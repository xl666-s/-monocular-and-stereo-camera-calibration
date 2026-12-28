#include "StereoCalibration.h"
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
namespace {
using Corners = std::vector<cv::Point2f>;

struct Board {
    cv::Size inner, image;
    double meters = 0;
    int swapped = 0;
};

struct Pair {
    fs::path dir;
    Corners left, right;
    std::string status;
};

struct Solution {
    cv::Mat K1, D1, K2, D2, R, T, E, F, R1, R2, P1, P2, Q;
    cv::Rect roi1, roi2;
    double rms;
};

std::string readFile(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("Cannot read " + path.u8string());
    return std::string(std::istreambuf_iterator<char>(in), {});
}

void writeFile(const fs::path& path, const char* data, size_t size) {
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(path, std::ios::binary);
    out.write(data, static_cast<std::streamsize>(size));
    out.close();
}

Board readBoard(const fs::path& dir) {
    auto file = dir / "capture.yml";
    if (!fs::exists(file)) file = dir / "corners.yml";
    cv::FileStorage meta(readFile(file), cv::FileStorage::READ | cv::FileStorage::MEMORY);
    Board b;
    meta["board_inner_cols"] >> b.inner.width;
    meta["board_inner_rows"] >> b.inner.height;
    meta["image_width"] >> b.image.width;
    meta["image_height"] >> b.image.height;
    meta["square_size_m"] >> b.meters;
    meta["swapped"] >> b.swapped;
    if (b.inner.width < 3 || b.inner.height < 3 || b.image.width <= 0 || b.image.height <= 0 ||
        !(b.meters > 0) || !std::isfinite(b.meters))
        throw std::runtime_error("Invalid capture metadata in " + dir.u8string());
    return b;
}

cv::Mat imageAt(const fs::path& file, int mode) {
    const auto bytes = readFile(file);
    cv::Mat raw(1, static_cast<int>(bytes.size()), CV_8U, const_cast<char*>(bytes.data()));
    cv::Mat image = cv::imdecode(raw, mode);
    if (image.empty()) throw std::runtime_error("Invalid image " + file.u8string());
    return image;
}

bool find(const fs::path& path, const Board& b, Corners& corners) {
    cv::Mat image = imageAt(path, cv::IMREAD_GRAYSCALE);
    if (image.size() != b.image) throw std::runtime_error("Unexpected resolution in " + path.u8string());
    if (cv::findChessboardCornersSB(image, b.inner, corners, cv::CALIB_CB_NORMALIZE_IMAGE))
        return true;
    if (!cv::findChessboardCorners(image, b.inner, corners,
                                   cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE))
        return false;
    cv::cornerSubPix(image, corners, {5,5}, {-1,-1},
                     {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 40, 0.001});
    return true;
}

void checkCancelled(const std::atomic<bool>& cancel) {
    if (cancel.load()) throw std::runtime_error("标定已取消。");
}

std::vector<Pair> detect(const fs::path& dataset, Board& board,
                         std::atomic<int>& progress, const std::atomic<bool>& cancel) {
    std::vector<fs::path> dirs;
    for (const auto& entry : fs::directory_iterator(dataset)) {
        const std::string name = entry.path().filename().u8string();
        if (entry.is_directory() && name.size() >= 7 && name.size() <= 9 && name.substr(0,5) == "pair_" &&
            name.find_first_not_of("0123456789",5) == std::string::npos)
            dirs.push_back(entry.path());
    }
    if (dirs.empty()) throw std::runtime_error("所选目录中没有 pair_XX 图像组：" + dataset.u8string());
    std::sort(dirs.begin(), dirs.end(), [](const fs::path& a,const fs::path& b) {
        auto x=a.filename().string(), y=b.filename().string();
        return x.size()==y.size()?x<y:x.size()<y.size();
    });
    board = readBoard(dirs.front());
    std::vector<Pair> pairs;
    for (const auto& dir : dirs) {
        checkCancelled(cancel);
        Board b = readBoard(dir);
        if (b.inner != board.inner || b.image != board.image || b.swapped != board.swapped ||
            std::abs(b.meters - board.meters) > 1e-10)
            throw std::runtime_error("棋盘参数、分辨率或左右顺序与其他组不一致：" + dir.u8string());
        Pair p{dir, {}, {}, "ok"};
        bool left = find(dir / "left.png", b, p.left);
        bool right = find(dir / "right.png", b, p.right);
        if (!left || !right) p.status = left ? "missing_right" : right ? "missing_left" : "missing_both";
        else if ((p.left.back()-p.left.front()).dot(p.right.back()-p.right.front()) < 0)
            std::reverse(p.right.begin(), p.right.end());
        pairs.push_back(std::move(p));
        progress = static_cast<int>(80 * pairs.size() / dirs.size());
    }
    return pairs;
}

Solution fit(const Board& b, const std::vector<Pair>& pairs, const std::vector<size_t>& indices) {
    std::vector<cv::Point3f> grid;
    for (int row = 0; row < b.inner.height; ++row)
        for (int col = 0; col < b.inner.width; ++col)
            grid.emplace_back(float(col*b.meters), float(row*b.meters), 0.f);
    std::vector<std::vector<cv::Point3f>> object(indices.size(), grid);
    std::vector<Corners> left, right;
    for (auto i : indices) { left.push_back(pairs[i].left); right.push_back(pairs[i].right); }
    Solution s;
    cv::calibrateCamera(object,left,b.image,s.K1,s.D1,cv::noArray(),cv::noArray());
    cv::calibrateCamera(object,right,b.image,s.K2,s.D2,cv::noArray(),cv::noArray());
    s.rms = cv::stereoCalibrate(object,left,right,s.K1,s.D1,s.K2,s.D2,b.image,
                                s.R,s.T,s.E,s.F,cv::CALIB_USE_INTRINSIC_GUESS);
    if (!std::isfinite(s.rms) || !(cv::norm(s.T) > 0))
        throw std::runtime_error("Degenerate stereo fit.");
    cv::stereoRectify(s.K1,s.D1,s.K2,s.D2,b.image,s.R,s.T,s.R1,s.R2,s.P1,s.P2,s.Q,
                      cv::CALIB_ZERO_DISPARITY,0,b.image,&s.roi1,&s.roi2);
    if (!cv::checkRange(s.Q) || std::abs(s.P2.at<double>(0,3)) <= std::abs(s.P2.at<double>(1,3)))
        throw std::runtime_error("Expected a horizontal rectified pair.");
    return s;
}

std::vector<double> verticalErrors(const Pair& pair, const Solution& s) {
    Corners a,b;
    cv::undistortPoints(pair.left,a,s.K1,s.D1,s.R1,s.P1);
    cv::undistortPoints(pair.right,b,s.K2,s.D2,s.R2,s.P2);
    std::vector<double> errors;
    for (size_t i = 0; i < a.size(); ++i) errors.push_back(std::abs(a[i].y - b[i].y));
    return errors;
}

double quantile(std::vector<double> errors, double fraction) {
    std::sort(errors.begin(),errors.end());
    double index = fraction * (errors.size()-1);
    size_t lo = static_cast<size_t>(index), hi = static_cast<size_t>(std::ceil(index));
    return errors[lo] + (index-lo)*(errors[hi]-errors[lo]);
}

void preview(const fs::path& file, const Pair& p, const Board& b, const Solution& s) {
    cv::Mat panes[2];
    for (int i = 0; i < 2; ++i) {
        auto raw = imageAt(p.dir / (i ? "right.png" : "left.png"),cv::IMREAD_COLOR);
        cv::Mat mx,my;
        cv::initUndistortRectifyMap(i?s.K2:s.K1,i?s.D2:s.D1,i?s.R2:s.R1,i?s.P2:s.P1,
                                    b.image,CV_16SC2,mx,my);
        cv::remap(raw,panes[i],mx,my,cv::INTER_LINEAR);
    }
    cv::Mat both;
    cv::hconcat(panes[0],panes[1],both);
    for (int y = 20; y < both.rows; y += 40)
        cv::line(both,{0,y},{both.cols-1,y},{40,200,40},1);
    std::vector<uchar> png;
    if (!cv::imencode(".png",both,png)) throw std::runtime_error("Preview encoding failed.");
    writeFile(file,reinterpret_cast<const char*>(png.data()),png.size());
}

} // namespace

StereoCalibrationResult calibrateStereo(const fs::path& dataset, const fs::path& output,
                                        std::atomic<int>& progress, const std::atomic<bool>& cancel) {
    Board board;
    auto pairs = detect(dataset, board, progress, cancel);
    std::vector<size_t> all, training, held;
    for (size_t i = 0; i < pairs.size(); ++i) {
        if (pairs[i].status != "ok") continue;
        all.push_back(i);
        (all.size()%5 == 0 ? held : training).push_back(i);
    }
    if (all.size() < 10)
        throw std::runtime_error("至少需要 10 组左右均检出棋盘的图像，当前有效 " + std::to_string(all.size()) + " / " + std::to_string(pairs.size()) + " 组。");
    checkCancelled(cancel);
    progress = 82;
    Solution validation = fit(board,pairs,training);
    checkCancelled(cancel);
    progress = 90;
    Solution s = fit(board,pairs,all);
    checkCancelled(cancel);
    progress = 97;
    std::ostringstream report;
    report << "pair,detection,final_median_abs_dy_px,final_p95_abs_dy_px,holdout_median_abs_dy_px,holdout_p95_abs_dy_px\n";
    std::vector<double> checkErrors, finalErrors;
    std::vector<std::string> usedNames, heldNames;
    for (size_t i = 0; i < pairs.size(); ++i) {
        const auto name = pairs[i].dir.filename().string();
        report << name << ',' << pairs[i].status << ',';
        if (pairs[i].status != "ok") { report << ",,,\n"; continue; }
        usedNames.push_back(name);
        auto errors = verticalErrors(pairs[i],s);
        finalErrors.insert(finalErrors.end(),errors.begin(),errors.end());
        report << quantile(errors,.5) << ',' << quantile(errors,.95) << ',';
        if (std::find(held.begin(),held.end(),i) != held.end()) {
            heldNames.push_back(name);
            errors = verticalErrors(pairs[i],validation);
            checkErrors.insert(checkErrors.end(),errors.begin(),errors.end());
            report << quantile(errors,.5) << ',' << quantile(errors,.95);
        } else report << ',';
        report << '\n';
    }
    cv::FileStorage y("stereo.yml",cv::FileStorage::WRITE | cv::FileStorage::MEMORY);
    y << "opencv_version" << CV_VERSION << "image_width" << board.image.width << "image_height" << board.image.height
      << "board_inner_cols" << board.inner.width << "board_inner_rows" << board.inner.height
      << "square_size_m" << board.meters << "swapped" << board.swapped << "translation_unit" << "m"
      << "used_pairs" << usedNames << "holdout_pairs" << heldNames << "stereo_rms_px" << s.rms
      << "baseline_m" << cv::norm(s.T) << "final_median_abs_dy_px" << quantile(finalErrors,.5)
      << "final_p95_abs_dy_px" << quantile(finalErrors,.95)
      << "holdout_median_abs_dy_px" << quantile(checkErrors,.5) << "holdout_p95_abs_dy_px" << quantile(checkErrors,.95)
      << "K1" << s.K1 << "D1" << s.D1 << "K2" << s.K2 << "D2" << s.D2 << "R" << s.R << "T" << s.T
      << "E" << s.E << "F" << s.F << "R1" << s.R1 << "R2" << s.R2 << "P1" << s.P1 << "P2" << s.P2
      << "Q" << s.Q << "valid_roi_left" << s.roi1 << "valid_roi_right" << s.roi2;
    auto yaml = y.releaseAndGetString(), csv = report.str();
    checkCancelled(cancel);
    fs::create_directories(output);
    fs::path run;
    for (int i = 1; ; ++i) {
        run = output / ("run_" + std::to_string(i));
        if (fs::create_directory(run)) break;
    }
    try {
        writeFile(run / "pairs.csv",csv.data(),csv.size());
        preview(run / "rectified.png",pairs[all.front()],board,s);
        writeFile(run / "stereo.yml",yaml.data(),yaml.size());
    } catch (...) {
        std::error_code ec;
        for (auto name : {"pairs.csv", "rectified.png", "stereo.yml"}) fs::remove(run / name, ec);
        fs::remove(run, ec);
        throw;
    }
    progress = 100;
    return {run / "stereo.yml", all.size(), pairs.size(), s.rms, cv::norm(s.T),
            quantile(checkErrors,.5), quantile(checkErrors,.95)};
}
