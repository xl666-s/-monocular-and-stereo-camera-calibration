#include "StereoFaceDistance.h"
#include "facedetectcnn.h"
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <optional>
#include <sstream>

namespace face_distance {

Stereo::Stereo(const std::filesystem::path& calibration) {
    std::ifstream input(calibration, std::ios::binary);
    if (!input) throw std::runtime_error("无法读取所选标定文件。");
    std::string yaml(std::istreambuf_iterator<char>(input), {});
    cv::FileStorage f(yaml, cv::FileStorage::READ | cv::FileStorage::MEMORY);
    if (!f.isOpened() || f["Q"].empty() || std::string(f["translation_unit"]) != "m")
        throw std::runtime_error("请选择双目标定生成的 stereo.yml（含 Q 矩阵，平移单位为米）。");
    size = {int(f["image_width"]), int(f["image_height"])};
    if (size.width < 2 || size.height < 2 || size.width > 16383 || size.height > 32766 ||
        static_cast<int64_t>(size.width)*size.height > 32000000)
        throw std::runtime_error("标定文件中的单眼图像尺寸无效。");
    const int order = int(f["swapped"]);
    if (order != 0 && order != 1) throw std::runtime_error("标定文件中的左右顺序无效。");
    swapped = order != 0;
    f["board_inner_cols"] >> boardInner.width;
    f["board_inner_rows"] >> boardInner.height;
    f["square_size_m"] >> squareMeters;
    auto matrix = [&](const std::string& key) {
        cv::Mat m = f[key].mat();
        if (m.empty() || (m.type()!=CV_32F && m.type()!=CV_64F) || !cv::checkRange(m))
            throw std::runtime_error("标定矩阵无效：" + key);
        m.convertTo(m,CV_64F);
        return m;
    };
    cv::Mat Q=matrix("Q");
    if (Q.size()!=cv::Size(4,4) || Q.at<double>(3,2)==0 || Q.at<double>(2,3)<=0)
        throw std::runtime_error("水平双目重投影矩阵 Q 无效。");
    q=Q;
    for (int i=0; i<2; ++i) {
        auto eye=std::to_string(i+1);
        cv::Mat K=matrix("K"+eye), D=matrix("D"+eye), R=matrix("R"+eye), P=matrix("P"+eye);
        if (K.size()!=cv::Size(3,3) || R.size()!=cv::Size(3,3) || P.size()!=cv::Size(4,3) ||
            K.at<double>(0,0)<=0 || K.at<double>(1,1)<=0 ||
            (i==1 && std::abs(P.at<double>(0,3))<=std::abs(P.at<double>(1,3))))
            throw std::runtime_error("请选择水平双目相机的有效标定参数。");
        cv::initUndistortRectifyMap(K,D,R,P,size,CV_16SC2,map1[i],map2[i]);
    }
}

namespace {
std::vector<Face> detect(const cv::Mat& full, std::vector<unsigned char>& buffer) {
    cv::Mat small;
    cv::resize(full, small, {}, .5, .5, cv::INTER_AREA);
    auto infer = [&] {
        return facedetect_cnn(buffer.data(), small.data, small.cols, small.rows,
                              static_cast<int>(small.step));
    };
    // YuNet lazily initializes shared weights on the first inference.
    static std::once_flag initialize;
    int* result = nullptr;
    std::call_once(initialize, [&] { result = infer(); });
    if (!result) result = infer();
    std::vector<Face> faces;
    for (int i = 0; result && i < *result; ++i) {
        const short* p = reinterpret_cast<const short*>(result+1) + 142*i;
        Face face;
        face.box = cv::Rect(2*p[1], 2*p[2], 2*p[3], 2*p[4]) & cv::Rect({},full.size());
        if (face.box.empty()) continue;
        for (int k = 0; k < 5; ++k)
            face.points[k] = {2*p[5+2*k], 2*p[6+2*k]};
        faces.push_back(face);
    }
    return faces;
}

double median(std::vector<double> values) {
    std::sort(values.begin(),values.end());
    return (values[(values.size()-1)/2] + values[values.size()/2]) * .5;
}

// Search along the rectified epipolar line around the landmark predicted by the right detector.
std::optional<double> disparity(const cv::Mat& left, const cv::Mat& right, cv::Point a,
                                cv::Point b, int radius, int search) {
    cv::Rect patch(a.x-radius,a.y-radius,2*radius+1,2*radius+1);
    cv::Rect strip(b.x-search-radius,a.y-radius-1,2*(search+radius)+1,2*radius+3);
    cv::Rect bounds({}, left.size());
    if ((patch & bounds) != patch || (strip & bounds) != strip) return {};
    cv::Scalar mean, deviation;
    cv::meanStdDev(left(patch),mean,deviation);
    if (deviation[0] < 4) return {};
    cv::Mat scores;
    cv::matchTemplate(right(strip),left(patch),scores,cv::TM_CCOEFF_NORMED);
    cv::Point best;
    double score;
    cv::minMaxLoc(scores,nullptr,&score,nullptr,&best);
    if (score < .72 || best.x == 0 || best.x == scores.cols-1) return {};
    for (int x = 0; x < scores.cols; ++x) {
        if (std::abs(x-best.x) <= 3) continue;
        for (int y = 0; y < scores.rows; ++y)
            if (scores.at<float>(y,x) > score-.025) return {};
    }
    const float* row = scores.ptr<float>(best.y);
    double denom = 2*row[best.x] - row[best.x-1] - row[best.x+1];
    double sub = denom > 1e-6 ? .5*(row[best.x+1]-row[best.x-1])/denom : 0.;
    double dx = a.x - (strip.x + radius + best.x + sub);
    return std::abs(dx) >= 2 ? std::optional<double>(dx) : std::nullopt;
}

std::optional<Reading> measure(const Face& a, const Face& b, const cv::Mat& left,
                               const cv::Mat& right, const cv::Matx44d& q) {
    double ratio = double(b.box.width) / a.box.width;
    if (ratio < .72 || ratio > 1.38) return {};
    int search = std::clamp(a.box.width/14,8,30);
    int radius = std::clamp(a.box.width/18,6,15);
    std::vector<double> disps, ranges;
    for (size_t k = 0; k < a.points.size(); ++k) {
        auto p = a.points[k], r = b.points[k];
        if (std::abs(p.y-r.y) > search || (q(3,2)>0 ? p.x-r.x : r.x-p.x) < 2-search) continue;
        auto d = disparity(left,right,p,r,radius,search);
        if (!d) continue;
        auto h = q * cv::Vec4d(p.x,p.y,*d,1);
        if (h[3] <= 0 || h[2]/h[3] <= 0) continue;
        disps.push_back(*d);
        ranges.push_back(cv::norm(cv::Vec3d(h[0],h[1],h[2]))/h[3]);
    }
    if (disps.size() < 3) return {};
    double typical = median(disps);
    std::vector<double> inliers;
    for (size_t i = 0; i < disps.size(); ++i)
        if (std::abs(disps[i]-typical) <= std::max(1.0,.13*std::abs(typical)))
            inliers.push_back(ranges[i]);
    if (inliers.size() < 3) return {};
    return Reading{median(inliers), static_cast<int>(inliers.size())};
}

std::vector<Face> track(const std::vector<Face>& faces, const cv::Mat& previous,
                        const cv::Mat& current, cv::Size fullSize) {
    if (faces.empty()) return {};
    std::vector<cv::Point2f> from, to, back;
    for (const auto& f : faces)
        for (auto p : f.points) from.emplace_back(p.x*.5f,p.y*.5f);
    std::vector<uchar> ok, reverseOk;
    std::vector<float> error, reverseError;
    cv::calcOpticalFlowPyrLK(previous,current,from,to,ok,error,{15,15},2);
    cv::calcOpticalFlowPyrLK(current,previous,to,back,reverseOk,reverseError,{15,15},2);
    std::vector<Face> updated;
    for (size_t i=0; i<faces.size(); ++i) {
        Face face = faces[i];
        cv::Point2d centerBefore{}, centerAfter{};
        bool valid = true;
        for (size_t k=0; k<face.points.size(); ++k) {
            const auto n = i*face.points.size()+k;
            if (!ok[n] || !reverseOk[n] || error[n]>20 || cv::norm(back[n]-from[n])>1.0 ||
                !cv::Rect({},current.size()).contains(cv::Point(to[n]))) {
                valid = false;
                break;
            }
            centerBefore += cv::Point2d(face.points[k]);
            face.points[k] = cv::Point(to[n]*2);
            centerAfter += cv::Point2d(face.points[k]);
        }
        if (!valid) continue;
        centerBefore *= .2;
        centerAfter *= .2;
        const auto& old = faces[i];
        double oldSpan = cv::norm(old.points[0]-old.points[1]);
        double scale = cv::norm(face.points[0]-face.points[1])/std::max(1.,oldSpan);
        if (scale<.8 || scale>1.25) continue;
        auto corner = [&](cv::Point p) {
            return cv::Point(centerAfter + (cv::Point2d(p)-centerBefore)*scale);
        };
        face.box = cv::Rect(corner(old.box.tl()),corner(old.box.br())) & cv::Rect({},fullSize);
        if (!face.box.empty()) updated.push_back(face);
    }
    return updated;
}

} // namespace

FrameResult process(const cv::Mat& left, const cv::Mat& right, const Stereo& stereo,
                    DetectorBuffers& buffers, Tracking* tracking) {
    cv::Mat rect[2];
    for (int eye=0;eye<2;++eye) {
        const auto& raw=eye ? right : left;
        if (raw.size()!=stereo.size || raw.type()!=CV_8UC3)
            throw std::runtime_error("Eye images must match the BGR calibration resolution.");
        cv::remap(raw,rect[eye],stereo.map1[eye],stereo.map2[eye],cv::INTER_LINEAR);
    }
    auto result=analyzeFaces(rect[0],rect[1],stereo,buffers,tracking);
    result.preview=rect[0];
    drawFaces(result.preview,result.marks);
    return result;
}

FrameResult analyzeFaces(const cv::Mat& rectLeft,const cv::Mat& rectRight,const Stereo& stereo,
                         DetectorBuffers& buffers,Tracking* tracking) {
    const cv::Mat rect[2]={rectLeft,rectRight};
    cv::Mat gray[2];
    std::vector<Face> faces[2];
    const bool refresh = !tracking || Clock::now() >= tracking->nextDetection;
    cv::parallel_for_(cv::Range(0,2), [&](const cv::Range& range) {
        for (int eye = range.start; eye < range.end; ++eye) {
            cv::cvtColor(rect[eye],gray[eye],cv::COLOR_BGR2GRAY);
            if (refresh) faces[eye] = detect(rect[eye],buffers.eye[eye]);
            if (tracking) {
                cv::Mat small;
                if (!(refresh ? faces[eye] : tracking->faces[eye]).empty()) {
                    cv::resize(gray[eye],small,{},.5,.5,cv::INTER_AREA);
                    if (!refresh)
                        faces[eye] = track(tracking->faces[eye],tracking->previous[eye],small,stereo.size);
                }
                tracking->previous[eye] = small;
            }
        }
    }, 2);
    if (tracking) {
        if (refresh)
            tracking->nextDetection = Clock::now() + std::chrono::milliseconds(240);
        else if (faces[0].size()!=tracking->faces[0].size() || faces[1].size()!=tracking->faces[1].size())
            tracking->nextDetection = Clock::now();
        for (int eye=0; eye<2; ++eye) tracking->faces[eye] = faces[eye];
    }
    struct Match { size_t left, right; Reading value; };
    std::vector<Match> matches;
    std::vector<int> lCount(faces[0].size()), rCount(faces[1].size());
    for (size_t i=0; i<faces[0].size(); ++i)
        for (size_t j=0; j<faces[1].size(); ++j) {
            auto m = measure(faces[0][i],faces[1][j],gray[0],gray[1],stereo.q);
            if (m) { matches.push_back({i,j,*m}); ++lCount[i]; ++rCount[j]; }
        }
    FrameResult out;
    for (size_t i=0; i<faces[0].size(); ++i) {
        const auto& f = faces[0][i];
        std::string label = "No stereo match";
        bool matched=false;
        for (auto& m : matches) {
            if (m.left != i || lCount[i] != 1 || rCount[m.right] != 1) continue;
            std::ostringstream text;
            text << std::fixed << std::setprecision(1) << m.value.range*100 << " cm";
            label = text.str();
            matched=true;
            out.measured.push_back(m.value);
        }
        out.marks.push_back({f,std::move(label),matched});
    }
    return out;
}

void drawFaces(cv::Mat& image,const std::vector<FaceMark>& marks) {
    for (const auto& mark:marks) {
        const auto& f=mark.face;
        const auto& label=mark.label;
        cv::Scalar color=mark.matched ? cv::Scalar(60,235,80) : cv::Scalar(20,180,255);
        cv::rectangle(image,f.box,color,2);
        for (auto pt : f.points) cv::circle(image,pt,2,color,-1);
        const cv::Point anchor(std::clamp(f.box.x,0,std::max(0,image.cols-200)), std::max(25,f.box.y-7));
        cv::putText(image,label,anchor,cv::FONT_HERSHEY_SIMPLEX,.8,{0,0,0},4,cv::LINE_AA);
        cv::putText(image,label,anchor,cv::FONT_HERSHEY_SIMPLEX,.8,color,2,cv::LINE_AA);
    }
    if (marks.empty())
        cv::putText(image,"Waiting for face",{16,34},cv::FONT_HERSHEY_SIMPLEX,.8,{30,200,255},2);
}

} // namespace face_distance
