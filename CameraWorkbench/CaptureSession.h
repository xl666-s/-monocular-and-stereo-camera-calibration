#pragma once
#include <windows.h>
#include <opencv2/imgcodecs.hpp>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace fs = std::filesystem;

inline cv::Mat loadPicture(const fs::path& path) {
    std::ifstream in(path,std::ios::binary|std::ios::ate);
    const auto length=in.tellg();
    if (length<=0 || length>INT_MAX) return {};
    std::vector<unsigned char> bytes(static_cast<size_t>(length));
    in.seekg(0);
    if (!in.read(reinterpret_cast<char*>(bytes.data()),length)) return {};
    return cv::imdecode(bytes,cv::IMREAD_UNCHANGED);
}

struct BoardSpec {
    cv::Size inner{8,6};
    double squareMm=24.5;
    bool valid() const {
        return inner.width>=3 && inner.height>=3 && inner.width<=256 && inner.height<=256 &&
            squareMm>0 && squareMm<=5000 && std::isfinite(squareMm);
    }
};

struct CaptureSession {
    fs::path folder;
    int target=0, count=0;
    cv::Size size;
    std::wstring camera;
    bool half=false;
    bool stereo=false;
    BoardSpec board;

    fs::path imagePath(int number) const {
        std::wostringstream name;
        if (stereo) {
            name<<L"pair_"<<std::setfill(L'0')<<std::setw(2)<<number;
            return folder/name.str();
        }
        name<<L"image_"<<std::setfill(L'0')<<std::setw(5)<<number<<L".png";
        return folder/name.str();
    }
    static CaptureSession open(const fs::path& parent,int requested,const std::wstring& device,bool crop,
                               bool stereoMode,BoardSpec spec) {
        CaptureSession s;
        s.stereo=stereoMode;
        s.board=spec;
        const auto config=stereoMode?L"stereo_session.yml":L"mono_session.yml";
        if (fs::exists(parent/(stereoMode?L"mono_session.yml":L"stereo_session.yml")))
            throw std::runtime_error("请切换到此数据集对应的采集模式再续采。");
        if (fs::exists(parent/config)) {
            s.folder=parent;
            std::ifstream file(parent/config,std::ios::binary);
            std::string bytes((std::istreambuf_iterator<char>(file)),{});
            cv::FileStorage meta(bytes,cv::FileStorage::READ|cv::FileStorage::MEMORY);
            s.target=int(meta["target"]);
            if (int(meta["format"])!=1 || s.target<1 || s.target>9999)
                throw std::runtime_error("采集目录中的会话参数无效。");
            s.camera=fs::u8path(std::string(meta["camera"])).wstring();
            s.half=int(meta["left_half"])!=0;
            if (stereoMode || !meta["board_inner_cols"].empty()) {
                s.board={{int(meta["board_inner_cols"]),int(meta["board_inner_rows"])},double(meta["square_mm"])};
                if (!s.board.valid()) throw std::runtime_error("无效的棋盘参数。");
            }
            for (int i=1;i<=s.target;++i) {
                if (!fs::exists(s.imagePath(i))) continue;
                if (i!=s.count+1) throw std::runtime_error("Missing image in session sequence");
                if (stereoMode && (!fs::is_regular_file(s.imagePath(i)/"left.png") ||
                    !fs::is_regular_file(s.imagePath(i)/"right.png") || !fs::is_regular_file(s.imagePath(i)/"capture.yml")))
                    throw std::runtime_error("已有组缺少左右图或采集参数，请检查采集目录。");
                if (i==1) {
                    s.size=loadPicture(stereoMode?s.imagePath(i)/"left.png":s.imagePath(i)).size();
                    if (s.size.empty()) throw std::runtime_error("Cannot read first session image");
                    if (stereoMode && loadPicture(s.imagePath(i)/"right.png").size()!=s.size)
                        throw std::runtime_error("首组左右图尺寸不同或图像损坏。");
                }
                ++s.count;
            }
        } else {
            if (requested<1 || requested>9999) throw std::runtime_error("Target out of range");
            s.target=requested; s.camera=device; s.half=crop;
            SYSTEMTIME t; GetLocalTime(&t);
            wchar_t stamp[80];
            if (!spec.valid()) throw std::runtime_error("请填写正确的棋盘内角点数和格边长。");
            swprintf_s(stamp,L"%ls_%04u%02u%02u_%02u%02u%02u",stereoMode?L"Stereo":L"Mono",t.wYear,t.wMonth,t.wDay,t.wHour,t.wMinute,t.wSecond);
            for (int i=0;;++i) {
                s.folder=parent/(std::wstring(stamp)+(i?L"_"+std::to_wstring(i):L""));
                if (fs::create_directory(s.folder)) break;
            }
            cv::FileStorage meta("session.yml",cv::FileStorage::WRITE|cv::FileStorage::MEMORY);
            meta<<"format"<<1<<"target"<<s.target<<"camera"<<fs::path(device).u8string()<<"left_half"<<int(crop);
            meta<<"board_inner_cols"<<spec.inner.width<<"board_inner_rows"<<spec.inner.height<<"square_mm"<<spec.squareMm;
            auto data=meta.releaseAndGetString();
            std::ofstream file;
            file.exceptions(std::ios::badbit|std::ios::failbit);
            file.open(s.folder/config,std::ios::binary);
            file<<data; file.close();
        }
        return s;
    }
    static void writePng(const fs::path& path,const cv::Mat& image) {
        if ((image.depth()!=CV_8U && image.depth()!=CV_16U) ||
            (image.channels()!=1 && image.channels()!=3 && image.channels()!=4))
            throw std::runtime_error("Unsupported pixel format");
        std::vector<uchar> bytes;
        if (!cv::imencode(".png",image,bytes)) throw std::runtime_error("PNG encoding failed");
        std::ofstream file;
        file.exceptions(std::ios::badbit|std::ios::failbit);
        file.open(path,std::ios::binary);
        file.write(reinterpret_cast<const char*>(bytes.data()),bytes.size());
        file.close();
    }
    void append(const cv::Mat& image,const cv::Mat& right={}) {
        if (count>=target) throw std::runtime_error("已达到目标组数。");
        if (image.empty() || (!size.empty() && size!=image.size()))
            throw std::runtime_error("图像尺寸与本次数据集不一致。");
        if (stereo && (right.empty() || right.size()!=image.size()))
            throw std::runtime_error("需要一对同尺寸的左右图。");
        if (!stereo && !right.empty()) throw std::runtime_error("单目模式仅接受一张图像。");
        fs::path final=imagePath(count+1);
        fs::path temp=final.wstring()+L"."+std::to_wstring(GetCurrentProcessId())+L".tmp";
        if (stereo && !fs::create_directory(temp)) throw std::runtime_error("临时目录已存在。");
        try {
            if (stereo) {
                writePng(temp/"left.png",image);
                writePng(temp/"right.png",right);
                cv::FileStorage y("capture.yml",cv::FileStorage::WRITE|cv::FileStorage::MEMORY);
                y<<"group"<<count+1<<"board_inner_cols"<<board.inner.width<<"board_inner_rows"<<board.inner.height
                 <<"square_size_m"<<board.squareMm/1000.<<"image_width"<<image.cols<<"image_height"<<image.rows<<"swapped"<<0;
                std::ofstream out;
                out.exceptions(std::ios::badbit|std::ios::failbit);
                out.open(temp/"capture.yml",std::ios::binary);
                out<<y.releaseAndGetString(); out.close();
            } else writePng(temp,image);
            if (!MoveFileExW(temp.c_str(),final.c_str(),MOVEFILE_WRITE_THROUGH))
                throw std::runtime_error("Image already exists or cannot be saved");
        } catch (...) {
            std::error_code ignored; fs::remove_all(temp,ignored); throw;
        }
        size=image.size(); ++count;
    }
};
