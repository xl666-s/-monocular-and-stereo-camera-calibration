#include "MonoCalibration.h"
#include <cwctype>
#include <opencv2/calib.hpp>
#include <opencv2/geometry/3d.hpp>
#include <opencv2/objdetect.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>

namespace {
bool pictureFile(const fs::path& path) {
    auto ext=path.extension().wstring();
    for (auto& ch:ext) ch=static_cast<wchar_t>(std::towlower(ch));
    return ext==L".png" || ext==L".jpg" || ext==L".jpeg" || ext==L".bmp" || ext==L".tif" || ext==L".tiff";
}
using Corners=std::vector<cv::Point2f>;

// Zhang's constraints h1' B h2 = 0 and h1' B h1 = h2' B h2.
// First normalize image coordinates so the six SVD columns have comparable scales.
cv::Mat initialK(const Corners& plane,const std::vector<Corners>& observations,cv::Size size) {
    double s=std::max(size.width,size.height), mx=(size.width-1)*.5, my=(size.height-1)*.5;
    cv::Mat V(static_cast<int>(2*observations.size()),6,CV_64F);
    for (size_t i=0;i<observations.size();++i) {
        Corners uv=observations[i];
        for (auto& p:uv) p=cv::Point2f(float((p.x-mx)/s),float((p.y-my)/s));
        cv::Mat H=cv::findHomography(plane,uv,0);
        if (H.empty() || !cv::checkRange(H)) throw std::runtime_error("棋盘平面单应矩阵求解失败。");
        auto v=[&](int a,int b) {
            auto x=H.at<double>(0,a),y=H.at<double>(1,a),z=H.at<double>(2,a);
            auto X=H.at<double>(0,b),Y=H.at<double>(1,b),Z=H.at<double>(2,b);
            return cv::Vec<double,6>(x*X,x*Y+y*X,y*Y,z*X+x*Z,z*Y+y*Z,z*Z);
        };
        auto cross=v(0,1), diff=v(0,0)-v(1,1);
        for (int k=0;k<6;++k) {
            V.at<double>(int(2*i),k)=cross[k];
            V.at<double>(int(2*i+1),k)=diff[k];
        }
    }
    cv::SVD svd(V);
    if (svd.w.at<double>(4)<1e-6*svd.w.at<double>(0))
        throw std::runtime_error("图像姿态过于相似。请补拍几个不同倾角的棋盘。");
    const double* b=svd.vt.ptr<double>(5);
    double det=b[0]*b[2]-b[1]*b[1];
    double cy=(b[1]*b[3]-b[0]*b[4])/det;
    double lambda=b[5]-(b[3]*b[3]+cy*(b[1]*b[3]-b[0]*b[4]))/b[0];
    double fx=std::sqrt(lambda/b[0]),fy=std::sqrt(lambda*b[0]/det);
    double skew=-b[1]*fx*fx*fy/lambda;
    double cx=skew*cy/fy-b[3]*fx*fx/lambda;
    cv::Mat K=cv::Mat::eye(3,3,CV_64F);
    K.at<double>(0,0)=fx*s; K.at<double>(1,1)=fy*s;
    K.at<double>(0,2)=cx*s+mx; K.at<double>(1,2)=cy*s+my;
    if (!cv::checkRange(K) || !(fx>0 && fy>0) || K.at<double>(0,2)<0 ||
        K.at<double>(0,2)>=size.width || K.at<double>(1,2)<0 || K.at<double>(1,2)>=size.height)
        throw std::runtime_error("内参初值无效，请核对棋盘规格并增加不同位置、倾角的照片。");
    return K;
}

void active(const std::atomic<bool>& cancel) {
    if (cancel.load()) throw std::runtime_error("标定已取消。");
}
}

MonoCalibrationResult calibrateMono(const fs::path& folder,BoardSpec board,std::atomic<int>& progress,
                                    const std::atomic<bool>& cancel) {
    if (!board.valid()) throw std::runtime_error("请检查棋盘内角点数和格边长。");
    if (fs::exists(folder/"stereo_session.yml"))
        throw std::runtime_error("请选择单目图像目录。");
    bool session=fs::is_regular_file(folder/"mono_session.yml");
    std::vector<fs::path> files, used;
    for (const auto& e:fs::directory_iterator(folder)) {
        if (!e.is_regular_file() || !pictureFile(e.path())) continue;
        auto name=e.path().filename().wstring();
        if (session && !(name.size()==15 && name.substr(0,6)==L"image_" &&
            name.substr(6,5).find_first_not_of(L"0123456789")==std::wstring::npos &&
            name.substr(11)==L".png")) continue;
        files.push_back(e.path());
    }
    std::sort(files.begin(),files.end());
    if (files.size()<3) throw std::runtime_error("至少需要三张从不同角度拍摄的单目棋盘图像。");
    cv::Size size;
    std::vector<Corners> observed;
    std::vector<std::pair<std::string,std::string>> skipped;
    for (size_t i=0;i<files.size();++i) {
        active(cancel);
        auto image=loadPicture(files[i]);
        if (image.empty()) { skipped.emplace_back(files[i].filename().u8string(),"unreadable"); continue; }
        if (size.empty()) size=image.size();
        if (image.size()!=size) throw std::runtime_error("目录内图像分辨率不一致："+files[i].filename().u8string());
        cv::Mat gray;
        if (image.channels()==1) gray=image;
        else cv::cvtColor(image,gray,image.channels()==4?cv::COLOR_BGRA2GRAY:cv::COLOR_BGR2GRAY);
        if (gray.depth()!=CV_8U) cv::normalize(gray,gray,0,255,cv::NORM_MINMAX,CV_8U);
        Corners corners;
        if (cv::findChessboardCorners(gray,board.inner,corners,cv::CALIB_CB_ADAPTIVE_THRESH|cv::CALIB_CB_NORMALIZE_IMAGE)) {
            cv::cornerSubPix(gray,corners,{11,11},{-1,-1},{cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,.001});
        } else if (!cv::findChessboardCornersSB(gray,board.inner,corners,cv::CALIB_CB_NORMALIZE_IMAGE)) {
            skipped.emplace_back(files[i].filename().u8string(),"corners_not_found");
            progress=int(85*(i+1)/files.size()); continue;
        }
        observed.push_back(std::move(corners)); used.push_back(files[i]);
        progress=int(85*(i+1)/files.size());
    }
    if (observed.size()<3) throw std::runtime_error("仅识别到 "+std::to_string(observed.size())+" 张完整棋盘。请核对内角点列数、行数。");
    Corners plane;
    std::vector<cv::Point3f> grid;
    for (int r=0;r<board.inner.height;++r) for (int c=0;c<board.inner.width;++c) {
        plane.emplace_back(float(c*board.squareMm*.001),float(r*board.squareMm*.001));
        grid.emplace_back(plane.back().x,plane.back().y,0.f);
    }
    active(cancel);
    MonoCalibrationResult result;
    result.K=initialK(plane,observed,size);
    cv::Mat seed=result.K.clone();
    result.used=int(used.size()); result.total=int(files.size());
    std::vector<cv::Mat> rv,tv;
    std::vector<std::vector<cv::Point3f>> objects(used.size(),grid);
    progress=90;
    result.rms=cv::calibrateCamera(objects,observed,size,result.K,result.distortion,rv,tv,
        cv::CALIB_USE_INTRINSIC_GUESS|cv::CALIB_ZERO_TANGENT_DIST|cv::CALIB_FIX_K3,
        {cv::TermCriteria::COUNT|cv::TermCriteria::EPS,100,1e-10});
    if (!std::isfinite(result.rms) || !cv::checkRange(result.K) || !cv::checkRange(result.distortion))
        throw std::runtime_error("优化未得到有效的相机参数。");
    active(cancel);
    cv::FileStorage y("mono.yml",cv::FileStorage::WRITE|cv::FileStorage::MEMORY);
    y<<"method"<<"Zhang_planar_SVD_LM"<<"image_width"<<size.width<<"image_height"<<size.height
     <<"board_inner_cols"<<board.inner.width<<"board_inner_rows"<<board.inner.height<<"square_size_m"<<board.squareMm*.001
     <<"translation_unit"<<"m"<<"initial_K"<<seed<<"K"<<result.K<<"D"<<result.distortion
     <<"distortion_order"<<"k1,k2,p1,p2,k3"<<"rms_px"<<result.rms<<"used_count"<<result.used<<"total_count"<<result.total;
    y<<"views"<<"[";
    for (size_t i=0;i<used.size();++i) {
        Corners projected; cv::projectPoints(grid,rv[i],tv[i],result.K,result.distortion,projected);
        double sum=0, squared=0;
        for (size_t j=0;j<grid.size();++j) {
            double e=cv::norm(projected[j]-observed[i][j]); sum+=e; squared+=e*e;
        }
        result.meanError+=sum;
        y<<"{"<<"file"<<used[i].filename().u8string()<<"rms_px"<<std::sqrt(squared/grid.size())
         <<"mean_error_px"<<sum/grid.size()<<"rvec"<<rv[i]<<"tvec"<<tv[i]<<"}";
    }
    result.meanError/=double(used.size())*grid.size();
    y<<"]"<<"mean_error_px"<<result.meanError<<"skipped"<<"[";
    for (auto& entry:skipped) y<<"{"<<"file"<<entry.first<<"reason"<<entry.second<<"}";
    y<<"]";
    auto bytes=y.releaseAndGetString();
    auto parent=folder/"mono_calibration"; fs::create_directories(parent);
    for (int n=1;;++n) {
        auto run=parent/("run_"+std::to_string(n));
        if (!fs::create_directory(run)) continue;
        auto temp=run/"mono.tmp";
        result.file=run/"mono.yml";
        try {
            std::ofstream out; out.exceptions(std::ios::badbit|std::ios::failbit);
            out.open(temp,std::ios::binary); out<<bytes; out.close(); fs::rename(temp,result.file);
        } catch (...) {std::error_code ec; fs::remove(temp,ec); fs::remove(run,ec); throw;}
        break;
    }
    progress=100; return result;
}
