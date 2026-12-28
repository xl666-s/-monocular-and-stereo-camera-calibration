#include "MonoReprojection.h"
#include <opencv2/calib.hpp>
#include <opencv2/geometry/3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>

MonoReprojection::MonoReprojection(const fs::path& file) {
    std::ifstream input(file,std::ios::binary);
    if (!input) throw std::runtime_error("无法读取单目标定文件。");
    std::string yaml(std::istreambuf_iterator<char>(input),{});
    cv::FileStorage f(yaml,cv::FileStorage::READ|cv::FileStorage::MEMORY);
    if (!f.isOpened() || f["K"].empty() || f["D"].empty())
        throw std::runtime_error("请选择单目标定生成的 mono.yml，文件需包含内参 K 和畸变系数 D。");
    size={int(f["image_width"]),int(f["image_height"])};
    board={{int(f["board_inner_cols"]),int(f["board_inner_rows"])},1000.*double(f["square_size_m"])};
    if (size.empty() || size.width>INT_MAX/2 || !board.valid())
        throw std::runtime_error("标定文件中的图像尺寸、棋盘内角点数或格边长无效。");
    K=f["K"].mat();
    distortion=f["D"].mat();
    auto valid=[](const cv::Mat& m) {
        return !m.empty() && (m.type()==CV_32F || m.type()==CV_64F) && cv::checkRange(m);
    };
    size_t n=distortion.total();
    if (!valid(K) || K.size()!=cv::Size(3,3) || !valid(distortion) ||
        (distortion.rows!=1 && distortion.cols!=1) || (n!=4 && n!=5 && n!=8 && n!=12 && n!=14))
        throw std::runtime_error("标定文件中的 K 或 D 矩阵无效。");
    K.convertTo(K,CV_64F);
    if (K.at<double>(0,0)<=0 || K.at<double>(1,1)<=0 || std::abs(K.at<double>(2,2)-1)>1e-6)
        throw std::runtime_error("标定文件中的相机内参无效。");
    for (int r=0;r<board.inner.height;++r)
        for (int c=0;c<board.inner.width;++c)
            grid.emplace_back(float(c*board.squareMm*.001),float(r*board.squareMm*.001),0.f);
}

std::optional<ReprojectionError> MonoReprojection::overlay(cv::Mat& bgr) const {
    if (bgr.size()!=size || bgr.type()!=CV_8UC3)
        throw std::runtime_error("检验图像必须与标定分辨率一致。");
    cv::Mat gray;
    cv::cvtColor(bgr,gray,cv::COLOR_BGR2GRAY);
    std::vector<cv::Point2f> observed, projected;
    if (!cv::findChessboardCorners(gray,board.inner,observed,
            cv::CALIB_CB_FAST_CHECK|cv::CALIB_CB_ADAPTIVE_THRESH|cv::CALIB_CB_NORMALIZE_IMAGE))
        return {};
    cv::cornerSubPix(gray,observed,{11,11},{-1,-1},{cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,.001});
    cv::Mat rvec,tvec;
    if (!cv::solvePnP(grid,observed,K,distortion,rvec,tvec) ||
        !cv::checkRange(rvec) || !cv::checkRange(tvec) || tvec.at<double>(2)<=0) return {};
    cv::projectPoints(grid,rvec,tvec,K,distortion,projected);
    double sumSquared=0, maxSquared=0;
    size_t worst=0;
    for (size_t i=0;i<observed.size();++i) {
        cv::Point2d d=cv::Point2d(projected[i])-cv::Point2d(observed[i]);
        double squared=d.dot(d);
        if (!std::isfinite(squared)) return {};
        sumSquared+=squared;
        if (squared>maxSquared) { maxSquared=squared; worst=i; }
    }
    for (size_t i=0;i<observed.size();++i) {
        cv::circle(bgr,observed[i],5,{50,230,50},1,cv::LINE_AA);
        cv::drawMarker(bgr,projected[i],{40,70,255},cv::MARKER_CROSS,7,1,cv::LINE_AA);
    }
    cv::circle(bgr,observed[worst],9,{30,220,255},2,cv::LINE_AA);
    return ReprojectionError{std::sqrt(sumSquared/grid.size()),std::sqrt(maxSquared)};
}
