#include "StereoBoardSize.h"
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>
#include <algorithm>
#include <cmath>

namespace {
using Corners=std::vector<cv::Point2f>;

bool findGrid(const cv::Mat& rectified, cv::Size inner, Corners& corners) {
    cv::Mat gray;
    cv::cvtColor(rectified,gray,cv::COLOR_BGR2GRAY);
    constexpr int flags=cv::CALIB_CB_FAST_CHECK|cv::CALIB_CB_NORMALIZE_IMAGE|cv::CALIB_CB_ADAPTIVE_THRESH;
    bool found=false;
    if (gray.cols>=960 && gray.rows>=480) {
        cv::Mat small;
        cv::resize(gray,small,{},.5,.5,cv::INTER_AREA);
        found=cv::findChessboardCorners(small,inner,corners,flags);
        if (found)
            for (auto& p:corners) p=p*2.f+cv::Point2f(.5f,.5f);
    }
    if (!found && !cv::findChessboardCorners(gray,inner,corners,flags)) return false;
    cv::cornerSubPix(gray,corners,{5,5},{-1,-1},{cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,.001});
    return true;
}

double median(std::vector<double>& values) {
    std::sort(values.begin(),values.end());
    return .5*(values[(values.size()-1)/2]+values[values.size()/2]);
}

// Corner enumerations can start at different corners in the two images.
// After rectification both physical grid axes must have consistent directions.
Corners alignRight(const Corners& left,const Corners& right,cv::Size n) {
    const cv::Point2f leftX=left[n.width-1]-left.front(), leftY=left[left.size()-n.width]-left.front();
    for (int transpose=0; transpose<=(n.width==n.height); ++transpose) {
        for (int flipY=0;flipY<2;++flipY) for (int flipX=0;flipX<2;++flipX) {
            auto at=[&](int x,int y) {
                if (transpose) std::swap(x,y);
                if (flipX) x=n.width-1-x;
                if (flipY) y=n.height-1-y;
                return right[y*n.width+x];
            };
            auto aligned=[](cv::Point2f a, cv::Point2f b) {
                return a.dot(b)>.85*cv::norm(a)*cv::norm(b);
            };
            if (!aligned(leftX,at(n.width-1,0)-at(0,0)) || !aligned(leftY,at(0,n.height-1)-at(0,0))) continue;
            Corners ordered;
            for (int y=0;y<n.height;++y) for (int x=0;x<n.width;++x) ordered.push_back(at(x,y));
            return ordered;
        }
    }
    return {};
}
}

BoardSizeFrame measureStereoBoard(const cv::Mat& left,const cv::Mat& right,const face_distance::Stereo& stereo) {
    cv::Mat rect[2];
    for (int i=0;i<2;++i)
        cv::remap(i?right:left,rect[i],stereo.map1[i],stereo.map2[i],cv::INTER_LINEAR);
    auto result=analyzeRectifiedBoard(rect[0],rect[1],stereo);
    result.preview=rect[0];
    drawBoardSpans(result.preview,result.corners,stereo.boardInner);
    return result;
}

BoardSizeFrame analyzeRectifiedBoard(const cv::Mat& left,const cv::Mat& right,const face_distance::Stereo& stereo) {
    const auto n=stereo.boardInner;
    Corners corners[2];
    bool found[2]{};
    cv::parallel_for_(cv::Range(0,2),[&](const cv::Range& range) {
        for (int i=range.start;i<range.end;++i)
            found[i]=findGrid(i?right:left,n,corners[i]);
    },2);
    BoardSizeFrame result{{},{},L"请让左右镜头同时看到完整棋盘。",{}};
    if (!found[0] || !found[1]) return result;
    result.status=L"左右角点无法可靠匹配。请检查标定参数、左右顺序或调整棋盘姿态。";
    const auto& l=corners[0];
    auto r=alignRight(l,corners[1],n);
    if (r.empty()) return result;
    std::vector<cv::Vec3d> points;
    for (size_t i=0;i<l.size();++i) {
        if (std::abs(l[i].y-r[i].y)>3.) return result;
        auto h=stereo.q*cv::Vec4d(l[i].x,l[i].y,l[i].x-r[i].x,1.);
        if (h[3]<=0 || std::abs(h[3]/stereo.q(3,2))<1.) return result;
        cv::Vec3d mm=cv::Vec3d(h[0],h[1],h[2])*(1000./h[3]);
        if (!cv::checkRange(mm) || mm[2]<=0) return result;
        points.push_back(mm);
    }
    std::vector<double> widths,heights;
    for (int row=0;row<n.height;++row) {
        int a=row*n.width,b=a+n.width-1;
        widths.push_back(cv::norm(points[a]-points[b]));
    }
    for (int col=0;col<n.width;++col) {
        int b=(n.height-1)*n.width+col;
        heights.push_back(cv::norm(points[col]-points[b]));
    }
    result.corners=std::move(corners[0]);
    result.measuredMm=cv::Size2d(median(widths),median(heights));
    return result;
}

void drawBoardSpans(cv::Mat& image,const std::vector<cv::Point2f>& corners,cv::Size n) {
    if (corners.empty()) return;
    for (int row=0;row<n.height;++row) {
        int a=row*n.width;
        cv::line(image,corners[a],corners[a+n.width-1],{50,220,70},1,cv::LINE_AA);
    }
    for (int col=0;col<n.width;++col)
        cv::line(image,corners[col],corners[(n.height-1)*n.width+col],{20,165,255},1,cv::LINE_AA);
}
