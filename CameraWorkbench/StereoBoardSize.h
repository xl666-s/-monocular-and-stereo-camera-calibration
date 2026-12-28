#pragma once
#include "../TB2FaceDistance/StereoFaceDistance.h"
#include <optional>

struct BoardSizeFrame {
    cv::Mat preview;
    std::optional<cv::Size2d> measuredMm;
    const wchar_t* status;
    std::vector<cv::Point2f> corners;
};

BoardSizeFrame measureStereoBoard(const cv::Mat& left, const cv::Mat& right,
                                 const face_distance::Stereo& stereo);

BoardSizeFrame analyzeRectifiedBoard(const cv::Mat& left,const cv::Mat& right,const face_distance::Stereo& stereo);
void drawBoardSpans(cv::Mat& image,const std::vector<cv::Point2f>& corners,cv::Size inner);
