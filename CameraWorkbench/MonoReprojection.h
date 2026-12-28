#pragma once

#include "CaptureSession.h"
#include <optional>

struct ReprojectionError {
    double rms, maximum;
};

class MonoReprojection {
    cv::Mat K, distortion;
    std::vector<cv::Point3f> grid;
public:
    cv::Size size;
    BoardSpec board;
    explicit MonoReprojection(const fs::path& file);
    std::optional<ReprojectionError> overlay(cv::Mat& bgr) const;
};
