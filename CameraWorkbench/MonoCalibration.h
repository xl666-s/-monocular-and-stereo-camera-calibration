#pragma once
#include "CaptureSession.h"
#include <atomic>

struct MonoCalibrationResult {
    fs::path file;
    cv::Mat K, distortion;
    double rms=0, meanError=0;
    int used=0, total=0;
};

MonoCalibrationResult calibrateMono(const fs::path& folder,BoardSpec board,
                                    std::atomic<int>& progress,const std::atomic<bool>& cancel);
