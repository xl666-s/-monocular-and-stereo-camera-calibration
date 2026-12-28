#pragma once

#include <atomic>
#include <filesystem>

struct StereoCalibrationResult {
    std::filesystem::path file;
    size_t used, total;
    double rms, baselineMeters, holdoutMedian, holdoutP95;
};

StereoCalibrationResult calibrateStereo(const std::filesystem::path& dataset,
                                        const std::filesystem::path& output,
                                        std::atomic<int>& progress,
                                        const std::atomic<bool>& cancel);
