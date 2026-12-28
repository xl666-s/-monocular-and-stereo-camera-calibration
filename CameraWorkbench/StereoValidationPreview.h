#pragma once
#include "StereoBoardSize.h"
#include <condition_variable>
#include <mutex>
#include <thread>

class StereoValidationPreview {
    using Clock=std::chrono::steady_clock;
    struct Pair {
        cv::Mat leftRect, rightRaw, thumbnail;
        Clock::time_point captured;
    };
    struct Result {
        std::wstring message;
        std::vector<face_distance::FaceMark> faces;
        std::vector<cv::Point2f> corners;
        std::vector<cv::Rect> regions;
        cv::Mat thumbnail;
        Clock::time_point captured;
    };
    const face_distance::Stereo& stereo;
    const std::optional<cv::Size2d> reference;
    std::mutex mutex;
    std::condition_variable changed;
    std::optional<Pair> pending;
    std::shared_ptr<const Result> latest;
    std::exception_ptr failure;
    bool stopping=false;
    std::thread worker;
    void analyze();
public:
    StereoValidationPreview(const face_distance::Stereo& calibration,std::optional<cv::Size2d> boardReference);
    ~StereoValidationPreview();
    std::wstring render(const cv::Mat& left,const cv::Mat& right,cv::Mat& bgra);
};
