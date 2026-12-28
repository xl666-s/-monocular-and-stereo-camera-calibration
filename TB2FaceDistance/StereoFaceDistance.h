#pragma once

#include <opencv2/core.hpp>
#include <array>
#include <chrono>
#include <filesystem>
#include <vector>

namespace face_distance {

struct Stereo {
    cv::Size size;
    cv::Size boardInner;
    double squareMeters = 0;
    bool swapped;
    cv::Matx44d q;
    cv::Mat map1[2], map2[2];

    explicit Stereo(const std::filesystem::path& calibration);
};

struct Face {
    cv::Rect box;
    std::array<cv::Point,5> points;
};

struct Reading { double range; int points; };

struct FaceMark { Face face; std::string label; bool matched; };

struct FrameResult {
    cv::Mat preview;
    std::vector<Reading> measured;
    std::vector<FaceMark> marks;
};

struct DetectorBuffers {
    // Each concurrent YuNet invocation owns its result buffer.
    std::vector<unsigned char> eye[2] = {std::vector<unsigned char>(0x20000),
                                         std::vector<unsigned char>(0x20000)};
};

using Clock = std::chrono::steady_clock;

struct Tracking {
    cv::Mat previous[2];
    std::vector<Face> faces[2];
    Clock::time_point nextDetection{};
};

FrameResult analyzeFaces(const cv::Mat& rectLeft, const cv::Mat& rectRight, const Stereo& stereo,
                         DetectorBuffers& buffers, Tracking* tracking);
void drawFaces(cv::Mat& image, const std::vector<FaceMark>& marks);

FrameResult process(const cv::Mat& left, const cv::Mat& right, const Stereo& stereo,
                    DetectorBuffers& buffers, Tracking* tracking = nullptr);

} // namespace face_distance
