#include "StereoValidationPreview.h"
#include <opencv2/imgproc.hpp>
#include <opencv2/geometry/2d.hpp>
#include <iomanip>
#include <sstream>

StereoValidationPreview::StereoValidationPreview(const face_distance::Stereo& calibration,
                                                 std::optional<cv::Size2d> boardReference)
    : stereo(calibration),reference(boardReference),worker(&StereoValidationPreview::analyze,this) {}

StereoValidationPreview::~StereoValidationPreview() {
    {
        std::lock_guard<std::mutex> lock(mutex);
        stopping=true;
        pending.reset();
    }
    changed.notify_one();
    worker.join();
}

void StereoValidationPreview::analyze() {
    try {
        face_distance::Tracking tracking;
        std::optional<face_distance::DetectorBuffers> buffers;
        if (!reference) buffers.emplace();
        for (;;) {
            Pair pair;
            {
                std::unique_lock<std::mutex> lock(mutex);
                changed.wait(lock,[&]{return stopping || pending.has_value();});
                if (stopping) return;
                pair=std::move(*pending);
                pending.reset();
            }
            cv::Mat right;
            cv::remap(pair.rightRaw,right,stereo.map1[1],stereo.map2[1],cv::INTER_LINEAR);
            auto result=std::make_shared<Result>();
            result->captured=pair.captured;
            result->thumbnail=std::move(pair.thumbnail);
            if (reference) {
                auto board=analyzeRectifiedBoard(pair.leftRect,right,stereo);
                result->message=board.status;
                if (board.measuredMm) {
                    auto span=[](double measured,double expected) {
                        std::wostringstream s;
                        s<<std::fixed<<std::setprecision(2)<<measured<<L" mm（"
                         <<std::showpos<<measured-expected<<L" mm）";
                        return s.str();
                    };
                    result->message=L"横向 "+span(board.measuredMm->width,reference->width)+
                                    L"　纵向 "+span(board.measuredMm->height,reference->height);
                    result->regions.push_back(cv::boundingRect(board.corners));
                    result->corners=std::move(board.corners);
                }
            } else {
                auto face=face_distance::analyzeFaces(pair.leftRect,right,stereo,*buffers,&tracking);
                result->message=L"双目验证 · 等待左右画面中可可靠匹配的人脸";
                if (!face.measured.empty()) {
                    std::wostringstream s;
                    s<<L"双目验证 · 人脸距离　"<<std::fixed<<std::setprecision(1);
                    for (const auto& r:face.measured) s<<r.range*100<<L" cm　";
                    result->message=s.str();
                }
                result->faces=std::move(face.marks);
                for (const auto& f:result->faces) result->regions.push_back(f.face.box);
            }
            std::lock_guard<std::mutex> lock(mutex);
            latest=std::move(result);
        }
    } catch (...) {
        std::lock_guard<std::mutex> lock(mutex);
        failure=std::current_exception();
    }
}

std::wstring StereoValidationPreview::render(const cv::Mat& left,const cv::Mat& right,cv::Mat& bgra) {
    auto now=Clock::now();
    cv::Mat rect,small,gray;
    cv::remap(left,rect,stereo.map1[0],stereo.map2[0],cv::INTER_LINEAR);
    cv::resize(rect,small,{(rect.cols+7)/8,(rect.rows+7)/8},0,0,cv::INTER_AREA);
    cv::cvtColor(small,gray,cv::COLOR_BGR2GRAY);
    std::shared_ptr<const Result> result;
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (failure) std::rethrow_exception(failure);
        pending=Pair{rect,right,gray,now};
        result=latest;
    }
    changed.notify_one();
    cv::cvtColor(rect,bgra,cv::COLOR_BGR2BGRA);
    // Only carry annotations forward while their source is recent and the target still looks stationary.
    if (result && now-result->captured<std::chrono::milliseconds(350)) {
        for (const auto& box:result->regions) {
            cv::Rect area=cv::Rect(box.x/8,box.y/8,(box.width+7)/8,(box.height+7)/8)&cv::Rect({},gray.size());
            if (area.empty() || cv::norm(gray(area),result->thumbnail(area),cv::NORM_L1)>12.*area.area()) {
                result.reset();
                break;
            }
        }
        if (result) {
            if (reference) drawBoardSpans(bgra,result->corners,stereo.boardInner);
            else face_distance::drawFaces(bgra,result->faces);
            return result->message;
        }
    }
    return reference?L"正在更新棋盘尺寸…":L"正在更新人脸距离…";
}
