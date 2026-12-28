#include <windows.h>
#include <windowsx.h>
#include <shellapi.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/videoio/registry.hpp>
#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <optional>
#include "BoardGuide.h"
#include "CaptureSession.h"
#include "ImageDialog.h"
#include "MonoCalibration.h"
#include "MonoReprojection.h"
#include "StereoCalibration.h"
#include "StereoValidationPreview.h"
#include "BoardSizeDialog.h"
#include "../TB2FaceDistance/StereoFaceDistance.h"
#include <future>
#include <memory>
#include <variant>

using std::wstring;
constexpr int cameraListId = 101, refreshId = 102;
constexpr int targetId=103, sessionId=104, folderId=106;
constexpr int modeId=107;
constexpr int calibrateId=111;
constexpr int validateId=112, boardSizeId=113;
constexpr int generatorId=114;
constexpr wchar_t generatorUrl[]=L"https://github.com/xl666-s/ChessboardPrint";
constexpr UINT firstScan = WM_APP + 1;
constexpr COLORREF canvasColor = RGB(25, 32, 35);

wstring deviceName(const std::string& name) {
    if (name.empty()) return L"未命名摄像头";
    int count = MultiByteToWideChar(CP_UTF8,0,name.data(),static_cast<int>(name.size()),nullptr,0);
    wstring result(count,L' ');
    MultiByteToWideChar(CP_UTF8,0,name.data(),static_cast<int>(name.size()),result.data(),count);
    return result;
}

INT_PTR CALLBACK boardReferenceDialog(HWND dlg,UINT msg,WPARAM wp,LPARAM lp) {
    if (msg==WM_INITDIALOG) {
        auto* reference=reinterpret_cast<cv::Size2d*>(lp);
        SetWindowLongPtrW(dlg,DWLP_USER,lp);
        auto set=[&](int id,double value) {
            std::wostringstream text;
            text<<std::setprecision(12)<<value;
            SetDlgItemTextW(dlg,id,text.str().c_str());
        };
        set(IDC_REFERENCE_WIDTH,reference->width);
        set(IDC_REFERENCE_HEIGHT,reference->height);
        return TRUE;
    }
    if (msg!=WM_COMMAND) return FALSE;
    if (LOWORD(wp)==IDCANCEL) { EndDialog(dlg,IDCANCEL); return TRUE; }
    if (LOWORD(wp)!=IDOK) return FALSE;
    auto read=[&](int id) {
        wchar_t text[128]{};
        GetDlgItemTextW(dlg,id,text,128);
        wchar_t* end=nullptr;
        double value=wcstod(text,&end);
        return *end || !std::isfinite(value) ? 0. : value;
    };
    cv::Size2d value(read(IDC_REFERENCE_WIDTH),read(IDC_REFERENCE_HEIGHT));
    if (value.empty()) {
        MessageBoxW(dlg,L"请输入大于零的横向和纵向参考跨度（毫米）。",L"棋盘参考尺寸",MB_OK);
        return TRUE;
    }
    *reinterpret_cast<cv::Size2d*>(GetWindowLongPtrW(dlg,DWLP_USER))=value;
    EndDialog(dlg,IDOK);
    return TRUE;
}

struct CameraDevice {
    int index;
    wstring name;
    wstring label() const { return L"Camera " + std::to_wstring(index) + L"  ·  " + name; }
};

struct Snapshot {
    cv::Mat pixels;
    wstring message;
    unsigned long long sequence = 0;
};

// Only the worker touches VideoCapture. A new selection invalidates pending frames
// even if the previous device takes some time to finish a driver call.
class PreviewStream {
    std::mutex mutex;
    std::condition_variable changed;
    bool closing = false;
    unsigned long long generation = 0;
    int wanted = -1;
    bool fullTb2 = false;
    std::shared_ptr<const face_distance::Stereo> validation;
    std::shared_ptr<const MonoReprojection> monoValidation;
    std::optional<cv::Size2d> boardReference;
    Snapshot latest;
    std::thread worker;

    bool publish(unsigned long long token, cv::Mat image, wstring message) {
        std::lock_guard<std::mutex> guard(mutex);
        if (closing || token != generation) return false;
        latest = {std::move(image), std::move(message), latest.sequence+1};
        return true;
    }
    void run() {
        HRESULT com = CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);
        unsigned long long previous = 0;
        for (;;) {
            std::unique_lock<std::mutex> lock(mutex);
            changed.wait(lock,[&]{ return closing || generation != previous; });
            if (closing) break;
            previous = generation;
            int index = wanted;
            bool highResolution = fullTb2;
            auto stereo = validation;
            auto mono = monoValidation;
            auto reference = boardReference;
            lock.unlock();
            if (index < 0) continue;
            try {
                cv::VideoCapture cap(index,cv::CAP_DSHOW);
                if (!cap.isOpened()) {
                    publish(previous,{},L"无法打开摄像头。请检查连接、相机权限或其他程序的占用，然后刷新。");
                    continue;
                }
                if (stereo || mono || highResolution) {
                    const cv::Size eye=mono ? mono->size : (stereo ? stereo->size : cv::Size(1280,720));
                    cap.set(cv::CAP_PROP_FPS,30);
                    cap.set(cv::CAP_PROP_FRAME_WIDTH,(highResolution || stereo ? 2 : 1)*eye.width);
                    cap.set(cv::CAP_PROP_FRAME_HEIGHT,eye.height);
                    if (highResolution || stereo) cap.set(cv::CAP_PROP_FOURCC,cv::VideoWriter::fourcc('M','J','P','G'));
                }
                std::optional<StereoValidationPreview> stereoPreview;
                if (stereo) stereoPreview.emplace(*stereo,reference);
                for (;;) {
                    {
                        std::lock_guard<std::mutex> guard(mutex);
                        if (closing || generation != previous) break;
                    }
                    cv::Mat frame, bgra;
                    if (!cap.read(frame) || frame.empty()) {
                        publish(previous,{},L"未收到画面。请检查设备连接，然后刷新。");
                        break;
                    }
                    wstring message=L"实时预览";
                    if (mono) {
                        const cv::Size expected(mono->size.width*(highResolution?2:1),mono->size.height);
                        if (frame.size()!=expected) {
                            publish(previous,{},L"分辨率不匹配：实际 "+std::to_wstring(frame.cols)+L" × "+
                                std::to_wstring(frame.rows)+L"，本次检验需要 "+std::to_wstring(expected.width)+
                                L" × "+std::to_wstring(expected.height)+L"。请核对相机和标定文件。");
                            break;
                        }
                        cv::Mat eye=frame.colRange(0,mono->size.width);
                        cv::Mat bgr;
                        if (eye.type()==CV_8UC3) bgr=eye;
                        else if (eye.type()==CV_8UC4) cv::cvtColor(eye,bgr,cv::COLOR_BGRA2BGR);
                        else if (eye.type()==CV_8UC1) cv::cvtColor(eye,bgr,cv::COLOR_GRAY2BGR);
                        else throw std::runtime_error("当前视频像素格式无法检验。");
                        auto error=mono->overlay(bgr);
                        cv::cvtColor(bgr,bgra,cv::COLOR_BGR2BGRA);
                        if (error) {
                            std::wostringstream label;
                            label<<std::fixed<<std::setprecision(3)<<L"单目重投影　RMS "<<error->rms
                                 <<L" px　最大误差 "<<error->maximum<<L" px";
                            message=label.str();
                        } else message=L"等待完整棋盘和有效姿态，请将棋盘全部内角点放入画面。";
                    } else if (stereo) {
                        const auto eye=stereo->size;
                        if (frame.size()!=cv::Size(eye.width*2,eye.height)) {
                            publish(previous,{},L"分辨率不匹配：实际 "+std::to_wstring(frame.cols)+L" × "+
                                std::to_wstring(frame.rows)+L"，标定需要左右拼接 "+std::to_wstring(eye.width*2)+
                                L" × "+std::to_wstring(eye.height)+L"。请检查摄像头和 YML。");
                            break;
                        }
                        if (frame.type()==CV_8UC4) cv::cvtColor(frame,frame,cv::COLOR_BGRA2BGR);
                        else if (frame.type()==CV_8UC1) cv::cvtColor(frame,frame,cv::COLOR_GRAY2BGR);
                        auto left=frame.colRange(0,eye.width), right=frame.colRange(eye.width,frame.cols);
                        if (stereo->swapped) std::swap(left,right);
                        message=stereoPreview->render(left,right,bgra);
                    } else if (frame.type() == CV_8UC3) cv::cvtColor(frame,bgra,cv::COLOR_BGR2BGRA);
                    else if (frame.type() == CV_8UC1) cv::cvtColor(frame,bgra,cv::COLOR_GRAY2BGRA);
                    else if (frame.type() == CV_8UC4) bgra = frame.clone();
                    else { publish(previous,{},L"当前视频像素格式无法预览。"); break; }
                    if (!publish(previous,std::move(bgra),std::move(message))) break;
                }
            } catch (const std::exception& e) {
                publish(previous,{},(mono || stereo)?L"验证失败："+deviceName(e.what()):L"摄像头读取失败。请重新选择设备或刷新。");
            }
        }
        if (SUCCEEDED(com)) CoUninitialize();
    }
public:
    PreviewStream() : worker(&PreviewStream::run,this) {}
    ~PreviewStream() {
        { std::lock_guard<std::mutex> guard(mutex); closing = true; }
        changed.notify_one();
        worker.join();
    }
    void select(int index, wstring message,bool highResolution=false,
                std::shared_ptr<const face_distance::Stereo> stereo={},
                std::shared_ptr<const MonoReprojection> mono={}, std::optional<cv::Size2d> reference={}) {
        {
            std::lock_guard<std::mutex> guard(mutex);
            wanted=index;
            fullTb2=highResolution;
            validation=std::move(stereo);
            monoValidation=std::move(mono);
            boardReference=reference;
            ++generation;
            latest={{},std::move(message),latest.sequence+1};
        }
        changed.notify_one();
    }
    Snapshot snapshot() {
        std::lock_guard<std::mutex> guard(mutex);
        return latest;
    }
};

struct Window {
    PreviewStream stream;
    HWND list{}, refresh{}, caption{}, status{};
    HWND targetLabel{}, targetEdit{}, sessionButton{}, folderButton{}, hint{};
    HWND modeBox{},boardLabel{},colsBox{},rowsBox{},cellLabel{},cellBox{};
    HWND calibrateButton{}, validateButton{}, boardSizeButton{}, generatorButton{};
    std::shared_ptr<const face_distance::Stereo> validation;
    std::shared_ptr<const MonoReprojection> monoValidation;
    std::optional<cv::Size2d> boardReference;
    fs::path validationFile;
    std::atomic<int> calibrationProgress{0};
    std::atomic<bool> cancelCalibration{false};
    using CalibrationResult = std::variant<MonoCalibrationResult, StereoCalibrationResult>;
    std::future<CalibrationResult> calibration;
    int displayedProgress=-1;
    std::optional<CaptureSession> session;
    bool stereoMode=false;
    fs::path lastFolder;
    HFONT font{};
    std::vector<CameraDevice> devices;
    int selected = -1;
    Snapshot shown;
    wstring statusText, previewRate;
    face_distance::Clock::time_point rateSince{};
    int previewFrames=0;
    RECT preview{};
    RECT imageArea{};

    bool validating() const { return validation || monoValidation; }
    bool taking() const { return session && session->count<session->target; }
    bool sourceMatches() const {
        return session && selected>=0 && devices[selected].name==session->camera &&
            (!session->stereo || session->half);
    }
    bool tb2Stream() const { return session && session->half && sourceMatches(); }
    bool leftHalf() const { return !validating() && tb2Stream() && !stereoMode; }
    int groupPose() const {
        if (session->target<=guide::total)
            return session->target==1?0:session->count*(guide::total-1)/(session->target-1);
        return session->count%guide::total;
    }
    BoardSpec boardInputs(HWND hwnd) const {
        wchar_t cell[48]; GetWindowTextW(cellBox,cell,48);
        wchar_t* end=nullptr;
        double length=wcstod(cell,&end);
        return {{int(GetDlgItemInt(hwnd,108,nullptr,FALSE)),int(GetDlgItemInt(hwnd,109,nullptr,FALSE))},*end?0:length};
    }
    void displayBoard(HWND hwnd,BoardSpec b) {
        SetDlgItemInt(hwnd,108,b.inner.width,FALSE); SetDlgItemInt(hwnd,109,b.inner.height,FALSE);
        std::wostringstream cell; cell<<std::setprecision(12)<<b.squareMm;
        SetWindowTextW(cellBox,cell.str().c_str());
    }
    void startCalibration(HWND hwnd) {
        if (validating() || calibration.valid()) return;
        auto b=boardInputs(hwnd);
        fs::path folder;
        if (session) {folder=session->folder; b=session->board;}
        else {
            folder=pickFolder(hwnd,stereoMode ? L"选择双目采集目录（包含 pair_01、pair_02 等）" :
                                               L"选择 Mono 采集目录或存有单目棋盘图像的文件夹");
            if (folder.empty()) return;
            if (stereoMode && folder.filename().wstring().rfind(L"pair_",0)==0 &&
                (fs::exists(folder/"capture.yml") || fs::exists(folder/"corners.yml")))
                folder=folder.parent_path();
            if (!stereoMode && fs::exists(folder/"mono_session.yml")) {
                b=CaptureSession::open(folder,1,L"",false,false,b).board;
                displayBoard(hwnd,b);
            }
        }
        if (!stereoMode && !b.valid()) throw std::runtime_error("请检查棋盘内角点列数、行数和格边长。");
        calibrationProgress=0; displayedProgress=-1; cancelCalibration=false;
        calibration=std::async(std::launch::async,[this,folder,b,stereo=stereoMode]() -> CalibrationResult {
            if (stereo)
                return calibrateStereo(folder,folder/"stereo_calibration",calibrationProgress,cancelCalibration);
            return calibrateMono(folder,b,calibrationProgress,cancelCalibration);
        });
        updateControls();
    }
    void checkCalibration(HWND hwnd) {
        if (!calibration.valid()) return;
        if (calibration.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready) {
            int value=calibrationProgress.load();
            if (displayedProgress!=value) {
                displayedProgress=value;
                const wchar_t* stage=value<90?L"正在提取单目棋盘角点":L"正在优化相机内参";
                if (stereoMode) {
                    if (value<=80) stage=L"正在检测左右棋盘角点";
                    else if (value<90) stage=L"正在拟合留出验证模型";
                    else if (value<97) stage=L"正在用全部有效组求解双目参数";
                    else stage=L"正在保存标定结果和校正预览";
                }
                auto label=std::wstring(stage)+L"　"+std::to_wstring(value)+L"%";
                SetWindowTextW(hint,label.c_str());
            }
            return;
        }
        try {
            auto result=calibration.get();
            updateControls();
            std::wostringstream msg;
            fs::path file;
            msg<<std::fixed<<std::setprecision(3);
            if (const auto* stereo=std::get_if<StereoCalibrationResult>(&result)) {
                file=stereo->file;
                msg<<L"有效图像对 "<<stereo->used<<L" / "<<stereo->total
                   <<L"　双目重投影 RMS "<<stereo->rms<<L" px"
                   <<L"\n双目基线 "<<stereo->baselineMeters*1000.0<<L" mm"
                   <<L"\n留出组校正后垂直误差：中位数 "<<stereo->holdoutMedian
                   <<L" px，P95 "<<stereo->holdoutP95<<L" px";
            } else {
                const auto& r=std::get<MonoCalibrationResult>(result);
                file=r.file;
                msg<<L"有效图像 "<<r.used<<L" / "<<r.total
               <<L"　重投影 RMS "<<r.rms<<L" px\n平均重投影误差 "<<r.meanError<<L" px"
               <<L"\n\nfx = "<<r.K.at<double>(0,0)<<L"    fy = "<<r.K.at<double>(1,1)
               <<L"\ncx = "<<r.K.at<double>(0,2)<<L"    cy = "<<r.K.at<double>(1,2)
               <<L"\nk1 = "<<std::setprecision(6)<<r.distortion.at<double>(0)<<L"    k2 = "<<r.distortion.at<double>(1);
            }
            msg<<L"\n\n"<<file.wstring()<<L"\n\n打开结果目录？";
            auto answer=MessageBoxW(hwnd,msg.str().c_str(),stereoMode?L"双目标定完成":L"单目标定完成",MB_YESNO|MB_ICONINFORMATION);
            if (answer==IDYES) ShellExecuteW(hwnd,L"open",file.parent_path().c_str(),nullptr,nullptr,SW_SHOWNORMAL);
        } catch (const std::exception& e) {
            updateControls(); MessageBoxW(hwnd,deviceName(e.what()).c_str(),stereoMode?L"双目标定失败":L"单目标定失败",MB_ICONERROR);
        }
    }
    void toggleValidation(HWND hwnd,bool sizeCheck=false) {
        if (calibration.valid()) return;
        if (sizeCheck && !stereoMode) return;
        if (validating()) { validation.reset(); monoValidation.reset(); boardReference.reset(); }
        else {
            if (selected<0) throw std::runtime_error("请先连接并选择要检验的相机。");
            auto file=pickPath(hwnd,stereoMode?L"选择该双目相机的标定参数":L"选择单目重投影检验用的 mono.yml",false);
            if (file.empty()) return;
            if (stereoMode) {
                auto stereo=std::make_shared<face_distance::Stereo>(file);
                if (sizeCheck) {
                    BoardSpec spec{stereo->boardInner,1000.*stereo->squareMeters};
                    if (!spec.valid()) throw std::runtime_error("双目标定文件中的棋盘内角点数或格边长无效。");
                    cv::Size2d reference((spec.inner.width-1)*spec.squareMm,(spec.inner.height-1)*spec.squareMm);
                    auto answer=DialogBoxParamW(GetModuleHandleW(nullptr),MAKEINTRESOURCEW(IDD_BOARD_REFERENCE),
                        hwnd,boardReferenceDialog,reinterpret_cast<LPARAM>(&reference));
                    if (answer==-1) throw std::runtime_error("无法打开棋盘参考尺寸窗口。");
                    if (answer!=IDOK) return;
                    boardReference=reference;
                }
                validation=std::move(stereo);
            }
            else monoValidation=std::make_shared<MonoReprojection>(file);
            validationFile=file;
        }
        SetTimer(hwnd,1,validation?15:33,nullptr);
        choose(selected);
        updateControls();
        poll(hwnd);
    }
    void updateControls() {
        bool idle=!calibration.valid() && !validating();
        EnableWindow(list,idle && !session && !devices.empty());
        EnableWindow(refresh,idle && !session);
        EnableWindow(targetEdit,idle && !session);
        EnableWindow(modeBox,idle && !session);
        for (auto c:{boardLabel,colsBox,rowsBox,cellLabel,cellBox}) {
            EnableWindow(c,idle && !session);
        }
        SetWindowTextW(calibrateButton,stereoMode?L"双目标定":L"单目标定");
        EnableWindow(calibrateButton,idle);
        ShowWindow(boardSizeButton,stereoMode?SW_SHOW:SW_HIDE);
        EnableWindow(boardSizeButton,boardReference.has_value() || (idle && selected>=0));
        SetWindowTextW(boardSizeButton,boardReference?L"停止尺寸检验":L"棋盘尺寸检验");
        EnableWindow(validateButton,!boardReference && !calibration.valid() && (validating() || selected>=0));
        SetWindowTextW(validateButton,validating() && !boardReference?L"停止验证":(stereoMode?L"双目测距验证":L"重投影检验"));
        EnableWindow(sessionButton,idle);
        EnableWindow(folderButton,!lastFolder.empty());
        SetWindowTextW(sessionButton,session ? (taking()?L"结束本次":L"结束 / 新建") : L"开始采集");
        wstring text;
        if (monoValidation) text=L"内角点 "+std::to_wstring(monoValidation->board.inner.width)+L" × "+
            std::to_wstring(monoValidation->board.inner.height)+
            L"　绿圈：检测点　红十字：重投影点　黄圈：误差最大的点。请移动或倾斜棋盘。";
        else if (boardReference) {
            std::wostringstream label;
            label<<L"最外侧内角点跨度　绿色横向参考 "<<boardReference->width<<L" mm　橙色纵向参考 "
                 <<boardReference->height<<L" mm。括号内为测量值减参考值。";
            text=label.str();
        }
        else if (validation) text=L"校正左目画面 · 绿框显示人脸到左相机光心的距离，单位 cm。参数："+validationFile.wstring();
        else if (!session) text=stereoMode?L"选择「双目标定」处理采集图像，或载入标定 YML 检验人脸距离、棋盘尺寸。":
            L"点击「开始采集」拍摄棋盘，「单目标定」求解参数，或点击「重投影检验」验证已有参数。";
        else if (!taking()) text=L"已完成 "+std::to_wstring(session->count)+
            (stereoMode?L" 组。点击「双目标定」处理本次数据。":L" 组。点击「单目标定」处理本次数据。");
        else {
            const auto& pose=guide::poses[groupPose()];
            text=L"第 "+std::to_wstring(session->count+1)+L"/"+std::to_wstring(session->target)+L" 组　"+
                 pose.position+L" · "+pose.action+(stereoMode?L"　｜　左图对框，右图完整，左键拍一对":L"　｜　左键拍照");
            if (!sourceMatches()) text=L"已采 "+std::to_wstring(session->count)+L"/"+std::to_wstring(session->target)+
                (stereoMode?L" 组　｜　请连接本组 TB2 后重新打开采集目录。":L" 组　｜　请连接本组摄像头后重新打开采集目录。");
        }
        SetWindowTextW(hint,text.c_str());
    }
    void toggleSession(HWND hwnd) {
        if (session) {
            session.reset();
        } else {
            BOOL valid=FALSE;
            UINT target=GetDlgItemInt(hwnd,targetId,&valid,FALSE);
            if (!valid || target<1 || target>9999) {
                MessageBoxW(hwnd,L"请输入 1 至 9999 之间的目标组数。",L"图像采集",MB_OK); return;
            }
            const auto dir=pickFolder(hwnd);
            if (dir.empty()) return;
            wstring device=selected>=0?devices[selected].name:L"";
            BoardSpec board=boardInputs(hwnd);
            session=CaptureSession::open(dir,target,device,device.find(L"WN CAMERA TB2")!=wstring::npos,stereoMode,board);
            displayBoard(hwnd,session->board);
            for (int i=0;i<static_cast<int>(devices.size());++i)
                if (devices[i].name==session->camera) {
                    selected=i; SendMessageW(list,CB_SETCURSEL,i,0); break;
                }
            lastFolder=session->folder;
            SetDlgItemInt(hwnd,targetId,session->target,FALSE);
        }
        choose(selected);
        updateControls();
        poll(hwnd);
    }
    void shoot(HWND hwnd) {
        if (validating() || calibration.valid() || !taking() || !sourceMatches() || shown.pixels.empty()) return;
        cv::Mat frame=shown.pixels;
        if (leftHalf()) {
            if (frame.cols%2) throw std::runtime_error("Invalid side-by-side width");
            frame=frame.colRange(0,frame.cols/2);
        }
        cv::Mat bgr; cv::cvtColor(frame,bgr,cv::COLOR_BGRA2BGR);
        if (stereoMode) {
            if (bgr.cols<2 || bgr.cols%2) throw std::runtime_error("双目拼接画面的宽度必须为偶数。");
            session->append(bgr.colRange(0,bgr.cols/2),bgr.colRange(bgr.cols/2,bgr.cols));
        } else session->append(bgr);
        updateControls(); InvalidateRect(hwnd,&preview,FALSE);
    }
    void choose(int row) {
        previewFrames=0;
        previewRate.clear();
        rateSince={};
        selected = row;
        if (row >= 0 && row < static_cast<int>(devices.size()))
            stream.select(devices[row].index,L"正在打开摄像头…",tb2Stream() ||
                (monoValidation && devices[row].name.find(L"WN CAMERA TB2")!=wstring::npos),validation,monoValidation,boardReference);
        else stream.select(-1,L"未检测到摄像头。连接设备后点击「刷新设备」。");
    }
    void scan() {
        wstring oldName;
        int oldIndex=-1;
        if (selected>=0) { oldName=devices[selected].name; oldIndex=devices[selected].index; }
        std::vector<CameraDevice> found;
        try {
            for (const auto& d : cv::videoio_registry::enumerateDevices(cv::CAP_DSHOW))
                found.push_back({d.cam_idx,deviceName(d.cam_name)});
        } catch (const cv::Exception&) {
            SendMessageW(list,CB_RESETCONTENT,0,0);
            devices.clear(); selected=-1; EnableWindow(list,FALSE);
            stream.select(-1,L"读取设备列表失败，请点击「刷新设备」重试。");
            return;
        }
        devices=std::move(found);
        SendMessageW(list,CB_RESETCONTENT,0,0);
        int best=-1, priority=-1;
        for (int i=0;i<static_cast<int>(devices.size());++i) {
            const auto& d=devices[i];
            auto label=d.label();
            SendMessageW(list,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(label.c_str()));
            int rank=0;
            if (d.name==oldName) rank=(d.index==oldIndex)?3:2;
            else if (d.name.find(L"WN CAMERA TB2")!=wstring::npos) rank=1;
            if (rank>priority) { priority=rank; best=i; }
        }
        EnableWindow(list,!devices.empty());
        SendMessageW(list,CB_SETCURSEL,best,0);
        choose(best);
    }
    void poll(HWND hwnd) {
        auto current=stream.snapshot();
        if (current.sequence==shown.sequence) return;
        shown=std::move(current);
        wstring text=shown.message;
        if (validation && !shown.pixels.empty()) {
            auto now=face_distance::Clock::now();
            if (!previewFrames) rateSince=now;
            ++previewFrames;
            double seconds=std::chrono::duration<double>(now-rateSince).count();
            if (seconds>=1.) {
                std::wostringstream fps;
                fps<<L"　｜　预览 "<<std::fixed<<std::setprecision(1)<<(previewFrames-1)/seconds<<L" FPS";
                previewRate=fps.str();
                previewFrames=1;
                rateSince=now;
            }
            text+=previewRate;
        }
        if (!validating() && !shown.pixels.empty()) {
            bool pair=tb2Stream() && stereoMode;
            text+=(pair?wstring(L" · 双目，每眼 "):leftHalf()?wstring(L" · 左目 "):wstring(L"    "))+
                std::to_wstring(shown.pixels.cols/(tb2Stream()?2:1))+L" × "+std::to_wstring(shown.pixels.rows);
        }
        if (text!=statusText) { statusText=text; SetWindowTextW(status,text.c_str()); }
        InvalidateRect(hwnd,&preview,FALSE);
    }
    void layout(HWND hwnd) {
        RECT client; GetClientRect(hwnd,&client);
        int w=client.right, h=client.bottom;
        MoveWindow(caption,18,16,68,28,TRUE);
        MoveWindow(list,90,11,std::max(80,std::min(550,w-365)),360,TRUE);
        MoveWindow(modeBox,w-253,11,132,130,TRUE);
        MoveWindow(refresh,w-112,10,96,30,TRUE);
        MoveWindow(targetLabel,18,59,78,26,TRUE);
        MoveWindow(targetEdit,98,54,68,28,TRUE);
        MoveWindow(sessionButton,176,52,110,32,TRUE);
        MoveWindow(folderButton,296,52,100,32,TRUE);
        MoveWindow(boardLabel,18,96,150,24,TRUE);
        MoveWindow(colsBox,171,91,50,27,TRUE);
        MoveWindow(rowsBox,228,91,50,27,TRUE);
        MoveWindow(cellLabel,302,96,138,24,TRUE);
        MoveWindow(cellBox,438,91,68,27,TRUE);
        MoveWindow(calibrateButton,406,52,102,32,TRUE);
        MoveWindow(validateButton,514,52,114,32,TRUE);
        MoveWindow(generatorButton,514,89,114,32,TRUE);
        bool wrapBoardSize=stereoMode && w<760;
        MoveWindow(boardSizeButton,wrapBoardSize?514:636,wrapBoardSize?126:52,114,32,TRUE);
        int hintY=wrapBoardSize?164:127;
        MoveWindow(hint,18,hintY,w-34,42,TRUE);
        preview={0,hintY+46,w,std::max(hintY+46,h-34)};
        MoveWindow(status,15,h-28,std::max(1,w-30),25,TRUE);
        InvalidateRect(hwnd,nullptr,FALSE);
    }
    void paint(HWND hwnd) {
        PAINTSTRUCT ps; HDC dc=BeginPaint(hwnd,&ps);
        auto brush=GetStockObject(DC_BRUSH);
        SetDCBrushColor(dc,RGB(245,247,247));
        RECT client; GetClientRect(hwnd,&client);
        RECT top={0,0,client.right,preview.top}, bottom={0,preview.bottom,client.right,client.bottom};
        FillRect(dc,&top,static_cast<HBRUSH>(brush));
        FillRect(dc,&bottom,static_cast<HBRUSH>(brush));
        int w=preview.right-preview.left,h=preview.bottom-preview.top;
        imageArea={};
        if (w>0 && h>0) {
            SetDCBrushColor(dc,canvasColor);
            const cv::Mat& img=shown.pixels;
            if (!img.empty()) {
                int sourceWidth=img.cols/(leftHalf()?2:1);
                double scale=std::min(double(w)/sourceWidth,double(h)/img.rows);
                int dw=std::max(1,int(sourceWidth*scale)), dh=std::max(1,int(img.rows*scale));
                int x=(w-dw)/2,y=preview.top+(h-dh)/2;
                imageArea={x,y,x+dw,y+dh};
                // Paint only the letterbox bars to avoid flashing behind each frame.
                RECT bars[]={{0,preview.top,w,y},{0,y+dh,w,preview.bottom},{0,y,x,y+dh},{x+dw,y,w,y+dh}};
                for (auto r:bars) FillRect(dc,&r,static_cast<HBRUSH>(brush));
                BITMAPINFO info{};
                info.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);
                info.bmiHeader.biWidth=img.cols; info.bmiHeader.biHeight=-img.rows;
                info.bmiHeader.biPlanes=1; info.bmiHeader.biBitCount=32;
                SetStretchBltMode(dc,COLORONCOLOR);
                StretchDIBits(dc,x,y,dw,dh,0,0,sourceWidth,img.rows,img.data,&info,DIB_RGB_COLORS,SRCCOPY);
                if (!validating() && taking() && sourceMatches()) {
                    auto box=guide::placementBox(guide::poses[groupPose()],session->board.inner,x,y,stereoMode?dw/2:dw,dh);
                    auto pen=CreatePen(PS_SOLID,3,RGB(30,170,255));
                    auto prevPen=SelectObject(dc,pen);
                    auto prevBrush=SelectObject(dc,GetStockObject(NULL_BRUSH));
                    Polygon(dc,box.data(),static_cast<int>(box.size()));
                    SelectObject(dc,prevBrush); SelectObject(dc,prevPen); DeleteObject(pen);
                }
                if (!validating() && stereoMode && tb2Stream()) {
                    auto prevFont=SelectObject(dc,font);
                    SetTextColor(dc,RGB(255,255,255)); SetBkColor(dc,canvasColor); SetBkMode(dc,OPAQUE);
                    TextOutW(dc,x+5,y+4,L"左眼",2); TextOutW(dc,x+dw/2+5,y+4,L"右眼",2);
                    SelectObject(dc,prevFont);
                }
            } else {
                FillRect(dc,&preview,static_cast<HBRUSH>(brush));
                auto old=SelectObject(dc,font);
                SetBkMode(dc,TRANSPARENT); SetTextColor(dc,RGB(222,229,227));
                DrawTextW(dc,shown.message.c_str(),-1,&preview,DT_CENTER|DT_VCENTER|DT_SINGLELINE|DT_END_ELLIPSIS);
                SelectObject(dc,old);
            }
        }
        EndPaint(hwnd,&ps);
    }
};

LRESULT CALLBACK events(HWND hwnd,UINT msg,WPARAM wp,LPARAM lp) {
    auto* s=reinterpret_cast<Window*>(GetWindowLongPtrW(hwnd,GWLP_USERDATA));
    if (msg==WM_NCCREATE) {
        s=static_cast<Window*>(reinterpret_cast<CREATESTRUCTW*>(lp)->lpCreateParams);
        SetWindowLongPtrW(hwnd,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(s));
    }
    if (!s) return DefWindowProcW(hwnd,msg,wp,lp);
    try { switch (msg) {
    case WM_CREATE: {
        auto control=[&](const wchar_t* cls,const wchar_t* text,DWORD style,int id) {
            return CreateWindowW(cls,text,WS_CHILD|WS_VISIBLE|style,0,0,0,0,hwnd,
                    reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),GetModuleHandleW(nullptr),nullptr);
        };
        s->caption=control(L"STATIC",L"摄像头",0,0);
        s->list=control(L"COMBOBOX",L"",CBS_DROPDOWNLIST|WS_VSCROLL|WS_TABSTOP, cameraListId);
        s->refresh=control(L"BUTTON",L"刷新设备",WS_TABSTOP,refreshId);
        s->modeBox=control(L"COMBOBOX",L"",CBS_DROPDOWNLIST|WS_TABSTOP,modeId);
        SendMessageW(s->modeBox,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(L"单目采集"));
        SendMessageW(s->modeBox,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(L"双目采集"));
        SendMessageW(s->modeBox,CB_SETCURSEL,s->stereoMode?1:0,0);
        s->status=control(L"STATIC",L"正在读取设备列表…",SS_LEFTNOWORDWRAP,0);
        s->targetLabel=control(L"STATIC",L"目标组数",0,0);
        s->targetEdit=control(L"EDIT",L"30",ES_NUMBER|WS_BORDER|WS_TABSTOP,targetId);
        SendMessageW(s->targetEdit,EM_SETLIMITTEXT,4,0);
        s->sessionButton=control(L"BUTTON",L"开始采集",WS_TABSTOP,sessionId);
        s->folderButton=control(L"BUTTON",L"查看文件",WS_TABSTOP,folderId);
        s->calibrateButton=control(L"BUTTON",L"单目标定",WS_TABSTOP,calibrateId);
        s->validateButton=control(L"BUTTON",L"双目测距验证",WS_TABSTOP,validateId);
        s->boardSizeButton=control(L"BUTTON",L"棋盘尺寸检验",WS_TABSTOP,boardSizeId);
        s->hint=control(L"STATIC",L"",0,0);
        s->boardLabel=control(L"STATIC",L"内角点（列 × 行）",0,0);
        s->colsBox=control(L"EDIT",L"8",ES_NUMBER|WS_BORDER|WS_TABSTOP,108);
        s->rowsBox=control(L"EDIT",L"6",ES_NUMBER|WS_BORDER|WS_TABSTOP,109);
        s->cellLabel=control(L"STATIC",L"方格边长（mm）",0,0);
        s->cellBox=control(L"EDIT",L"24.5",WS_BORDER|WS_TABSTOP|ES_AUTOHSCROLL,110);
        s->generatorButton=control(L"BUTTON",L"生成棋盘格",WS_TABSTOP,generatorId);
        s->font=CreateFontW(-17,0,0,0,FW_NORMAL,0,0,0,DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0,L"Microsoft YaHei UI");
        for (auto c:{s->caption,s->list,s->refresh,s->status,s->targetLabel,s->targetEdit,
                     s->sessionButton,s->folderButton,s->hint,s->modeBox,
                     s->boardLabel,s->colsBox,s->rowsBox,s->cellLabel,s->cellBox,s->generatorButton,s->calibrateButton,s->validateButton,s->boardSizeButton})
            SendMessageW(c,WM_SETFONT,reinterpret_cast<WPARAM>(s->font),TRUE);
        s->updateControls();
        PostMessageW(hwnd,firstScan,0,0);
        SetTimer(hwnd,1,33,nullptr);
        return 0;
    }
    case firstScan: s->scan(); s->updateControls(); s->poll(hwnd); return 0;
    case WM_COMMAND:
        if (LOWORD(wp)==modeId && HIWORD(wp)==CBN_SELCHANGE && !s->session) {
            s->stereoMode=SendMessageW(s->modeBox,CB_GETCURSEL,0,0)==1;
            s->updateControls(); s->layout(hwnd);
        } else if (LOWORD(wp)==cameraListId && HIWORD(wp)==CBN_SELCHANGE && !s->session)
            s->choose(static_cast<int>(SendMessageW(s->list,CB_GETCURSEL,0,0)));
        else if (LOWORD(wp)==refreshId && HIWORD(wp)==BN_CLICKED && !s->session) { s->scan(); s->updateControls(); }
        else if (LOWORD(wp)==sessionId && HIWORD(wp)==BN_CLICKED) s->toggleSession(hwnd);
        else if (LOWORD(wp)==calibrateId && HIWORD(wp)==BN_CLICKED) s->startCalibration(hwnd);
        else if (LOWORD(wp)==boardSizeId && HIWORD(wp)==BN_CLICKED) s->toggleValidation(hwnd,true);
        else if (LOWORD(wp)==validateId && HIWORD(wp)==BN_CLICKED) s->toggleValidation(hwnd);
        else if (LOWORD(wp)==generatorId && HIWORD(wp)==BN_CLICKED) {
            if (reinterpret_cast<INT_PTR>(ShellExecuteW(hwnd,L"open",generatorUrl,nullptr,nullptr,SW_SHOWNORMAL))<=32)
                MessageBoxW(hwnd,generatorUrl,L"无法打开默认浏览器，请手动访问",MB_OK|MB_ICONERROR);
        }
        else if (LOWORD(wp)==folderId && !s->lastFolder.empty())
            ShellExecuteW(hwnd,L"open",s->lastFolder.c_str(),nullptr,nullptr,SW_SHOWNORMAL);
        s->poll(hwnd); return 0;
    case WM_LBUTTONDOWN:
        if (PtInRect(&s->imageArea,{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)})) s->shoot(hwnd);
        return 0;
    case WM_CTLCOLORSTATIC:
        SetBkColor(reinterpret_cast<HDC>(wp),RGB(245,247,247));
        SetDCBrushColor(reinterpret_cast<HDC>(wp),RGB(245,247,247));
        return reinterpret_cast<LRESULT>(GetStockObject(DC_BRUSH));
    case WM_TIMER: s->poll(hwnd); s->checkCalibration(hwnd); return 0;
    case WM_SIZE: s->layout(hwnd); return 0;
    case WM_GETMINMAXINFO: reinterpret_cast<MINMAXINFO*>(lp)->ptMinTrackSize={650,410}; return 0;
    case WM_PAINT: s->paint(hwnd); return 0;
    case WM_ERASEBKGND: return 1;
    case WM_DESTROY: s->cancelCalibration=true; KillTimer(hwnd,1); PostQuitMessage(0); return 0;
    } } catch (const std::exception& e) {
        MessageBoxW(hwnd,(L"操作失败："+deviceName(e.what())).c_str(),L"图像采集",MB_ICONERROR);
        return 0;
    }
    return DefWindowProcW(hwnd,msg,wp,lp);
}

int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,PWSTR,int show) {
    SetProcessDPIAware();
    HRESULT apartment=CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);
    int result=0;
    {
        Window state;
        WNDCLASSW cls{}; cls.hInstance=instance; cls.lpfnWndProc=events;
        cls.hIcon=LoadIconW(instance,MAKEINTRESOURCEW(IDI_CAMERA_WORKBENCH));
        cls.lpszClassName=L"CameraWorkbenchWindow"; cls.hCursor=LoadCursor(nullptr,IDC_ARROW);
        RegisterClassW(&cls);
        HWND hwnd=CreateWindowW(cls.lpszClassName,L"相机标定工作台",WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN,
            CW_USEDEFAULT,CW_USEDEFAULT,1000,660,nullptr,nullptr,instance,&state);
        if (hwnd) {
            ShowWindow(hwnd,show);
            MSG msg{};
            while (GetMessageW(&msg,nullptr,0,0)>0) {
                if (!IsDialogMessageW(hwnd,&msg)) { TranslateMessage(&msg); DispatchMessageW(&msg); }
            }
        } else result=1;
        if (state.font) DeleteObject(state.font);
    }
    if (SUCCEEDED(apartment)) CoUninitialize();
    return result;
}
