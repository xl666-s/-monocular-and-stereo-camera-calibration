#pragma once
#include <windows.h>
#include <opencv2/core.hpp>
#include <cmath>
#include <array>

namespace guide {
struct Pose {
    double x, y;
    double width, yaw, pitch, roll;  // Width fraction and illustrative rotations in degrees.
    const wchar_t* position;
    const wchar_t* action;
};

// Target centers refer to the left view. Keep the whole board in both views.
const Pose poses[] = {
    {.50,.50,0.4,0,0,0,L"中央",L"正对镜头，板宽约占单眼画面宽度的 40%"},
    {.30,.50,0.4,0,0,0,L"左侧",L"正对镜头，保持与上一组相近的距离"},
    {.70,.50,0.4,0,0,0,L"右侧",L"正对镜头，保持中等距离"},
    {.50,.30,0.36,0,0,0,L"上方",L"正对镜头，棋盘上沿留出空白"},
    {.50,.70,0.36,0,0,0,L"下方",L"正对镜头，棋盘下沿留出空白"},
    {.30,.30,0.3,0,0,0,L"左上",L"稍微后移，使整块棋盘和白边都入镜"},
    {.70,.30,0.3,0,0,0,L"右上",L"保持棋盘正对镜头"},
    {.30,.70,0.3,0,0,0,L"左下",L"保持棋盘正对镜头"},
    {.70,.70,0.3,0,0,0,L"右下",L"保持棋盘正对镜头"},
    {.50,.50,0.55,0,0,0,L"中央",L"靠近一些，板宽约占单眼画面宽度的 55%，上下留边"},
    {.50,.50,0.25,0,0,0,L"中央",L"后移，板宽缩小到单眼画面宽度的 25% 左右"},
    {.50,.50,0.4,-25,0,0,L"中央",L"回到中等距离，左边缘向镜头倾斜约 25°"},
    {.50,.50,0.4,25,0,0,L"中央",L"右边缘向镜头倾斜约 25°"},
    {.50,.50,0.4,0,25,0,L"中央",L"上边缘向镜头倾斜约 25°"},
    {.50,.50,0.4,0,-25,0,L"中央",L"下边缘向镜头倾斜约 25°"},
    {.32,.50,0.38,-20,0,0,L"左侧",L"左边缘向镜头倾斜约 20°"},
    {.68,.50,0.38,20,0,0,L"右侧",L"右边缘向镜头倾斜约 20°"},
    {.50,.32,0.34,0,20,0,L"上方",L"上边缘向镜头倾斜约 20°"},
    {.50,.68,0.34,0,-20,0,L"下方",L"下边缘向镜头倾斜约 20°"},
    {.32,.32,0.31,25,0,0,L"左上",L"后移少许，右边缘向镜头倾斜约 25°"},
    {.68,.32,0.31,-25,0,0,L"右上",L"后移少许，左边缘向镜头倾斜约 25°"},
    {.32,.68,0.31,0,25,0,L"左下",L"上边缘向镜头倾斜约 25°"},
    {.68,.68,0.31,0,-25,0,L"右下",L"下边缘向镜头倾斜约 25°"},
    {.50,.50,0.4,0,0,20,L"中央",L"板面朝前，在画面内顺时针旋转约 20°"},
    {.50,.50,0.4,0,0,-20,L"中央",L"板面朝前，在画面内逆时针旋转约 20°"},
    {.35,.50,0.45,30,0,0,L"左侧",L"稍微靠近，右边缘向镜头倾斜约 30°"},
    {.65,.50,0.45,-30,0,0,L"右侧",L"稍微靠近，左边缘向镜头倾斜约 30°"},
    {.50,.35,0.35,0,20,15,L"上方",L"上边缘靠近镜头，再顺时针旋转约 15°"},
    {.50,.65,0.35,0,-20,-15,L"下方",L"下边缘靠近镜头，再逆时针旋转约 15°"},
    {.50,.50,0.4,20,20,0,L"中央",L"让棋盘右上角靠近镜头，同时保持四角清晰可见"}
};
constexpr int total = sizeof(poses) / sizeof(Pose);
// Perspective sketch in the left preview. These dimensions guide placement only.
inline std::array<POINT, 4> placementBox(const Pose& pose, cv::Size innerCorners,
                                  int x, int y, int width, int height) {
    const double radians = std::acos(-1.0) / 180.0;
    const double yaw = pose.yaw * radians, pitch = pose.pitch * radians, roll = pose.roll * radians;
    const double halfW = pose.width * width / 2;
    const double halfH = halfW * (innerCorners.height + 1) / (innerCorners.width + 1);
    const double focal = width;
    std::array<POINT, 4> corners{};
    const int sx[] = {-1, 1, 1, -1}, sy[] = {-1, -1, 1, 1};
    for (size_t i = 0; i < corners.size(); ++i) {
        const double bx = sx[i] * halfW, by = sy[i] * halfH;
        const double u = bx * std::cos(yaw);
        const double v = by * std::cos(pitch) + bx * std::sin(yaw) * std::sin(pitch);
        const double z = by * std::sin(pitch) - bx * std::sin(yaw) * std::cos(pitch);
        const double scale = focal / (focal + z);
        corners[i].x = std::lround(x + width * pose.x + scale * (u * std::cos(roll) - v * std::sin(roll)));
        corners[i].y = std::lround(y + height * pose.y + scale * (u * std::sin(roll) + v * std::cos(roll)));
    }
    return corners;
}

}

