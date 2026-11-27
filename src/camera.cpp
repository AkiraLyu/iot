/**
 * @file camera.cpp
 * @brief 基于 OpenCV 的道路车辆遮挡视觉检测实现（C++ 内部实现，对外提供纯 C 接口）
 *
 * 算法核心流程：
 * 1. 将 BGR 图像转换至 HSV 空间，提取紫色跑道掩膜并执行形态学闭运算弥合细小噪点；
 * 2. 查找外部轮廓并截取面积最大的跑道连通域外接矩形；
 * 3. 采用缓存友好的单遍行主序扫描，统计每一列紫色像素起止纵坐标跨度与有效像素总数；
 * 4. 裁剪掉倾斜/梯形跑道左右两侧厚度不足峰值 45% 的尖角边缘，避免边缘几何收缩造成误检；
 * 5. 取有效跑道区间列填充率的 75 分位数作为抗遮挡动态基线，低于（基线 - 遮挡裕量）的连续列段
 *    即判定为跑道上方车辆遮挡区域，输出其归一化水平中心坐标。
 */

#include "camera.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry.hpp>
#endif
#include <string>
#include <vector>

#include "log.h"

namespace
{

/** 跑道有效连通域最小像素面积阈值，过滤背景散落紫色噪点 */
constexpr double kMinTrackAreaPx = 64.0;
/** 左右梯形斜边裁剪比例：仅保留垂直紫色像素数达到全局峰值 45% 以上的中间主跑道段 */
constexpr int kEdgeTrimRatioPct = 45;
/** 判定存在车辆遮挡所需的最小列填充率下降幅度（满值 255，12 约对应 4.7% 纵向遮挡） */
constexpr int kOcclusionMargin = 12;
/** 摄像头打开失败或断流后的自动重连退避等待时长（毫秒） */
constexpr uint32_t kCameraRetryDelayMs = 2000U;

/**
 * @brief 一次性初始化 OpenCV 运行时线程配置
 *
 * OpenCV 默认会拉起与 CPU 核数相当的 TBB/OpenMP 内部工作线程池；在 4 核树莓派等嵌入式
 * SoC 上，过多后台计算线程会与实时串口收发线程争抢调度时间片并增加内存开销，故固定为单线程。
 */
void init_opencv_runtime_once()
{
    static std::once_flag once;
    std::call_once(once, []() { cv::setNumThreads(1); });
}

/**
 * @brief 判断输入源字符串是否为纯数字摄像头索引（如 "0"、"1"）
 */
bool parse_camera_index(const char *src, int *out_index)
{
    if (src == nullptr || src[0] == '\0') {
        return false;
    }
    for (const char *p = src; *p != '\0'; ++p) {
        if (!std::isdigit(static_cast<unsigned char>(*p))) {
            return false;
        }
    }
    *out_index = std::atoi(src);
    return true;
}

/**
 * @brief 根据源路径类型智能选择 V4L2 硬件后端或通用解码后端打开视频流
 */
bool open_capture_source(cv::VideoCapture &cap, const char *src)
{
    int cam_idx = 0;
    if (parse_camera_index(src, &cam_idx)) {
        if (cap.open(cam_idx, cv::CAP_V4L2)) {
            return true;
        }
        return cap.open(cam_idx, cv::CAP_ANY);
    }

    /* 仅针对 /dev/video* 设备节点优先指定 V4L2 驱动，普通视频文件直接走通用复用器 */
    if (std::strncmp(src, "/dev/video", 10) == 0 && cap.open(src, cv::CAP_V4L2)) {
        return true;
    }
    return cap.open(src, cv::CAP_ANY);
}

/**
 * @brief 在单帧 BGR 图像中检测跑道上的所有车辆归一化水平中心坐标
 */
std::vector<double> detect_cars_in_frame(const cv::Mat &frame)
{
    std::vector<double> centers;
    if (frame.empty()) {
        return centers;
    }

    /* 1. 转换至 HSV 色彩空间并分割紫色跑道掩膜（无需额外 clone 原图） */
    cv::Mat hsv;
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

    cv::Mat purple_mask;
    const cv::Scalar lower_purple(150, 80, 80);
    const cv::Scalar upper_purple(170, 255, 255);
    cv::inRange(hsv, lower_purple, upper_purple, purple_mask);

    /* 3x3 矩形结构元素闭运算：弥合反光噪点导致的细微孔洞 */
    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(purple_mask, purple_mask, cv::MORPH_CLOSE, kernel);

    /* 2. 提取面积最大的外部轮廓作为主跑道区域 */
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(purple_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) {
        return centers;
    }

    size_t best_idx = 0;
    double best_area = 0.0;
    for (size_t i = 0; i < contours.size(); ++i) {
        double area = cv::contourArea(contours[i]);
        if (area > best_area) {
            best_area = area;
            best_idx = i;
        }
    }

    if (best_area < kMinTrackAreaPx) {
        return centers;
    }

    const cv::Rect track_rect = cv::boundingRect(contours[best_idx]);
    if (track_rect.width <= 0 || track_rect.height <= 0) {
        return centers;
    }

    /* 3. 单遍行主序连续指针遍历裁剪区域，充分利用 CPU L1 缓存行预取机制 */
    const cv::Mat cropped = purple_mask(track_rect);
    const int cols = cropped.cols;
    const int rows = cropped.rows;

    std::vector<int> y_start(static_cast<size_t>(cols), -1);
    std::vector<int> y_end(static_cast<size_t>(cols), -1);
    std::vector<int> purple_cnt(static_cast<size_t>(cols), 0);

    for (int y = 0; y < rows; ++y) {
        const uchar *row_ptr = cropped.ptr<uchar>(y);
        for (int x = 0; x < cols; ++x) {
            if (row_ptr[x] != 0) {
                const size_t ux = static_cast<size_t>(x);
                if (y_start[ux] < 0) {
                    y_start[ux] = y;
                }
                y_end[ux] = y;
                purple_cnt[ux]++;
            }
        }
    }

    const int max_purple = *std::max_element(purple_cnt.begin(), purple_cnt.end());
    if (max_purple <= 0) {
        return centers;
    }

    /* 4. 收缩左右两端因视角倾斜产生的三角形窄边，保留内部完整宽度的跑道区间 [left_col, right_col]
     */
    const int min_edge_purple = std::max(1, (max_purple * kEdgeTrimRatioPct) / 100);
    int left_col = 0;
    while (left_col < cols && purple_cnt[static_cast<size_t>(left_col)] < min_edge_purple) {
        ++left_col;
    }
    int right_col = cols - 1;
    while (right_col > left_col && purple_cnt[static_cast<size_t>(right_col)] < min_edge_purple) {
        --right_col;
    }

    if (right_col <= left_col) {
        return centers;
    }

    /* 5. 计算各列在跑道上下边界跨度内的紫色像素填充比例（0..255） */
    std::vector<int> fill_ratio(static_cast<size_t>(cols), 255);
    std::vector<int> active_samples;
    active_samples.reserve(static_cast<size_t>(right_col - left_col + 1));

    for (int x = left_col; x <= right_col; ++x) {
        const size_t ux = static_cast<size_t>(x);
        int fill = 0;
        if (y_start[ux] >= 0 && y_end[ux] >= y_start[ux]) {
            const int span = y_end[ux] - y_start[ux] + 1;
            fill = (purple_cnt[ux] * 255) / span;
        }
        fill_ratio[ux] = fill;
        active_samples.push_back(fill);
    }

    /*
     * 使用 O(N) 的 std::nth_element 求取 75 分位数作为无车干净路面的参考基线：
     * 即使多辆车同时占据近半数路面宽度，75 分位数仍稳定锚定在未遮挡路面填充率，不会被均值拉低。
     */
    const size_t p75_idx = (active_samples.size() * 3U) / 4U;
    std::nth_element(active_samples.begin(),
                     active_samples.begin() + static_cast<std::ptrdiff_t>(p75_idx),
                     active_samples.end());
    const int baseline = active_samples[p75_idx];
    const int threshold = baseline - kOcclusionMargin;

    /* 6. 提取宽度达到最小阈值（过滤单列毛刺）的连续遮挡区段，计算归一化水平中心 */
    const int min_seg_width = std::max(2, cols / 200);
    int seg_start = -1;

    for (int x = left_col; x <= right_col; ++x) {
        const bool occluded = (fill_ratio[static_cast<size_t>(x)] < threshold);
        if (occluded) {
            if (seg_start < 0) {
                seg_start = x;
            }
        } else if (seg_start >= 0) {
            const int seg_end = x - 1;
            if (seg_end - seg_start + 1 >= min_seg_width) {
                const double center =
                    (static_cast<double>(seg_start + seg_end) * 0.5) / static_cast<double>(cols);
                centers.push_back(center);
            }
            seg_start = -1;
        }
    }

    if (seg_start >= 0) {
        const int seg_end = right_col;
        if (seg_end - seg_start + 1 >= min_seg_width) {
            const double center =
                (static_cast<double>(seg_start + seg_end) * 0.5) / static_cast<double>(cols);
            centers.push_back(center);
        }
    }

    return centers;
}

} // namespace

extern "C" int camera_detect_image_file(const char *image_path, double *out_centers,
                                        size_t max_cars, size_t *out_count)
{
    if (image_path == nullptr || out_count == nullptr) {
        return -1;
    }

    init_opencv_runtime_once();
    const cv::Mat frame = cv::imread(image_path, cv::IMREAD_COLOR);
    if (frame.empty()) {
        return -1;
    }

    const std::vector<double> detected = detect_cars_in_frame(frame);
    const size_t n = std::min(detected.size(), max_cars);
    if (out_centers != nullptr && n > 0) {
        std::memcpy(out_centers, detected.data(), n * sizeof(double));
    }
    *out_count = n;
    return 0;
}

extern "C" void *camera_thread(void *arg)
{
    init_opencv_runtime_once();
    auto *ctx = static_cast<AppContext *>(arg);
    LOG_INFO("camera", "Vision worker started (source=%s)", ctx->cfg.camera_source);

    while (!app_context_should_stop(ctx)) {
        cv::VideoCapture cap;
        if (!open_capture_source(cap, ctx->cfg.camera_source)) {
            LOG_WARN("camera", "Cannot open video source %s; retrying in %u ms",
                     ctx->cfg.camera_source, kCameraRetryDelayMs);
            /* 打开失败时进入可中断退避休眠，杜绝摄像头未接入时 100% CPU 空转 */
            if (!app_context_wait_ms(ctx, kCameraRetryDelayMs)) {
                break;
            }
            continue;
        }

        /* 将 V4L2 环形帧队列深度压至 1，避免周期性休眠期间堆积陈旧历史画面 */
        cap.set(cv::CAP_PROP_BUFFERSIZE, 1.0);
        LOG_INFO("camera", "Connected to video source %s", ctx->cfg.camera_source);

        cv::Mat frame;
        while (!app_context_should_stop(ctx)) {
            if (!cap.read(frame) || frame.empty()) {
                LOG_WARN("camera", "Video stream ended or read failed on %s; reconnecting",
                         ctx->cfg.camera_source);
                app_context_set_cars(ctx, nullptr, 0);
                break;
            }

            const std::vector<double> centers = detect_cars_in_frame(frame);
            app_context_set_cars(ctx, centers.data(), centers.size());
            LOG_DEBUG("camera", "Detected %zu vehicle(s) on track", centers.size());

            if (!app_context_wait_ms(ctx, ctx->cfg.camera_interval_ms)) {
                break;
            }
        }

        cap.release();
        if (!app_context_should_stop(ctx)) {
            app_context_wait_ms(ctx, kCameraRetryDelayMs);
        }
    }

    LOG_INFO("camera", "Vision worker stopped");
    return nullptr;
}
