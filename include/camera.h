/**
 * @file camera.h
 * @brief 基于 OpenCV 的紫色跑道车辆遮挡视觉检测模块 C 语言桥接接口
 *
 * 将底层 OpenCV C++ 类型完全隐藏于实现文件内部，仅向纯 C11 核心层暴露标准 C ABI。
 */

#ifndef IOT_CAMERA_H
#define IOT_CAMERA_H

#include <stddef.h>

#include "app_context.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 从静态图像文件检测跑道上的车辆水平中心位置（用于离线检验与单元测试）
 * @param image_path  输入图像文件路径
 * @param out_centers 输出归一化车辆中心坐标缓冲区（可为 NULL，此时仅统计数量）
 * @param max_cars    输出缓冲区最大可容纳的车辆数
 * @param out_count   实际写入（或受限于 max_cars）的检测车辆数量
 * @return 0 表示图像读取与处理成功，-1 表示参数非法或图像解码失败
 */
int camera_detect_image_file(const char *image_path, double *out_centers, size_t max_cars,
                             size_t *out_count);

/**
 * @brief 视觉采集与检测工作线程入口：支持 V4L2 摄像头与视频文件输入及断线自动退避重连
 */
void *camera_thread(void *arg);

#ifdef __cplusplus
}
#endif

#endif /* IOT_CAMERA_H */
