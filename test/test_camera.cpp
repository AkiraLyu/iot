/**
 * @file test_camera.cpp
 * @brief 紫色跑道车辆遮挡视觉定位算法回归测试（基于样本图像 test/road.jpg）
 */

#include <cstdio>

#include "camera.h"
#include "protocol.h"
#include "test_harness.h"

int main(int argc, char **argv)
{
    const char *img_path = (argc >= 2) ? argv[1] : "test/road.jpg";

    /* 验证不存在的图像路径能够安全返回失败状态码而不崩溃 */
    size_t bad_count = 99U;
    TEST_ASSERT(camera_detect_image_file("/nonexistent/file.jpg", nullptr, 0U, &bad_count) == -1);

    /* 验证标准测试道路图像中能够准确检出两辆模型车且坐标落在合理区间 */
    double centers[IOT_MAX_CARS] = {0.0};
    size_t count = 0U;
    int rc = camera_detect_image_file(img_path, centers, IOT_MAX_CARS, &count);
    TEST_ASSERT(rc == 0);

    std::printf("Detected %zu vehicle(s) in %s:\n", count, img_path);
    for (size_t i = 0; i < count; ++i) {
        std::printf("  car[%zu] center = %.4f\n", i, centers[i]);
    }

    TEST_ASSERT(count == 2U);
    TEST_ASSERT(centers[0] > 0.30 && centers[0] < 0.42);
    TEST_ASSERT(centers[1] > 0.55 && centers[1] < 0.67);

    std::printf("[PASS] test_camera\n");
    return 0;
}
