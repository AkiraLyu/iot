/**
 * @file coder.c
 * @brief 路灯调光策略计算（手动线性映射与智能高斯分布衰减）及 64 位帧打包解包实现
 */

#include "coder.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/**
 * @brief 整型闭区间钳位辅助函数
 */
static inline int clamp_int(int val, int lo, int hi)
{
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

/**
 * @brief 计算归一化一维高斯核函数值：exp(-(x - mu)^2 / (2 * sigma^2))
 * @param x     目标路灯在道路上的归一化位置
 * @param mu    车辆在道路上的归一化中心位置
 * @param sigma 控制灯光平滑过渡宽度的标准差
 * @return 峰值在 x == mu 处为 1.0 的无量纲衰减权重
 */
static inline double gaussian_falloff(double x, double mu, double sigma)
{
    double diff = x - mu;
    return exp(-(diff * diff) / (2.0 * sigma * sigma));
}

void coder_compute_manual_pwm(const ControlData *ctrl, uint16_t out_pwm[IOT_LIGHT_COUNT])
{
    if (out_pwm == NULL) {
        return;
    }
    if (ctrl == NULL) {
        memset(out_pwm, 0, IOT_LIGHT_COUNT * sizeof(uint16_t));
        return;
    }

    for (int i = 0; i < IOT_LIGHT_COUNT; ++i) {
        int pct = clamp_int(ctrl->lights[i].brightness, 0, IOT_BRIGHTNESS_MAX);
        double scaled = ((double)pct / (double)IOT_BRIGHTNESS_MAX) * (double)IOT_PWM_MAX;
        out_pwm[i] = (uint16_t)lround(scaled);
    }
}

void coder_compute_smart_pwm(const CarList *cars, int adjustment, uint16_t out_pwm[IOT_LIGHT_COUNT])
{
    if (out_pwm == NULL) {
        return;
    }

    /* 环境光比例系数换算为满量程 PWM 缩放上限 */
    int adj = clamp_int(adjustment, 0, IOT_BRIGHTNESS_MAX);
    double adj_scale = ((double)adj / (double)IOT_BRIGHTNESS_MAX) * (double)IOT_PWM_MAX;

    for (int i = 0; i < IOT_LIGHT_COUNT; ++i) {
        /* 16 盏路灯等距分布于 [0/16, 15/16] 归一化坐标点上 */
        double light_pos = (double)i / (double)IOT_LIGHT_COUNT;
        double brightness = 0.0;

        if (cars != NULL) {
            size_t n = (cars->count <= IOT_MAX_CARS) ? cars->count : IOT_MAX_CARS;
            for (size_t c = 0; c < n; ++c) {
                double car_pos = cars->centers[c];
                double dist = fabs(light_pos - car_pos);
                /* 仅在车辆照明影响半径内累加高斯亮度贡献，截断远处微弱尾项 */
                if (dist <= IOT_LIGHT_RADIUS) {
                    brightness += gaussian_falloff(light_pos, car_pos, IOT_GAUSSIAN_SIGMA);
                }
            }
        }

        /* 多车交汇叠加时对归一化亮度执行饱和截断 */
        if (brightness > 1.0) {
            brightness = 1.0;
        } else if (brightness < 0.0) {
            brightness = 0.0;
        }

        out_pwm[i] = (uint16_t)lround(brightness * adj_scale);
    }
}

void coder_pack_lights(const uint16_t pwm[IOT_LIGHT_COUNT], LightPacket *out_pkt)
{
    if (pwm == NULL || out_pkt == NULL) {
        return;
    }

    /*
     * 全程使用无符号 uint64_t 执行左移与按位或：
     * 避免将 uint16_t 转为有符号整数左移 48 位写入最高符号位触发 C11 未定义行为（UB）。
     */
    for (int g = 0; g < IOT_LIGHT_GROUPS; ++g) {
        uint64_t packed = 0ULL;
        for (int ch = 0; ch < IOT_LIGHTS_PER_GROUP; ++ch) {
            int idx = g * IOT_LIGHTS_PER_GROUP + ch;
            packed |= ((uint64_t)pwm[idx]) << ((unsigned int)ch * 16U);
        }
        out_pkt->groups[g] = packed;
    }
}

void coder_unpack_lights(const LightPacket *pkt, uint16_t out_pwm[IOT_LIGHT_COUNT])
{
    if (pkt == NULL || out_pwm == NULL) {
        return;
    }

    for (int g = 0; g < IOT_LIGHT_GROUPS; ++g) {
        uint64_t group_val = pkt->groups[g];
        for (int ch = 0; ch < IOT_LIGHTS_PER_GROUP; ++ch) {
            int idx = g * IOT_LIGHTS_PER_GROUP + ch;
            out_pwm[idx] = (uint16_t)((group_val >> ((unsigned int)ch * 16U)) & 0xFFFFULL);
        }
    }
}
