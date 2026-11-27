/**
 * @file telemetry.h
 * @brief 环境光调节换算、LED 功耗时间积分及分时遥测数据持久化线程接口
 */

#ifndef IOT_TELEMETRY_H
#define IOT_TELEMETRY_H

#include <stdint.h>

#include "app_context.h"
#include "protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 将 12 位环境光 ADC 采样值（0..4096）线性换算并钳位为百分比调节系数（0..100）
 */
int telemetry_compute_adjustment(uint16_t light_adc);

/**
 * @brief 根据 16 路当前 PWM 占空比与真实采样时间差 dt_sec（秒）积分本周期消耗的电能（单位：mWh）
 */
double telemetry_step_energy_mwh(const uint16_t pwm[IOT_LIGHT_COUNT], double dt_sec);

/**
 * @brief 遥测统计工作线程入口：维护单调运行时长、分时能耗与车流量，并原子持久化至 data.json
 */
void *telemetry_thread(void *arg);

#ifdef __cplusplus
}
#endif

#endif /* IOT_TELEMETRY_H */
