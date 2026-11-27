/**
 * @file coder.h
 * @brief 路灯 PWM 占空比计算（手动模式 / 智能高斯感应模式）与 64 位协议帧编解码接口
 *
 * 本模块所有函数均为无全局副作用的纯逻辑函数，便于独立单元测试与多线程安全调用。
 */

#ifndef IOT_CODER_H
#define IOT_CODER_H

#include <stdint.h>

#include "app_context.h"
#include "json_parser.h"
#include "protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 手动模式编码：将配置中 16 盏灯各自的百分比亮度（0..100）线性映射为 16 位 PWM 值
 * @param ctrl    控制配置输入（若为 NULL 则输出全 0）
 * @param out_pwm 输出的 16 路 PWM 占空比数组
 */
void coder_compute_manual_pwm(const ControlData *ctrl, uint16_t out_pwm[IOT_LIGHT_COUNT]);

/**
 * @brief 智能感应模式编码：根据跑道车辆位置叠加高斯衰减曲线，并乘以环境光调节系数生成 PWM 值
 * @param cars       当前跑道车辆归一化中心坐标列表
 * @param adjustment 环境光调节比例（0..100）
 * @param out_pwm    输出的 16 路 PWM 占空比数组
 */
void coder_compute_smart_pwm(const CarList *cars, int adjustment,
                             uint16_t out_pwm[IOT_LIGHT_COUNT]);

/**
 * @brief 将 16 路 uint16_t PWM 占空比按协议小端位域规则打包至 32 字节 LightPacket
 */
void coder_pack_lights(const uint16_t pwm[IOT_LIGHT_COUNT], LightPacket *out_pkt);

/**
 * @brief 从 32 字节 LightPacket 解包还原出 16 路 uint16_t PWM 占空比（用于回环校验与测试）
 */
void coder_unpack_lights(const LightPacket *pkt, uint16_t out_pwm[IOT_LIGHT_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* IOT_CODER_H */
