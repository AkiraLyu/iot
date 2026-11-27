/**
 * @file protocol.h
 * @brief 串口底层通信协议常量、调光工作模式枚举及紧凑二进制报文结构定义
 *
 * 本头文件定义了边缘控制器（树莓派）与下位机微控制器（MCU）之间通过 UART
 * 传输的定长二进制帧结构及物理量标定常数。所有跨设备报文均采用紧凑字节对齐
 * （packed）与小端字节序（Little-Endian）。
 */

#ifndef IOT_PROTOCOL_H
#define IOT_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 路灯总通道数 */
#define IOT_LIGHT_COUNT 16
/** 64 位打包分组数量 */
#define IOT_LIGHT_GROUPS 4
/** 每个 64 位分组内包含的路灯通道数（4 * 16 bit = 64 bit） */
#define IOT_LIGHTS_PER_GROUP 4
/** 每日按小时统计的时段槽位数 */
#define IOT_HOURS_PER_DAY 24
/** 单帧支持追踪的最大车辆数上限（静态容量，避免运行期堆分配） */
#define IOT_MAX_CARS 32

/** 16 位无符号 PWM 满量程计数值 */
#define IOT_PWM_MAX 65535U
/** 百分比亮度及环境光调节比例上限 */
#define IOT_BRIGHTNESS_MAX 100
/** 下位机 12 位环境光 ADC 满量程基准值（0..4095 对应 4096 级） */
#define IOT_ADC_FULL_SCALE 4096.0
/** 单颗路灯 LED 满载额定功率（单位：毫瓦 mW） */
#define IOT_LED_MAX_POWER_MW 50.0

/** 智能感应模式下单车对路灯的归一化作用半径（道路全长归一化为 1.0） */
#define IOT_LIGHT_RADIUS 0.2
/** 智能感应模式下高斯亮度衰减曲线的标准差参数 */
#define IOT_GAUSSIAN_SIGMA 0.1

/**
 * @brief 路灯运行控制模式
 */
typedef enum LightMode {
    LIGHT_MODE_INVALID = 0, /**< 未初始化或非法模式 */
    LIGHT_MODE_MANUAL = 1,  /**< 手动模式：按配置文件给定的各灯百分比直接输出 */
    LIGHT_MODE_SMART = 2    /**< 智能模式：按车辆位置高斯分布叠加环境光系数输出 */
} LightMode;

/**
 * @brief 下行控制报文（树莓派 -> 下位机 MCU，固定 32 字节）
 *
 * 将 16 路 16 位无符号 PWM 占空比按小端序打包进 4 个 uint64_t 分组：
 * groups[g] 的第 [ch*16 + 15 : ch*16] 位存放第 (g*4 + ch) 路灯的 PWM 值。
 */
typedef struct __attribute__((packed)) LightPacket {
    uint64_t groups[IOT_LIGHT_GROUPS];
} LightPacket;

/**
 * @brief 上行传感器反馈报文（下位机 MCU -> 树莓派，固定 4 字节）
 */
typedef struct __attribute__((packed)) SensorPacket {
    uint16_t light_sensor; /**< 12 位环境光传感器 ADC 采样原值 */
    uint16_t hall_sensor;  /**< 霍尔车辆检测传感器状态（0：无车，非 0：磁铁触发） */
} SensorPacket;

/* 编译期静态断言：确保跨平台编译时底层串口帧字节长度严格符合协议约定 */
#ifdef __cplusplus
static_assert(sizeof(LightPacket) == 32, "LightPacket wire size must be 32 bytes");
static_assert(sizeof(SensorPacket) == 4, "SensorPacket wire size must be 4 bytes");
#else
_Static_assert(sizeof(LightPacket) == 32, "LightPacket wire size must be 32 bytes");
_Static_assert(sizeof(SensorPacket) == 4, "SensorPacket wire size must be 4 bytes");
#endif

#ifdef __cplusplus
}
#endif

#endif /* IOT_PROTOCOL_H */
