/**
 * @file app_context.h
 * @brief 全局运行配置、多线程共享状态容器及线程安全同步访问接口
 *
 * 替代散落的全局变量与裸指针，集中管理串口句柄、车辆检测快照、传感器最新读数、
 * 霍尔脉冲计数、当前各路 PWM 输出以及基于单调时钟（CLOCK_MONOTONIC）的优雅退出信号。
 */

#ifndef IOT_APP_CONTEXT_H
#define IOT_APP_CONTEXT_H

#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>

#include "json_parser.h"
#include "protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 默认硬件设备节点与数据文件路径（适用于树莓派标准部署环境） */
#define IOT_DEFAULT_SERIAL_DEV "/dev/ttyAMA0"
#define IOT_DEFAULT_CAMERA_SRC "/dev/video0"
#define IOT_DEFAULT_CONTROL_PATH "/home/akira/data/control.json"
#define IOT_DEFAULT_DATA_PATH "/home/akira/data/data.json"
#define IOT_DEFAULT_INTERVAL_MS 1000U

/**
 * @brief 当前帧检测到的跑道车辆位置快照（定长数组避免频繁堆内存分配与碎片）
 */
typedef struct CarList {
    double centers[IOT_MAX_CARS]; /**< 车辆在跑道上的归一化水平中心位置 [0.0, 1.0] */
    size_t count;                 /**< 当前有效车辆数量（0 .. IOT_MAX_CARS） */
} CarList;

/**
 * @brief 守护进程启动运行参数配置（支持命令行覆盖）
 */
typedef struct AppConfig {
    const char *serial_device;      /**< UART 串口设备路径 */
    const char *camera_source;      /**< V4L2 摄像头节点、索引或视频文件路径 */
    const char *control_json_path;  /**< 控制指令 JSON 文件路径 */
    const char *data_json_path;     /**< 遥测数据 JSON 输出路径 */
    uint32_t tx_interval_ms;        /**< 串口控制帧发送周期（毫秒） */
    uint32_t telemetry_interval_ms; /**< 遥测统计与持久化周期（毫秒） */
    uint32_t camera_interval_ms;    /**< 视觉采样与检测周期（毫秒） */
    bool verbose;                   /**< 是否启用 DEBUG 级别详细日志 */
} AppConfig;

/**
 * @brief 守护进程核心上下文（由 main 初始化并以指针形式注入各工作线程）
 */
typedef struct AppContext {
    AppConfig cfg; /**< 只读运行配置 */
    int serial_fd; /**< 已打开并完成 termios 配置的串口文件描述符 */

    pthread_mutex_t state_mutex; /**< 保护下方业务共享状态的互斥锁 */
    pthread_mutex_t stop_mutex;  /**< 保护退出标志并配合条件变量等待的互斥锁 */
    pthread_cond_t stop_cond;    /**< 绑定 CLOCK_MONOTONIC 的可中断休眠条件变量 */
    bool stop_requested;         /**< 全局优雅退出请求标志 */

    ControlData control;           /**< 最近一次成功加载的控制配置缓存 */
    struct timespec control_mtime; /**< 最近加载的 control.json 文件修改时间戳 */
    bool control_loaded;           /**< 是否至少成功加载过一次控制配置 */

    CarList cars;               /**< 视觉模块最新更新的车辆坐标快照 */
    SensorPacket latest_sensor; /**< 串口接收模块最新收到的传感器报文 */
    uint16_t prev_hall_state;   /**< 上一帧归一化后的霍尔状态（0 或 1），用于上升沿检测 */
    bool hall_initialized;      /**< 是否已收到首帧传感器数据 */
    uint32_t total_cars_passed; /**< 进程启动以来累计检测到的霍尔上升沿过车总数 */

    int adjustment;                        /**< 当前生效的环境光亮度调节百分比（0..100） */
    uint16_t current_pwm[IOT_LIGHT_COUNT]; /**< 当前最近一次下发的 16 路 PWM 占空比快照 */
} AppContext;

/**
 * @brief 使用树莓派默认路径与 1000ms 周期初始化配置结构体
 */
void app_config_init_defaults(AppConfig *cfg);

/**
 * @brief 初始化应用上下文及内部互斥锁与 CLOCK_MONOTONIC 条件变量
 * @return 0 表示成功，-1 表示参数非法或系统同步原语初始化失败
 */
int app_context_init(AppContext *ctx, const AppConfig *cfg);

/**
 * @brief 销毁应用上下文内部的互斥锁与条件变量资源
 */
void app_context_destroy(AppContext *ctx);

/**
 * @brief 触发全局停止信号并广播唤醒所有处于定时休眠中的工作线程
 */
void app_context_request_stop(AppContext *ctx);

/**
 * @brief 查询是否已收到停止运行请求（线程安全）
 */
bool app_context_should_stop(AppContext *ctx);

/**
 * @brief 可被退出信号立即中断的毫秒级定时等待（基于 CLOCK_MONOTONIC，不受系统校时影响）
 * @param ctx        应用上下文
 * @param timeout_ms 计划休眠时长（毫秒）
 * @return true 表示正常超时到期（可继续下一轮循环），false 表示收到退出请求被提前唤醒
 */
bool app_context_wait_ms(AppContext *ctx, uint32_t timeout_ms);

/**
 * @brief 线程安全地更新当前帧检测到的车辆坐标列表
 */
void app_context_set_cars(AppContext *ctx, const double *centers, size_t count);

/**
 * @brief 线程安全地拷贝当前车辆坐标列表快照
 */
void app_context_get_cars(AppContext *ctx, CarList *out);

/**
 * @brief 更新最新传感器报文，并在锁内实时捕捉霍尔传感器 0 -> 1 上升沿累加车次
 */
void app_context_update_sensor(AppContext *ctx, const SensorPacket *pkt);

/**
 * @brief 原子获取传感器最新报文快照与累计过车总数
 */
void app_context_get_sensor_snapshot(AppContext *ctx, SensorPacket *out_pkt,
                                     uint32_t *out_total_cars);

/**
 * @brief 记录最新计算并下发的 16 路 PWM 值，供遥测线程统计实时功耗
 */
void app_context_set_pwm(AppContext *ctx, const uint16_t pwm[IOT_LIGHT_COUNT]);

/**
 * @brief 获取当前生效的 16 路 PWM 值快照
 */
void app_context_get_pwm(AppContext *ctx, uint16_t out_pwm[IOT_LIGHT_COUNT]);

/**
 * @brief 设置环境光调节百分比（0..100）
 */
void app_context_set_adjustment(AppContext *ctx, int adjustment);

/**
 * @brief 读取当前环境光调节百分比（0..100）
 */
int app_context_get_adjustment(AppContext *ctx);

/**
 * @brief 检查 control.json 的修改时间戳（st_mtim），仅当文件发生变更时重新解析磁盘文件
 * @param ctx      应用上下文
 * @param out_ctrl 输出当前最新有效的控制配置副本
 * @return 0 表示已获取有效配置，-1 表示文件尚未就绪且无历史有效缓存
 */
int app_context_get_or_reload_control(AppContext *ctx, ControlData *out_ctrl);

#ifdef __cplusplus
}
#endif

#endif /* IOT_APP_CONTEXT_H */
