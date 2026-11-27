/**
 * @file telemetry.c
 * @brief 系统遥测采集、基于单调时钟的精确能耗积分与整点车流量统计持久化实现
 */

#define _POSIX_C_SOURCE 200809L

#include "telemetry.h"

#include <math.h>
#include <string.h>
#include <time.h>

#include "json_parser.h"
#include "log.h"

/**
 * @brief 线程安全地获取当前本地时区小时数（0..23）
 */
static int get_local_hour(void)
{
    time_t now = time(NULL);
    struct tm tm_buf;
    if (localtime_r(&now, &tm_buf) == NULL) {
        return 0;
    }
    return tm_buf.tm_hour;
}

/**
 * @brief 计算两个 timespec 时间点之间的秒级浮点差值（负值归零防护）
 */
static double timespec_diff_sec(const struct timespec *now, const struct timespec *prev)
{
    double sec = (double)(now->tv_sec - prev->tv_sec);
    double nsec = (double)(now->tv_nsec - prev->tv_nsec) * 1e-9;
    double dt = sec + nsec;
    return (dt > 0.0) ? dt : 0.0;
}

int telemetry_compute_adjustment(uint16_t light_adc)
{
    double ratio = (double)light_adc / IOT_ADC_FULL_SCALE;
    if (ratio < 0.0) {
        ratio = 0.0;
    } else if (ratio > 1.0) {
        ratio = 1.0;
    }
    return (int)lround(ratio * (double)IOT_BRIGHTNESS_MAX);
}

double telemetry_step_energy_mwh(const uint16_t pwm[IOT_LIGHT_COUNT], double dt_sec)
{
    if (pwm == NULL || dt_sec <= 0.0) {
        return 0.0;
    }

    /* 累加 16 路归一化占空比之和，乘以单灯满载功率 50mW 及小时折算系数 (dt / 3600) */
    double duty_sum = 0.0;
    for (int i = 0; i < IOT_LIGHT_COUNT; ++i) {
        duty_sum += (double)pwm[i] / (double)IOT_PWM_MAX;
    }

    return duty_sum * IOT_LED_MAX_POWER_MW * (dt_sec / 3600.0);
}

void *telemetry_thread(void *arg)
{
    AppContext *ctx = (AppContext *)arg;
    SystemData sys_data;
    memset(&sys_data, 0, sizeof(sys_data));

    /* 启动时仅从磁盘恢复一次既有统计数据，避免运行期反复读取覆盖实时状态 */
    int base_uptime_hours = 0;
    JsonError load_err = parse_data(ctx->cfg.data_json_path, &sys_data);
    if (load_err == JSON_OK) {
        base_uptime_hours = sys_data.uptime;
        app_context_set_adjustment(ctx, sys_data.adjustment);
        LOG_INFO("telemetry", "Restored persisted telemetry from %s (uptime=%dh)",
                 ctx->cfg.data_json_path, base_uptime_hours);
    } else {
        LOG_WARN("telemetry", "Starting with fresh telemetry (%s: %s)", ctx->cfg.data_json_path,
                 json_error_str(load_err));
    }

    /* 记录单调时钟起点与上一轮采样时刻，消除 sleep 调度抖动与跨午夜负时长问题 */
    struct timespec start_mono;
    struct timespec prev_mono;
    clock_gettime(CLOCK_MONOTONIC, &start_mono);
    prev_mono = start_mono;

    int last_hour = get_local_hour();
    int hour_base_traffic = sys_data.traffic[last_hour];

    SensorPacket sensor_snap;
    uint32_t hour_base_cars = 0;
    app_context_get_sensor_snapshot(ctx, &sensor_snap, &hour_base_cars);

    uint16_t pwm_snap[IOT_LIGHT_COUNT];
    bool save_warned = false;

    LOG_INFO("telemetry", "Telemetry worker started");
    while (!app_context_should_stop(ctx)) {
        bool timed_out = app_context_wait_ms(ctx, ctx->cfg.telemetry_interval_ms);

        struct timespec now_mono;
        clock_gettime(CLOCK_MONOTONIC, &now_mono);
        double dt_sec = timespec_diff_sec(&now_mono, &prev_mono);
        prev_mono = now_mono;

        /* 获取当前传感器快照与路灯 PWM 快照 */
        uint32_t total_cars = 0;
        app_context_get_sensor_snapshot(ctx, &sensor_snap, &total_cars);
        app_context_get_pwm(ctx, pwm_snap);

        /* 更新环境光调节比例并同步回共享上下文供智能调光编码使用 */
        int adj = telemetry_compute_adjustment(sensor_snap.light_sensor);
        app_context_set_adjustment(ctx, adj);
        sys_data.adjustment = adj;

        /*
         * 实时更新当前小时车流量，并在跨整点（current_hour != last_hour）时定格上一小时数据、
         * 重置新进入小时槽位的历史旧值，保证 24 小时滚动窗口统计准确。
         */
        int current_hour = get_local_hour();
        if (current_hour != last_hour) {
            sys_data.traffic[last_hour] = hour_base_traffic + (int)(total_cars - hour_base_cars);
            last_hour = current_hour;
            hour_base_traffic = 0;
            hour_base_cars = total_cars;
            sys_data.traffic[current_hour] = 0;
            sys_data.energy[current_hour] = 0.0;
        } else {
            sys_data.traffic[current_hour] = hour_base_traffic + (int)(total_cars - hour_base_cars);
        }

        /* 按真实流逝时间积分当前时段能耗，并以单调时钟累加运行时长（小时） */
        sys_data.energy[current_hour] += telemetry_step_energy_mwh(pwm_snap, dt_sec);
        sys_data.uptime = base_uptime_hours + (int)((now_mono.tv_sec - start_mono.tv_sec) / 3600L);

        LOG_DEBUG("telemetry", "light_adc=%u adj=%d%% hall=%u hour=%d cars_hour=%d",
                  sensor_snap.light_sensor, adj, sensor_snap.hall_sensor, current_hour,
                  sys_data.traffic[current_hour]);

        /* 若本次唤醒源于进程退出信号，则启用 fsync 确保最终统计数据可靠落盘 */
        bool is_final_flush = !timed_out || app_context_should_stop(ctx);
        JsonError save_err = save_data(ctx->cfg.data_json_path, &sys_data, is_final_flush);
        if (save_err != JSON_OK) {
            if (!save_warned) {
                LOG_WARN("telemetry", "Failed to save %s: %s", ctx->cfg.data_json_path,
                         json_error_str(save_err));
                save_warned = true;
            }
        } else {
            save_warned = false;
        }

        if (!timed_out) {
            break;
        }
    }

    LOG_INFO("telemetry", "Telemetry worker flushed and stopped");
    return NULL;
}
