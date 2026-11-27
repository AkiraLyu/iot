/**
 * @file app_context.c
 * @brief 应用上下文生命周期管理、单调时钟可中断等待及多线程共享状态访问器实现
 */

#define _POSIX_C_SOURCE 200809L

#include "app_context.h"

#include <errno.h>
#include <string.h>
#include <sys/stat.h>

#include "log.h"
#include "telemetry.h"

/** 单秒对应的纳秒常数，用于 timespec 进位归一化 */
#define NSEC_PER_SEC 1000000000L

void app_config_init_defaults(AppConfig *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->serial_device = IOT_DEFAULT_SERIAL_DEV;
    cfg->camera_source = IOT_DEFAULT_CAMERA_SRC;
    cfg->control_json_path = IOT_DEFAULT_CONTROL_PATH;
    cfg->data_json_path = IOT_DEFAULT_DATA_PATH;
    cfg->tx_interval_ms = IOT_DEFAULT_INTERVAL_MS;
    cfg->telemetry_interval_ms = IOT_DEFAULT_INTERVAL_MS;
    cfg->camera_interval_ms = IOT_DEFAULT_INTERVAL_MS;
    cfg->verbose = false;
}

int app_context_init(AppContext *ctx, const AppConfig *cfg)
{
    if (ctx == NULL || cfg == NULL) {
        return -1;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->cfg = *cfg;
    ctx->serial_fd = -1;

    if (pthread_mutex_init(&ctx->state_mutex, NULL) != 0) {
        return -1;
    }

    if (pthread_mutex_init(&ctx->stop_mutex, NULL) != 0) {
        pthread_mutex_destroy(&ctx->state_mutex);
        return -1;
    }

    /*
     * 将条件变量显式绑定到 CLOCK_MONOTONIC 单调递增时钟：
     * 嵌入式设备启动联网后 NTP（如 systemd-timesyncd）常大幅跳变系统日历时间，
     * 若使用默认的 CLOCK_REALTIME，pthread_cond_timedwait 可能出现长时间假死。
     */
    pthread_condattr_t cond_attr;
    if (pthread_condattr_init(&cond_attr) != 0) {
        pthread_mutex_destroy(&ctx->stop_mutex);
        pthread_mutex_destroy(&ctx->state_mutex);
        return -1;
    }

    if (pthread_condattr_setclock(&cond_attr, CLOCK_MONOTONIC) != 0 ||
        pthread_cond_init(&ctx->stop_cond, &cond_attr) != 0) {
        pthread_condattr_destroy(&cond_attr);
        pthread_mutex_destroy(&ctx->stop_mutex);
        pthread_mutex_destroy(&ctx->state_mutex);
        return -1;
    }

    pthread_condattr_destroy(&cond_attr);
    return 0;
}

void app_context_destroy(AppContext *ctx)
{
    if (ctx == NULL) {
        return;
    }
    pthread_cond_destroy(&ctx->stop_cond);
    pthread_mutex_destroy(&ctx->stop_mutex);
    pthread_mutex_destroy(&ctx->state_mutex);
}

void app_context_request_stop(AppContext *ctx)
{
    if (ctx == NULL) {
        return;
    }
    pthread_mutex_lock(&ctx->stop_mutex);
    ctx->stop_requested = true;
    /* 广播唤醒全部正在 app_context_wait_ms 中休眠的工作线程，实现毫秒级快速退出 */
    pthread_cond_broadcast(&ctx->stop_cond);
    pthread_mutex_unlock(&ctx->stop_mutex);
}

bool app_context_should_stop(AppContext *ctx)
{
    if (ctx == NULL) {
        return true;
    }
    bool stop;
    pthread_mutex_lock(&ctx->stop_mutex);
    stop = ctx->stop_requested;
    pthread_mutex_unlock(&ctx->stop_mutex);
    return stop;
}

bool app_context_wait_ms(AppContext *ctx, uint32_t timeout_ms)
{
    if (ctx == NULL) {
        return false;
    }

    struct timespec deadline;
    if (clock_gettime(CLOCK_MONOTONIC, &deadline) != 0) {
        return false;
    }

    /* 计算绝对超时时刻，并处理纳秒字段满 1 秒的进位 */
    deadline.tv_sec += (time_t)(timeout_ms / 1000U);
    deadline.tv_nsec += (long)(timeout_ms % 1000U) * 1000000L;
    if (deadline.tv_nsec >= NSEC_PER_SEC) {
        deadline.tv_sec += 1;
        deadline.tv_nsec -= NSEC_PER_SEC;
    }

    pthread_mutex_lock(&ctx->stop_mutex);
    while (!ctx->stop_requested) {
        int rc = pthread_cond_timedwait(&ctx->stop_cond, &ctx->stop_mutex, &deadline);
        if (rc == ETIMEDOUT) {
            bool stopped = ctx->stop_requested;
            pthread_mutex_unlock(&ctx->stop_mutex);
            return !stopped;
        }
        /* 若出现非信号中断的异常返回码，立即跳出防止死循环 */
        if (rc != 0 && rc != EINTR) {
            break;
        }
    }
    pthread_mutex_unlock(&ctx->stop_mutex);
    return false;
}

void app_context_set_cars(AppContext *ctx, const double *centers, size_t count)
{
    if (ctx == NULL) {
        return;
    }
    if (count > IOT_MAX_CARS) {
        count = IOT_MAX_CARS;
    }

    pthread_mutex_lock(&ctx->state_mutex);
    ctx->cars.count = count;
    if (count > 0 && centers != NULL) {
        memcpy(ctx->cars.centers, centers, count * sizeof(double));
    }
    pthread_mutex_unlock(&ctx->state_mutex);
}

void app_context_get_cars(AppContext *ctx, CarList *out)
{
    if (ctx == NULL || out == NULL) {
        return;
    }
    pthread_mutex_lock(&ctx->state_mutex);
    *out = ctx->cars;
    pthread_mutex_unlock(&ctx->state_mutex);
}

void app_context_update_sensor(AppContext *ctx, const SensorPacket *pkt)
{
    if (ctx == NULL || pkt == NULL) {
        return;
    }

    /* 将霍尔传感器非零原值统一归整为逻辑高电平 1U */
    uint16_t hall_active = (pkt->hall_sensor != 0U) ? 1U : 0U;
    int adj = telemetry_compute_adjustment(pkt->light_sensor);
    uint32_t new_total = 0;
    bool edge_detected = false;

    /*
     * 在收到下位机每帧报文的瞬间即实时同步环境光调节比例与 0 -> 1 霍尔上升沿：
     * 相比在 1 秒周期的遥测线程中轮询采样，既消除了环境光响应延迟，也确保短促过车脉冲绝不漏计。
     */
    pthread_mutex_lock(&ctx->state_mutex);
    ctx->latest_sensor = *pkt;
    ctx->adjustment = adj;
    if (ctx->hall_initialized) {
        if (ctx->prev_hall_state == 0U && hall_active == 1U) {
            ctx->total_cars_passed++;
            new_total = ctx->total_cars_passed;
            edge_detected = true;
        }
    } else {
        ctx->hall_initialized = true;
        if (hall_active == 1U) {
            ctx->total_cars_passed++;
            new_total = ctx->total_cars_passed;
            edge_detected = true;
        }
    }
    ctx->prev_hall_state = hall_active;
    pthread_mutex_unlock(&ctx->state_mutex);

    /* 将 I/O 日志打印置于锁外，尽量缩短互斥锁持有时间 */
    if (edge_detected) {
        LOG_INFO("sensor", "Vehicle passed Hall sensor (total=%u)", new_total);
    }
}

void app_context_get_sensor_snapshot(AppContext *ctx, SensorPacket *out_pkt,
                                     uint32_t *out_total_cars)
{
    if (ctx == NULL) {
        return;
    }
    pthread_mutex_lock(&ctx->state_mutex);
    if (out_pkt != NULL) {
        *out_pkt = ctx->latest_sensor;
    }
    if (out_total_cars != NULL) {
        *out_total_cars = ctx->total_cars_passed;
    }
    pthread_mutex_unlock(&ctx->state_mutex);
}

void app_context_set_pwm(AppContext *ctx, const uint16_t pwm[IOT_LIGHT_COUNT])
{
    if (ctx == NULL || pwm == NULL) {
        return;
    }
    pthread_mutex_lock(&ctx->state_mutex);
    memcpy(ctx->current_pwm, pwm, sizeof(ctx->current_pwm));
    pthread_mutex_unlock(&ctx->state_mutex);
}

void app_context_get_pwm(AppContext *ctx, uint16_t out_pwm[IOT_LIGHT_COUNT])
{
    if (ctx == NULL || out_pwm == NULL) {
        return;
    }
    pthread_mutex_lock(&ctx->state_mutex);
    memcpy(out_pwm, ctx->current_pwm, sizeof(ctx->current_pwm));
    pthread_mutex_unlock(&ctx->state_mutex);
}

void app_context_set_adjustment(AppContext *ctx, int adjustment)
{
    if (ctx == NULL) {
        return;
    }
    pthread_mutex_lock(&ctx->state_mutex);
    ctx->adjustment = adjustment;
    pthread_mutex_unlock(&ctx->state_mutex);
}

int app_context_get_adjustment(AppContext *ctx)
{
    if (ctx == NULL) {
        return 0;
    }
    int adj;
    pthread_mutex_lock(&ctx->state_mutex);
    adj = ctx->adjustment;
    pthread_mutex_unlock(&ctx->state_mutex);
    return adj;
}

int app_context_get_or_reload_control(AppContext *ctx, ControlData *out_ctrl)
{
    if (ctx == NULL || out_ctrl == NULL) {
        return -1;
    }

    /* 在锁外执行 stat 元数据查询，避免文件系统慢操作阻塞视觉或接收线程 */
    struct stat st;
    bool stat_ok = (stat(ctx->cfg.control_json_path, &st) == 0);

    bool need_reload = false;
    pthread_mutex_lock(&ctx->state_mutex);
    if (!ctx->control_loaded) {
        need_reload = true;
    } else if (stat_ok && (st.st_mtim.tv_sec != ctx->control_mtime.tv_sec ||
                           st.st_mtim.tv_nsec != ctx->control_mtime.tv_nsec)) {
        need_reload = true;
    }
    pthread_mutex_unlock(&ctx->state_mutex);

    /* 仅当首次加载或检测到文件修改时间戳变化时，才读取磁盘并调用 cJSON 解析 */
    if (need_reload && stat_ok) {
        ControlData fresh;
        JsonError err = parse_control(ctx->cfg.control_json_path, &fresh);
        if (err == JSON_OK) {
            pthread_mutex_lock(&ctx->state_mutex);
            ctx->control = fresh;
            ctx->control_mtime = st.st_mtim;
            ctx->control_loaded = true;
            *out_ctrl = ctx->control;
            pthread_mutex_unlock(&ctx->state_mutex);
            LOG_DEBUG("config", "Reloaded %s (mode=%d)", ctx->cfg.control_json_path, fresh.mode);
            return 0;
        }
        LOG_WARN("config", "Failed to parse %s: %s", ctx->cfg.control_json_path,
                 json_error_str(err));
    }

    /* 若重新解析失败但此前已有合法缓存，则自动回退沿用上一次有效配置，提高容错性 */
    int rc = -1;
    pthread_mutex_lock(&ctx->state_mutex);
    if (ctx->control_loaded) {
        *out_ctrl = ctx->control;
        rc = 0;
    }
    pthread_mutex_unlock(&ctx->state_mutex);
    return rc;
}
