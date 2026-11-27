/**
 * @file test_system.c
 * @brief 基于 Linux 伪终端（PTY）回路的多线程串口通信、半包重组与遥测落盘集成测试
 *
 * 在无需真实树莓派硬件串口的环境下，创建内核级主从伪终端对模拟下位机 MCU：
 * 检验 termios 配置、分片字节流重组、霍尔上升沿过车计数、高斯智能调光下发与优雅退出落盘。
 */

#define _XOPEN_SOURCE 600
#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L

#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "app_context.h"
#include "coder.h"
#include "json_parser.h"
#include "log.h"
#include "serial_port.h"
#include "telemetry.h"
#include "test_harness.h"

int main(void)
{
    log_set_level(LOG_LEVEL_WARN);

    /* 创建主从伪终端对：master_fd 扮演下位机 MCU，slave_name 注入被测边缘控制器 */
    int master_fd = posix_openpt(O_RDWR | O_NOCTTY);
    TEST_ASSERT(master_fd >= 0);
    TEST_ASSERT(grantpt(master_fd) == 0);
    TEST_ASSERT(unlockpt(master_fd) == 0);

    const char *slave_name = ptsname(master_fd);
    TEST_ASSERT(slave_name != NULL);
    TEST_ASSERT(serial_configure_fd(master_fd) == 0);

    char ctrl_path[64];
    char data_path[64];
    snprintf(ctrl_path, sizeof(ctrl_path), "/tmp/iot_sys_ctrl_%ld.json", (long)getpid());
    snprintf(data_path, sizeof(data_path), "/tmp/iot_sys_data_%ld.json", (long)getpid());
    unlink(data_path);

    /* 初始化智能调光模式配置文件 */
    ControlData ctrl;
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.mode = LIGHT_MODE_SMART;
    TEST_ASSERT(save_control(ctrl_path, &ctrl, false) == JSON_OK);

    AppConfig cfg;
    app_config_init_defaults(&cfg);
    cfg.serial_device = slave_name;
    cfg.control_json_path = ctrl_path;
    cfg.data_json_path = data_path;
    cfg.tx_interval_ms = 40U;
    cfg.telemetry_interval_ms = 40U;

    AppContext ctx;
    TEST_ASSERT(app_context_init(&ctx, &cfg) == 0);
    ctx.serial_fd = serial_open_and_configure(cfg.serial_device);
    TEST_ASSERT(ctx.serial_fd >= 0);

    /* 模拟跑道中点（0.5）处存在一辆车，并拉起收发与遥测三个核心工作线程 */
    const double car_pos = 0.5;
    app_context_set_cars(&ctx, &car_pos, 1U);

    pthread_t rx_tid;
    pthread_t tx_tid;
    pthread_t tel_tid;
    TEST_ASSERT(pthread_create(&rx_tid, NULL, serial_recv_thread, &ctx) == 0);
    TEST_ASSERT(pthread_create(&tx_tid, NULL, serial_send_thread, &ctx) == 0);
    TEST_ASSERT(pthread_create(&tel_tid, NULL, telemetry_thread, &ctx) == 0);

    /* 构造 5 帧传感器反馈：环境光 2048（对应 50% 调节系数），霍尔信号产生 2 次 0->1 上升沿 */
    const SensorPacket frames[] = {
        {.light_sensor = 2048U, .hall_sensor = 0U}, {.light_sensor = 2048U, .hall_sensor = 1U},
        {.light_sensor = 2048U, .hall_sensor = 0U}, {.light_sensor = 2048U, .hall_sensor = 1U},
        {.light_sensor = 2048U, .hall_sensor = 0U},
    };

    /* 故意将首帧拆分为 1 字节 + 3 字节两次写入，验证接收端字节流拼包逻辑不会误丢包 */
    const uint8_t *first_bytes = (const uint8_t *)&frames[0];
    TEST_ASSERT(write(master_fd, first_bytes, 1U) == 1);
    struct timespec short_nap = {.tv_sec = 0, .tv_nsec = 5000000L};
    nanosleep(&short_nap, NULL);
    TEST_ASSERT(write(master_fd, first_bytes + 1, sizeof(SensorPacket) - 1U) ==
                (ssize_t)(sizeof(SensorPacket) - 1U));

    for (size_t i = 1; i < sizeof(frames) / sizeof(frames[0]); ++i) {
        TEST_ASSERT(write(master_fd, &frames[i], sizeof(SensorPacket)) ==
                    (ssize_t)sizeof(SensorPacket));
    }

    /* 等待接收与遥测线程处理完传感器报文，清空此前积压在 PTY 缓冲区的初始帧后读取最新帧 */
    struct timespec wait_cycle = {.tv_sec = 0, .tv_nsec = 120000000L};
    nanosleep(&wait_cycle, NULL);
    tcflush(master_fd, TCIFLUSH);

    /* 读取最新下发的 LightPacket，验证第 8 号灯在 50% 环境光系数下精确输出 32768 */
    LightPacket rx_pkt;
    memset(&rx_pkt, 0, sizeof(rx_pkt));
    TEST_ASSERT(serial_read_exact(master_fd, &rx_pkt, sizeof(rx_pkt), &ctx) == 1);

    uint16_t pwm[IOT_LIGHT_COUNT];
    coder_unpack_lights(&rx_pkt, pwm);
    TEST_ASSERT(pwm[8] == 32768U);
    TEST_ASSERT(pwm[0] == 0U);

    /* 请求停止并汇合所有工作线程，随后校验最终落盘的 data.json 统计结果 */
    app_context_request_stop(&ctx);
    pthread_join(rx_tid, NULL);
    pthread_join(tx_tid, NULL);
    pthread_join(tel_tid, NULL);

    SystemData persisted;
    TEST_ASSERT(parse_data(data_path, &persisted) == JSON_OK);
    TEST_ASSERT(persisted.adjustment == 50);

    int total_traffic = 0;
    double total_energy = 0.0;
    for (int h = 0; h < IOT_HOURS_PER_DAY; ++h) {
        total_traffic += persisted.traffic[h];
        total_energy += persisted.energy[h];
    }
    TEST_ASSERT(total_traffic == 2);
    TEST_ASSERT(total_energy > 0.0);

    close(ctx.serial_fd);
    close(master_fd);
    app_context_destroy(&ctx);
    unlink(ctrl_path);
    unlink(data_path);

    printf("[PASS] test_system\n");
    return 0;
}
