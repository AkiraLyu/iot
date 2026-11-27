/**
 * @file main.c
 * @brief 智能路灯边缘控制器守护进程主入口：命令行解析、信号注册与工作线程编排监督
 */

#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <getopt.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "app_context.h"
#include "camera.h"
#include "log.h"
#include "serial_port.h"
#include "telemetry.h"

/** 异步信号安全标志位：仅在信号处理函数中写入捕获到的退出信号编号 */
static volatile sig_atomic_t g_stop_signal = 0;

/**
 * @brief SIGINT / SIGTERM 信号异步处理函数（仅执行异步信号安全的原子赋值）
 */
static void handle_termination_signal(int signo)
{
    g_stop_signal = signo;
}

/**
 * @brief 注册优雅退出信号（SIGINT、SIGTERM）并屏蔽 SIGPIPE 信号
 */
static int install_signal_handlers(void)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_termination_signal;
    sigemptyset(&sa.sa_mask);

    if (sigaction(SIGINT, &sa, NULL) < 0 || sigaction(SIGTERM, &sa, NULL) < 0) {
        return -1;
    }

    /* 忽略 SIGPIPE，防止文件描述符对端异常断开时触发默认杀死进程行为 */
    struct sigaction sa_ign;
    memset(&sa_ign, 0, sizeof(sa_ign));
    sa_ign.sa_handler = SIG_IGN;
    sigemptyset(&sa_ign.sa_mask);
    sigaction(SIGPIPE, &sa_ign, NULL);

    return 0;
}

/**
 * @brief 打印命令行参数帮助说明
 */
static void print_usage(const char *prog)
{
    printf("Usage: %s [options]\n\n"
           "Smart Streetlight Edge Controller (Embedded Linux)\n\n"
           "Options:\n"
           "  -d, --device <path>    UART serial device (default: %s)\n"
           "  -C, --camera <src>     V4L2 device or video path (default: %s)\n"
           "  -c, --control <path>   Control JSON path (default: %s)\n"
           "  -s, --state <path>     Telemetry state JSON path (default: %s)\n"
           "  -i, --interval <ms>    Worker cycle interval in ms (default: %u)\n"
           "  -v, --verbose          Enable debug logging\n"
           "  -h, --help             Show this help message\n",
           prog, IOT_DEFAULT_SERIAL_DEV, IOT_DEFAULT_CAMERA_SRC, IOT_DEFAULT_CONTROL_PATH,
           IOT_DEFAULT_DATA_PATH, IOT_DEFAULT_INTERVAL_MS);
}

/**
 * @brief 解析命令行短/长选项并写入 AppConfig
 * @return 0 表示解析成功，-1 表示存在非法参数
 */
static int parse_cli_args(int argc, char **argv, AppConfig *cfg)
{
    static const struct option long_opts[] = {
        {"device", required_argument, NULL, 'd'},   {"camera", required_argument, NULL, 'C'},
        {"control", required_argument, NULL, 'c'},  {"state", required_argument, NULL, 's'},
        {"interval", required_argument, NULL, 'i'}, {"verbose", no_argument, NULL, 'v'},
        {"help", no_argument, NULL, 'h'},           {NULL, 0, NULL, 0},
    };

    int opt;
    while ((opt = getopt_long(argc, argv, "d:C:c:s:i:vh", long_opts, NULL)) != -1) {
        switch (opt) {
        case 'd':
            cfg->serial_device = optarg;
            break;
        case 'C':
            cfg->camera_source = optarg;
            break;
        case 'c':
            cfg->control_json_path = optarg;
            break;
        case 's':
            cfg->data_json_path = optarg;
            break;
        case 'i': {
            char *endptr = NULL;
            errno = 0;
            unsigned long ms = strtoul(optarg, &endptr, 10);
            if (errno != 0 || endptr == optarg || *endptr != '\0' || ms < 10UL || ms > 3600000UL) {
                fprintf(stderr, "Invalid interval '%s' (expected 10..3600000 ms)\n", optarg);
                return -1;
            }
            cfg->tx_interval_ms = (uint32_t)ms;
            cfg->telemetry_interval_ms = (uint32_t)ms;
            cfg->camera_interval_ms = (uint32_t)ms;
            break;
        }
        case 'v':
            cfg->verbose = true;
            break;
        case 'h':
            print_usage(argv[0]);
            exit(EXIT_SUCCESS);
        default:
            print_usage(argv[0]);
            return -1;
        }
    }
    return 0;
}

int main(int argc, char **argv)
{
    AppConfig cfg;
    app_config_init_defaults(&cfg);

    if (parse_cli_args(argc, argv, &cfg) < 0) {
        return EXIT_FAILURE;
    }

    log_set_level(cfg.verbose ? LOG_LEVEL_DEBUG : LOG_LEVEL_INFO);
    LOG_INFO("main", "Raspberry Pi Smart Streetlight Controller starting");

    if (install_signal_handlers() < 0) {
        LOG_ERROR("main", "Failed to install signal handlers: %s", strerror(errno));
        return EXIT_FAILURE;
    }

    AppContext ctx;
    if (app_context_init(&ctx, &cfg) < 0) {
        LOG_ERROR("main", "Failed to initialize application context");
        return EXIT_FAILURE;
    }

    /* 启动工作线程前先行打开并配置硬件串口，若串口不可用则立即报错退出 */
    ctx.serial_fd = serial_open_and_configure(cfg.serial_device);
    if (ctx.serial_fd < 0) {
        app_context_destroy(&ctx);
        return EXIT_FAILURE;
    }

    typedef void *(*ThreadFn)(void *);
    const struct {
        const char *name;
        ThreadFn fn;
    } workers[] = {
        {"serial_tx", serial_send_thread},
        {"serial_rx", serial_recv_thread},
        {"camera", camera_thread},
        {"telemetry", telemetry_thread},
    };

    enum { WORKER_COUNT = sizeof(workers) / sizeof(workers[0]) };
    pthread_t tids[WORKER_COUNT];
    size_t started_count = 0;

    /* 依次拉起四个业务工作线程；若任一创建失败，立即通知已启动线程停止并回收资源 */
    for (size_t i = 0; i < WORKER_COUNT; ++i) {
        int rc = pthread_create(&tids[i], NULL, workers[i].fn, &ctx);
        if (rc != 0) {
            LOG_ERROR("main", "Failed to spawn %s thread: %s", workers[i].name, strerror(rc));
            app_context_request_stop(&ctx);
            break;
        }
        started_count++;
    }

    /* 主线程轮询异步退出信号标志，捕获后通过条件变量广播通知全部子线程优雅收敛 */
    if (started_count == WORKER_COUNT) {
        while (g_stop_signal == 0 && !app_context_should_stop(&ctx)) {
            struct timespec sleep_ts = {.tv_sec = 0, .tv_nsec = 100000000L};
            nanosleep(&sleep_ts, NULL);
        }

        if (g_stop_signal != 0) {
            LOG_INFO("main", "Received signal %d, initiating graceful shutdown",
                     (int)g_stop_signal);
            app_context_request_stop(&ctx);
        }
    }

    /* 等待所有已启动子线程完成资源释放与最终落盘后再关闭共享串口与锁 */
    for (size_t i = 0; i < started_count; ++i) {
        pthread_join(tids[i], NULL);
    }

    close(ctx.serial_fd);
    app_context_destroy(&ctx);
    LOG_INFO("main", "Controller shut down cleanly");
    return (started_count == WORKER_COUNT) ? EXIT_SUCCESS : EXIT_FAILURE;
}
