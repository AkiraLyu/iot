/**
 * @file serial_port.c
 * @brief POSIX 串口配置、非阻塞 poll 超时重同步读写及收发线程实现
 */

#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L

#include "serial_port.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#include "coder.h"
#include "log.h"
#include "protocol.h"

/** 空闲等待首字节或可写事件时的单次 poll 分片超时（毫秒），保证及时响应退出信号 */
#define POLL_SLICE_MS 200
/** 同一数据帧内部相邻字节之间的最大允许间隔（毫秒），超时则判定为残包并清空重同步 */
#define INTER_BYTE_LIMIT_MS 50

int serial_configure_fd(int fd)
{
    struct termios tty;
    memset(&tty, 0, sizeof(tty));

    if (tcgetattr(fd, &tty) < 0) {
        LOG_ERROR("serial", "tcgetattr failed: %s", strerror(errno));
        return -1;
    }

    /* 设为原始二进制透传模式（关闭回显、行缓冲、特殊控制字符转换与软件流控） */
    cfmakeraw(&tty);
    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    /* 显式指定 8 数据位、无奇偶校验、1 停止位，忽略调制解调器状态线并禁用硬件 RTS/CTS 流控 */
    tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
    tty.c_cflag |= (CS8 | CLOCAL | CREAD);
#ifdef CRTSCTS
    tty.c_cflag &= ~CRTSCTS;
#endif

    /* 配合 O_NONBLOCK 与外部 poll() 控制超时，read() 自身不阻塞 */
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tty) < 0) {
        LOG_ERROR("serial", "tcsetattr failed: %s", strerror(errno));
        return -1;
    }

    /* 清空端口打开前可能残留的内核收发 FIFO 脏字节 */
    tcflush(fd, TCIOFLUSH);
    return 0;
}

int serial_open_and_configure(const char *device_path)
{
    if (device_path == NULL) {
        return -1;
    }

    /*
     * O_NOCTTY: 防止该串口成为进程的控制终端（避免收到异常挂断信号）；
     * O_NONBLOCK: 避免打开未就绪串口或读写时发生不可中断阻塞；
     * O_CLOEXEC: 子进程 exec 时自动关闭描述符，防止句柄泄漏。
     */
    int fd = open(device_path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        LOG_ERROR("serial", "Failed to open %s: %s", device_path, strerror(errno));
        return -1;
    }

    if (serial_configure_fd(fd) < 0) {
        close(fd);
        return -1;
    }

    LOG_INFO("serial", "Opened %s (115200 8N1)", device_path);
    return fd;
}

int serial_write_all(int fd, const void *buf, size_t len, AppContext *ctx)
{
    if (fd < 0 || buf == NULL) {
        return -1;
    }

    const uint8_t *ptr = (const uint8_t *)buf;
    size_t offset = 0;

    while (offset < len) {
        if (ctx != NULL && app_context_should_stop(ctx)) {
            return 0;
        }

        struct pollfd pfd = {
            .fd = fd,
            .events = POLLOUT,
            .revents = 0,
        };

        int prc = poll(&pfd, 1, POLL_SLICE_MS);
        if (prc < 0) {
            if (errno == EINTR) {
                continue;
            }
            LOG_ERROR("serial", "TX poll failed: %s", strerror(errno));
            return -1;
        }
        if (prc == 0) {
            continue;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            LOG_ERROR("serial", "TX port hangup or error (revents=0x%x)", pfd.revents);
            return -1;
        }

        ssize_t written = write(fd, ptr + offset, len - offset);
        if (written < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            LOG_ERROR("serial", "write failed: %s", strerror(errno));
            return -1;
        }
        offset += (size_t)written;
    }

    /*
     * 使用 tcdrain() 等待内核串口驱动将发送缓冲区中的所有字节真正移位发送完毕；
     * 严禁在此处调用 tcflush(fd, TCOFLUSH)，否则会直接丢弃尚未发出的尾字节。
     */
    if (tcdrain(fd) < 0 && errno != EINTR && errno != ENOTTY && errno != EINVAL) {
        LOG_WARN("serial", "tcdrain warning: %s", strerror(errno));
    }

    return 1;
}

int serial_read_exact(int fd, void *buf, size_t len, AppContext *ctx)
{
    if (fd < 0 || buf == NULL || len == 0) {
        return -1;
    }

    uint8_t *ptr = (uint8_t *)buf;
    size_t offset = 0;

    /*
     * UART 是无消息边界的字节流：当首字节到达唤醒 poll 时，后续字节可能仍在串口线上
     * 传输途中。因此采用分段拼接策略：
     * - offset == 0（等待新帧首字节）：正常分片轮询；
     * - offset > 0（帧接收中途）：限定短超时（50ms），若超时仍未凑齐整帧则说明发生断帧，
     *   主动清空接收缓冲并归零偏移量以恢复下一帧边界对齐。
     */
    while (offset < len) {
        if (ctx != NULL && app_context_should_stop(ctx)) {
            return 0;
        }

        int timeout_ms = (offset == 0) ? POLL_SLICE_MS : INTER_BYTE_LIMIT_MS;
        struct pollfd pfd = {
            .fd = fd,
            .events = POLLIN,
            .revents = 0,
        };

        int prc = poll(&pfd, 1, timeout_ms);
        if (prc < 0) {
            if (errno == EINTR) {
                continue;
            }
            LOG_ERROR("serial", "RX poll failed: %s", strerror(errno));
            return -1;
        }
        if (prc == 0) {
            if (offset > 0) {
                LOG_WARN("serial", "Discarding incomplete frame (%zu/%zu bytes)", offset, len);
                tcflush(fd, TCIFLUSH);
                offset = 0;
            }
            continue;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 && (pfd.revents & POLLIN) == 0) {
            LOG_ERROR("serial", "RX port hangup or error (revents=0x%x)", pfd.revents);
            return -1;
        }

        ssize_t nread = read(fd, ptr + offset, len - offset);
        if (nread < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            LOG_ERROR("serial", "read failed: %s", strerror(errno));
            return -1;
        }
        if (nread == 0) {
            return -1;
        }
        offset += (size_t)nread;
    }

    return 1;
}

void *serial_recv_thread(void *arg)
{
    AppContext *ctx = (AppContext *)arg;
    SensorPacket pkt;

    LOG_INFO("serial", "RX worker started");
    while (!app_context_should_stop(ctx)) {
        int rc = serial_read_exact(ctx->serial_fd, &pkt, sizeof(pkt), ctx);
        if (rc == 1) {
            app_context_update_sensor(ctx, &pkt);
            LOG_DEBUG("serial", "RX sensor packet: light=%u hall=%u", pkt.light_sensor,
                      pkt.hall_sensor);
        } else if (rc < 0) {
            /* 发生底层设备异常时短暂退避休眠，避免故障态下高速空转打印刷屏 */
            if (!app_context_wait_ms(ctx, 500U)) {
                break;
            }
        }
    }
    LOG_INFO("serial", "RX worker stopped");
    return NULL;
}

void *serial_send_thread(void *arg)
{
    AppContext *ctx = (AppContext *)arg;
    ControlData ctrl;
    CarList cars;
    uint16_t pwm[IOT_LIGHT_COUNT];
    LightPacket pkt;
    bool warned_no_ctrl = false;

    LOG_INFO("serial", "TX worker started");
    while (!app_context_should_stop(ctx)) {
        /* 按需热重载 control.json，若首次启动文件尚未生成则等待且仅告警一次 */
        if (app_context_get_or_reload_control(ctx, &ctrl) != 0) {
            if (!warned_no_ctrl) {
                LOG_WARN("serial", "Waiting for valid control config at %s",
                         ctx->cfg.control_json_path);
                warned_no_ctrl = true;
            }
            if (!app_context_wait_ms(ctx, ctx->cfg.tx_interval_ms)) {
                break;
            }
            continue;
        }
        warned_no_ctrl = false;

        /* 根据当前模式计算 16 路目标 PWM 占空比 */
        if (ctrl.mode == LIGHT_MODE_MANUAL) {
            coder_compute_manual_pwm(&ctrl, pwm);
        } else if (ctrl.mode == LIGHT_MODE_SMART) {
            app_context_get_cars(ctx, &cars);
            int adj = app_context_get_adjustment(ctx);
            coder_compute_smart_pwm(&cars, adj, pwm);
        } else {
            LOG_WARN("serial", "Unsupported control mode %d (expected 1 or 2)", ctrl.mode);
            if (!app_context_wait_ms(ctx, ctx->cfg.tx_interval_ms)) {
                break;
            }
            continue;
        }

        /* 同步最新 PWM 快照至上下文供功耗积分使用，随后打包发送至下位机 */
        app_context_set_pwm(ctx, pwm);
        coder_pack_lights(pwm, &pkt);

        if (serial_write_all(ctx->serial_fd, &pkt, sizeof(pkt), ctx) == 1) {
            LOG_DEBUG("serial", "TX %zu-byte LightPacket (mode=%d)", sizeof(pkt), ctrl.mode);
        }

        if (!app_context_wait_ms(ctx, ctx->cfg.tx_interval_ms)) {
            break;
        }
    }
    LOG_INFO("serial", "TX worker stopped");
    return NULL;
}
