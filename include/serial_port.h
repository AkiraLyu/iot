/**
 * @file serial_port.h
 * @brief POSIX UART 串口初始化、定长字节流可靠读写及收发工作线程接口
 */

#ifndef IOT_SERIAL_PORT_H
#define IOT_SERIAL_PORT_H

#include <stddef.h>

#include "app_context.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 以非阻塞原始模式打开指定串口设备并配置为 115200 8N1 无流控参数
 * @param device_path 串口设备节点路径（如 "/dev/ttyAMA0"）
 * @return 成功返回非负文件描述符，失败返回 -1
 */
int serial_open_and_configure(const char *device_path);

/**
 * @brief 对已打开的终端文件描述符应用 115200 8N1 原始模式 termios 配置（亦可用于 PTY 测试）
 * @param fd 终端或伪终端文件描述符
 * @return 成功返回 0，失败返回 -1
 */
int serial_configure_fd(int fd);

/**
 * @brief 可靠写满指定字节数并调用 tcdrain 等待内核发送队列排空
 * @param fd  串口文件描述符
 * @param buf 待发送数据首地址
 * @param len 待发送总字节数
 * @param ctx 应用上下文（用于在阻塞等待期间响应退出信号，可为 NULL）
 * @return 1 表示全部写入成功，0 表示因收到退出请求提前中止，-1 表示发生 I/O 故障
 */
int serial_write_all(int fd, const void *buf, size_t len, AppContext *ctx);

/**
 * @brief 从字节流串口读取固定长度的完整协议帧，内置字节间超时以自愈半包错位
 * @param fd  串口文件描述符
 * @param buf 接收缓冲区首地址
 * @param len 期望读取的完整帧字节数
 * @param ctx 应用上下文（用于响应退出请求，可为 NULL）
 * @return 1 表示成功读满整帧，0 表示收到退出请求安全返回，-1 表示发生底层读取错误
 */
int serial_read_exact(int fd, void *buf, size_t len, AppContext *ctx);

/**
 * @brief 串口接收工作线程入口：持续读取 4 字节 SensorPacket 并更新共享传感器状态
 */
void *serial_recv_thread(void *arg);

/**
 * @brief 串口发送工作线程入口：按周期热重载控制配置、计算 PWM 并下发 32 字节 LightPacket
 */
void *serial_send_thread(void *arg);

#ifdef __cplusplus
}
#endif

#endif /* IOT_SERIAL_PORT_H */
