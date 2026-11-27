/**
 * @file log.h
 * @brief 线程安全的分级时间戳日志接口
 *
 * 为多线程守护进程提供带毫秒级本地时间戳与模块标签的格式化日志输出能力，
 * 内部通过互斥锁保证并发打印不交错，并在每次输出后立即刷新流缓冲区。
 */

#ifndef IOT_LOG_H
#define IOT_LOG_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 日志严重程度级别（按数值递增过滤）
 */
typedef enum LogLevel {
    LOG_LEVEL_DEBUG = 0, /**< 调试级：高频状态与收发帧细节 */
    LOG_LEVEL_INFO = 1,  /**< 信息级：线程生命周期与关键业务事件 */
    LOG_LEVEL_WARN = 2,  /**< 警告级：可自愈的瞬态异常（如文件暂缺、重连） */
    LOG_LEVEL_ERROR = 3  /**< 错误级：硬件打开失败或不可恢复的系统调用故障 */
} LogLevel;

/**
 * @brief 设置全局最低输出日志级别（线程安全）
 * @param level 低于该级别的日志将被静默丢弃
 */
void log_set_level(LogLevel level);

/**
 * @brief 获取当前全局最低输出日志级别（线程安全）
 * @return 当前生效的 LogLevel
 */
LogLevel log_get_level(void);

/**
 * @brief 格式化输出单条日志记录（内部使用互斥锁串行化输出）
 * @param level  日志级别（WARN 及以上输出至 stderr，其余输出至 stdout）
 * @param module 模块短名称（如 "serial"、"camera"、"telemetry"）
 * @param fmt    printf 风格格式化字符串
 */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((format(printf, 3, 4)))
#endif
void log_message(LogLevel level, const char *module, const char *fmt, ...);

/** 便捷日志宏 */
#define LOG_DEBUG(mod, ...) log_message(LOG_LEVEL_DEBUG, (mod), __VA_ARGS__)
#define LOG_INFO(mod, ...) log_message(LOG_LEVEL_INFO, (mod), __VA_ARGS__)
#define LOG_WARN(mod, ...) log_message(LOG_LEVEL_WARN, (mod), __VA_ARGS__)
#define LOG_ERROR(mod, ...) log_message(LOG_LEVEL_ERROR, (mod), __VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* IOT_LOG_H */
