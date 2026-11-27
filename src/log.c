/**
 * @file log.c
 * @brief 线程安全的分级时间戳日志模块实现
 */

#define _POSIX_C_SOURCE 200809L

#include "log.h"

#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <time.h>

/** 全局日志互斥锁：确保多线程并发打印时单行日志内容完整、不交错 */
static pthread_mutex_t g_log_mutex = PTHREAD_MUTEX_INITIALIZER;
/** 当前最低输出日志级别，默认仅打印 INFO 及以上级别 */
static LogLevel g_min_level = LOG_LEVEL_INFO;

/**
 * @brief 将日志枚举映射为等宽 5 字符标签，便于终端与日志文件对齐阅读
 */
static const char *level_to_tag(LogLevel level)
{
    switch (level) {
    case LOG_LEVEL_DEBUG:
        return "DEBUG";
    case LOG_LEVEL_INFO:
        return "INFO ";
    case LOG_LEVEL_WARN:
        return "WARN ";
    case LOG_LEVEL_ERROR:
        return "ERROR";
    default:
        return "UNK  ";
    }
}

void log_set_level(LogLevel level)
{
    pthread_mutex_lock(&g_log_mutex);
    g_min_level = level;
    pthread_mutex_unlock(&g_log_mutex);
}

LogLevel log_get_level(void)
{
    LogLevel lvl;
    pthread_mutex_lock(&g_log_mutex);
    lvl = g_min_level;
    pthread_mutex_unlock(&g_log_mutex);
    return lvl;
}

void log_message(LogLevel level, const char *module, const char *fmt, ...)
{
    struct timespec ts;
    struct tm tm_buf;
    char time_str[24];

    pthread_mutex_lock(&g_log_mutex);
    if (level < g_min_level) {
        pthread_mutex_unlock(&g_log_mutex);
        return;
    }

    /* 使用可重入的 localtime_r 转换日历时间，避免传统 localtime 静态缓冲区数据竞争 */
    if (clock_gettime(CLOCK_REALTIME, &ts) == 0 && localtime_r(&ts.tv_sec, &tm_buf) != NULL) {
        strftime(time_str, sizeof(time_str), "%Y-%m-%d %H:%M:%S", &tm_buf);
    } else {
        snprintf(time_str, sizeof(time_str), "0000-00-00 00:00:00");
        ts.tv_nsec = 0;
    }

    /* 警告与错误走标准错误流，调试与普通信息走标准输出流 */
    FILE *out = (level >= LOG_LEVEL_WARN) ? stderr : stdout;
    fprintf(out, "[%s.%03ld] [%s] [%s] ", time_str, ts.tv_nsec / 1000000L, level_to_tag(level),
            (module != NULL) ? module : "core");

    va_list args;
    va_start(args, fmt);
    vfprintf(out, fmt, args);
    va_end(args);

    fputc('\n', out);
    /* 立即刷新流缓冲区，确保 systemd journal 或管道重定向场景下实时可见 */
    fflush(out);
    pthread_mutex_unlock(&g_log_mutex);
}
