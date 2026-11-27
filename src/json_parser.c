/**
 * @file json_parser.c
 * @brief 基于 cJSON 的控制指令与遥测数据解析、严格模式校验及原子文件持久化实现
 */

#define _POSIX_C_SOURCE 200809L

#include "json_parser.h"

#include <cjson/cJSON.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/** 配置文件读取上限（1 MiB），防止异常超大文件耗尽嵌入式设备内存 */
#define MAX_JSON_FILE_BYTES (1024L * 1024L)

const char *json_error_str(JsonError err)
{
    switch (err) {
    case JSON_OK:
        return "OK";
    case JSON_ERR_INVALID_ARG:
        return "Invalid argument";
    case JSON_ERR_FILE_IO:
        return "File I/O error";
    case JSON_ERR_PARSE:
        return "JSON syntax parse error";
    case JSON_ERR_SCHEMA:
        return "JSON schema validation failed";
    default:
        return "Unknown JSON error";
    }
}

/**
 * @brief 将整个文本文件安全读入以 '\0' 结尾的堆缓冲区
 * @return 成功返回需由调用方 free() 释放的字符串指针，失败返回 NULL
 */
static char *read_text_file(const char *filename)
{
    FILE *fp = fopen(filename, "rb");
    if (fp == NULL) {
        return NULL;
    }

    if (fseek(fp, 0, SEEK_END) != 0) {
        fclose(fp);
        return NULL;
    }

    long length = ftell(fp);
    if (length < 0 || length > MAX_JSON_FILE_BYTES) {
        fclose(fp);
        return NULL;
    }

    if (fseek(fp, 0, SEEK_SET) != 0) {
        fclose(fp);
        return NULL;
    }

    size_t ulen = (size_t)length;
    char *buffer = (char *)malloc(ulen + 1U);
    if (buffer == NULL) {
        fclose(fp);
        return NULL;
    }

    size_t read_bytes = fread(buffer, 1U, ulen, fp);
    if (read_bytes != ulen || ferror(fp)) {
        free(buffer);
        fclose(fp);
        return NULL;
    }

    buffer[ulen] = '\0';
    fclose(fp);
    return buffer;
}

/**
 * @brief 兼容解析 JSON 数值型或十进制字符串型整数字段
 *
 * 外部平台下发或保存的 uptime / adjustment 在协议中以字符串存储，此处同时兼容
 * JSON Number 与 JSON String，并使用 strtol 替代 atoi 以拦截非法字符与整数溢出。
 */
static bool parse_int_or_string_field(const cJSON *obj, const char *key, int *out_val)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (item == NULL) {
        return false;
    }

    if (cJSON_IsNumber(item)) {
        if (!isfinite(item->valuedouble)) {
            return false;
        }
        *out_val = item->valueint;
        return true;
    }

    if (cJSON_IsString(item) && item->valuestring != NULL && item->valuestring[0] != '\0') {
        char *endptr = NULL;
        errno = 0;
        long val = strtol(item->valuestring, &endptr, 10);
        if (errno != 0 || endptr == item->valuestring || *endptr != '\0') {
            return false;
        }
        if (val < INT_MIN || val > INT_MAX) {
            return false;
        }
        *out_val = (int)val;
        return true;
    }

    return false;
}

/**
 * @brief 原子写入文本文件：先写同目录临时文件，再通过 POSIX rename() 原子覆盖目标文件
 *
 * 若直接以 "w" 模式打开目标文件，内核会先将其截断为 0 字节，导致并发读取该文件的
 * Web 后端拿到半截或空文件。同文件系统下的 rename() 在内核 VFS 层保证原子替换。
 */
static JsonError write_file_atomic(const char *filename, const char *content, bool sync_disk)
{
    size_t path_len = strlen(filename);
    size_t tmp_cap = path_len + 32U;
    char *tmp_path = (char *)malloc(tmp_cap);
    if (tmp_path == NULL) {
        return JSON_ERR_FILE_IO;
    }

    int n = snprintf(tmp_path, tmp_cap, "%s.tmp.%ld", filename, (long)getpid());
    if (n < 0 || (size_t)n >= tmp_cap) {
        free(tmp_path);
        return JSON_ERR_FILE_IO;
    }

    int fd = open(tmp_path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        free(tmp_path);
        return JSON_ERR_FILE_IO;
    }

    /* 循环写满全部字节，妥善处理信号中断（EINTR）及部分写（Short Write） */
    size_t total = strlen(content);
    size_t offset = 0;
    while (offset < total) {
        ssize_t written = write(fd, content + offset, total - offset);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            close(fd);
            unlink(tmp_path);
            free(tmp_path);
            return JSON_ERR_FILE_IO;
        }
        offset += (size_t)written;
    }

    /* 保证生成的 JSON 文件末尾带有标准 POSIX 换行符 */
    if (total == 0 || content[total - 1U] != '\n') {
        const char nl = '\n';
        if (write(fd, &nl, 1U) < 0 && errno != EINTR) {
            close(fd);
            unlink(tmp_path);
            free(tmp_path);
            return JSON_ERR_FILE_IO;
        }
    }

    /* 常驻循环期跳过高频 fsync 以降低树莓派 SD 卡闪存磨损，仅在退出落盘时强制刷盘 */
    if (sync_disk && fsync(fd) != 0) {
        close(fd);
        unlink(tmp_path);
        free(tmp_path);
        return JSON_ERR_FILE_IO;
    }

    if (close(fd) != 0) {
        unlink(tmp_path);
        free(tmp_path);
        return JSON_ERR_FILE_IO;
    }

    if (rename(tmp_path, filename) != 0) {
        unlink(tmp_path);
        free(tmp_path);
        return JSON_ERR_FILE_IO;
    }

    free(tmp_path);
    return JSON_OK;
}

JsonError parse_control(const char *filename, ControlData *out)
{
    if (filename == NULL || out == NULL) {
        return JSON_ERR_INVALID_ARG;
    }

    char *json_str = read_text_file(filename);
    if (json_str == NULL) {
        return JSON_ERR_FILE_IO;
    }

    cJSON *root = cJSON_Parse(json_str);
    free(json_str);
    if (root == NULL) {
        return JSON_ERR_PARSE;
    }

    /* 先解析至局部临时结构，全部字段校验通过后再一次性赋值给 *out */
    ControlData parsed;
    memset(&parsed, 0, sizeof(parsed));

    const cJSON *mode = cJSON_GetObjectItemCaseSensitive(root, "currentMode");
    if (!cJSON_IsNumber(mode) || !isfinite(mode->valuedouble)) {
        cJSON_Delete(root);
        return JSON_ERR_SCHEMA;
    }
    parsed.mode = mode->valueint;

    const cJSON *lights = cJSON_GetObjectItemCaseSensitive(root, "lights");
    if (!cJSON_IsArray(lights) || cJSON_GetArraySize(lights) != IOT_LIGHT_COUNT) {
        cJSON_Delete(root);
        return JSON_ERR_SCHEMA;
    }

    for (int i = 0; i < IOT_LIGHT_COUNT; ++i) {
        const cJSON *item = cJSON_GetArrayItem(lights, i);
        if (!cJSON_IsObject(item)) {
            cJSON_Delete(root);
            return JSON_ERR_SCHEMA;
        }

        const cJSON *id = cJSON_GetObjectItemCaseSensitive(item, "id");
        const cJSON *brightness = cJSON_GetObjectItemCaseSensitive(item, "brightness");
        if (!cJSON_IsNumber(id) || !cJSON_IsNumber(brightness)) {
            cJSON_Delete(root);
            return JSON_ERR_SCHEMA;
        }

        /* 将亮度安全钳位在 [0, 100] 区间内，防止异常配置导致后续 PWM 溢出 */
        int b = brightness->valueint;
        if (b < 0) {
            b = 0;
        } else if (b > IOT_BRIGHTNESS_MAX) {
            b = IOT_BRIGHTNESS_MAX;
        }

        parsed.lights[i].id = id->valueint;
        parsed.lights[i].brightness = b;
    }

    cJSON_Delete(root);
    *out = parsed;
    return JSON_OK;
}

JsonError parse_data(const char *filename, SystemData *out)
{
    if (filename == NULL || out == NULL) {
        return JSON_ERR_INVALID_ARG;
    }

    char *json_str = read_text_file(filename);
    if (json_str == NULL) {
        return JSON_ERR_FILE_IO;
    }

    cJSON *root = cJSON_Parse(json_str);
    free(json_str);
    if (root == NULL) {
        return JSON_ERR_PARSE;
    }

    SystemData parsed;
    memset(&parsed, 0, sizeof(parsed));

    /* 校验并提取 24 小时分时能耗数组 */
    const cJSON *energy = cJSON_GetObjectItemCaseSensitive(root, "energy");
    if (!cJSON_IsArray(energy) || cJSON_GetArraySize(energy) != IOT_HOURS_PER_DAY) {
        cJSON_Delete(root);
        return JSON_ERR_SCHEMA;
    }
    for (int i = 0; i < IOT_HOURS_PER_DAY; ++i) {
        const cJSON *val = cJSON_GetArrayItem(energy, i);
        if (!cJSON_IsNumber(val) || !isfinite(val->valuedouble)) {
            cJSON_Delete(root);
            return JSON_ERR_SCHEMA;
        }
        parsed.energy[i] = val->valuedouble;
    }

    /* 校验并提取 24 小时分时车流量数组 */
    const cJSON *traffic = cJSON_GetObjectItemCaseSensitive(root, "traffic");
    if (!cJSON_IsArray(traffic) || cJSON_GetArraySize(traffic) != IOT_HOURS_PER_DAY) {
        cJSON_Delete(root);
        return JSON_ERR_SCHEMA;
    }
    for (int i = 0; i < IOT_HOURS_PER_DAY; ++i) {
        const cJSON *val = cJSON_GetArrayItem(traffic, i);
        if (!cJSON_IsNumber(val) || !isfinite(val->valuedouble)) {
            cJSON_Delete(root);
            return JSON_ERR_SCHEMA;
        }
        parsed.traffic[i] = val->valueint;
    }

    /* 提取运行时长与环境光调节系数 */
    if (!parse_int_or_string_field(root, "uptime", &parsed.uptime) ||
        !parse_int_or_string_field(root, "adjustment", &parsed.adjustment)) {
        cJSON_Delete(root);
        return JSON_ERR_SCHEMA;
    }

    cJSON_Delete(root);
    *out = parsed;
    return JSON_OK;
}

JsonError save_control(const char *filename, const ControlData *data, bool sync_disk)
{
    if (filename == NULL || data == NULL) {
        return JSON_ERR_INVALID_ARG;
    }

    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return JSON_ERR_PARSE;
    }

    if (cJSON_AddNumberToObject(root, "currentMode", data->mode) == NULL) {
        cJSON_Delete(root);
        return JSON_ERR_PARSE;
    }

    cJSON *lights = cJSON_CreateArray();
    if (lights == NULL || !cJSON_AddItemToObject(root, "lights", lights)) {
        cJSON_Delete(lights);
        cJSON_Delete(root);
        return JSON_ERR_PARSE;
    }

    for (int i = 0; i < IOT_LIGHT_COUNT; ++i) {
        cJSON *light = cJSON_CreateObject();
        if (light == NULL) {
            cJSON_Delete(root);
            return JSON_ERR_PARSE;
        }
        if (cJSON_AddNumberToObject(light, "id", data->lights[i].id) == NULL ||
            cJSON_AddNumberToObject(light, "brightness", data->lights[i].brightness) == NULL ||
            !cJSON_AddItemToArray(lights, light)) {
            cJSON_Delete(light);
            cJSON_Delete(root);
            return JSON_ERR_PARSE;
        }
    }

    char *json_str = cJSON_Print(root);
    cJSON_Delete(root);
    if (json_str == NULL) {
        return JSON_ERR_PARSE;
    }

    JsonError err = write_file_atomic(filename, json_str, sync_disk);
    cJSON_free(json_str);
    return err;
}

JsonError save_data(const char *filename, const SystemData *data, bool sync_disk)
{
    if (filename == NULL || data == NULL) {
        return JSON_ERR_INVALID_ARG;
    }

    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return JSON_ERR_PARSE;
    }

    cJSON *energy = cJSON_CreateDoubleArray(data->energy, IOT_HOURS_PER_DAY);
    if (energy == NULL || !cJSON_AddItemToObject(root, "energy", energy)) {
        cJSON_Delete(energy);
        cJSON_Delete(root);
        return JSON_ERR_PARSE;
    }

    cJSON *traffic = cJSON_CreateIntArray(data->traffic, IOT_HOURS_PER_DAY);
    if (traffic == NULL || !cJSON_AddItemToObject(root, "traffic", traffic)) {
        cJSON_Delete(traffic);
        cJSON_Delete(root);
        return JSON_ERR_PARSE;
    }

    /* 按照与前端/上层服务的接口约定，uptime 与 adjustment 格式化为 JSON 字符串输出 */
    char num_buf[24];
    snprintf(num_buf, sizeof(num_buf), "%d", data->uptime);
    if (cJSON_AddStringToObject(root, "uptime", num_buf) == NULL) {
        cJSON_Delete(root);
        return JSON_ERR_PARSE;
    }

    snprintf(num_buf, sizeof(num_buf), "%d", data->adjustment);
    if (cJSON_AddStringToObject(root, "adjustment", num_buf) == NULL) {
        cJSON_Delete(root);
        return JSON_ERR_PARSE;
    }

    char *json_str = cJSON_Print(root);
    cJSON_Delete(root);
    if (json_str == NULL) {
        return JSON_ERR_PARSE;
    }

    JsonError err = write_file_atomic(filename, json_str, sync_disk);
    cJSON_free(json_str);
    return err;
}
