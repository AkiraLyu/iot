/**
 * @file test_json.c
 * @brief 控制指令与系统遥测 JSON 原子读写回环、字符串字段协议格式及异常输入拦截单元测试
 */

#define _POSIX_C_SOURCE 200809L

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "json_parser.h"
#include "test_harness.h"

/**
 * @brief 验证 control.json 原子保存与解析回环，以及数组长度不符、语法损坏、文件缺失错误码
 */
static void test_control_roundtrip_and_validation(void)
{
    char path[64];
    snprintf(path, sizeof(path), "/tmp/iot_test_ctrl_%ld.json", (long)getpid());

    ControlData src;
    memset(&src, 0, sizeof(src));
    src.mode = LIGHT_MODE_SMART;
    for (int i = 0; i < IOT_LIGHT_COUNT; ++i) {
        src.lights[i].id = i + 1;
        src.lights[i].brightness = (i * 7) % 101;
    }

    TEST_ASSERT(save_control(path, &src, false) == JSON_OK);

    ControlData dst;
    TEST_ASSERT(parse_control(path, &dst) == JSON_OK);
    TEST_ASSERT(dst.mode == src.mode);
    for (int i = 0; i < IOT_LIGHT_COUNT; ++i) {
        TEST_ASSERT(dst.lights[i].id == src.lights[i].id);
        TEST_ASSERT(dst.lights[i].brightness == src.lights[i].brightness);
    }

    /* 写入灯组数量不足 16 的非法结构，应返回 JSON_ERR_SCHEMA */
    FILE *fp = fopen(path, "w");
    TEST_ASSERT(fp != NULL);
    fputs("{\"currentMode\": 1, \"lights\": []}", fp);
    fclose(fp);
    TEST_ASSERT(parse_control(path, &dst) == JSON_ERR_SCHEMA);

    /* 写入残损语法内容，应返回 JSON_ERR_PARSE */
    fp = fopen(path, "w");
    TEST_ASSERT(fp != NULL);
    fputs("{broken_json", fp);
    fclose(fp);
    TEST_ASSERT(parse_control(path, &dst) == JSON_ERR_PARSE);

    /* 删除文件后读取，应返回 JSON_ERR_FILE_IO */
    unlink(path);
    TEST_ASSERT(parse_control(path, &dst) == JSON_ERR_FILE_IO);
}

/**
 * @brief 验证 data.json 落盘时 uptime 与 adjustment 严格按字符串格式存储且可准确解析还原
 */
static void test_system_data_string_schema(void)
{
    char path[64];
    snprintf(path, sizeof(path), "/tmp/iot_test_data_%ld.json", (long)getpid());

    SystemData src;
    memset(&src, 0, sizeof(src));
    src.uptime = 42;
    src.adjustment = 75;
    for (int h = 0; h < IOT_HOURS_PER_DAY; ++h) {
        src.energy[h] = (double)h * 1.25;
        src.traffic[h] = h * 3;
    }

    TEST_ASSERT(save_data(path, &src, true) == JSON_OK);

    /* 直接检查落盘原始文本，确认 uptime 与 adjustment 为带引号的 JSON 字符串 */
    FILE *fp = fopen(path, "r");
    TEST_ASSERT(fp != NULL);
    char raw[4096];
    size_t n = fread(raw, 1U, sizeof(raw) - 1U, fp);
    raw[n] = '\0';
    fclose(fp);
    TEST_ASSERT(strstr(raw, "\"uptime\":\t\"42\"") != NULL ||
                strstr(raw, "\"uptime\": \"42\"") != NULL);
    TEST_ASSERT(strstr(raw, "\"adjustment\":\t\"75\"") != NULL ||
                strstr(raw, "\"adjustment\": \"75\"") != NULL);

    SystemData dst;
    TEST_ASSERT(parse_data(path, &dst) == JSON_OK);
    TEST_ASSERT(dst.uptime == 42);
    TEST_ASSERT(dst.adjustment == 75);
    for (int h = 0; h < IOT_HOURS_PER_DAY; ++h) {
        TEST_ASSERT(fabs(dst.energy[h] - src.energy[h]) < 1e-6);
        TEST_ASSERT(dst.traffic[h] == src.traffic[h]);
    }

    unlink(path);
}

int main(void)
{
    test_control_roundtrip_and_validation();
    test_system_data_string_schema();
    printf("[PASS] test_json\n");
    return 0;
}
