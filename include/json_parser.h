/**
 * @file json_parser.h
 * @brief 控制指令与系统遥测数据的 JSON 解析、校验及原子持久化接口
 *
 * 负责解析外部管控端下发的 control.json，并将系统运行状态（能耗、车流量、
 * 运行时长、环境光调节值）按约定 Schema 原子写入 data.json。
 */

#ifndef IOT_JSON_PARSER_H
#define IOT_JSON_PARSER_H

#include <stdbool.h>

#include "protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 单路路灯的手动控制配置项
 */
typedef struct LightConfig {
    int id;         /**< 路灯逻辑编号 */
    int brightness; /**< 目标亮度百分比（解析时自动钳位至 0..100） */
} LightConfig;

/**
 * @brief 控制输入配置数据结构（对应 control.json）
 */
typedef struct ControlData {
    int mode;                            /**< 运行模式：1=手动模式，2=智能模式 */
    LightConfig lights[IOT_LIGHT_COUNT]; /**< 16 路路灯独立亮度配置 */
} ControlData;

/**
 * @brief 系统遥测状态数据结构（对应 data.json）
 */
typedef struct SystemData {
    int uptime;                       /**< 累计运行时长（单位：小时，JSON 中存为字符串） */
    int adjustment;                   /**< 环境光亮度调节百分比（0..100，JSON 中存为字符串） */
    double energy[IOT_HOURS_PER_DAY]; /**< 0..23 时各时段累计能耗（单位：mWh） */
    int traffic[IOT_HOURS_PER_DAY];   /**< 0..23 时各时段累计通行车流量（单位：辆） */
} SystemData;

/**
 * @brief JSON 操作状态返回码
 */
typedef enum JsonError {
    JSON_OK = 0,          /**< 操作成功 */
    JSON_ERR_INVALID_ARG, /**< 传入空指针等非法参数 */
    JSON_ERR_FILE_IO,     /**< 文件打开、读写、同步或原子重命名失败 */
    JSON_ERR_PARSE,       /**< JSON 语法解析失败或内存分配失败 */
    JSON_ERR_SCHEMA       /**< 字段缺失、类型不匹配或数组长度不符合协议要求 */
} JsonError;

/**
 * @brief 将 JsonError 枚举值转换为可读英文描述字符串
 */
const char *json_error_str(JsonError err);

/**
 * @brief 读取并严格校验控制配置文件（control.json）
 * @param filename JSON 文件路径
 * @param out      解析成功时写入目标结构体；解析失败时保持原内容不变
 * @return JSON_OK 表示成功，其余值表示具体错误原因
 */
JsonError parse_control(const char *filename, ControlData *out);

/**
 * @brief 读取并严格校验系统遥测文件（data.json）
 * @param filename JSON 文件路径
 * @param out      解析成功时写入目标结构体；解析失败时保持原内容不变
 * @return JSON_OK 表示成功，其余值表示具体错误原因
 */
JsonError parse_data(const char *filename, SystemData *out);

/**
 * @brief 将控制配置以同目录临时文件 + rename 方式原子写入磁盘
 * @param filename  目标 JSON 文件路径
 * @param data      待保存的控制配置数据
 * @param sync_disk 是否在重命名前执行 fsync 强制刷写底层存储介质
 * @return JSON_OK 表示成功，其余值表示具体错误原因
 */
JsonError save_control(const char *filename, const ControlData *data, bool sync_disk);

/**
 * @brief 将系统遥测数据以原子替换方式写入磁盘（uptime 与 adjustment 序列化为字符串）
 * @param filename  目标 JSON 文件路径
 * @param data      待保存的遥测状态数据
 * @param sync_disk 是否在重命名前执行 fsync（守护进程退出落盘时应设为 true）
 * @return JSON_OK 表示成功，其余值表示具体错误原因
 */
JsonError save_data(const char *filename, const SystemData *data, bool sync_disk);

#ifdef __cplusplus
}
#endif

#endif /* IOT_JSON_PARSER_H */
