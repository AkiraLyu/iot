/**
 * @file test_harness.h
 * @brief 轻量级单元测试断言宏（不受 Release/RelWithDebInfo 下 -DNDEBUG 编译宏影响）
 *
 * 标准库 <assert.h> 中的 assert() 在定义 NDEBUG 时会被预处理器消除为空语句，
 * 若断言表达式内包含函数调用会导致测试逻辑在优化构建下失效，因此统一使用 TEST_ASSERT。
 */

#ifndef IOT_TEST_HARNESS_H
#define IOT_TEST_HARNESS_H

#include <stdio.h>
#include <stdlib.h>

#define TEST_ASSERT(expr)                                                                          \
    do {                                                                                           \
        if (!(expr)) {                                                                             \
            fprintf(stderr, "[FAIL] %s:%d: assertion failed: %s\n", __FILE__, __LINE__, #expr);    \
            abort();                                                                               \
        }                                                                                          \
    } while (0)

#endif /* IOT_TEST_HARNESS_H */
