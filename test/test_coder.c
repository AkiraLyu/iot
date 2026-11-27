/**
 * @file test_coder.c
 * @brief 调光算法（手动模式、智能高斯模式）与 64 位帧打包解包单元测试
 */

#include <stdio.h>
#include <string.h>

#include "coder.h"
#include "test_harness.h"

/**
 * @brief 验证手动模式百分比线性映射及越界输入（负数、超 100%）钳位保护
 */
static void test_manual_mode_pwm(void)
{
    ControlData ctrl;
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.mode = LIGHT_MODE_MANUAL;
    ctrl.lights[0].brightness = 0;
    ctrl.lights[1].brightness = 50;
    ctrl.lights[2].brightness = 100;
    ctrl.lights[3].brightness = -25;
    ctrl.lights[4].brightness = 180;

    uint16_t pwm[IOT_LIGHT_COUNT];
    coder_compute_manual_pwm(&ctrl, pwm);

    TEST_ASSERT(pwm[0] == 0U);
    TEST_ASSERT(pwm[1] == 32768U);
    TEST_ASSERT(pwm[2] == 65535U);
    TEST_ASSERT(pwm[3] == 0U);
    TEST_ASSERT(pwm[4] == 65535U);
}

/**
 * @brief 验证智能模式空跑道全灭、单车对称高斯衰减、影响半径截断与多车叠加饱和截断
 */
static void test_smart_mode_gaussian(void)
{
    CarList empty_cars;
    memset(&empty_cars, 0, sizeof(empty_cars));

    uint16_t pwm[IOT_LIGHT_COUNT];
    coder_compute_smart_pwm(&empty_cars, 100, pwm);
    for (int i = 0; i < IOT_LIGHT_COUNT; ++i) {
        TEST_ASSERT(pwm[i] == 0U);
    }

    CarList one_car;
    memset(&one_car, 0, sizeof(one_car));
    one_car.count = 1U;
    one_car.centers[0] = 0.5; /* 恰好对准第 8 号路灯（8 / 16 = 0.5） */

    coder_compute_smart_pwm(&one_car, 100, pwm);
    TEST_ASSERT(pwm[8] == 65535U);
    TEST_ASSERT(pwm[7] == pwm[9]);
    TEST_ASSERT(pwm[7] > 40000U && pwm[7] < 65535U);
    TEST_ASSERT(pwm[0] == 0U);
    TEST_ASSERT(pwm[15] == 0U);

    /* 两车重合叠加时归一化亮度先钳位至 1.0，再按 50% 环境光系数缩放至 32768 */
    CarList two_cars;
    memset(&two_cars, 0, sizeof(two_cars));
    two_cars.count = 2U;
    two_cars.centers[0] = 0.5;
    two_cars.centers[1] = 0.5;
    coder_compute_smart_pwm(&two_cars, 50, pwm);
    TEST_ASSERT(pwm[8] == 32768U);
}

/**
 * @brief 验证 16 路 16 位 PWM 打包至 4x64 位结构再解包的无损回环（覆盖最高位符号位边界）
 */
static void test_pack_unpack_roundtrip(void)
{
    const uint16_t expected[IOT_LIGHT_COUNT] = {
        0x0000U, 0x0001U, 0x7FFFU, 0x8000U, 0xBEEFU, 0xCAFEU, 0xFFFEU, 0xFFFFU,
        0x1234U, 0x5678U, 0x9ABCU, 0xDEF0U, 0x0F0FU, 0xF0F0U, 0xAAAAU, 0xFFFFU,
    };

    LightPacket pkt;
    uint16_t decoded[IOT_LIGHT_COUNT];

    coder_pack_lights(expected, &pkt);
    coder_unpack_lights(&pkt, decoded);

    for (int i = 0; i < IOT_LIGHT_COUNT; ++i) {
        TEST_ASSERT(decoded[i] == expected[i]);
    }
}

int main(void)
{
    test_manual_mode_pwm();
    test_smart_mode_gaussian();
    test_pack_unpack_roundtrip();
    printf("[PASS] test_coder\n");
    return 0;
}
