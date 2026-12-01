#ifndef INPUT_H
#define INPUT_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"

/* 按键位掩码：ENC/RUN/AUTO 各占一位，同一轮可同时报告多个按键。 */
enum
{
    INPUT_KEY_ENC  = 1U << 0,
    INPUT_KEY_RUN  = 1U << 1,
    INPUT_KEY_AUTO = 1U << 2
};

typedef struct
{
    int32_t encoder_steps;     /* 本轮有符号机械格变化量，不是累计值或原始边沿数。 */
    int32_t encoder_raw_delta; /* 本轮 TIM4 原始计数差，已转换为有符号数。 */
    uint16_t encoder_count;    /* 当前读取的 16 位 CNT 原始值，供诊断。 */
    int8_t encoder_remainder;  /* 未组成完整机械格的计数余数，可能为负。 */
    uint8_t pressed;           /* 本轮新确认按下的按键位掩码。 */
    uint8_t released;          /* 本轮新确认释放的按键位掩码。 */
    uint8_t short_press;       /* 本轮释放时产生的短按事件。 */
    uint8_t long_press;        /* 本轮产生的长按事件，每次按住至多一次。 */
    uint8_t held;              /* 消抖后的持续按住状态，置位表示按下。 */
} InputEvents;

/** @brief 启动 TIM4 编码器计数并初始化三路按键状态。
 *  @return HAL_OK 表示成功，否则返回 HAL 启动错误。
 */
HAL_StatusTypeDef Input_Init(void);

/**
 * @brief 轮询输入模块，由主循环频繁调用，每隔至少 5 ms 处理一次。
 * @param now_ms 当前 HAL_GetTick() 毫秒时间。
 * @param events 接收本轮事件的结构体指针；仅在返回 true 时有效。
 * @return true 表示已处理一轮（可以没有任何新事件）；false 表示未到采样时间等。
 * @note  pressed/released/short_press/long_press 是一次性事件，held 是持续状态。
 */
bool Input_Poll(uint32_t now_ms, InputEvents *events);

/** @brief 返回最近一次已确认的按住状态位掩码，不重新采样 GPIO。 */
uint8_t Input_HeldKeys(void);

#endif
