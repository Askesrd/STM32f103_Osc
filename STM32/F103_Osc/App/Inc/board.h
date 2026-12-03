#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>

/**
 * @brief 将扩展板相关控制引脚恢复到安全状态。
 *        关闭 AFE 模拟通路及 LCD 背光，禁用 LCD 电平缓冲器。
 * @note  上电、外设初始化失败或 LCD 出错时调用；不包含延时。
 */
void Board_Safe(void);

/**
 * @brief 准备 LCD 的控制引脚，使能缓冲器并产生硬件复位脉冲。
 * @note  仅在启动阶段调用，包含必要的阻塞延时；不发送屏幕初始化命令。
 */
void Board_PrepareLcd(void);

/** @brief 控制背光。enabled=true 点亮，false 关闭。 */
void Board_SetBacklight(bool enabled);

/**
 * @brief 控制 PA6 模拟通路使能。enabled=true 接通，false 隔离。
 * @note  开启前的 ADC 校准和前端稳定等待由应用层负责；本函数只改变引脚电平。
 *        阶段 2 已由应用层在校准和稳定等待后开启模拟通路。
 */
void Board_SetAfeEnabled(bool enabled);

#endif
