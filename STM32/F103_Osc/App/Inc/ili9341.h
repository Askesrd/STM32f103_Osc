#ifndef ILI9341_H
#define ILI9341_H

#include "stm32f1xx_hal.h"

#define ILI9341_WIDTH  320U /* 横屏逻辑宽度（像素）。 */
#define ILI9341_HEIGHT 240U /* 横屏逻辑高度（像素）。 */

/**
 * @brief 写入屏幕初始化命令，设置 RGB565、横屏，退出休眠并开启显示。
 * @param spi 已初始化且关联 TX DMA 的 SPI 句柄（本板为 &hspi1）。
 * @return HAL_OK 表示 MCU 已成功发送命令；本板只写屏，无屏幕端应答。
 * @note  调用前先执行 Board_PrepareLcd；本函数不负责点亮背光。
 */
HAL_StatusTypeDef ILI9341_Init(SPI_HandleTypeDef *spi);

/**
 * @brief 开启屏幕 GRAM（显示存储器）的矩形写入窗口。
 * @param x 窗口左上角的横坐标。
 * @param y 窗口左上角的纵坐标。
 * @param width 窗口像素宽度。
 * @param height 窗口像素高度。
 * @return HAL_OK 表示窗口已打开；HAL_BUSY 表示已有传输；其他返回值表示失败。
 * @note  使用 0x2A/0x2B/0x2C 指定区域；之后持续保持 CS 为低，直到结束或取消。
 */
HAL_StatusTypeDef ILI9341_BeginWrite(uint16_t x, uint16_t y,
                                     uint16_t width, uint16_t height);

/**
 * @brief 以 SPI TX DMA 异步发送一批 RGB565 像素字节，每像素高字节在前。
 * @param bytes 待发送缓冲区。
 * @param length 待发送字节数（正偶数），不是像素数。
 * @return HAL_OK 仅表示 DMA 已接受请求，不能认为发送完毕。
 * @note  发送期间不得修改或释放 bytes；正常完成前须持续调用 PollTransfer。
 *        如发生错误，取消本窗口；阶段 1 不再复用故障中的发送缓冲区。
 */
HAL_StatusTypeDef ILI9341_WritePixelsDMA(const uint8_t *bytes, uint16_t length);

/**
 * @brief 在主循环中检查本次 DMA 的进度并结算已发送字节。
 * @return HAL_BUSY 等待中；HAL_OK 完成或无待处理传输；HAL_ERROR/HAL_TIMEOUT 故障。
 */
HAL_StatusTypeDef ILI9341_PollTransfer(void);

/** @brief 整个窗口像素均发送完成且无在途 DMA 后，释放 CS 并关闭窗口。 */
HAL_StatusTypeDef ILI9341_EndWrite(void);

/** @brief 故障处理：取消窗口、尝试停止 SPI/DMA，之后需重新初始化 LCD 才能绘制。 */
void ILI9341_AbortWrite(void);

#endif
