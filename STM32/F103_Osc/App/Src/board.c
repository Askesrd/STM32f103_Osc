/* 板级控制层：集中处理与本 PCB 有关的 GPIO 电平和 LCD 上电时序。
   具体引脚名称来自 CubeMX 生成的 main.h，其他应用模块无需重复定义引脚。 */
#include "board.h"
#include "main.h"

/* PA6 的 AFE_EN 高有效：控制模拟开关，不负责启动 ADC。 */
void Board_SetAfeEnabled(bool enabled)
{
    HAL_GPIO_WritePin(AFE_EN_GPIO_Port, AFE_EN_Pin,
                      enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* PA8 控制外部背光开关；本阶段使用开关控制而非 PWM 调光。 */
void Board_SetBacklight(bool enabled)
{
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin,
                      enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 由 ScopeApp_Init、DisplayFault 及 main.c 的 Error_Handler 调用。 */
void Board_Safe(void)
{
    /* 允许在 GPIO 正式初始化前的 Error_Handler 中调用：先开启端口时钟，
       写入输出锁存值；若引脚仍处于复位输入状态，由板上外部上下拉维持安全电平。
       此处不能依赖 HAL_Delay，因为错误处理时可能已关闭中断。 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    Board_SetAfeEnabled(false);
    Board_SetBacklight(false);
    /* PB11 为开漏、低有效 /OE：写 SET 表示释放，由外部上拉禁用缓冲器。 */
    HAL_GPIO_WritePin(LCD_OE_N_GPIO_Port, LCD_OE_N_Pin, GPIO_PIN_SET);
    /* 片选不选中；屏幕复位保持低电平。AFE 关闭是隔离信号而非切断模拟电源。 */
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_RESET);
}

/* 仅在应用初始化时执行屏幕硬件准备；之后再由 ILI9341_Init 写控制器寄存器。 */
void Board_PrepareLcd(void)
{
    /* 第一步：背光关闭、缓冲器禁用，预先准备 CS/DC/RST 电平。 */
    Board_SetBacklight(false);
    HAL_GPIO_WritePin(LCD_OE_N_GPIO_Port, LCD_OE_N_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(10U);

    /* 第二步：拉低 PB11 使能缓冲器，等待信号稳定。 */
    HAL_GPIO_WritePin(LCD_OE_N_GPIO_Port, LCD_OE_N_Pin, GPIO_PIN_RESET);
    HAL_Delay(10U);
    /* 第三步：产生 20 ms 的低有效复位脉冲，释放复位后等待 120 ms。 */
    HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(20U);
    HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(120U);
    /* 此时仍不开背光，等应用层确认首帧已发送完毕再点亮。 */
}
