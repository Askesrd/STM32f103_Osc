/* ILI9341 底层驱动：负责命令、地址窗口和 SPI1 TX DMA。
   不决定绘制什么图形，只负责把上层提供的像素按正确顺序发送给屏幕。 */
#include "ili9341.h"
#include "main.h"
#include <stdbool.h>

#define COMMAND_TIMEOUT_MS 20U  /* 少量命令/参数的阻塞发送超时（ms）。 */
#define DMA_TIMEOUT_MS    100U  /* 单次像素 DMA 传输的最长等待时间（ms）。 */

/* 一项初始化命令及其参数；长度决定 data 中实际使用的字节数。 */
typedef struct
{
    uint8_t command;
    uint8_t length;
    uint8_t data[15];
} InitCommand;

/* CL28CK231-18A 厂商提供的初始化序列，已在教学固件中使用并验证。 */
static const InitCommand init_commands[] = {
    {0xCFU,  3U, {0x00U, 0xC1U, 0x30U}},
    {0xEDU,  4U, {0x64U, 0x03U, 0x12U, 0x81U}},
    {0xE8U,  3U, {0x85U, 0x01U, 0x7AU}},
    {0xCBU,  5U, {0x39U, 0x2CU, 0x00U, 0x34U, 0x02U}},
    {0xF7U,  1U, {0x20U}},
    {0xEAU,  2U, {0x00U, 0x00U}},
    {0xC0U,  1U, {0x21U}},
    {0xC1U,  1U, {0x11U}},
    {0xC5U,  2U, {0x31U, 0x3CU}},
    {0xC7U,  1U, {0x9FU}},
    {0x3AU,  1U, {0x55U}}, /* 设置像素格式为 16 位 RGB565。 */
    {0xB1U,  2U, {0x00U, 0x1BU}},
    {0xB6U,  2U, {0x0AU, 0xA2U}},
    {0xF2U,  1U, {0x00U}},
    {0x26U,  1U, {0x01U}},
    {0xE0U, 15U, {0x0FU, 0x20U, 0x1DU, 0x0BU, 0x10U,
                   0x0AU, 0x49U, 0xA9U, 0x3BU, 0x0AU,
                   0x15U, 0x06U, 0x0CU, 0x06U, 0x00U}},
    {0xE1U, 15U, {0x00U, 0x1FU, 0x22U, 0x04U, 0x0FU,
                   0x05U, 0x36U, 0x46U, 0x46U, 0x05U,
                   0x0BU, 0x09U, 0x33U, 0x39U, 0x0FU}}
};

/* 一次 DMA 事务的状态（不同于整个矩形窗口的生命周期）。 */
typedef enum
{
    DMA_IDLE,    /* 无在途 DMA，也没有待主循环结算的完成事件。 */
    DMA_PENDING, /* 已申请 DMA，等待中断通知。 */
    DMA_DONE,    /* 中断报告完成，等待主循环结算。 */
    DMA_FAILED   /* 启动失败或 SPI/DMA 错误。 */
} DmaEvent;

static SPI_HandleTypeDef *lcd_spi; /* ILI9341_Init 保存的 SPI 句柄。 */
static bool initialized;          /* 控制器初始化命令已发送成功。 */
static bool window_open;          /* 当前是否有打开的 GRAM 写窗口。 */
static uint32_t remaining_bytes;  /* 窗口总计尚未确认发送的像素字节数。 */
static uint16_t pending_bytes;    /* 本次 DMA 请求的字节数，完成后才扣减。 */
static uint32_t dma_started_at;   /* 本次 DMA 启动时刻，用于超时检查。 */
/* 中断写、主循环读写；volatile 使 CPU 每次实际读取这个标志。
   回调只通知结果；地址窗口和计数的推进均由主循环完成。 */
static volatile DmaEvent dma_event;

/* CS 低有效：selected=true 表示当前 MCU 正与 LCD 进行事务。 */
static void Select(bool selected)
{
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin,
                      selected ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/* D/C 低电平表示下一字节为命令，高电平表示参数或像素数据。 */
static void DataMode(bool data)
{
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin,
                      data ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 阻塞发送一个命令及可选参数（length=0 时 data 可为 NULL）。
   只用于初始化和少量控制命令，大块像素通过 DMA 发送。 */
static HAL_StatusTypeDef SendCommand(uint8_t command, const uint8_t *data,
                                     uint16_t length)
{
    DataMode(false);
    Select(true);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(lcd_spi, &command, 1U,
                                                COMMAND_TIMEOUT_MS);

    if (status == HAL_OK && length != 0U)
    {
        /* HAL 阻塞发送成功返回后命令已经移出 SPI，才改变 D/C 发送参数。 */
        DataMode(true);
        status = HAL_SPI_Transmit(lcd_spi, data, length, COMMAND_TIMEOUT_MS);
    }
    /* 不论命令成功还是失败都释放 CS，避免将后续传输误作为当前命令。 */
    Select(false);
    return status;
}

/* 执行控制器逻辑初始化；硬件复位、缓冲器使能应由 board 模块先完成。 */
HAL_StatusTypeDef ILI9341_Init(SPI_HandleTypeDef *spi)
{
    if (spi == NULL || spi->hdmatx == NULL || window_open)
    {
        return HAL_ERROR;
    }
    initialized = false;
    lcd_spi = spi;
    dma_event = DMA_IDLE;

    /* 依次发送厂商命令，若某条失败立即向应用层报告。 */
    for (unsigned int i = 0U; i < sizeof(init_commands) / sizeof(init_commands[0]); ++i)
    {
        const InitCommand *entry = &init_commands[i];
        HAL_StatusTypeDef status = SendCommand(entry->command, entry->data, entry->length);
        if (status != HAL_OK)
        {
            return status;
        }
    }

    const uint8_t landscape = 0x68U; /* MADCTL：MX | MV | BGR，教学固件横屏方向。 */
    HAL_StatusTypeDef status = SendCommand(0x36U, &landscape, 1U);
    if (status != HAL_OK)
    {
        return status;
    }
    status = SendCommand(0x11U, NULL, 0U); /* 退出休眠，之后需等待控制器稳定。 */
    if (status != HAL_OK)
    {
        return status;
    }
    HAL_Delay(120U);

    status = SendCommand(0x29U, NULL, 0U); /* 开启面板显示，不等于开启背光。 */
    if (status == HAL_OK)
    {
        HAL_Delay(20U);
        initialized = true;
    }
    return status;
}

/* 设置一条坐标轴的访问范围：first 和 last 都是包含在窗口内的像素坐标。
   参数格式为 16 位大端：起始高/低字节、结束高/低字节。 */
static HAL_StatusTypeDef SetAxis(uint8_t command, uint16_t first, uint16_t last)
{
    uint8_t data[4] = {(uint8_t)(first >> 8), (uint8_t)first,
                       (uint8_t)(last >> 8), (uint8_t)last};
    return SendCommand(command, data, sizeof(data));
}

/* 由 scope_view 的 Begin 调用：从此以后多次 DMA 都在同一个矩形中连续写入。 */
HAL_StatusTypeDef ILI9341_BeginWrite(uint16_t x, uint16_t y,
                                     uint16_t width, uint16_t height)
{
    if (!initialized || width == 0U || height == 0U ||
        x >= ILI9341_WIDTH || y >= ILI9341_HEIGHT ||
        width > ILI9341_WIDTH - x || height > ILI9341_HEIGHT - y)
    {
        return HAL_ERROR;
    }
    if (window_open || dma_event != DMA_IDLE)
    {
        return HAL_BUSY;
    }
    /* 0x2A：列地址；0x2B：行地址。终点包含最后一个像素，故宽/高需减 1。 */
    HAL_StatusTypeDef status = SetAxis(0x2AU, x, (uint16_t)(x + width - 1U));
    if (status != HAL_OK)
    {
        return status;
    }
    status = SetAxis(0x2BU, y, (uint16_t)(y + height - 1U));
    if (status != HAL_OK)
    {
        return status;
    }

    /* 0x2C RAMWR：开始写显示存储器，保持 CS 低直到整个矩形发送结束。 */
    uint8_t command = 0x2CU;
    DataMode(false);
    Select(true);
    status = HAL_SPI_Transmit(lcd_spi, &command, 1U, COMMAND_TIMEOUT_MS);
    if (status != HAL_OK)
    {
        Select(false);
        return status;
    }
    DataMode(true);
    /* RGB565 每像素两字节，窗口可大于单次 DMA 的传输能力。 */
    remaining_bytes = (uint32_t)width * height * 2U;
    window_open = true;
    return HAL_OK;
}

/* 请求 DMA 发送当前条带，立即返回启动结果；数据实际由 DMA 异步送入 SPI。 */
HAL_StatusTypeDef ILI9341_WritePixelsDMA(const uint8_t *bytes, uint16_t length)
{
    if (!window_open || bytes == NULL || length == 0U ||
        (length & 1U) != 0U || length > remaining_bytes)
    {
        return HAL_ERROR;
    }
    if (dma_event != DMA_IDLE)
    {
        return HAL_BUSY;
    }

    pending_bytes = length;
    dma_started_at = HAL_GetTick();
    /* 启动 DMA 前先记录 PENDING：很短的传输可能在 HAL 函数返回前完成。 */
    dma_event = DMA_PENDING;
    HAL_StatusTypeDef status = HAL_SPI_Transmit_DMA(lcd_spi, bytes, length);
    if (status != HAL_OK)
    {
        dma_event = DMA_FAILED;
    }
    return status;
}

/* 主循环轮询一笔 DMA 的完成/失败标志，不在此阻塞等待。 */
HAL_StatusTypeDef ILI9341_PollTransfer(void)
{
    switch (dma_event)
    {
        case DMA_PENDING:
            /* 尚未收到完成通知；超时后向上层报告故障。 */
            if ((uint32_t)(HAL_GetTick() - dma_started_at) >= DMA_TIMEOUT_MS &&
                dma_event == DMA_PENDING)
            {
                return HAL_TIMEOUT;
            }
            return HAL_BUSY;

        case DMA_DONE:
            /* F1 HAL 普通模式 TX DMA 的完成回调在 SPI 事务结束（BSY 清零）后调用。
               此时才结算本次字节数，并允许绘图层复用发送缓冲区。 */
            remaining_bytes -= pending_bytes;
            pending_bytes = 0U;
            dma_event = DMA_IDLE;
            return HAL_OK;

        case DMA_FAILED:
            return HAL_ERROR;

        case DMA_IDLE:
        default:
            return HAL_OK;
    }
}

/* 只有窗口全部像素已发送、DMA 已空闲时才能关闭正常事务。 */
HAL_StatusTypeDef ILI9341_EndWrite(void)
{
    if (!window_open)
    {
        return HAL_ERROR;
    }
    if (dma_event != DMA_IDLE)
    {
        return HAL_BUSY;
    }
    if (remaining_bytes != 0U)
    {
        return HAL_ERROR;
    }
    Select(false);
    window_open = false;
    return HAL_OK;
}

/* 主循环错误处理：释放 CS，尝试终止传输，并禁止后续绘制直到重新初始化。 */
void ILI9341_AbortWrite(void)
{
    /* 这是故障路径；停止传输前不可改写 DMA 正在读取的内存。
       阶段 1 故障后不自动恢复绘图。 */
    Select(false);
    initialized = false;
    if (lcd_spi != NULL && (dma_event != DMA_IDLE ||
        HAL_SPI_GetState(lcd_spi) != HAL_SPI_STATE_READY))
    {
        (void)HAL_SPI_Abort(lcd_spi);
    }
    window_open = false;
    remaining_bytes = 0U;
    pending_bytes = 0U;
    dma_event = DMA_IDLE;
}

/* SPI 发送完成回调：DMA1_Channel3_IRQHandler -> HAL_DMA_IRQHandler -> HAL 内部完成处理，
   最终由 HAL 调用本函数，而非应用层主动调用。
   只设标志，ScopeView_Poll 后续会通过 PollTransfer 得知结果。 */
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *spi)
{
    if (spi == lcd_spi && dma_event == DMA_PENDING)
    {
        dma_event = DMA_DONE;
    }
}

/* SPI/DMA 错误通知：同样只记录本 LCD 当前事务的错误，不在 ISR 中绘图或打印。 */
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *spi)
{
    if (spi == lcd_spi && dma_event == DMA_PENDING)
    {
        dma_event = DMA_FAILED;
    }
}
