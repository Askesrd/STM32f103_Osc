/* 界面绘制层：把应用层的 ScopeViewStatus 转换为 RGB565 像素。
   采用四行条带和 SPI DMA，不需要在 SRAM 中存放整屏像素。 */
#include "scope_view.h"
#include "ili9341.h"
#include "input.h"
#include <stdbool.h>
#include <stdio.h>

#define STRIP_ROWS  4U   /* 每次最多生成并发送四行像素。 */
#define STATUS_Y  180U  /* 状态栏起始纵坐标；180..239 共 60 行。 */

/* RGB565 颜色常量：红 5 位、绿 6 位、蓝 5 位，每个颜色占两字节。 */
#define COLOR_BG     0x0841U
#define COLOR_PANEL  0x10A4U
#define COLOR_GRID   0x2945U
#define COLOR_AXIS   0x4A69U
#define COLOR_WHITE  0xFFFFU
#define COLOR_MUTED  0x9CF3U
#define COLOR_CYAN   0x06FFU
#define COLOR_ACTIVE 0x04A6U
#define COLOR_AMBER  0xFD20U

/* 唯一的像素缓冲区：320 × 4 × 2 = 2560 B，静态分配而非函数栈。
   直接存放高字节在前的 RGB565 字节流；DMA 正读取时 CPU 不能改写。 */
static uint8_t pixel_strip[ILI9341_WIDTH * STRIP_ROWS * 2U];

/* 一项矩形绘制任务的上下文。主循环多次调用 Poll 逐步推进。 */
typedef struct
{
    bool active;             /* 矩形任务已启动，直到全部发送或出错。 */
    bool in_flight;          /* 当前条带已提交 DMA，尚未确认完成。 */
    uint16_t x;              /* 整个矩形的左上角横坐标。 */
    uint16_t y;              /* 整个矩形的左上角纵坐标。 */
    uint16_t width;          /* 整个矩形宽度（也是条带的行跨度）。 */
    uint16_t height;         /* 整个矩形高度。 */
    uint16_t next_row;       /* 当前待发送条带相对矩形首行的偏移。 */
    uint16_t rows;           /* 当前条带的实际行数，最后一条可能少于四行。 */
    ScopeViewStatus status;  /* 此次刷新固定使用的界面数据快照。 */
    char rate_text[10];      /* 每个任务启动时预先格式化，避免逐条带执行 snprintf。 */
    char frame_text[32];
} ViewJob;

static ViewJob job;

/* 5×7 点阵字库，存放在 Flash 中的只读常量。
   每字符 5 个字节，对应 5 列；每字节的 bit0..bit6 由上到下表示 7 个像素。 */
static const uint8_t digits[10][5] = {
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 0 */
    {0x00, 0x42, 0x7F, 0x40, 0x00},
    {0x42, 0x61, 0x51, 0x49, 0x46},
    {0x21, 0x41, 0x45, 0x4B, 0x31},
    {0x18, 0x14, 0x12, 0x7F, 0x10},
    {0x27, 0x45, 0x45, 0x45, 0x39},
    {0x3C, 0x4A, 0x49, 0x49, 0x30},
    {0x01, 0x71, 0x09, 0x05, 0x03},
    {0x36, 0x49, 0x49, 0x49, 0x36},
    {0x06, 0x49, 0x49, 0x29, 0x1E}  /* 9 */
};
static const uint8_t letters[26][5] = {
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, /* A */
    {0x7F, 0x49, 0x49, 0x49, 0x36},
    {0x3E, 0x41, 0x41, 0x41, 0x22},
    {0x7F, 0x41, 0x41, 0x22, 0x1C},
    {0x7F, 0x49, 0x49, 0x49, 0x41},
    {0x7F, 0x09, 0x09, 0x09, 0x01},
    {0x3E, 0x41, 0x49, 0x49, 0x7A},
    {0x7F, 0x08, 0x08, 0x08, 0x7F},
    {0x00, 0x41, 0x7F, 0x41, 0x00},
    {0x20, 0x40, 0x41, 0x3F, 0x01},
    {0x7F, 0x08, 0x14, 0x22, 0x41},
    {0x7F, 0x40, 0x40, 0x40, 0x40},
    {0x7F, 0x02, 0x0C, 0x02, 0x7F},
    {0x7F, 0x04, 0x08, 0x10, 0x7F},
    {0x3E, 0x41, 0x41, 0x41, 0x3E},
    {0x7F, 0x09, 0x09, 0x09, 0x06},
    {0x3E, 0x41, 0x51, 0x21, 0x5E},
    {0x7F, 0x09, 0x19, 0x29, 0x46},
    {0x46, 0x49, 0x49, 0x49, 0x31},
    {0x01, 0x01, 0x7F, 0x01, 0x01},
    {0x3F, 0x40, 0x40, 0x40, 0x3F},
    {0x1F, 0x20, 0x40, 0x20, 0x1F},
    {0x3F, 0x40, 0x38, 0x40, 0x3F},
    {0x63, 0x14, 0x08, 0x14, 0x63},
    {0x07, 0x08, 0x70, 0x08, 0x07},
    {0x61, 0x51, 0x49, 0x45, 0x43}  /* Z */
};

/* 根据 ASCII 字符返回对应的 5 字节点阵；未支持的字符显示为空白。 */
static const uint8_t *GetGlyph(char c)
{
    static const uint8_t blank[5] = {0};
    static const uint8_t plus[5]  = {0x08, 0x08, 0x3E, 0x08, 0x08};
    static const uint8_t minus[5] = {0x08, 0x08, 0x08, 0x08, 0x08};
    static const uint8_t colon[5] = {0x00, 0x36, 0x36, 0x00, 0x00};
    static const uint8_t slash[5] = {0x20, 0x10, 0x08, 0x04, 0x02};
    if (c >= '0' && c <= '9') return digits[c - '0'];
    if (c >= 'A' && c <= 'Z') return letters[c - 'A'];
    switch (c)
    {
        case '+': return plus;
        case '-': return minus;
        case ':': return colon;
        case '/': return slash;
        default:  return blank;
    }
}

/* 裁剪矩形边界时使用的最小值/最大值辅助函数。 */
static uint16_t Min(uint16_t a, uint16_t b) { return a < b ? a : b; }
static uint16_t Max(uint16_t a, uint16_t b) { return a > b ? a : b; }

/* 向当前条带的 RAM 缓冲中填充一个纯色矩形，不直接发送 SPI。
   x/y 是屏幕绝对坐标，width/height 是矩形尺寸；仅绘制与当前条带重叠的部分。 */
static void FillRect(uint16_t x, uint16_t y, uint16_t width, uint16_t height,
                     uint16_t color)
{
    uint16_t top = job.y + job.next_row;
    /* 求待绘制矩形与条带范围的交集，右/下边界均为不包含的终点。 */
    uint16_t x0 = Max(x, job.x);
    uint16_t x1 = Min(x + width, job.x + job.width);
    uint16_t y0 = Max(y, top);
    uint16_t y1 = Min(y + height, top + job.rows);
    if (x0 >= x1 || y0 >= y1)
    {
        return;
    }

    uint8_t high = (uint8_t)(color >> 8);
    uint8_t low = (uint8_t)color;
    for (uint16_t yy = y0; yy < y1; ++yy)
    {
        /* 把屏幕坐标换算为缓冲区内的行列偏移，再乘以每像素 2 字节。 */
        uint8_t *dst = &pixel_strip[2U * ((uint32_t)(yy - top) * job.width + x0 - job.x)];
        for (uint16_t xx = x0; xx < x1; ++xx)
        {
            *dst++ = high;
            *dst++ = low;
        }
    }
}

/* 在当前条带上画字符串：scale=1 为 5×7，scale=2 为 10×14。
   每个字符后留一列间距；只绘制字模中的亮点，背景由 FillRect 提前填充。 */
static void DrawText(uint16_t x, uint16_t y, const char *text, uint8_t scale,
                     uint16_t color)
{
    uint16_t top = job.y + job.next_row;
    /* 整行文字完全在条带之外时，跳过字库遍历。 */
    if (y >= top + job.rows || y + 7U * scale <= top)
    {
        return;
    }
    for (; *text != '\0' && x < ILI9341_WIDTH; ++text, x += 6U * scale)
    {
        const uint8_t *glyph = GetGlyph(*text);
        for (uint8_t col = 0U; col < 5U; ++col)
        {
            for (uint8_t row = 0U; row < 7U; ++row)
            {
                if ((glyph[col] & (1U << row)) != 0U)
                {
                    /* 字模中的一个亮点扩展为 scale×scale 像素的小矩形。 */
                    FillRect(x + col * scale, y + row * scale, scale, scale, color);
                }
            }
        }
    }
}

/* 绘制一个按键标签；文字居中，按住时更换背景色，不隐含操作功能。 */
static void DrawKeyBadge(uint16_t x, const char *label, uint8_t mask)
{
    bool held = (job.status.held_keys & mask) != 0U;
    uint16_t length = 0U;
    for (const char *p = label; *p != '\0'; ++p) ++length;
    uint16_t text_x = x + (94U - (12U * length - 2U)) / 2U;
    FillRect(x, 202U, 94U, 20U, held ? COLOR_ACTIVE : COLOR_AXIS);
    DrawText(text_x, 205U, label, 2U, COLOR_WHITE);
}

static const char *PhaseText(void)
{
    switch (job.status.phase)
    {
        case VIEW_CAPTURE_WAIT:  return "WAIT";
        case VIEW_CAPTURE_READY: return "READY";
        case VIEW_CAPTURE_ARM:   return "ARM";
        case VIEW_CAPTURE_HOLD:  return "HOLD";
        default:                 return "ERR";
    }
}

/* 生成当前条带的所有像素；只在没有在途 DMA 时调用。
   使用同一套绝对坐标布局，FillRect/DrawText 会自行裁剪到当前四行。 */
static void RenderStrip(void)
{
    /* 先填充背景和顶部标题，清除上次绘制可能残留的像素。 */
    FillRect(0U, 0U, ILI9341_WIDTH, ILI9341_HEIGHT, COLOR_BG);
    FillRect(0U, 0U, ILI9341_WIDTH, 20U, COLOR_PANEL);
    DrawText(10U, 3U, "F103 OSC", 2U, COLOR_WHITE);
    DrawText(220U, 3U, "STAGE 2", 2U, COLOR_CYAN);

    /* 为正式波形预留 300×160 区域：11 条竖线、9 条横线构成 10×8 格。 */
    for (uint16_t i = 0U; i <= 10U; ++i)
    {
        uint16_t x = (i == 10U) ? 309U : (uint16_t)(10U + 30U * i);
        FillRect(x, 20U, 1U, 160U, (i == 0U || i == 5U || i == 10U) ? COLOR_AXIS : COLOR_GRID);
    }
    for (uint16_t i = 0U; i <= 8U; ++i)
    {
        uint16_t y = (i == 8U) ? 179U : (uint16_t)(20U + 20U * i);
        FillRect(10U, y, 300U, 1U, (i == 0U || i == 4U || i == 8U) ? COLOR_AXIS : COLOR_GRID);
    }

    /* 当前只验证采集与冻结，尚不把 raw 映射成波形；网格暂作保留。 */
    FillRect(60U, 80U, 200U, 40U, COLOR_BG);
    DrawText(64U, 86U, "ADC CAPTURE TEST", 2U, COLOR_WHITE);
    DrawText(128U, 105U, "NO WAVEFORM", 1U, COLOR_MUTED);

    /* 底部两项可选测试参数：短按 ENC 切换高亮，旋转修改当前项。 */
    FillRect(0U, STATUS_Y, ILI9341_WIDTH, ILI9341_HEIGHT - STATUS_Y, COLOR_PANEL);
    uint16_t rate_color = job.status.test_selected ? COLOR_MUTED : COLOR_CYAN;
    uint16_t test_color = job.status.test_selected ? COLOR_CYAN : COLOR_MUTED;
    DrawText(10U, 186U, "RATE", 1U, rate_color);
    DrawText(40U, 183U, job.rate_text, 2U, rate_color);
    DrawText(112U, 184U, "TEST", 1U, test_color);
    DrawText(112U, 192U, job.status.wrap_test ? "WRAP" : "NORMAL", 1U, test_color);
    DrawText(178U, 186U, job.status.afe_on ? "AFE ON" : "AFE OFF", 1U,
             job.status.afe_on ? COLOR_MUTED : COLOR_AMBER);
    DrawText(246U, 183U, PhaseText(), 2U,
             job.status.phase == VIEW_CAPTURE_ERROR ? COLOR_AMBER : COLOR_CYAN);

    /* 与实物位置一致：编码器左、AUTO 中、RUN 右。 */
    DrawKeyBadge(10U,  "ENC", INPUT_KEY_ENC);
    DrawKeyBadge(113U, "AUTO", INPUT_KEY_AUTO);
    DrawKeyBadge(216U, "RUN", INPUT_KEY_RUN);
    DrawText(10U, 229U, job.frame_text, 1U, COLOR_WHITE);
    DrawText(178U, 229U, job.status.last_event, 1U, COLOR_MUTED);
}

/* 绘制故障的统一出口：取消 LCD 窗口，清除任务和在途状态。 */
static HAL_StatusTypeDef Fail(HAL_StatusTypeDef status)
{
    ILI9341_AbortWrite();
    job.active = false;
    job.in_flight = false;
    /* 启动失败时，即便 HAL 返回 BUSY 也不能继续等待已取消的任务。 */
    return status == HAL_BUSY ? HAL_ERROR : status;
}

/* 创建一个矩形绘制任务，由 BeginInitial 和 BeginStatus 共用。
   参数指定屏幕矩形以及当前界面数据，真正的像素生成与 DMA 在 Poll 中进行。 */
static HAL_StatusTypeDef Begin(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                               const ScopeViewStatus *status)
{
    if (status == NULL) return HAL_ERROR;
    if (job.active) return HAL_BUSY;

    HAL_StatusTypeDef result = ILI9341_BeginWrite(x, y, w, h);
    if (result != HAL_OK)
    {
        return Fail(result);
    }

    /* 复制快照后，应用层可以继续更新原 ScopeViewStatus，当前任务不受影响。 */
    job = (ViewJob){.active = true, .x = x, .y = y, .width = w, .height = h,
                    .status = *status};
    job.status.last_event[sizeof(job.status.last_event) - 1U] = '\0';
    (void)snprintf(job.rate_text, sizeof(job.rate_text), "%luK", (unsigned long)(status->rate_hz / 1000U));
    if (status->frame_count != 0U)
    {
        (void)snprintf(job.frame_text, sizeof(job.frame_text), "N:%u AVG:%u AT:%luK",
                       (unsigned int)status->frame_count, (unsigned int)status->frame_avg,
                       (unsigned long)(status->frame_rate_hz / 1000U));
    }
    else
    {
        (void)snprintf(job.frame_text, sizeof(job.frame_text), "NO FRAME");
    }
    return HAL_OK;
}

/* 由 ScopeApp_Init 调用：打开全屏写窗口，准备初始画面。 */
HAL_StatusTypeDef ScopeView_BeginInitial(const ScopeViewStatus *status)
{
    return Begin(0U, 0U, ILI9341_WIDTH, ILI9341_HEIGHT, status);
}

/* 由 PollDisplay 在输入状态变化后调用：只刷新底部状态栏。 */
HAL_StatusTypeDef ScopeView_BeginStatus(const ScopeViewStatus *status)
{
    return Begin(0U, STATUS_Y, ILI9341_WIDTH, ILI9341_HEIGHT - STATUS_Y, status);
}

/* 非阻塞绘制状态机：确认上一条 DMA，再生成并提交下一条，直到整个区域完成。 */
HAL_StatusTypeDef ScopeView_Poll(void)
{
    if (!job.active)
    {
        return HAL_OK;
    }

    if (job.in_flight)
    {
        /* DMA 仍忙则立即返回，让主循环继续处理输入等事件。 */
        HAL_StatusTypeDef status = ILI9341_PollTransfer();
        if (status == HAL_BUSY) return HAL_BUSY;
        if (status != HAL_OK) return Fail(status);

        /* 上一条的全部像素已发送，CPU 现在可以安全重用 pixel_strip。 */
        job.next_row += job.rows;
        job.in_flight = false;
    }

    if (job.next_row == job.height)
    {
        /* 所有行发送完毕后才释放 CS，结束这次矩形写入。 */
        HAL_StatusTypeDef status = ILI9341_EndWrite();
        if (status != HAL_OK) return Fail(status);
        job.active = false;
        return HAL_OK;
    }

    /* 最后一条可能不足 4 行，按剩余行数发送，避免越过窗口范围。 */
    job.rows = Min(STRIP_ROWS, job.height - job.next_row);
    RenderStrip();
    HAL_StatusTypeDef status = ILI9341_WritePixelsDMA(pixel_strip,
                                                   (uint16_t)(job.width * job.rows * 2U));
    if (status != HAL_OK) return Fail(status);

    /* 本轮只提交一条 DMA；下一个主循环继续检查，而不在这里死等。 */
    job.in_flight = true;
    return HAL_BUSY;
}
