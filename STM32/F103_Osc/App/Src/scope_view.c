/* 界面绘制层：把应用层的 ScopeViewStatus 转换为 RGB565 像素。
   采用四行条带和 SPI DMA，不需要在 SRAM 中存放整屏像素。 */
#include "scope_view.h"
#include "scope_font_zh.h"
#include "ili9341.h"
#include "input.h"
#include <stdbool.h>
#include <stdio.h>
#include <limits.h>
#include <string.h>

#define STRIP_ROWS  4U   /* 每次最多生成并发送四行像素。 */
#define PLOT_X      10U
#define PLOT_Y      20U
#define PLOT_W      300U
#define PLOT_H      160U
#define MEAS_Y      180U
#define FOOTER_Y    208U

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
#define COLOR_TRACE  0xFFE0U
#define COLOR_MARK   0xFBE0U

/* 唯一的像素缓冲区：320 × 4 × 2 = 2560 B，静态分配而非函数栈。
   直接存放高字节在前的 RGB565 字节流；DMA 正读取时 CPU 不能改写。 */
static uint8_t pixel_strip[ILI9341_WIDTH * STRIP_ROWS * 2U];

/* 300 列各存最小/最大纵坐标，1200 B；保存峰值和连线，不保留另一个 raw/全屏数组。 */
static struct
{
    bool valid;
    int16_t low[PLOT_W], high[PLOT_W];
    int16_t trigger_x; /* 相对绘图区横坐标，-1 为自由帧。 */
} wave;

typedef struct { uint16_t x, y, width, height; } ViewRegion;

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
    uint8_t region_index, region_count;
    ViewRegion regions[4];
    ScopeViewStatus status;  /* 此次刷新固定使用的界面数据快照。 */
    char time_text[20], vdiv_text[16], y_text[18], level_text[18], rate_text[16];
    char vpp_text[20], avg_text[20], min_text[20], max_text[20], freq_text[20], frame_text[64];
    char menu_value[24], rate_option_text[16], hyst_text[16], overrun_text[20];
    char zero_progress[16], zero_codes[24];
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
    static const uint8_t dot[5]   = {0x00, 0x60, 0x60, 0x00, 0x00};
    static const uint8_t hash[5]  = {0x14, 0x7F, 0x14, 0x7F, 0x14};
    static const uint8_t arrow[5] = {0x00, 0x41, 0x22, 0x14, 0x08};
    if (c >= '0' && c <= '9') return digits[c - '0'];
    if (c >= 'A' && c <= 'Z') return letters[c - 'A'];
    switch (c)
    {
        case '+': return plus;
        case '-': return minus;
        case ':': return colon;
        case '/': return slash;
        case '.': return dot;
        case '#': return hash;
        case '>': return arrow;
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

/* 12×12 内置汉字子集和 5×7 ASCII 混排；每个 glyph 只映射当前条带，不占另一块显存。 */
static void DrawLabel(uint16_t x, uint16_t y, const char *text, uint16_t color)
{
    uint16_t top = job.y + job.next_row;
    if (y >= top + job.rows || y + SCOPE_ZH_SIZE <= top) return;
    const unsigned char *p = (const unsigned char *)text;
    while (*p != 0U && x < ILI9341_WIDTH)
    {
        if (*p < 128U)
        {
            char letter[2] = {(char)*p++, '\0'};
            DrawText(x, y + 3U, letter, 1U, color); x += 6U;
            continue;
        }
        if ((*p & 0xF0U) != 0xE0U || p[1] == 0U || p[2] == 0U) { ++p; continue; }
        uint16_t code = (uint16_t)(((*p & 0x0FU) << 12) | ((p[1] & 0x3FU) << 6) | (p[2] & 0x3FU));
        p += 3;
        const uint16_t *rows = NULL;
        for (size_t i = 0U; i < sizeof(scope_zh_glyphs) / sizeof(scope_zh_glyphs[0]); ++i)
            if (scope_zh_glyphs[i].code == code) { rows = scope_zh_glyphs[i].rows; break; }
        if (rows != NULL)
        {
            for (uint8_t yy = 0U; yy < SCOPE_ZH_SIZE; ++yy)
            {
                if (y + yy < top || y + yy >= top + job.rows) continue;
                for (uint8_t xx = 0U; xx < SCOPE_ZH_SIZE; ++xx)
                    if ((rows[yy] & (1U << (SCOPE_ZH_SIZE - 1U - xx))) != 0U)
                        FillRect(x + xx, y + yy, 1U, 1U, color);
            }
        }
        x += SCOPE_ZH_SIZE + 1U;
    }
}

/* Y 坐标越小越靠上。保留屏外坐标，绘制时裁剪，以免整段屏外信号被画成边缘假平台。 */
static int16_t YForMv(int32_t mv, const ScopeSettings *settings)
{
    uint16_t vdiv = ScopeSettings_Vdiv(settings->vdiv_index);
    if (vdiv == 0U) return 100;
    int32_t scaled = (mv + settings->y_offset_mv) * 20;
    int32_t divisor = (int32_t)vdiv;
    int32_t pixel = 100 - (scaled >= 0 ? (scaled + divisor / 2) / divisor : (scaled - divisor / 2) / divisor);
    if (pixel < INT16_MIN + 1) pixel = INT16_MIN + 1;
    if (pixel > INT16_MAX - 1) pixel = INT16_MAX - 1;
    return (int16_t)pixel;
}

static void AddPoint(uint16_t column, int16_t y)
{
    if (y < wave.low[column]) wave.low[column] = y;
    if (y > wave.high[column]) wave.high[column] = y;
}

/* 多样本/列时保留 min/max，少样本/列时用实测端点连线。两种情况均不会漏掉尖峰。 */
bool ScopeView_PrepareFrame(const ScopeFrame *frame, const ScopeSettings *settings)
{
    if (job.active || frame == NULL || settings == NULL || frame->ring == NULL || frame->count != SCOPE_FRAME_SAMPLE_COUNT ||
        frame->visible_intervals == 0U || frame->visible_intervals >= frame->count ||
        !ScopeCalibration_IsValid(&frame->calibration) || ScopeSettings_Vdiv(settings->vdiv_index) == 0U) return false;
    wave.valid = false;
    uint16_t intervals = frame->visible_intervals;
    uint16_t latest_start = frame->count - 1U - intervals;
    uint16_t start = latest_start / 2U;
    wave.trigger_x = -1;
    if (frame->trigger_index != SCOPE_TRIGGER_INDEX_NONE && frame->trigger_index < frame->count)
    {
        int32_t desired = (int32_t)frame->trigger_index - intervals / 4U;
        start = desired < 0 ? 0U : (desired > latest_start ? latest_start : (uint16_t)desired);
        if (frame->trigger_index >= start && frame->trigger_index <= start + intervals)
            wave.trigger_x = (int16_t)(((uint32_t)(frame->trigger_index - start) * (PLOT_W - 1U)) / intervals);
    }
    for (uint16_t x = 0U; x < PLOT_W; ++x) { wave.low[x] = INT16_MAX; wave.high[x] = INT16_MIN; }
    int16_t previous_y = 0;
    uint16_t previous_x = 0U;
    for (uint16_t i = 0U; i <= intervals; ++i)
    {
        uint16_t raw = ScopeFrame_GetSample(frame, start + i);
        if (raw > 4095U) return false;
        int16_t y = YForMv(ScopeCalibration_RawToMv(&frame->calibration, raw), settings);
        uint16_t x = (uint16_t)(((uint32_t)i * (PLOT_W - 1U)) / intervals);
        if (i == 0U || x == previous_x) AddPoint(x, y);
        else
        {
            int16_t last_y = previous_y;
            for (uint16_t col = previous_x + 1U; col <= x; ++col)
            {
                int16_t next_y = (int16_t)(previous_y + ((int32_t)y - previous_y) * (col - previous_x) / (x - previous_x));
                AddPoint(col, last_y);
                AddPoint(col, next_y);
                last_y = next_y;
            }
        }
        previous_x = x; previous_y = y;
    }
    wave.valid = true;
    return true;
}

void ScopeView_ClearWave(void) { if (!job.active) wave.valid = false; }

static const char *PhaseText(void)
{
    switch (job.status.phase)
    {
        case VIEW_POWER_WAIT: return "WAIT";
        case VIEW_READY:      return "READY";
        case VIEW_RUNNING:    return "RUN";
        case VIEW_HOLD:       return "HOLD";
        case VIEW_AUTOSET:    return "SET";
        case VIEW_ZERO:       return "ZERO";
        default:              return "ERR";
    }
}

static uint16_t Selected(ScopeField field) { return job.status.ui.selected == field ? COLOR_CYAN : COLOR_WHITE; }

static void RenderHeader(void)
{
    FillRect(0U, 0U, ILI9341_WIDTH, 20U, COLOR_PANEL);
    DrawText(6U, 2U, job.time_text, 1U, Selected(SCOPE_FIELD_TIME));
    DrawText(82U, 2U, job.vdiv_text, 1U, Selected(SCOPE_FIELD_VDIV));
    DrawText(164U, 2U, ScopeSettings_ModeName(job.status.settings.trigger.mode), 1U, COLOR_CYAN);
    DrawText(250U, 2U, PhaseText(), 1U, job.status.phase == VIEW_ERROR ? COLOR_AMBER : COLOR_CYAN);
    DrawText(6U, 11U, job.y_text, 1U, Selected(SCOPE_FIELD_Y));
    DrawText(90U, 11U, job.level_text, 1U, Selected(SCOPE_FIELD_LEVEL));
    DrawText(181U, 11U, ScopeSettings_EdgeName(job.status.settings.trigger.edge), 1U, Selected(SCOPE_FIELD_EDGE));
    DrawText(245U, 11U, job.rate_text, 1U, job.status.settings.rate_index == SCOPE_RATE_AUTO ? COLOR_MUTED : COLOR_CYAN);
}

static void RenderMenu(void)
{
    if (!job.status.ui.menu_open) return;
    static const char *const labels[SCOPE_MENU_COUNT] = {"触发模式", "采样率", "迟滞半宽", "恢复默认", "退出"};
    /* 增加一行，整个菜单仍处于可局部刷新的 300×160 波形区内。 */
    FillRect(36U, 25U, 248U, 150U, COLOR_AXIS);
    FillRect(38U, 27U, 244U, 146U, COLOR_PANEL);
    DrawLabel(48U, 33U, "设置", COLOR_CYAN);
    DrawText(89U, 36U, "F103 OSC", 1U, COLOR_MUTED);
    for (uint8_t i = 0U; i < SCOPE_MENU_COUNT; ++i)
    {
        uint16_t y = 51U + i * 20U;
        bool selected = (uint8_t)job.status.ui.menu_item == i;
        if (selected) FillRect(44U, y, 232U, 18U, job.status.ui.menu_edit ? COLOR_ACTIVE : COLOR_GRID);
        DrawText(50U, y + 5U, selected ? ">" : " ", 1U, COLOR_CYAN);
        DrawLabel(63U, y + 3U, labels[i], COLOR_WHITE);
        const char *value = "";
        if (i == (uint8_t)SCOPE_MENU_MODE) value = ScopeSettings_ModeName(job.status.settings.trigger.mode);
        if (i == (uint8_t)SCOPE_MENU_RATE) value = job.rate_option_text;
        if (i == (uint8_t)SCOPE_MENU_HYST) value = job.hyst_text;
        if (i == (uint8_t)SCOPE_MENU_DEFAULTS) value = "恢复";
        if (selected && job.status.ui.menu_edit) value = job.menu_value;
        DrawLabel(199U, y + 3U, value, selected ? COLOR_CYAN : COLOR_MUTED);
    }
    DrawLabel(48U, 153U, "短按确认 长按返回", COLOR_MUTED);
}

/* 校准确认与结果窗口位于波形区，和菜单一样使用现有的四行条带。 */
static void RenderZero(void)
{
    ScopeZeroViewPhase phase = job.status.zero_phase;
    if (phase == ZERO_VIEW_NONE) return;
    FillRect(36U, 28U, 248U, 144U, COLOR_AXIS);
    FillRect(38U, 30U, 244U, 140U, COLOR_PANEL);
    DrawLabel(48U, 39U, "零点校准", COLOR_CYAN);
    if (phase == ZERO_VIEW_CONFIRM)
    {
        DrawLabel(48U, 61U, "先断开 BNC 信号源", COLOR_AMBER);
        DrawLabel(48U, 82U, "VIN 短接 GND", COLOR_WHITE);
        DrawLabel(48U, 109U, "短按 ENC 确认", COLOR_CYAN);
        DrawLabel(48U, 135U, "长按 ENC 取消", COLOR_MUTED);
    }
    else if (phase == ZERO_VIEW_COLLECT)
    {
        DrawLabel(48U, 61U, "保持 VIN 短接", COLOR_WHITE);
        DrawLabel(48U, 85U, "正在采样", COLOR_CYAN);
        DrawText(119U, 84U, job.zero_progress, 2U, COLOR_CYAN);
        DrawLabel(48U, 135U, "长按 ENC 取消", COLOR_MUTED);
    }
    else if (phase == ZERO_VIEW_SAVE)
    {
        DrawLabel(48U, 61U, "已通过稳定检查", COLOR_WHITE);
        DrawText(48U, 86U, job.zero_codes, 2U, COLOR_CYAN);
        DrawLabel(48U, 127U, "保存中 请勿断电", COLOR_AMBER);
    }
    else if (phase == ZERO_VIEW_SUCCESS)
    {
        DrawLabel(48U, 61U, "校准成功 已保存", COLOR_CYAN);
        DrawText(48U, 86U, job.zero_codes, 2U, COLOR_WHITE);
        DrawLabel(48U, 111U, "移除短接", COLOR_WHITE);
        DrawLabel(48U, 135U, "短按 ENC 返回", COLOR_MUTED);
    }
    else
    {
        const char *reason;
        switch (job.status.zero_result)
        {
            case SCOPE_ZERO_RANGE: reason = "零点超界"; break;
            case SCOPE_ZERO_NOISE: reason = "波动过大"; break;
            case SCOPE_ZERO_DRIFT: reason = "均值漂移"; break;
            case SCOPE_ZERO_STORAGE: reason = "保存失败"; break;
            case SCOPE_ZERO_CAPTURE: reason = "采集故障"; break;
            default: reason = "数据无效"; break;
        }
        DrawLabel(48U, 61U, "校准失败", COLOR_AMBER);
        DrawLabel(48U, 82U, reason, COLOR_WHITE);
        DrawLabel(48U, 107U, "保留原值", COLOR_WHITE);
        DrawLabel(48U, 135U, job.status.afe_on ? "短按 ENC 返回" : "请复位", COLOR_MUTED);
    }
}

static void RenderPlot(void)
{
    for (uint16_t i = 0U; i <= 10U; ++i)
    {
        uint16_t x = i == 10U ? PLOT_X + PLOT_W - 1U : PLOT_X + 30U * i;
        FillRect(x, PLOT_Y, 1U, PLOT_H, (i == 0U || i == 10U) ? COLOR_AXIS : COLOR_GRID);
    }
    for (uint16_t i = 0U; i <= 8U; ++i)
    {
        uint16_t y = i == 8U ? PLOT_Y + PLOT_H - 1U : PLOT_Y + 20U * i;
        FillRect(PLOT_X, y, PLOT_W, 1U, (i == 0U || i == 8U) ? COLOR_AXIS : COLOR_GRID);
    }
    int16_t zero = YForMv(0, &job.status.settings);
    int16_t level = YForMv(job.status.settings.trigger.level_mv, &job.status.settings);
    if (zero >= (int16_t)PLOT_Y && zero < (int16_t)(PLOT_Y + PLOT_H))
        FillRect(PLOT_X, (uint16_t)zero, PLOT_W, 1U, COLOR_AXIS);
    if (level >= (int16_t)PLOT_Y && level < (int16_t)(PLOT_Y + PLOT_H))
        for (uint16_t x = 0U; x < PLOT_W; x += 8U) FillRect(PLOT_X + x, (uint16_t)level, 4U, 1U, COLOR_MARK);

    if (wave.valid)
    {
        if (wave.trigger_x >= 0)
            for (uint16_t y = 0U; y < PLOT_H; y += 8U) FillRect(PLOT_X + (uint16_t)wave.trigger_x, PLOT_Y + y, 1U, 4U, COLOR_MARK);
        /* 每条带只写相交的波形列，屏外的线段裁剪掉。 */
        uint16_t top = job.y + job.next_row;
        for (uint16_t x = 0U; x < PLOT_W; ++x)
        {
            int16_t lo = wave.low[x], hi = wave.high[x];
            if (lo > hi || hi < (int16_t)PLOT_Y || lo >= (int16_t)(PLOT_Y + PLOT_H)) continue;
            if (lo < (int16_t)PLOT_Y) lo = PLOT_Y;
            if (hi >= (int16_t)(PLOT_Y + PLOT_H)) hi = PLOT_Y + PLOT_H - 1U;
            if (hi < (int16_t)top || lo >= (int16_t)(top + job.rows)) continue;
            FillRect(PLOT_X + x, (uint16_t)lo, 1U, (uint16_t)(hi - lo + 1), COLOR_TRACE);
        }
    }
    else
    {
        FillRect(90U, 81U, 140U, 38U, COLOR_BG);
        DrawLabel(134U, 87U, "暂无波形", COLOR_WHITE);
        if (job.status.phase == VIEW_RUNNING) DrawLabel(134U, 104U, "等待触发", COLOR_MUTED);
        else if (job.status.phase == VIEW_AUTOSET) DrawLabel(134U, 104U, "自动设置", COLOR_MUTED);
        else DrawLabel(125U, 104U, "按 RUN 开始", COLOR_MUTED);
    }
    if (job.status.zero_phase != ZERO_VIEW_NONE) RenderZero();
    else RenderMenu();
}

static void RenderMeasure(void)
{
    FillRect(0U, MEAS_Y, ILI9341_WIDTH, FOOTER_Y - MEAS_Y, COLOR_PANEL);
    DrawText(6U, 182U, job.vpp_text, 1U, COLOR_TRACE);
    DrawText(113U, 182U, job.avg_text, 1U, COLOR_WHITE);
    DrawText(225U, 182U, job.freq_text, 1U, COLOR_CYAN);
    DrawText(6U, 192U, job.min_text, 1U, COLOR_MUTED);
    DrawText(113U, 192U, job.max_text, 1U, COLOR_MUTED);
    /* ZCAL 只代表零点已校准，不能冒充整个量程的增益校准。 */
    DrawText(225U, 192U, job.status.calibrated ? "CAL" : job.status.zero_calibrated ? "ZCAL" : "UNCAL", 1U,
             job.status.calibrated || job.status.zero_calibrated ? COLOR_CYAN : COLOR_AMBER);
    if (job.status.has_frame && job.status.measurement.clipped) DrawText(275U, 192U, "CLIP", 1U, COLOR_AMBER);
    DrawText(6U, 201U, job.frame_text, 1U, COLOR_MUTED);
}

static void DrawKeyBadge(uint16_t x, const char *label, uint8_t mask)
{
    bool held = (job.status.ui.held_keys & mask) != 0U;
    uint16_t length = (uint16_t)strlen(label);
    uint16_t text_x = x + (94U - (12U * length - 2U)) / 2U;
    FillRect(x, 209U, 94U, 19U, held ? COLOR_ACTIVE : COLOR_AXIS);
    DrawText(text_x, 211U, label, 2U, COLOR_WHITE);
}

static void RenderFooter(void)
{
    FillRect(0U, FOOTER_Y, ILI9341_WIDTH, ILI9341_HEIGHT - FOOTER_Y, COLOR_PANEL);
    DrawKeyBadge(10U, "ENC", INPUT_KEY_ENC);
    DrawKeyBadge(113U, "AUTO", INPUT_KEY_AUTO);
    DrawKeyBadge(216U, "RUN", INPUT_KEY_RUN);
    DrawLabel(10U, 228U, job.status.afe_on ? job.status.last_event : "前端关闭", COLOR_MUTED);
    DrawText(231U, 231U, job.overrun_text, 1U, job.status.overruns != 0U ? COLOR_AMBER : COLOR_MUTED);
}

static void RenderStrip(void)
{
    FillRect(0U, 0U, ILI9341_WIDTH, ILI9341_HEIGHT, COLOR_BG);
    uint16_t top = job.y + job.next_row;
    if (top < PLOT_Y) RenderHeader();
    else if (top < MEAS_Y) RenderPlot();
    else if (top < FOOTER_Y) RenderMeasure();
    else RenderFooter();
}

static void TimeText(char *out, size_t length, uint32_t us)
{
    if (us >= 1000U) (void)snprintf(out, length, "%luMS", (unsigned long)(us / 1000U));
    else (void)snprintf(out, length, "%luUS", (unsigned long)us);
}

static void FormatRateOption(char *out, size_t length, uint8_t option)
{
    if (option == SCOPE_RATE_AUTO) (void)snprintf(out, length, "自动");
    else (void)snprintf(out, length, "%luK", (unsigned long)(ScopeSettings_RateAt(option) / 1000U));
}

static void FormatStatus(const ScopeTimebase *tb)
{
    const ScopeViewStatus *s = &job.status;
    char short_time[16];
    TimeText(short_time, sizeof(short_time), tb->us_per_div);
    (void)snprintf(job.time_text, sizeof(job.time_text), "T:%s", short_time);
    uint16_t vdiv = ScopeSettings_Vdiv(s->settings.vdiv_index);
    if (vdiv >= 1000U) (void)snprintf(job.vdiv_text, sizeof(job.vdiv_text), "V:%uV", (unsigned)(vdiv / 1000U));
    else (void)snprintf(job.vdiv_text, sizeof(job.vdiv_text), "V:%uMV", (unsigned)vdiv);
    (void)snprintf(job.y_text, sizeof(job.y_text), "Y:%+ldMV", (long)s->settings.y_offset_mv);
    (void)snprintf(job.level_text, sizeof(job.level_text), "L:%+ldMV", (long)s->settings.trigger.level_mv);
    /* M = 手动锁定；HOLD 的旧帧采样率继续由底部 AT 表示。 */
    (void)snprintf(job.rate_text, sizeof(job.rate_text), "FS:%luK%s", (unsigned long)(tb->sample_rate_hz / 1000U),
        s->settings.rate_index == SCOPE_RATE_AUTO ? "" : " M");
    (void)snprintf(job.overrun_text, sizeof(job.overrun_text), "OVR:%lu", (unsigned long)s->overruns);
    (void)snprintf(job.hyst_text, sizeof(job.hyst_text), "%uMV", (unsigned)s->settings.trigger.hysteresis_mv);
    FormatRateOption(job.rate_option_text, sizeof(job.rate_option_text), s->settings.rate_index);
    if (s->ui.menu_item == SCOPE_MENU_MODE) (void)snprintf(job.menu_value, sizeof(job.menu_value), "%s", ScopeSettings_ModeName((ScopeTriggerMode)s->ui.edit_index));
    else if (s->ui.menu_item == SCOPE_MENU_RATE) FormatRateOption(job.menu_value, sizeof(job.menu_value), s->ui.edit_index);
    else if (s->ui.menu_item == SCOPE_MENU_HYST) (void)snprintf(job.menu_value, sizeof(job.menu_value), "%uMV", (unsigned)ScopeSettings_HystAt(s->ui.edit_index));
    else (void)snprintf(job.menu_value, sizeof(job.menu_value), "确认");
    (void)snprintf(job.zero_progress, sizeof(job.zero_progress), "%u/%u", (unsigned)s->zero_frames, (unsigned)SCOPE_ZERO_FRAME_COUNT);
    (void)snprintf(job.zero_codes, sizeof(job.zero_codes), "N0:%u>%u", (unsigned)s->zero_old_raw, (unsigned)s->zero_new_raw);

    if (!s->has_frame)
    {
        strcpy(job.vpp_text, "VPP:--"); strcpy(job.avg_text, "AVG:--"); strcpy(job.freq_text, "F:--");
        strcpy(job.min_text, "MIN:--"); strcpy(job.max_text, "MAX:--"); strcpy(job.frame_text, "NO FRAME");
        return;
    }
    (void)snprintf(job.vpp_text, sizeof(job.vpp_text), "VPP:%luMV", (unsigned long)s->measurement.vpp_mv);
    (void)snprintf(job.avg_text, sizeof(job.avg_text), "AVG:%+ldMV", (long)s->measurement.mean_mv);
    (void)snprintf(job.min_text, sizeof(job.min_text), "MIN:%+ldMV", (long)s->measurement.min_mv);
    (void)snprintf(job.max_text, sizeof(job.max_text), "MAX:%+ldMV", (long)s->measurement.max_mv);
    uint32_t f = s->measurement.frequency_mhz;
    if (!s->measurement.frequency_valid) strcpy(job.freq_text, "F:--");
    else if (f >= 1000000U) (void)snprintf(job.freq_text, sizeof(job.freq_text), "F:%lu.%03luK", (unsigned long)(f / 1000000U), (unsigned long)((f % 1000000U) / 1000U));
    else (void)snprintf(job.freq_text, sizeof(job.freq_text), "F:%lu.%luHZ", (unsigned long)(f / 1000U), (unsigned long)((f % 1000U) / 100U));
    TimeText(short_time, sizeof(short_time), s->frame_time_div_us);
    const char *reason = s->frame_reason == SCOPE_FRAME_TRIGGERED ? ScopeSettings_EdgeName(s->frame_edge) :
                         s->frame_reason == SCOPE_FRAME_AUTO_FREE ? "AUTO FREE" : "STOP FREE";
    (void)snprintf(job.frame_text, sizeof(job.frame_text), "AT:%s %luK %s L:%+ld", short_time,
        (unsigned long)(s->frame_rate_hz / 1000U), reason, (long)s->frame_level_mv);
}

static HAL_StatusTypeDef Fail(HAL_StatusTypeDef status)
{
    ILI9341_AbortWrite(); job.active = false; job.in_flight = false;
    return status == HAL_BUSY ? HAL_ERROR : status;
}

static HAL_StatusTypeDef BeginRegion(void)
{
    ViewRegion r = job.regions[job.region_index];
    HAL_StatusTypeDef status = ILI9341_BeginWrite(r.x, r.y, r.width, r.height);
    if (status != HAL_OK) return Fail(status);
    job.x = r.x; job.y = r.y; job.width = r.width; job.height = r.height; job.next_row = 0U;
    return HAL_OK;
}

static HAL_StatusTypeDef Begin(const ScopeViewStatus *status, uint8_t regions, bool full)
{
    ScopeTimebase tb;
    if (status == NULL || !ScopeSettings_ResolveTimebase(&status->settings, &tb)) return HAL_ERROR;
    if (job.active) return HAL_BUSY;
    job = (ViewJob){.active = true, .status = *status};
    job.status.last_event[sizeof(job.status.last_event) - 1U] = '\0';
    FormatStatus(&tb);
    if (full) job.regions[job.region_count++] = (ViewRegion){0U, 0U, ILI9341_WIDTH, ILI9341_HEIGHT};
    else
    {
        if ((regions & SCOPE_VIEW_HEADER) != 0U) job.regions[job.region_count++] = (ViewRegion){0U, 0U, ILI9341_WIDTH, PLOT_Y};
        if ((regions & SCOPE_VIEW_PLOT) != 0U) job.regions[job.region_count++] = (ViewRegion){PLOT_X, PLOT_Y, PLOT_W, PLOT_H};
        if ((regions & SCOPE_VIEW_MEAS) != 0U) job.regions[job.region_count++] = (ViewRegion){0U, MEAS_Y, ILI9341_WIDTH, FOOTER_Y - MEAS_Y};
        if ((regions & SCOPE_VIEW_FOOTER) != 0U) job.regions[job.region_count++] = (ViewRegion){0U, FOOTER_Y, ILI9341_WIDTH, ILI9341_HEIGHT - FOOTER_Y};
    }
    if (job.region_count == 0U) { job.active = false; return HAL_ERROR; }
    return BeginRegion();
}
HAL_StatusTypeDef ScopeView_BeginInitial(const ScopeViewStatus *status) { return Begin(status, SCOPE_VIEW_ALL, true); }
HAL_StatusTypeDef ScopeView_BeginUpdate(const ScopeViewStatus *status, uint8_t regions) { return Begin(status, regions, false); }

/* 一次提交一个四行条带；多个局部窗口使用同一固定状态快照。 */
HAL_StatusTypeDef ScopeView_Poll(void)
{
    if (!job.active) return HAL_OK;
    if (job.in_flight)
    {
        HAL_StatusTypeDef status = ILI9341_PollTransfer();
        if (status == HAL_BUSY) return HAL_BUSY;
        if (status != HAL_OK) return Fail(status);
        job.next_row += job.rows;
        job.in_flight = false;
    }
    if (job.next_row == job.height)
    {
        HAL_StatusTypeDef status = ILI9341_EndWrite();
        if (status != HAL_OK) return Fail(status);
        if (++job.region_index == job.region_count) { job.active = false; return HAL_OK; }
        status = BeginRegion();
        if (status != HAL_OK) return status;
    }
    job.rows = Min(STRIP_ROWS, job.height - job.next_row);
    RenderStrip();
    HAL_StatusTypeDef status = ILI9341_WritePixelsDMA(pixel_strip, (uint16_t)(job.width * job.rows * 2U));
    if (status != HAL_OK) return Fail(status);
    job.in_flight = true;
    return HAL_BUSY;
}
