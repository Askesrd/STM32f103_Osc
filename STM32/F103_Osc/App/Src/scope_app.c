/* 应用调度层：协调板级安全、输入、采集和显示。
   阶段 2 仅发起定长自检；采集活跃时不提交 LCD 绘制或串口文本。 */
#include "scope_app.h"
#include "board.h"
#include "input.h"
#include "ili9341.h"
#include "scope_view.h"
#include "scope_capture.h"
#include "spi.h"
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#define UART_LOG_TIMEOUT_MS 25U
#define HEARTBEAT_MS        2000U
#define AFE_POWER_WAIT_MS   500U
#define AFE_SETTLE_MS       20U
#define DEFAULT_RATE_INDEX  2U       /* 50 kSa/s。 */
#define WRAP_TEST_TARGET    (2U * ADC_ACQ_RING_COUNT + 1024U)

typedef enum
{
    DISPLAY_FAULT,
    DISPLAY_FIRST_FRAME,
    DISPLAY_IDLE,
    DISPLAY_STATUS_FRAME
} DisplayState;

typedef enum
{
    AFE_FAULT,
    AFE_POWER_WAIT, /* 校准成功，仍保持隔离，等待上电稳定。 */
    AFE_SETTLING,   /* PA6 已使能，再等待模拟信号建立。 */
    AFE_READY
} AfeState;

static struct
{
    bool input_ok;
    bool status_dirty;
    bool start_pending;            /* RUN 请求已受理，等 SPI 最后一条传输完成。 */
    bool capture_fault_reported;
    uint8_t rate_index;
    DisplayState display;
    AfeState afe;
    ScopeViewStatus view;          /* 仅应用修改；绘图模块复制数值与短字符串。 */
    uint32_t frame_started;
    uint32_t afe_started;
    uint32_t last_heartbeat;
    uint32_t uart_errors;
    uint32_t capture_errors;
    uint32_t continuity_errors;
} app;

/* 当前采集一旦启动，至少等到安全停采后才允许较慢的工作。 */
static bool IsCapturing(void)
{
    ScopeCaptureState state = ScopeCapture_GetState();
    return state == SCOPE_CAPTURE_COLLECTING || state == SCOPE_CAPTURE_STOPPING;
}

/* 短有界文本复制，供输入事件和状态机使用；本函数不触发屏幕传输。 */
static void SetEvent(const char *message)
{
    uint16_t i = 0U;
    while (i + 1U < sizeof(app.view.last_event) && message[i] != '\0')
    {
        app.view.last_event[i] = message[i];
        ++i;
    }
    app.view.last_event[i] = '\0';
    app.status_dirty = true;
}

/* 所有文本日志在未采集时发送，避免 HAL_UART_Transmit 阻塞 DMA 进度轮询。
   阶段 6 会进一步独立为 scope_protocol 的非阻塞接口。 */
static void Log(const char *format, ...)
{
    char message[160];
    va_list args;
    va_start(args, format);
    int length = vsnprintf(message, sizeof(message), format, args);
    va_end(args);
    if (length <= 0 || (unsigned int)length >= sizeof(message) ||
        HAL_UART_Transmit(&huart1, (const uint8_t *)message,
                          (uint16_t)length, UART_LOG_TIMEOUT_MS) != HAL_OK)
    {
        ++app.uart_errors;
    }
}

/* ADC/TIM/DMA 故障：隔离 AFE，保留正常 LCD 与输入以展示错误；不发布不可信的帧。 */
static void CaptureFault(const char *where)
{
    app.start_pending = false;
    Board_SetAfeEnabled(false);
    app.afe = AFE_FAULT;
    app.view.afe_on = false;
    app.view.frame_count = 0U;
    app.view.phase = VIEW_CAPTURE_ERROR;
    SetEvent("RESET TO RETRY");
    if (!app.capture_fault_reported)
    {
        uint32_t faults = AdcAcq_GetFaults();
        ++app.capture_errors;
        if ((faults & (ADC_ACQ_ERR_SEQUENCE | ADC_ACQ_ERR_PROGRESS)) != 0U)
            ++app.continuity_errors;
        app.capture_fault_reported = true;
        Log("CAPTURE ERROR %s cap=0x%lX adc=0x%lX faults=%lu continuity=%lu; AFE OFF\r\n",
            where, (unsigned long)ScopeCapture_GetFaults(), (unsigned long)faults,
            (unsigned long)app.capture_errors, (unsigned long)app.continuity_errors);
    }
}

/* LCD 故障时不再启动采集；撤销可能的冻结帧，并恢复整板安全电平。 */
static void DisplayFault(const char *where, HAL_StatusTypeDef status)
{
    if (IsCapturing() || ScopeCapture_GetState() == SCOPE_CAPTURE_FRAME_READY)
        ScopeCapture_Abort();
    Board_Safe();
    ILI9341_AbortWrite();
    app.display = DISPLAY_FAULT;
    app.afe = AFE_FAULT;
    app.start_pending = false;
    app.view.afe_on = false;
    app.view.phase = VIEW_CAPTURE_ERROR;
    app.view.frame_count = 0U;
    Log("LCD ERROR %s hal=%u; BL/OE safe, AFE OFF\r\n", where, (unsigned int)status);
}

/* main 完成 MX_*_Init 后调用一次。上电先隔离模拟通路、校准 ADC，再初始化 UI。 */
void ScopeApp_Init(void)
{
    Board_Safe();
    app.afe_started = HAL_GetTick();
    app.rate_index = DEFAULT_RATE_INDEX;
    app.view.rate_hz = AdcAcq_RateAt(app.rate_index);
    app.view.phase = VIEW_CAPTURE_WAIT;
    SetEvent("POWER WAIT");
    Log("\r\nBOOT F103_Osc stage2; AFE=OFF ADC=OFF SYSCLK=%lu\r\n",
        (unsigned long)HAL_RCC_GetSysClockFreq());

    if (ScopeCapture_Init() == HAL_OK)
    {
        app.afe = AFE_POWER_WAIT;
        Log("ADC CAL OK; ADC OFF; TIM3 TRGO DMA1 CH1 4096 x 16bit\r\n");
    }
    else CaptureFault("init/calibration");

    Board_PrepareLcd();
    HAL_StatusTypeDef lcd_status = ILI9341_Init(&hspi1);
    if (lcd_status != HAL_OK) DisplayFault("init", lcd_status);

    HAL_StatusTypeDef input_status = Input_Init();
    app.input_ok = input_status == HAL_OK;
    if (!app.input_ok)
    {
        Board_Safe();
        ILI9341_AbortWrite();
        app.display = DISPLAY_FAULT;
        app.afe = AFE_FAULT;
        Log("INPUT ERROR TIM4 start hal=%u; AFE OFF\r\n", (unsigned int)input_status);
        return;
    }
    app.view.held_keys = Input_HeldKeys();
    Log("INPUT OK; ENC selects RATE/TEST; RUN captures; AUTO reserved\r\n");

    if (lcd_status == HAL_OK)
    {
        app.frame_started = HAL_GetTick();
        HAL_StatusTypeDef status = ScopeView_BeginInitial(&app.view);
        if (status == HAL_OK)
        {
            app.display = DISPLAY_FIRST_FRAME;
            app.status_dirty = false;
        }
        else DisplayFault("first window", status);
    }
    app.last_heartbeat = HAL_GetTick();
}

/* 安全上电状态机：至少等待 500 ms，并在 AFE 接通后等待 20 ms 才允许布防。 */
static void PollAfe(uint32_t now)
{
    if (app.afe == AFE_POWER_WAIT && app.display != DISPLAY_FAULT &&
        app.display != DISPLAY_FIRST_FRAME && (uint32_t)(now - app.afe_started) >= AFE_POWER_WAIT_MS)
    {
        Board_SetAfeEnabled(true);
        app.view.afe_on = true;
        app.afe_started = HAL_GetTick();
        app.afe = AFE_SETTLING;
        SetEvent("AFE SETTLING");
    }
    else if (app.afe == AFE_SETTLING && (uint32_t)(now - app.afe_started) >= AFE_SETTLE_MS)
    {
        app.afe = AFE_READY;
        app.view.phase = VIEW_CAPTURE_READY;
        SetEvent("RUN TO CAPTURE");
        Log("STAGE2 READY; AFE ON settled; ADC idle; defaults 50 kSa/s NORMAL\r\n");
    }
}

/* 对冻结的同一组样本计算自检 raw 统计；绝不在 DMA 正写环时遍历数组。
   后续校准、频率等产品测量会归入 scope_measure，本阶段暂不推算输入电压。 */
static void ReportFrame(bool report)
{
    const ScopeFrame *frame = ScopeCapture_GetFrame();
    const ScopeCaptureStats *stats = ScopeCapture_GetStats();
    if (frame == NULL || stats == NULL || frame->count != SCOPE_FRAME_SAMPLE_COUNT)
    {
        ScopeCapture_Abort();
        CaptureFault("invalid frame");
        return;
    }

    uint32_t sum = 0U;
    uint16_t min = 4095U;
    uint16_t max = 0U;
    for (uint16_t i = 0U; i < frame->count; ++i)
    {
        uint16_t raw = ScopeFrame_GetSample(frame, i);
        if (raw > 4095U)
        {
            ScopeCapture_Abort();
            CaptureFault("raw out of range");
            return;
        }
        sum += raw;
        if (raw < min) min = raw;
        if (raw > max) max = raw;
    }
    app.view.frame_count = frame->count;
    app.view.frame_avg = (uint16_t)((sum + frame->count / 2U) / frame->count);
    app.view.frame_rate_hz = frame->sample_rate_hz;
    app.view.phase = VIEW_CAPTURE_HOLD;
    SetEvent(frame->reason == SCOPE_FRAME_STOP_FREE ? "STOP FREE" : "FRAME FROZEN");
    if (!report) return;

    /* 阶段 2 最多采 10 秒，写入数范围内可安全转成 32 位以适配 nano printf。
       逻辑写入位置及帧元数据本身仍为 64 位，以支持之后的长期等待。 */
    uint32_t written = (uint32_t)stats->progress.written;
    uint32_t observed = stats->timing_valid ? (uint32_t)((uint64_t)written * 1000000U / stats->elapsed_us) : 0U;
    Log("FRAME id=%lu reason=%s fs=%lu target=%lu written=%lu ht=%lu tc=%lu\r\n",
        (unsigned long)frame->sequence, frame->reason == SCOPE_FRAME_FREE ? "FREE" : "STOP/FREE",
        (unsigned long)frame->sample_rate_hz, (unsigned long)stats->target_samples,
        (unsigned long)written, (unsigned long)((stats->progress.half_events + 1U) / 2U),
        (unsigned long)(stats->progress.half_events / 2U));
    Log("DATA n=%u first=%lu start=%u next=%u min=%u max=%u avg=%u\r\n",
        (unsigned int)frame->count, (unsigned long)frame->first_sample,
        (unsigned int)frame->start_index, (unsigned int)stats->progress.next_index,
        (unsigned int)min, (unsigned int)max, (unsigned int)app.view.frame_avg);
    Log("TIMING valid=%u elapsed_us=%lu measured_sps=%lu wraps=%lu continuity=%lu\r\n",
        (unsigned int)stats->timing_valid, (unsigned long)stats->elapsed_us, (unsigned long)observed,
        (unsigned long)(written / ADC_ACQ_RING_COUNT), (unsigned long)app.continuity_errors);
}

/* ScopeCapture_Poll 每一轮优先推进，状态进入 FRAME_READY 的那轮才报告一次新帧。 */
static void PollCapture(void)
{
    ScopeCaptureState before = ScopeCapture_GetState();
    ScopeCapture_Poll();
    ScopeCaptureState after = ScopeCapture_GetState();
    if (after == SCOPE_CAPTURE_FRAME_READY && before != after) ReportFrame(true);
    else if (after == SCOPE_CAPTURE_ERROR && !app.capture_fault_reported) CaptureFault("poll");
}

/* RUN 短按：发起一次新的定长采集，或在慢档/WRAP 采集期间尽快冻结。 */
static void OnRun(void)
{
    if (app.afe != AFE_READY || app.display == DISPLAY_FAULT)
    {
        SetEvent(app.afe == AFE_FAULT ? "RESET TO RETRY" : "WAIT AFE");
        return;
    }
    if (IsCapturing())
    {
        ScopeCapture_RequestStop();
        SetEvent("STOP REQUEST");
        return;
    }
    if (app.start_pending)
    {
        /* DMA 尚未启动，再短按可取消。旧帧还未释放时继续保持。 */
        app.start_pending = false;
        if (ScopeCapture_GetState() == SCOPE_CAPTURE_FRAME_READY) ReportFrame(false);
        else app.view.phase = VIEW_CAPTURE_READY;
        if (app.afe == AFE_READY) SetEvent("ARM CANCELLED");
        return;
    }

    app.start_pending = true;
    app.view.phase = VIEW_CAPTURE_ARM;
    app.view.frame_count = 0U;
    SetEvent("ARM");
}

/* 将已消抖的输入事件翻译成临时自检参数。正式五参数循环/菜单在 Stage 5 接入。
   采集中仍可轮询 RUN，但冻结参数，不打印每次旋钮/按键事件（避免串口干扰采样）。 */
static void ProcessInput(const InputEvents *events)
{
    if (app.view.held_keys != events->held)
    {
        app.view.held_keys = events->held;
        app.status_dirty = true;
    }

    bool settings_allowed = !IsCapturing() && !app.start_pending && app.afe != AFE_FAULT;
    if (settings_allowed && events->encoder_steps != 0)
    {
        if (app.view.test_selected)
        {
            /* 两档选择夹在两端，不循环；正向为 WRAP，反向为 NORMAL。 */
            app.view.wrap_test = events->encoder_steps > 0;
            SetEvent(app.view.wrap_test ? "WRAP TEST" : "NORMAL TEST");
        }
        else
        {
            int64_t index = (int64_t)app.rate_index + events->encoder_steps;
            if (index < 0) index = 0;
            if (index >= ADC_ACQ_RATE_COUNT) index = ADC_ACQ_RATE_COUNT - 1U;
            app.rate_index = (uint8_t)index;
            app.view.rate_hz = AdcAcq_RateAt(app.rate_index);
            SetEvent("RATE CHANGE");
        }
    }
    if (settings_allowed && (events->short_press & INPUT_KEY_ENC) != 0U)
    {
        app.view.test_selected = !app.view.test_selected;
        SetEvent(app.view.test_selected ? "SELECT TEST" : "SELECT RATE");
    }

    if (!IsCapturing() && !app.start_pending && app.afe != AFE_FAULT)
    {
        if ((events->long_press & INPUT_KEY_ENC) != 0U) SetEvent("MENU LATER");
        if (((events->short_press | events->long_press) & INPUT_KEY_AUTO) != 0U) SetEvent("AUTO LATER");
        if ((events->long_press & INPUT_KEY_RUN) != 0U) SetEvent("RUN LONG RESERVED");
    }
    if ((events->short_press & INPUT_KEY_RUN) != 0U) OnRun();
}

/* 显示任务一次只推进一小段；与采集互斥。第一次完整发送后才点亮背光。 */
static void PollDisplay(void)
{
    if (app.display == DISPLAY_FIRST_FRAME || app.display == DISPLAY_STATUS_FRAME)
    {
        HAL_StatusTypeDef status = ScopeView_Poll();
        if (status == HAL_BUSY) return;
        if (status != HAL_OK)
        {
            DisplayFault("pixel DMA", status);
            return;
        }
        if (app.display == DISPLAY_FIRST_FRAME)
        {
            Board_SetBacklight(true);
            Log("LCD first frame sent in %lu ms; MADCTL=68 SPI=9MHz\r\n",
                (unsigned long)(HAL_GetTick() - app.frame_started));
        }
        app.display = DISPLAY_IDLE;
    }

    if (app.display == DISPLAY_IDLE && app.status_dirty)
    {
        HAL_StatusTypeDef status = ScopeView_BeginStatus(&app.view);
        if (status != HAL_OK)
        {
            DisplayFault("status window", status);
            return;
        }
        app.display = DISPLAY_STATUS_FRAME;
        app.status_dirty = false;
    }
}

/* 先给用户送出 ARM 状态，并确认所有 SPI DMA 已完成。接下来先释放旧帧，
   再打印一次 ARM 日志，然后才能让 ADC DMA 接管缓冲。 */
static bool TryStartCapture(void)
{
    if (!app.start_pending || app.afe != AFE_READY || app.display != DISPLAY_IDLE || app.status_dirty)
        return false;

    app.start_pending = false;
    if (ScopeCapture_GetState() == SCOPE_CAPTURE_FRAME_READY && ScopeCapture_Release() != HAL_OK)
    {
        CaptureFault("release");
        return false;
    }
    uint32_t target = app.view.wrap_test ? WRAP_TEST_TARGET : SCOPE_FRAME_SAMPLE_COUNT;
    Log("ARM fs=%lu mode=%s target=%lu\r\n", (unsigned long)app.view.rate_hz,
        app.view.wrap_test ? "WRAP" : "NORMAL", (unsigned long)target);
    if (ScopeCapture_Arm(app.view.rate_hz, target) != HAL_OK)
    {
        ScopeCapture_Abort();
        CaptureFault("arm");
        return false;
    }
    return true;
}

static void Heartbeat(uint32_t now)
{
    if ((uint32_t)(now - app.last_heartbeat) < HEARTBEAT_MS) return;
    app.last_heartbeat = now;
    const char *afe = app.afe == AFE_READY ? "READY" : app.afe == AFE_FAULT ? "OFF" : "WAIT";
    const char *adc = ScopeCapture_GetState() == SCOPE_CAPTURE_FRAME_READY ? "HOLD" :
                      ScopeCapture_GetState() == SCOPE_CAPTURE_ERROR ? "ERR" : "IDLE";
    Log("STAGE2 AFE=%s ADC=%s fs=%lu mode=%s n=%u cap_err=%lu continuity=%lu uart_err=%lu\r\n",
        afe, adc, (unsigned long)app.view.rate_hz, app.view.wrap_test ? "WRAP" : "NORMAL",
        (unsigned int)app.view.frame_count, (unsigned long)app.capture_errors,
        (unsigned long)app.continuity_errors, (unsigned long)app.uart_errors);
}

/* 裸机主循环：活跃采集路径只推进采集和输入，停采/冻结后才允许显示与日志。
   这也为后续 500 kSa/s 的逐批触发检测预留了主循环时间。 */
void ScopeApp_Poll(void)
{
    PollCapture();
    uint32_t now = HAL_GetTick();
    InputEvents events;
    if (app.input_ok && Input_Poll(now, &events)) ProcessInput(&events);

    if (IsCapturing()) return;
    PollAfe(now);
    PollDisplay();
    if (TryStartCapture()) return;
    Heartbeat(HAL_GetTick());
}
