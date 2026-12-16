/* 阶段 5 整机调度：ADC 采集与显示/诊断互斥，单帧所有权明确。
   输入、菜单、自动设置均通过请求及非阻塞采集状态机实现。 */
#include "scope_app.h"
#include "board.h"
#include "input.h"
#include "ili9341.h"
#include "scope_view.h"
#include "scope_capture.h"
#include "scope_autoset.h"
#include "scope_zero.h"
#include "scope_cal_flash.h"
#include "spi.h"
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define AFE_POWER_WAIT_MS 500U
#define AFE_SETTLE_MS 20U
#define HEARTBEAT_MS 2000U
#define LOG_TIMEOUT_MS 30U
#define DROP_LIMIT 3U

typedef enum { DISPLAY_FAULT, DISPLAY_FIRST, DISPLAY_IDLE, DISPLAY_UPDATE } DisplayState;
typedef enum { AFE_FAULT, AFE_POWER_WAIT, AFE_SETTLING, AFE_READY } AfeState;

static struct
{
    bool input_ok;
    bool run_requested;  /* 用户希望持续布防，与当下 ADC 是否正在采样分开。 */
    bool autoset_active;
    bool resume_before_autoset;
    bool rebuild_wave;
    bool capture_fault_reported;
    bool zero_prompt_shown;   /* 必须先实际显示确认窗口，再接受新的 ENC 按压。 */
    bool zero_confirm_pressed;
    uint8_t dirty;
    uint8_t display_regions;
    uint8_t consecutive_drops;
    DisplayState display;
    ScopeZeroViewPhase display_zero_phase; /* 正在进行的绘图任务所使用的校准阶段。 */
    AfeState afe;
    ScopeViewStatus view; /* 主界面设置和 UI 的唯一可变模型。 */
    ScopeCalibration calibration;
    ScopeAutoSet autoset;
    ScopeZeroCal zero;
    uint32_t display_started;
    uint32_t afe_started;
    uint32_t last_heartbeat;
    uint32_t last_frame_tick;
    uint32_t last_draw_ms;
    uint32_t uart_errors;
    uint32_t capture_errors;
    uint32_t seen_overruns;
} app;

/* 所有菜单/状态提示均为短 UTF-8 字符串，只在状态变化时置脏，不逐帧重画按钮。 */
static void SetEvent(const char *message)
{
    size_t n = strlen(message);
    if (n >= sizeof(app.view.last_event)) n = sizeof(app.view.last_event) - 1U;
    if (strlen(app.view.last_event) == n && memcmp(app.view.last_event, message, n) == 0) return;
    memcpy(app.view.last_event, message, n);
    app.view.last_event[n] = '\0';
    app.dirty |= SCOPE_VIEW_FOOTER;
}

static void Log(const char *format, ...)
{
    /* 只在 ADC 已停止时调用；长度/阻塞时间有上限，阶段 6 再接非阻塞协议。 */
    char line[208];
    va_list args;
    va_start(args, format);
    int length = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    if (length <= 0 || (unsigned)length >= sizeof(line) ||
        HAL_UART_Transmit(&huart1, (const uint8_t *)line, (uint16_t)length, LOG_TIMEOUT_MS) != HAL_OK)
        ++app.uart_errors;
}

/* nano printf 不依赖 %llu；Normal 可能长时间等待，逻辑点数不能截成 32 位。 */
static const char *U64(uint64_t value, char buffer[21])
{
    char *p = buffer + 20;
    *p = '\0';
    do { *--p = (char)('0' + value % 10U); value /= 10U; } while (value != 0U);
    return p;
}

static void RefreshPhase(void)
{
    ScopeViewPhase phase;
    if (app.afe == AFE_FAULT) phase = VIEW_ERROR;
    else if (app.afe != AFE_READY) phase = VIEW_POWER_WAIT;
    else if (app.view.zero_phase != ZERO_VIEW_NONE) phase = VIEW_ZERO;
    else if (app.autoset_active) phase = VIEW_AUTOSET;
    else if (app.run_requested && !app.view.ui.menu_open) phase = VIEW_RUNNING;
    else phase = app.view.has_frame ? VIEW_HOLD : VIEW_READY;
    if (phase != app.view.phase)
    {
        app.view.phase = phase;
        app.dirty |= SCOPE_VIEW_HEADER;
        if (!app.view.has_frame) app.dirty |= SCOPE_VIEW_PLOT;
    }
}

static void CaptureFault(const char *where)
{
    if (ScopeCapture_IsActive()) ScopeCapture_Abort();
    app.run_requested = false;
    app.autoset_active = false;
    if (app.view.zero_phase != ZERO_VIEW_NONE)
    {
        app.view.zero_phase = ZERO_VIEW_FAILED;
        app.view.zero_result = SCOPE_ZERO_CAPTURE;
    }
    Board_SetAfeEnabled(false);
    app.afe = AFE_FAULT;
    app.view.afe_on = false;
    app.view.has_frame = false;
    app.rebuild_wave = true;
    app.dirty |= SCOPE_VIEW_ALL;
    RefreshPhase();
    SetEvent("采集故障");
    if (!app.capture_fault_reported)
    {
        ++app.capture_errors;
        app.capture_fault_reported = true;
        Log("CAPTURE ERROR %s cap=0x%lX adc=0x%lX faults=%lu; AFE OFF\r\n", where,
            (unsigned long)ScopeCapture_GetFaults(), (unsigned long)AdcAcq_GetFaults(), (unsigned long)app.capture_errors);
    }
}

static void DisplayFault(const char *where, HAL_StatusTypeDef status)
{
    if (ScopeCapture_IsActive() || ScopeCapture_GetState() == SCOPE_CAPTURE_FRAME_READY) ScopeCapture_Abort();
    Board_Safe();
    ILI9341_AbortWrite();
    app.display = DISPLAY_FAULT;
    app.afe = AFE_FAULT;
    app.run_requested = false;
    app.autoset_active = false;
    app.view.afe_on = false;
    Log("LCD ERROR %s hal=%u; AFE OFF\r\n", where, (unsigned)status);
}

void ScopeApp_Init(void)
{
    Board_Safe();
    app.afe_started = HAL_GetTick();
    ScopeSettings_Default(&app.view.settings);
    ScopeUi_Init(&app.view.ui);
    app.calibration = ScopeCalibration_Nominal();
    uint16_t stored_zero;
    if (ScopeCalFlash_Load(&stored_zero) && ScopeZero_IsPlausible(stored_zero))
    {
        app.calibration.zero_raw = stored_zero;
        app.calibration.zero_calibrated = true;
    }
    app.view.calibrated = app.calibration.calibrated;
    app.view.zero_calibrated = app.calibration.zero_calibrated;
    SetEvent("电源等待");
    Log("\r\nBOOT F103_Osc stage5-zero; AFE=OFF ADC=OFF SYSCLK=%lu\r\n", (unsigned long)HAL_RCC_GetSysClockFreq());
    Log("ZERO LOAD source=%s n0=%u gain_uv=%lu\r\n", app.calibration.zero_calibrated ? "FLASH" : "NOMINAL",
        (unsigned)app.calibration.zero_raw, (unsigned long)app.calibration.uv_per_code);
    if (ScopeCapture_Init() == HAL_OK)
    {
        app.afe = AFE_POWER_WAIT;
        Log("ADC CAL OK; ring=4096 frame=2048 pre=512; external gain nominal\r\n");
    }
    else CaptureFault("init");
    Board_PrepareLcd();
    HAL_StatusTypeDef lcd = ILI9341_Init(&hspi1);
    if (lcd != HAL_OK) DisplayFault("init", lcd);
    HAL_StatusTypeDef input = Input_Init();
    app.input_ok = input == HAL_OK;
    if (!app.input_ok)
    {
        Board_Safe(); ILI9341_AbortWrite(); app.display = DISPLAY_FAULT; app.afe = AFE_FAULT;
        Log("INPUT ERROR hal=%u; AFE OFF\r\n", (unsigned)input); return;
    }
    app.view.ui.held_keys = Input_HeldKeys();
    RefreshPhase();
    if (lcd == HAL_OK)
    {
        app.display_started = HAL_GetTick();
        HAL_StatusTypeDef status = ScopeView_BeginInitial(&app.view);
        if (status == HAL_OK) { app.display = DISPLAY_FIRST; app.dirty = 0U; }
        else DisplayFault("first window", status);
    }
    app.last_heartbeat = HAL_GetTick();
}

static void PollAfe(uint32_t now)
{
    if (app.afe == AFE_POWER_WAIT && app.display != DISPLAY_FAULT && app.display != DISPLAY_FIRST &&
        (uint32_t)(now - app.afe_started) >= AFE_POWER_WAIT_MS)
    {
        Board_SetAfeEnabled(true); app.view.afe_on = true;
        app.afe_started = HAL_GetTick(); app.afe = AFE_SETTLING;
        SetEvent("前端稳定");
    }
    else if (app.afe == AFE_SETTLING && (uint32_t)(now - app.afe_started) >= AFE_SETTLE_MS)
    {
        app.afe = AFE_READY;
        SetEvent("准备就绪"); RefreshPhase();
        Log("STAGE5 READY; RUN start/stop long zero, AUTO autoset, ENC select/edit long menu\r\n");
    }
}

static const char *ReasonName(ScopeFrameReason reason)
{
    switch (reason)
    {
        case SCOPE_FRAME_TRIGGERED: return "TRIGGER";
        case SCOPE_FRAME_AUTO_FREE: return "AUTO/FREE";
        case SCOPE_FRAME_STOP_FREE: return "STOP/FREE";
        default: return "PROBE";
    }
}

static void LogFrame(const ScopeFrame *frame, const ScopeCaptureStats *stats, const ScopeMeasurements *m)
{
    char written[21], first[21], target[21], scanned[21];
    unsigned trigger_index = frame->trigger_index;
    uint32_t epochs = stats->progress.half_events;
    uint32_t observed = stats->timing_valid ? (uint32_t)(stats->progress.written * 1000000ULL / stats->elapsed_us) : 0U;
    uint32_t now = HAL_GetTick();
    uint32_t frame_interval = app.last_frame_tick == 0U ? 0U : now - app.last_frame_tick;
    app.last_frame_tick = now;
    Log("FRAME id=%lu reason=%s mode=%s fs=%lu t_us=%lu n=%u trig=%u written=%s first=%s start=%u next=%u\r\n",
        (unsigned long)frame->sequence, ReasonName(frame->reason), ScopeSettings_ModeName(frame->trigger.mode),
        (unsigned long)frame->sample_rate_hz, (unsigned long)frame->time_div_us, (unsigned)frame->count, trigger_index,
        U64(stats->progress.written, written), U64(frame->first_sample, first), (unsigned)frame->start_index, (unsigned)stats->progress.next_index);
    if (frame->reason == SCOPE_FRAME_TRIGGERED)
        Log("TRIG edge=%s level_mv=%ld lo=%u hi=%u prev=%u at=%u pre=512 post=1535 target=%s\r\n",
            ScopeSettings_EdgeName(frame->trigger.edge), (long)frame->trigger.level_mv, (unsigned)frame->band.low,
            (unsigned)frame->band.high, (unsigned)ScopeFrame_GetSample(frame, SCOPE_PRETRIGGER_COUNT - 1U),
            (unsigned)ScopeFrame_GetSample(frame, SCOPE_PRETRIGGER_COUNT), U64(stats->target_written, target));
    Log("MEAS vmin_mv=%ld vmax_mv=%ld vpp_mv=%lu avg_mv=%ld f_mhz=%lu valid=%u cycles=%u raw=%u/%u/%u ovr=%u n0=%u %s\r\n",
        (long)m->min_mv, (long)m->max_mv, (unsigned long)m->vpp_mv, (long)m->mean_mv,
        (unsigned long)m->frequency_mhz, (unsigned)m->frequency_valid, (unsigned)m->periods,
        (unsigned)m->raw_min, (unsigned)m->raw_mean, (unsigned)m->raw_max, (unsigned)m->clipped,
        (unsigned)frame->calibration.zero_raw,
        frame->calibration.calibrated ? "CAL" : frame->calibration.zero_calibrated ? "ZCAL" : "UNCAL");
    Log("TIMING valid=%u us=%lu sps=%lu ht=%lu tc=%lu scanned=%s lag=%lu retry=%lu overrun=%lu draw_ms=%lu period_ms=%lu\r\n",
        (unsigned)stats->timing_valid, (unsigned long)stats->elapsed_us, (unsigned long)observed,
        (unsigned long)(epochs / 2U + (epochs & 1U)), (unsigned long)(epochs / 2U), U64(stats->scanned, scanned),
        (unsigned long)stats->peak_backlog, (unsigned long)stats->scan_retries, (unsigned long)ScopeCapture_GetDiagnostics()->overruns,
        (unsigned long)app.last_draw_ms, (unsigned long)frame_interval);
}

static void ZeroFailed(ScopeZeroResult result)
{
    app.view.zero_phase = ZERO_VIEW_FAILED;
    app.view.zero_result = result;
    app.run_requested = false;
    app.dirty |= SCOPE_VIEW_ALL;
    SetEvent("校准失败");
    RefreshPhase();
    Log("ZERO FAIL reason=%s kept=%u\r\n", ScopeZero_ResultName(result), (unsigned)app.calibration.zero_raw);
}

/* 探测帧只统计 raw，不用旧零码计算校准结果，也不当成普通显示帧。 */
static void ReportZeroProbe(const ScopeFrame *frame)
{
    ScopeZeroResult result = ScopeZero_Accept(&app.zero, frame);
    Log("ZERO FRAME accepted=%u/%u raw=%u/%u/%u result=%s\r\n",
        (unsigned)app.zero.frames, (unsigned)SCOPE_ZERO_FRAME_COUNT,
        (unsigned)app.zero.last_min, (unsigned)app.zero.last_mean, (unsigned)app.zero.last_max,
        ScopeZero_ResultName(result));
    if (ScopeCapture_Release() != HAL_OK) { CaptureFault("zero release"); return; }
    app.view.zero_frames = app.zero.frames;
    app.dirty |= SCOPE_VIEW_PLOT;
    if (result == SCOPE_ZERO_MORE) return;
    if (result != SCOPE_ZERO_DONE) { ZeroFailed(result); return; }
    /* 先结束采集，再交给主循环保存；此轮输入仍有机会取消，而不是回调里直接擦写。 */
    app.view.zero_new_raw = app.zero.zero_raw;
    app.view.zero_phase = ZERO_VIEW_SAVE;
    SetEvent("保存零点");
}

static void ReportFrame(void)
{
    const ScopeFrame *frame = ScopeCapture_GetFrame();
    const ScopeCaptureStats *stats = ScopeCapture_GetStats();
    ScopeMeasurements result;
    if (frame == NULL || stats == NULL)
    { ScopeCapture_Abort(); CaptureFault("frame"); return; }
    app.consecutive_drops = 0U;
    if (app.view.zero_phase == ZERO_VIEW_COLLECT && frame->reason == SCOPE_FRAME_PROBE)
    { ReportZeroProbe(frame); return; }
    if (!ScopeMeasure_Compute(frame, &result))
    { ScopeCapture_Abort(); CaptureFault("frame/measure"); return; }
    if (frame->reason == SCOPE_FRAME_PROBE)
    {
        if (app.autoset_active)
        {
            Log("PROBE fs=%lu vpp_mv=%lu f_mhz=%lu valid=%u\r\n", (unsigned long)frame->sample_rate_hz,
                (unsigned long)result.vpp_mv, (unsigned long)result.frequency_mhz, (unsigned)result.frequency_valid);
            bool done = ScopeAutoSet_Accept(&app.autoset, &result, &app.view.settings);
            if (done)
            {
                ScopeTimebase tb;
                if (!ScopeSettings_ResolveTimebase(&app.view.settings, &tb))
                { ScopeCapture_Abort(); CaptureFault("autoset timebase"); return; }
                app.autoset_active = false; app.run_requested = true;
                app.view.has_frame = false; app.rebuild_wave = true; app.dirty |= SCOPE_VIEW_ALL;
                SetEvent("设置完成");
                Log("AUTOSET DONE time_us=%lu fs=%lu fs_policy=%s vdiv_mv=%u y_mv=%ld level_mv=%ld hyst_mv=%u mode=AUTO\r\n",
                    (unsigned long)tb.us_per_div, (unsigned long)tb.sample_rate_hz,
                    app.view.settings.rate_index == SCOPE_RATE_AUTO ? "AUTO" : "FIXED",
                    (unsigned)ScopeSettings_Vdiv(app.view.settings.vdiv_index), (long)app.view.settings.y_offset_mv,
                    (long)app.view.settings.trigger.level_mv, (unsigned)app.view.settings.trigger.hysteresis_mv);
            }
        }
        /* 探测帧只是 Auto Set 中间数据，不当成真正的触发结果。 */
        if (ScopeCapture_Release() != HAL_OK) CaptureFault("probe release");
        RefreshPhase();
        return;
    }

    app.view.measurement = result;
    app.view.frame_sequence = frame->sequence;
    app.view.frame_rate_hz = frame->sample_rate_hz;
    app.view.frame_time_div_us = frame->time_div_us;
    app.view.frame_reason = frame->reason;
    app.view.frame_edge = frame->trigger.edge;
    app.view.frame_level_mv = frame->trigger.level_mv;
    app.view.calibrated = frame->calibration.calibrated;
    app.view.zero_calibrated = frame->calibration.zero_calibrated;
    app.view.has_frame = true;
    app.rebuild_wave = true;
    app.dirty |= SCOPE_VIEW_PLOT | SCOPE_VIEW_MEAS;
    if (frame->trigger.mode == SCOPE_MODE_SINGLE && frame->reason == SCOPE_FRAME_TRIGGERED) app.run_requested = false;
    SetEvent(frame->reason == SCOPE_FRAME_TRIGGERED ? "已触发" : frame->reason == SCOPE_FRAME_AUTO_FREE ? "自动帧" : "停止帧");
    RefreshPhase();
    LogFrame(frame, stats, &result);
}

static void PollCapture(void)
{
    ScopeCaptureState before = ScopeCapture_GetState();
    ScopeCapture_Poll();
    ScopeCaptureState after = ScopeCapture_GetState();
    if (after == SCOPE_CAPTURE_ERROR && !app.capture_fault_reported) { CaptureFault("poll"); return; }
    if (after == SCOPE_CAPTURE_FRAME_READY && before != after) ReportFrame();

    /* 覆盖丢帧时只在硬件安全停稳后记录/重启；连续三次则暂停，避免无休止错误循环。 */
    if (!ScopeCapture_IsActive())
    {
        const ScopeCaptureDiagnostics *diag = ScopeCapture_GetDiagnostics();
        if (diag->overruns != app.seen_overruns)
        {
            app.seen_overruns = diag->overruns;
            app.view.overruns = diag->overruns;
            app.dirty |= SCOPE_VIEW_FOOTER;
            ++app.consecutive_drops;
            Log("DROP overrun=%lu continuity=%lu last_adc=0x%lX consecutive=%u\r\n", (unsigned long)diag->overruns,
                (unsigned long)diag->continuity_losses, (unsigned long)diag->last_adc_faults, (unsigned)app.consecutive_drops);
            if (app.view.zero_phase == ZERO_VIEW_COLLECT)
            {
                ZeroFailed(SCOPE_ZERO_CAPTURE);
            }
            else if (app.consecutive_drops >= DROP_LIMIT)
            {
                app.run_requested = false; app.autoset_active = false; SetEvent("溢出停止");
            }
            else SetEvent("丢帧重试");
            RefreshPhase();
        }
    }
}

static void CancelAutoSet(bool resume)
{
    if (!app.autoset_active) return;
    app.autoset_active = false;
    app.run_requested = resume && app.resume_before_autoset;
    if (ScopeCapture_IsActive()) ScopeCapture_Cancel();
    SetEvent("取消自动");
}

static void RequestZero(void)
{
    if (app.afe != AFE_READY || app.display == DISPLAY_FAULT || app.view.ui.menu_open) return;
    CancelAutoSet(false);
    app.run_requested = false;
    if (ScopeCapture_IsActive()) ScopeCapture_Cancel();
    app.view.zero_phase = ZERO_VIEW_CONFIRM;
    app.view.zero_result = SCOPE_ZERO_MORE;
    app.view.zero_old_raw = app.calibration.zero_raw;
    app.view.zero_new_raw = app.calibration.zero_raw;
    app.view.zero_frames = 0U;
    app.zero_prompt_shown = false;
    app.zero_confirm_pressed = false;
    app.dirty |= SCOPE_VIEW_ALL;
    SetEvent("零点校准");
    RefreshPhase();
}

static void BeginZeroCollect(void)
{
    /* 确认窗口已显示、旧采集应已停稳。释放旧帧，避免用新零点重标历史波形。 */
    if (ScopeCapture_IsActive()) return;
    if (ScopeCapture_GetState() == SCOPE_CAPTURE_FRAME_READY && ScopeCapture_Release() != HAL_OK)
    { CaptureFault("zero old frame"); return; }
    ScopeZero_Begin(&app.zero);
    app.consecutive_drops = 0U;
    app.view.has_frame = false;
    app.rebuild_wave = true;
    app.view.zero_phase = ZERO_VIEW_COLLECT;
    app.view.zero_frames = 0U;
    app.dirty |= SCOPE_VIEW_ALL;
    SetEvent("校准采样");
    RefreshPhase();
}

static void ExitZero(bool cancelled)
{
    if (ScopeCapture_IsActive()) ScopeCapture_Cancel();
    app.view.zero_phase = ZERO_VIEW_NONE;
    app.zero_confirm_pressed = false;
    app.zero_prompt_shown = false;
    app.run_requested = false; /* 退出后也保持停止，等用户移除短接再按 RUN。 */
    app.dirty |= SCOPE_VIEW_ALL;
    if (cancelled) SetEvent("校准取消");
    RefreshPhase();
}

/* 校准窗口独占输入。必须是在本次窗口显示后新按下并短按释放的 ENC 才确认。 */
static void ProcessZeroInput(const InputEvents *events)
{
    if (app.view.ui.held_keys != events->held)
    {
        app.view.ui.held_keys = events->held;
        app.dirty |= SCOPE_VIEW_FOOTER;
    }
    bool cancel = (events->long_press & (INPUT_KEY_ENC | INPUT_KEY_RUN)) != 0U ||
                  (events->short_press & INPUT_KEY_RUN) != 0U;
    bool short_enc = (events->short_press & INPUT_KEY_ENC) != 0U;
    if (app.view.zero_phase == ZERO_VIEW_SUCCESS || app.view.zero_phase == ZERO_VIEW_FAILED)
    {
        if (short_enc || cancel) ExitZero(false);
        return;
    }
    if (cancel) { ExitZero(true); return; }
    if (app.view.zero_phase == ZERO_VIEW_CONFIRM && app.zero_prompt_shown)
    {
        if ((events->pressed & INPUT_KEY_ENC) != 0U) app.zero_confirm_pressed = true;
        if (short_enc && app.zero_confirm_pressed) BeginZeroCollect();
        if ((events->released & INPUT_KEY_ENC) != 0U || short_enc) app.zero_confirm_pressed = false;
    }
}

/* 固件 Flash 擦写可能使 CPU 暂停：仅当 ADC 与 LCD DMA 均空闲且显示任务完成时保存。
   保存回读成功之后才更新当前校准，失败保留旧值。 */
static bool TrySaveZero(void)
{
    if (app.view.zero_phase != ZERO_VIEW_SAVE || app.display != DISPLAY_IDLE || app.dirty != 0U) return false;
    if (ScopeCapture_GetState() != SCOPE_CAPTURE_IDLE || AdcAcq_GetState() != ADC_ACQ_IDLE)
    { CaptureFault("zero storage state"); return true; }
    if (!ScopeCalFlash_Save(app.zero.zero_raw)) { ZeroFailed(SCOPE_ZERO_STORAGE); return true; }
    app.calibration.zero_raw = app.zero.zero_raw;
    app.calibration.zero_calibrated = true;
    app.view.zero_calibrated = true;
    app.view.calibrated = app.calibration.calibrated;
    app.view.zero_phase = ZERO_VIEW_SUCCESS;
    app.view.zero_result = SCOPE_ZERO_DONE;
    app.dirty |= SCOPE_VIEW_ALL;
    SetEvent("校准已保存");
    Log("ZERO SAVE OK old=%u new=%u frames=%u samples=%lu gain_uv=%lu\r\n",
        (unsigned)app.view.zero_old_raw, (unsigned)app.calibration.zero_raw, (unsigned)app.zero.frames,
        (unsigned long)(SCOPE_ZERO_FRAME_COUNT * SCOPE_FRAME_SAMPLE_COUNT),
        (unsigned long)app.calibration.uv_per_code);
    RefreshPhase();
    return true;
}

static void StartAutoSet(void)
{
    if (app.afe != AFE_READY || app.view.ui.menu_open) return;
    if (app.autoset_active) { CancelAutoSet(true); RefreshPhase(); return; }
    app.resume_before_autoset = app.run_requested;
    app.run_requested = false;
    app.autoset_active = true;
    app.consecutive_drops = 0U;
    if (ScopeCapture_IsActive()) ScopeCapture_Cancel();
    ScopeAutoSet_Begin(&app.autoset, &app.view.settings);
    SetEvent("自动设置"); RefreshPhase();
}

static void OnRun(void)
{
    if (app.afe != AFE_READY || app.display == DISPLAY_FAULT) return;
    if (app.autoset_active) { CancelAutoSet(false); RefreshPhase(); return; }
    app.run_requested = !app.run_requested;
    if (app.run_requested) { app.consecutive_drops = 0U; SetEvent("等待触发"); }
    else
    {
        if (ScopeCapture_IsActive()) ScopeCapture_RequestStop();
        SetEvent("已停止");
    }
    RefreshPhase();
}

static void ProcessInput(const InputEvents *events)
{
    if (app.afe == AFE_FAULT) return;
    if (app.view.zero_phase != ZERO_VIEW_NONE) { ProcessZeroInput(events); return; }
    uint8_t old_vdiv = app.view.settings.vdiv_index;
    int32_t old_y = app.view.settings.y_offset_mv;
    uint32_t action = ScopeUi_HandleEvents(&app.view.ui, &app.view.settings, events);
    if ((action & SCOPE_UI_ZERO) != 0U) { RequestZero(); return; }
    if ((action & SCOPE_UI_STATUS) != 0U) app.dirty |= SCOPE_VIEW_HEADER | SCOPE_VIEW_FOOTER;
    if ((action & SCOPE_UI_PLOT) != 0U) app.dirty |= SCOPE_VIEW_PLOT;
    if (old_vdiv != app.view.settings.vdiv_index || old_y != app.view.settings.y_offset_mv)
        app.rebuild_wave = true;

    if ((action & SCOPE_UI_REARM) != 0U)
    {
        if (app.autoset_active) CancelAutoSet(true);
        if (ScopeCapture_IsActive()) ScopeCapture_Cancel();
        if ((action & SCOPE_UI_SETTINGS) != 0U) SetEvent("参数修改");
        if ((action & SCOPE_UI_MENU) != 0U) SetEvent(app.view.ui.menu_open ? "菜单暂停" : "返回");
    }
    if ((action & SCOPE_UI_RUN) != 0U) OnRun();
    else if ((action & SCOPE_UI_AUTOSET) != 0U) StartAutoSet();
    RefreshPhase();
}

/* 绘图读取冻结帧，只在 SPI 空闲时重算列缓存；运行中的旧图只作屏幕预览。 */
static void PollDisplay(void)
{
    if (app.display == DISPLAY_FIRST || app.display == DISPLAY_UPDATE)
    {
        HAL_StatusTypeDef status = ScopeView_Poll();
        if (status == HAL_BUSY) return;
        if (status != HAL_OK) { DisplayFault("pixel DMA", status); return; }
        if (app.display == DISPLAY_FIRST)
        {
            Board_SetBacklight(true);
            Log("LCD first frame sent in %lu ms; MADCTL=68 SPI=9MHz\r\n", (unsigned long)(HAL_GetTick() - app.display_started));
        }
        else if ((app.display_regions & SCOPE_VIEW_PLOT) != 0U)
        {
            app.last_draw_ms = HAL_GetTick() - app.display_started;
            if (app.display_zero_phase == ZERO_VIEW_CONFIRM && app.view.zero_phase == ZERO_VIEW_CONFIRM)
                app.zero_prompt_shown = true;
        }
        app.display = DISPLAY_IDLE;
    }
    if (app.display != DISPLAY_IDLE || app.dirty == 0U) return;
    if (app.rebuild_wave)
    {
        const ScopeFrame *frame = ScopeCapture_GetFrame();
        if (frame != NULL && frame->reason != SCOPE_FRAME_PROBE && app.afe != AFE_FAULT)
        {
            if (!ScopeView_PrepareFrame(frame, &app.view.settings)) { DisplayFault("wave", HAL_ERROR); return; }
        }
        else
        {
            /* 当前没有冻结 raw 时不能对旧列重缩放；清除旧波形及测量，下一帧重新建立。 */
            ScopeView_ClearWave(); app.view.has_frame = false; app.dirty |= SCOPE_VIEW_MEAS;
        }
        app.rebuild_wave = false;
        app.dirty |= SCOPE_VIEW_PLOT;
    }
    app.display_regions = app.dirty;
    app.display_zero_phase = app.view.zero_phase;
    app.display_started = HAL_GetTick();
    HAL_StatusTypeDef status = ScopeView_BeginUpdate(&app.view, app.display_regions);
    if (status != HAL_OK) { DisplayFault("update", status); return; }
    app.dirty = 0U;
    app.display = DISPLAY_UPDATE;
}

static bool TryStartCapture(void)
{
    bool zero = app.view.zero_phase == ZERO_VIEW_COLLECT;
    if ((!app.run_requested && !app.autoset_active && !zero) ||
        (app.view.zero_phase != ZERO_VIEW_NONE && !zero) || app.view.ui.menu_open || app.afe != AFE_READY ||
        app.display != DISPLAY_IDLE || app.dirty != 0U || ScopeCapture_IsActive()) return false;
    ScopeTimebase tb;
    if (!ScopeSettings_ResolveTimebase(&app.view.settings, &tb))
    { ScopeCapture_Abort(); CaptureFault("timebase"); return false; }
    if (ScopeCapture_GetState() == SCOPE_CAPTURE_FRAME_READY && ScopeCapture_Release() != HAL_OK)
    { CaptureFault("release"); return false; }
    /* 只有这里布防，使用同一份解析后的时基、采样率与显示间隔，菜单确认不直接改 TIM3。 */
    bool probe = zero || app.autoset_active;
    ScopeCaptureConfig config = {.sample_rate_hz = zero ? SCOPE_ZERO_RATE_HZ : app.autoset_active ? ScopeAutoSet_Rate(&app.autoset) : tb.sample_rate_hz,
        .time_div_us = probe ? 0U : tb.us_per_div,
        .visible_intervals = probe ? SCOPE_FRAME_SAMPLE_COUNT - 1U : tb.intervals,
        .trigger = app.view.settings.trigger, .calibration = app.calibration, .free_probe = probe};
    if (zero)
    {
        config.trigger = (ScopeTriggerSettings){.level_mv = 0, .hysteresis_mv = 20U,
            .mode = SCOPE_MODE_AUTO, .edge = SCOPE_EDGE_RISING};
        Log("ZERO ARM frame=%u/%u fs=%lu\r\n", (unsigned)app.zero.frames + 1U,
            (unsigned)SCOPE_ZERO_FRAME_COUNT, (unsigned long)config.sample_rate_hz);
    }
    else Log("ARM mode=%s fs=%lu t_us=%lu edge=%s level_mv=%ld hyst_mv=%u probe=%u fs_policy=%s\r\n",
        ScopeSettings_ModeName(config.trigger.mode), (unsigned long)config.sample_rate_hz, (unsigned long)config.time_div_us,
        ScopeSettings_EdgeName(config.trigger.edge), (long)config.trigger.level_mv, (unsigned)config.trigger.hysteresis_mv, (unsigned)config.free_probe,
        app.view.settings.rate_index == SCOPE_RATE_AUTO ? "AUTO" : "FIXED");
    if (ScopeCapture_Arm(&config) != HAL_OK) { ScopeCapture_Abort(); CaptureFault("arm"); return false; }
    return true;
}

static void Heartbeat(uint32_t now)
{
    if ((uint32_t)(now - app.last_heartbeat) < HEARTBEAT_MS) return;
    app.last_heartbeat = now;
    const ScopeCaptureDiagnostics *d = ScopeCapture_GetDiagnostics();
    Log("STAGE5 AFE=%s run=%u mode=%s cap_err=%lu overrun=%lu continuity=%lu cancel=%lu uart_err=%lu draw_ms=%lu\r\n",
        app.afe == AFE_READY ? "READY" : app.afe == AFE_FAULT ? "OFF" : "WAIT", (unsigned)app.run_requested,
        ScopeSettings_ModeName(app.view.settings.trigger.mode), (unsigned long)app.capture_errors,
        (unsigned long)d->overruns, (unsigned long)d->continuity_losses, (unsigned long)d->cancelled,
        (unsigned long)app.uart_errors, (unsigned long)app.last_draw_ms);
}

void ScopeApp_Poll(void)
{
    PollCapture();
    uint32_t now = HAL_GetTick();
    InputEvents events;
    if (app.input_ok && Input_Poll(now, &events)) ProcessInput(&events);
    /* 包括停止确认的几毫秒，也不启动 SPI 绘制或串口阻塞发送。 */
    if (ScopeCapture_IsActive()) return;
    PollAfe(now);
    PollDisplay();
    if (TrySaveZero()) return;
    if (TryStartCapture()) return;
    Heartbeat(HAL_GetTick());
}
