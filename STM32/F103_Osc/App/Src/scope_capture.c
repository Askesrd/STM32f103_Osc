/* 采集策略：实时扫描 DMA 环，找到真实边沿后只保留精确触发窗。
   所有扫描和帧发布均在主循环；不直接控制 TIM/ADC/DMA 寄存器。 */
#include "scope_capture.h"
#include <stddef.h>

#define SCAN_BATCH 256U
#define SCAN_MIN_BATCH 32U /* 摊薄 500K 的两次寄存器快照开销；最大等待约 3.2ms(10K)。 */
#define AUTO_WAIT_MS 200U
#define NO_PROGRESS_MS 100U
#define EXTRA_WAIT_MS 100U

_Static_assert(SCOPE_FRAME_SAMPLE_COUNT <= ADC_ACQ_RING_COUNT, "frame must fit in ring");
_Static_assert(SCOPE_PRETRIGGER_COUNT < SCOPE_FRAME_SAMPLE_COUNT, "invalid pretrigger count");

typedef enum { FINISH_NONE, FINISH_TRIGGER, FINISH_AUTO, FINISH_STOP, FINISH_PROBE, FINISH_CANCEL, FINISH_DROP } FinishKind;

static struct
{
    ScopeCaptureState state;
    uint32_t faults;
    uint32_t sequence;
    ScopeCaptureConfig config;
    ScopeTrigger detector;
    FinishKind finish;
    uint32_t start_tick;
    uint32_t wait_started;
    uint32_t wait_timeout;
    uint32_t last_progress_tick;
    uint64_t last_progress;
    uint64_t scan_next;
    uint64_t auto_cutoff;       /* Auto 超时瞬间的逻辑边界，扫描至此再自由取帧。 */
    uint64_t frame_first;       /* 真实触发的固定逻辑起点。 */
    uint64_t stop_target;
    uint16_t trigger_raw;
    uint32_t peak_backlog;
    uint32_t scan_retries;
    ScopeFrame frame;
    ScopeCaptureStats stats;
    ScopeCaptureDiagnostics diag;
} capture;

bool ScopeCapture_IsActive(void)
{
    return capture.state >= SCOPE_CAPTURE_PREFILL && capture.state <= SCOPE_CAPTURE_STOPPING;
}

static void Fail(uint32_t reason)
{
    capture.faults |= reason;
    AdcAcq_Abort();
    capture.frame.ring = NULL;
    capture.state = SCOPE_CAPTURE_ERROR;
}

/* HAL 已安全清理的序号故障允许丢帧后重布防；实质外设错误保持故障。 */
static void DriverFault(void)
{
    uint32_t bits = AdcAcq_GetFaults();
    capture.diag.last_adc_faults = bits;
    if (AdcAcq_TryRecover() == HAL_OK)
    {
        ++capture.diag.continuity_losses;
        if (capture.finish != FINISH_DROP) ++capture.diag.overruns;
        capture.frame.ring = NULL;
        capture.state = SCOPE_CAPTURE_IDLE;
    }
    else Fail(SCOPE_CAPTURE_ERR_ACQ);
}

HAL_StatusTypeDef ScopeCapture_Init(void)
{
    HAL_StatusTypeDef status = AdcAcq_Init();
    if (status != HAL_OK) Fail(SCOPE_CAPTURE_ERR_ACQ);
    return status;
}

static void BeginWait(uint32_t now)
{
    capture.wait_started = now;
    capture.wait_timeout = (SCOPE_FRAME_SAMPLE_COUNT * 1000U + capture.config.sample_rate_hz - 1U) /
                           capture.config.sample_rate_hz + EXTRA_WAIT_MS;
}

HAL_StatusTypeDef ScopeCapture_Arm(const ScopeCaptureConfig *config)
{
    if (capture.state != SCOPE_CAPTURE_IDLE) return HAL_BUSY;
    if (config == NULL || config->sample_rate_hz == 0U ||
        (!config->free_probe && (config->visible_intervals == 0U || config->visible_intervals >= SCOPE_FRAME_SAMPLE_COUNT ||
         (uint64_t)config->time_div_us * config->sample_rate_hz * 10U != (uint64_t)config->visible_intervals * 1000000U))) return HAL_ERROR;
    ScopeTrigger detector;
    if (!ScopeTrigger_Init(&detector, &config->trigger, &config->calibration)) return HAL_ERROR;

    HAL_StatusTypeDef status = AdcAcq_Start(config->sample_rate_hz);
    if (status != HAL_OK)
    {
        if (AdcAcq_GetState() == ADC_ACQ_FAULT) Fail(SCOPE_CAPTURE_ERR_ACQ);
        return status;
    }
    capture.config = *config;
    capture.detector = detector;
    capture.finish = config->free_probe ? FINISH_PROBE : FINISH_NONE;
    capture.start_tick = HAL_GetTick();
    capture.last_progress_tick = capture.start_tick;
    capture.last_progress = 0U;
    capture.scan_next = 0U;
    capture.auto_cutoff = 0U;
    capture.frame_first = 0U;
    capture.stop_target = config->free_probe ? SCOPE_FRAME_SAMPLE_COUNT : 0U;
    capture.peak_backlog = 0U;
    capture.scan_retries = 0U;
    capture.frame.ring = NULL;
    capture.state = config->free_probe ? SCOPE_CAPTURE_FREE_WAIT : SCOPE_CAPTURE_PREFILL;
    if (config->free_probe) BeginWait(capture.start_tick);
    return HAL_OK;
}

static void BeginStop(FinishKind finish)
{
    capture.finish = finish;
    if (capture.state == SCOPE_CAPTURE_STOPPING) return;
    if (AdcAcq_RequestStop() != HAL_OK) { DriverFault(); return; }
    capture.state = SCOPE_CAPTURE_STOPPING;
}

/* 覆盖时禁止发布数据。若 DMA 位置仍可信，则正常停采、释放、由应用重新布防。 */
static void Drop(void)
{
    if (capture.finish != FINISH_DROP) ++capture.diag.overruns;
    BeginStop(FINISH_DROP);
}

static void ReleaseDiscard(void)
{
    if (AdcAcq_Release() != HAL_OK) { Fail(SCOPE_CAPTURE_ERR_ACQ); return; }
    capture.frame.ring = NULL;
    capture.state = SCOPE_CAPTURE_IDLE;
}

static void DropFrozen(void)
{
    ++capture.diag.overruns;
    ReleaseDiscard();
}

/* AdcAcq_GetProgress 返回 BUSY 时本轮不提交任何检测状态；错误则丢帧或故障。 */
static bool Progress(AdcAcqProgress *progress)
{
    HAL_StatusTypeDef status = AdcAcq_GetProgress(progress);
    if (status == HAL_ERROR) { DriverFault(); return false; }
    if (status == HAL_BUSY) { if (capture.scan_retries != UINT32_MAX) ++capture.scan_retries; return false; }
    uint32_t now = HAL_GetTick();
    if (progress->written != capture.last_progress)
    {
        capture.last_progress = progress->written;
        capture.last_progress_tick = now;
    }
    else if ((uint32_t)(now - capture.last_progress_tick) >= NO_PROGRESS_MS)
    {
        Fail(SCOPE_CAPTURE_ERR_TIMEOUT);
        return false;
    }
    return true;
}

/* 真触发之后，既要等待后史收齐，也要保证最早前史未被写者覆盖。 */
static void PollPost(const AdcAcqProgress *progress)
{
    if (progress->written - capture.frame_first >= ADC_ACQ_RING_COUNT) { Drop(); return; }
    if (progress->written >= capture.stop_target) BeginStop(FINISH_TRIGGER);
    else if ((uint32_t)(HAL_GetTick() - capture.wait_started) >= capture.wait_timeout) Fail(SCOPE_CAPTURE_ERR_TIMEOUT);
}

static void UpdateLag(uint64_t lag)
{
    uint32_t value = lag > UINT32_MAX ? UINT32_MAX : (uint32_t)lag;
    if (value > capture.peak_backlog) capture.peak_backlog = value;
}

/* 每轮最多处理一个 256 点连续块。由前后两次生产量证明这一块未被 DMA 覆盖。
   只提交临时检测器和候选触发点，BUSY/覆盖时不先进游标、不跳过任何样本。 */
static void PollScan(const AdcAcqProgress *before)
{
    uint64_t first = capture.scan_next;
    if (before->written < first) { Fail(SCOPE_CAPTURE_ERR_FRAME); return; }
    uint64_t lag = before->written - first;
    UpdateLag(lag);
    if (lag >= ADC_ACQ_RING_COUNT) { Drop(); return; }

    /* Auto 优先扫描超时之前已经到达的全部样本；固定截止序号，不无限追赶新样本。 */
    if (capture.config.trigger.mode == SCOPE_MODE_AUTO && capture.auto_cutoff == 0U &&
        before->written >= SCOPE_FRAME_SAMPLE_COUNT && (uint32_t)(HAL_GetTick() - capture.start_tick) >= AUTO_WAIT_MS)
        capture.auto_cutoff = before->written;
    uint64_t limit = capture.auto_cutoff != 0U ? capture.auto_cutoff : before->written;
    if (first >= limit)
    {
        if (capture.auto_cutoff != 0U) { capture.stop_target = limit; BeginStop(FINISH_AUTO); }
        return;
    }
    if (capture.auto_cutoff == 0U && limit - first < SCAN_MIN_BATCH) return;
    uint16_t budget = (uint16_t)((limit - first) > SCAN_BATCH ? SCAN_BATCH : (limit - first));
    AdcAcqSpan span;
    if (!AdcAcq_GetSpan(before, first, budget, &span)) { Fail(SCOPE_CAPTURE_ERR_FRAME); return; }

    ScopeTrigger working = capture.detector;
    uint16_t min_offset = first < SCOPE_PRETRIGGER_COUNT ? (uint16_t)(SCOPE_PRETRIGGER_COUNT - first) : 0U;
    uint16_t at = 0U;
    ScopeScanResult result = ScopeTrigger_Scan(&working, span.samples, span.count, min_offset, &at);
    uint16_t hit_raw = result == SCOPE_SCAN_FOUND ? span.samples[at] : 0U;

    AdcAcqProgress after;
    if (!Progress(&after)) return;
    if (after.written < first) { Fail(SCOPE_CAPTURE_ERR_FRAME); return; }
    UpdateLag(after.written - first);
    if (after.written - first >= ADC_ACQ_RING_COUNT) { Drop(); return; }
    if (result == SCOPE_SCAN_INVALID) { Fail(SCOPE_CAPTURE_ERR_FRAME); return; }

    capture.detector = working;
    if (result == SCOPE_SCAN_FOUND)
    {
        uint64_t trigger = first + at;
        capture.scan_next = trigger + 1U;
        capture.frame_first = trigger - SCOPE_PRETRIGGER_COUNT;
        capture.stop_target = capture.frame_first + SCOPE_FRAME_SAMPLE_COUNT;
        capture.trigger_raw = hit_raw;
        capture.finish = FINISH_TRIGGER;
        capture.state = SCOPE_CAPTURE_POST_TRIGGER;
        BeginWait(HAL_GetTick());
        PollPost(&after); /* 若后史已经收齐，立即停 TIM3，而非再等下一次半环中断。 */
        return;
    }
    capture.scan_next = first + span.count;
    if (capture.scan_next >= SCOPE_PRETRIGGER_COUNT) capture.state = SCOPE_CAPTURE_ARMED;
    if (capture.auto_cutoff != 0U && capture.scan_next >= capture.auto_cutoff)
    {
        capture.stop_target = capture.auto_cutoff;
        BeginStop(FINISH_AUTO);
    }
}

static void PublishFrame(void)
{
    const AdcAcqFrozen *frozen = AdcAcq_GetFrozen();
    if (frozen == NULL || frozen->ring == NULL ||
        (frozen->progress.written & (ADC_ACQ_RING_COUNT - 1U)) != frozen->progress.next_index)
    { Fail(SCOPE_CAPTURE_ERR_FRAME); return; }
    if (capture.finish == FINISH_CANCEL || capture.finish == FINISH_DROP) { ReleaseDiscard(); return; }
    uint64_t written = frozen->progress.written;
    if (written < capture.stop_target || written < SCOPE_FRAME_SAMPLE_COUNT) { Fail(SCOPE_CAPTURE_ERR_FRAME); return; }

    bool triggered = capture.finish == FINISH_TRIGGER;
    uint64_t first = triggered ? capture.frame_first : written - SCOPE_FRAME_SAMPLE_COUNT;
    if (written < first || written - first > ADC_ACQ_RING_COUNT) { DropFrozen(); return; }
    ScopeFrameReason reason;
    switch (capture.finish)
    {
        case FINISH_TRIGGER: reason = SCOPE_FRAME_TRIGGERED; break;
        case FINISH_AUTO: reason = SCOPE_FRAME_AUTO_FREE; break;
        case FINISH_STOP: reason = SCOPE_FRAME_STOP_FREE; break;
        case FINISH_PROBE: reason = SCOPE_FRAME_PROBE; break;
        default: Fail(SCOPE_CAPTURE_ERR_FRAME); return;
    }
    ScopeFrame frame = {.ring = frozen->ring, .first_sample = first,
        .sample_rate_hz = capture.config.sample_rate_hz, .time_div_us = capture.config.time_div_us,
        .visible_intervals = capture.config.visible_intervals, .start_index = (uint16_t)(first & (ADC_ACQ_RING_COUNT - 1U)),
        .count = SCOPE_FRAME_SAMPLE_COUNT, .trigger_index = triggered ? SCOPE_PRETRIGGER_COUNT : SCOPE_TRIGGER_INDEX_NONE,
        .reason = reason, .trigger = capture.config.trigger, .band = capture.detector.band, .calibration = capture.config.calibration};
    /* 再读冻结的触发点及前一样本，必须与扫描结果一致并满足实际阈值跨越。 */
    if (triggered && (ScopeFrame_GetSample(&frame, SCOPE_PRETRIGGER_COUNT) != capture.trigger_raw ||
        !ScopeTrigger_AtThreshold(frame.trigger.edge, frame.band, ScopeFrame_GetSample(&frame, SCOPE_PRETRIGGER_COUNT-1U),
                                  ScopeFrame_GetSample(&frame, SCOPE_PRETRIGGER_COUNT)))) { DropFrozen(); return; }
    frame.sequence = ++capture.sequence;
    capture.frame = frame;
    capture.stats = (ScopeCaptureStats){.progress = frozen->progress, .scanned = capture.scan_next,
        .target_written = capture.stop_target, .peak_backlog = capture.peak_backlog, .scan_retries = capture.scan_retries,
        .elapsed_us = frozen->elapsed_us, .timing_valid = frozen->timing_valid};
    capture.state = SCOPE_CAPTURE_FRAME_READY;
}

void ScopeCapture_Poll(void)
{
    if (!ScopeCapture_IsActive()) return;
    AdcAcq_Poll();
    if (AdcAcq_GetState() == ADC_ACQ_FAULT) { DriverFault(); return; }
    if (capture.state == SCOPE_CAPTURE_STOPPING)
    {
        if (AdcAcq_GetState() == ADC_ACQ_FROZEN) PublishFrame();
        return;
    }
    AdcAcqProgress progress;
    if (!Progress(&progress)) return;
    if (capture.state == SCOPE_CAPTURE_POST_TRIGGER) PollPost(&progress);
    else if (capture.state == SCOPE_CAPTURE_FREE_WAIT)
    {
        if (progress.written >= capture.stop_target) BeginStop(capture.finish);
        else if ((uint32_t)(HAL_GetTick() - capture.wait_started) >= capture.wait_timeout) Fail(SCOPE_CAPTURE_ERR_TIMEOUT);
    }
    else PollScan(&progress);
}

void ScopeCapture_RequestStop(void)
{
    /* 真触发已经锁定时不改掉窗口，应用层停止下一次布防即可。 */
    if (capture.state != SCOPE_CAPTURE_PREFILL && capture.state != SCOPE_CAPTURE_ARMED) return;
    capture.finish = FINISH_STOP;
    capture.stop_target = SCOPE_FRAME_SAMPLE_COUNT;
    capture.state = SCOPE_CAPTURE_FREE_WAIT;
    BeginWait(HAL_GetTick());
}

void ScopeCapture_Cancel(void)
{
    if (!ScopeCapture_IsActive() || capture.finish == FINISH_CANCEL || capture.finish == FINISH_DROP) return;
    ++capture.diag.cancelled;
    BeginStop(FINISH_CANCEL);
}

const ScopeFrame *ScopeCapture_GetFrame(void) { return capture.state == SCOPE_CAPTURE_FRAME_READY ? &capture.frame : NULL; }
const ScopeCaptureStats *ScopeCapture_GetStats(void) { return capture.state == SCOPE_CAPTURE_FRAME_READY ? &capture.stats : NULL; }
const ScopeCaptureDiagnostics *ScopeCapture_GetDiagnostics(void) { return &capture.diag; }

HAL_StatusTypeDef ScopeCapture_Release(void)
{
    if (capture.state != SCOPE_CAPTURE_FRAME_READY) return HAL_ERROR;
    ReleaseDiscard();
    return capture.state == SCOPE_CAPTURE_IDLE ? HAL_OK : HAL_ERROR;
}
void ScopeCapture_Abort(void) { if (capture.state != SCOPE_CAPTURE_ERROR) Fail(SCOPE_CAPTURE_ERR_ABORT); }
ScopeCaptureState ScopeCapture_GetState(void) { return capture.state; }
uint32_t ScopeCapture_GetFaults(void) { return capture.faults; }
