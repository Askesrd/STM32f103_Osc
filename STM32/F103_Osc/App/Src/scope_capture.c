/* 采集策略层：决定何时开始与停止，以及冻结后的 2048 点属于哪段逻辑时间。
   不直接访问 TIM/ADC/DMA 寄存器；之后的软件触发也在这一层协调。 */
#include "scope_capture.h"
#include <stddef.h>

#define CAPTURE_MARGIN_MS 100U /* 定长测试超时余量；不是 Auto 触发超时。 */
#define MAX_CAPTURE_S     10U  /* 阶段 2 定长测试上限；阶段 3 按触发模式扩展。 */

_Static_assert(SCOPE_FRAME_SAMPLE_COUNT <= ADC_ACQ_RING_COUNT, "frame must fit in DMA ring");

static struct
{
    ScopeCaptureState state;
    uint32_t faults;
    uint32_t sequence;
    uint32_t rate_hz;
    uint32_t target;
    uint32_t start_tick;
    uint32_t timeout_ms;
    ScopeFrameReason reason;
    ScopeFrame frame;
    ScopeCaptureStats stats;
} capture;

/* 下层故障或上层约束不满足时，拒绝交出帧；目前需要复位才能再次尝试。 */
static void Fail(uint32_t reason)
{
    capture.faults |= reason;
    AdcAcq_Abort();
    capture.frame.ring = NULL;
    capture.state = SCOPE_CAPTURE_ERROR;
}

HAL_StatusTypeDef ScopeCapture_Init(void)
{
    HAL_StatusTypeDef status = AdcAcq_Init();
    if (status != HAL_OK) Fail(SCOPE_CAPTURE_ERR_ACQ);
    return status;
}

HAL_StatusTypeDef ScopeCapture_Arm(uint32_t rate_hz, uint32_t target_samples)
{
    if (capture.state != SCOPE_CAPTURE_IDLE) return HAL_BUSY;
    if (rate_hz == 0U || target_samples < SCOPE_FRAME_SAMPLE_COUNT ||
        (uint64_t)target_samples > (uint64_t)MAX_CAPTURE_S * rate_hz)
        return HAL_ERROR;

    HAL_StatusTypeDef status = AdcAcq_Start(rate_hz);
    if (status != HAL_OK)
    {
        if (AdcAcq_GetState() == ADC_ACQ_FAULT) Fail(SCOPE_CAPTURE_ERR_ACQ);
        return status;
    }

    capture.rate_hz = rate_hz;
    capture.target = target_samples;
    capture.start_tick = HAL_GetTick();
    /* 向上取整采集所需的毫秒数，用 64 位防止 target*1000 溢出。 */
    capture.timeout_ms = (uint32_t)(((uint64_t)target_samples * 1000U + rate_hz - 1U) / rate_hz) + CAPTURE_MARGIN_MS;
    capture.reason = SCOPE_FRAME_FREE;
    capture.state = SCOPE_CAPTURE_COLLECTING;
    return HAL_OK;
}

/* 如果已有 N 个样本，最新的 2048 点为 [N-2048, N)，最后一个序号为 N-1。
   无论写过几圈，N-2048 都没有被覆盖；DMA 停止后可以原地使用该帧。 */
static void PublishFrame(void)
{
    const AdcAcqFrozen *frozen = AdcAcq_GetFrozen();
    if (frozen == NULL || frozen->ring == NULL || frozen->progress.written < capture.target ||
        frozen->progress.written < SCOPE_FRAME_SAMPLE_COUNT ||
        (frozen->progress.written & (ADC_ACQ_RING_COUNT - 1U)) != frozen->progress.next_index)
    {
        Fail(SCOPE_CAPTURE_ERR_FRAME);
        return;
    }

    uint64_t first = frozen->progress.written - SCOPE_FRAME_SAMPLE_COUNT;
    capture.frame = (ScopeFrame){
        .ring = frozen->ring,
        .first_sample = first,
        .sequence = ++capture.sequence,
        .sample_rate_hz = capture.rate_hz,
        .start_index = (uint16_t)(first & (ADC_ACQ_RING_COUNT - 1U)),
        .count = SCOPE_FRAME_SAMPLE_COUNT,
        .trigger_index = SCOPE_TRIGGER_INDEX_NONE,
        .reason = capture.reason
    };
    capture.stats = (ScopeCaptureStats){
        .progress = frozen->progress,
        .target_samples = capture.target,
        .elapsed_us = frozen->elapsed_us,
        .timing_valid = frozen->timing_valid
    };
    capture.state = SCOPE_CAPTURE_FRAME_READY;
}

void ScopeCapture_Poll(void)
{
    if (capture.state != SCOPE_CAPTURE_COLLECTING && capture.state != SCOPE_CAPTURE_STOPPING) return;
    AdcAcq_Poll();
    if (AdcAcq_GetState() == ADC_ACQ_FAULT)
    {
        Fail(SCOPE_CAPTURE_ERR_ACQ);
        return;
    }

    if (capture.state == SCOPE_CAPTURE_COLLECTING)
    {
        AdcAcqProgress progress;
        HAL_StatusTypeDef status = AdcAcq_GetProgress(&progress);
        if (status == HAL_ERROR)
        {
            Fail(SCOPE_CAPTURE_ERR_ACQ);
        }
        else if (status == HAL_OK && progress.written >= capture.target)
        {
            /* 不等下一个 HT/TC 边界。任意逻辑位置一收齐就请求停止 TIM3。 */
            if (AdcAcq_RequestStop() == HAL_OK) capture.state = SCOPE_CAPTURE_STOPPING;
            else Fail(SCOPE_CAPTURE_ERR_ACQ);
        }
        else if ((uint32_t)(HAL_GetTick() - capture.start_tick) >= capture.timeout_ms)
        {
            Fail(SCOPE_CAPTURE_ERR_TIMEOUT);
        }
        return;
    }

    /* 等待下层完成最后的 ADC 转换、DMA 写入和位置复查。 */
    if (AdcAcq_GetState() == ADC_ACQ_FROZEN) PublishFrame();
}

void ScopeCapture_RequestStop(void)
{
    if (capture.state != SCOPE_CAPTURE_COLLECTING || capture.reason == SCOPE_FRAME_STOP_FREE) return;
    /* 用户主动停机只缩短目标，不丢弃已有样本；至少等待一帧有效数据。 */
    capture.target = SCOPE_FRAME_SAMPLE_COUNT;
    capture.reason = SCOPE_FRAME_STOP_FREE;
    capture.start_tick = HAL_GetTick();
    capture.timeout_ms = (uint32_t)((SCOPE_FRAME_SAMPLE_COUNT * 1000U + capture.rate_hz - 1U) / capture.rate_hz) + CAPTURE_MARGIN_MS;
    /* 若调用时已有 2048 点，下次 Poll 会直接请求停采；否则从请求停止时起限时等待。 */
}

const ScopeFrame *ScopeCapture_GetFrame(void)
{
    return capture.state == SCOPE_CAPTURE_FRAME_READY ? &capture.frame : NULL;
}

const ScopeCaptureStats *ScopeCapture_GetStats(void)
{
    return capture.state == SCOPE_CAPTURE_FRAME_READY ? &capture.stats : NULL;
}

HAL_StatusTypeDef ScopeCapture_Release(void)
{
    if (capture.state != SCOPE_CAPTURE_FRAME_READY) return HAL_ERROR;
    if (AdcAcq_Release() != HAL_OK)
    {
        Fail(SCOPE_CAPTURE_ERR_ACQ);
        return HAL_ERROR;
    }
    capture.frame.ring = NULL;
    capture.state = SCOPE_CAPTURE_IDLE;
    return HAL_OK;
}

void ScopeCapture_Abort(void)
{
    if (capture.state != SCOPE_CAPTURE_ERROR) Fail(SCOPE_CAPTURE_ERR_ABORT);
}

ScopeCaptureState ScopeCapture_GetState(void) { return capture.state; }
uint32_t ScopeCapture_GetFaults(void) { return capture.faults; }
