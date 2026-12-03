#ifndef SCOPE_FRAME_H
#define SCOPE_FRAME_H

#include "adc_acq.h"

#define SCOPE_FRAME_SAMPLE_COUNT 2048U
#define SCOPE_TRIGGER_INDEX_NONE UINT16_MAX

typedef enum
{
    SCOPE_FRAME_FREE,      /* 定长自检取帧，没有真实触发。 */
    SCOPE_FRAME_STOP_FREE  /* 用户请求停止时取得的无触发帧。 */
} ScopeFrameReason;

/* 冻结帧是对 DMA 环的只读视图，不复制 2048 点。
   采样顺序是 oldest -> newest，即使物理缓冲中间出现下标回绕。 */
typedef struct
{
    const uint16_t *ring;
    uint64_t first_sample;     /* 本帧第一个样本的逻辑（非物理）序号，从 0 开始。 */
    uint32_t sequence;         /* 帧编号，用于排除重复显示/输出。 */
    uint32_t sample_rate_hz;   /* 采集时的采样率，不随下一次设置改变。 */
    uint16_t start_index;
    uint16_t count;
    uint16_t trigger_index;    /* 阶段 2 无触发，始终为 SCOPE_TRIGGER_INDEX_NONE。 */
    ScopeFrameReason reason;
} ScopeFrame;

/** @brief 按时间先后读取本帧第 i 个 raw（0 <= i < count）。
 *  @note 必须持有 ScopeCapture 的冻结帧；Release 后不能再访问 frame 或 ring。
 */
static inline uint16_t ScopeFrame_GetSample(const ScopeFrame *frame, uint16_t i)
{
    return frame->ring[(frame->start_index + i) & (ADC_ACQ_RING_COUNT - 1U)];
}

#endif
