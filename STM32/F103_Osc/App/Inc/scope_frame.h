#ifndef SCOPE_FRAME_H
#define SCOPE_FRAME_H

#include "adc_acq.h"
#include "scope_trigger.h"

#define SCOPE_PRETRIGGER_COUNT 512U
#define SCOPE_TRIGGER_INDEX_NONE UINT16_MAX

typedef enum
{
    SCOPE_FRAME_TRIGGERED, /* 实际合格边沿，触发样本固定在索引 512。 */
    SCOPE_FRAME_AUTO_FREE, /* Auto 超时取得的自由帧。 */
    SCOPE_FRAME_STOP_FREE, /* 用户停止等待时取得的自由帧。 */
    SCOPE_FRAME_PROBE      /* Auto Set 内部无触发探测帧，不作为正常触发记录显示。 */
} ScopeFrameReason;

/* 冻结帧是对 DMA 环的只读视图，不复制 2048 点。
   采样顺序是 oldest -> newest，即使物理缓冲中间出现下标回绕。 */
typedef struct
{
    const uint16_t *ring;
    uint64_t first_sample;     /* 本帧第一个样本的逻辑（非物理）序号，从 0 开始。 */
    uint32_t sequence;         /* 帧编号，用于排除重复显示/输出。 */
    uint32_t sample_rate_hz;   /* 采集时的采样率，不随下一次设置改变。 */
    uint32_t time_div_us;      /* 本帧记录对应的实际时基。 */
    uint16_t visible_intervals;/* 屏幕十格所用采样间隔数。 */
    uint16_t start_index;
    uint16_t count;
    uint16_t trigger_index;    /* 真实触发为 512，自由帧为 SCOPE_TRIGGER_INDEX_NONE。 */
    ScopeFrameReason reason;
    ScopeTriggerSettings trigger;
    ScopeTriggerBand band;
    ScopeCalibration calibration; /* 冻结时的换算参数，随帧保存。 */
} ScopeFrame;

/** @brief 按时间先后读取本帧第 i 个 raw（0 <= i < count）。
 *  @note 必须持有 ScopeCapture 的冻结帧；Release 后不能再访问 frame 或 ring。
 */
static inline uint16_t ScopeFrame_GetSample(const ScopeFrame *frame, uint16_t i)
{
    return frame->ring[(frame->start_index + i) & (ADC_ACQ_RING_COUNT - 1U)];
}

#endif
