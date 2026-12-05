/* 完整原始帧测量，与屏幕可见窗口/纵轴倍率无关。 */
#include "scope_measure.h"
#include <stddef.h>

static int32_t RoundedDiv(int64_t numerator, int64_t denominator)
{
    return (int32_t)((numerator >= 0 ? numerator + denominator / 2 : numerator - denominator / 2) / denominator);
}

/* 同方向的迟滞交越估计周期。对交越附近两个真实样本进行线性插值，Q16 单位为样本。
   至少两个完整周期、交越间隔足够且一致；不将噪声、直流、削顶强行解释为频率。 */
static void Frequency(const ScopeFrame *frame, ScopeMeasurements *m)
{
    uint16_t span = m->raw_max - m->raw_min;
    if (span < 16U || m->clipped) return;
    uint16_t middle = (uint16_t)((m->raw_min + m->raw_max) / 2U);
    uint16_t hysteresis = span / 8U;
    if (hysteresis < 3U) hysteresis = 3U;
    uint16_t low = middle - hysteresis;
    uint16_t previous = ScopeFrame_GetSample(frame, 0U);
    bool primed = previous <= low;
    bool have_cross = false;
    uint32_t last = 0U, sum = 0U, pmin = UINT32_MAX, pmax = 0U;
    uint16_t periods = 0U;
    for (uint16_t i = 1U; i < frame->count; ++i)
    {
        uint16_t raw = ScopeFrame_GetSample(frame, i);
        if (raw <= low) primed = true;
        if (primed && previous < middle && raw >= middle)
        {
            primed = false;
            uint32_t fraction = ((uint32_t)(middle - previous) << 16) / (raw - previous);
            uint32_t position = ((uint32_t)(i - 1U) << 16) + fraction;
            if (have_cross)
            {
                uint32_t period = position - last;
                if (period < pmin) pmin = period;
                if (period > pmax) pmax = period;
                sum += period;
                ++periods;
            }
            last = position;
            have_cross = true;
        }
        previous = raw;
    }
    m->periods = periods;
    if (periods < 2U || pmin < (5U << 16)) return;
    uint32_t average = sum / periods;
    /* 无法辨别混叠信号，仅拒绝明显不稳或每周期样本过少的结果。 */
    if (pmax - pmin > average / 8U + (1U << 15)) return;
    uint64_t numerator = (uint64_t)frame->sample_rate_hz * 1000U * 65536U;
    m->frequency_mhz = (uint32_t)((numerator + average / 2U) / average);
    m->frequency_valid = true;
}

bool ScopeMeasure_Compute(const ScopeFrame *frame, ScopeMeasurements *result)
{
    if (frame == NULL || result == NULL || frame->ring == NULL || frame->count != SCOPE_FRAME_SAMPLE_COUNT ||
        frame->sample_rate_hz == 0U || !ScopeCalibration_IsValid(&frame->calibration)) return false;
    ScopeMeasurements m = {.raw_min = 4095U};
    uint32_t sum = 0U;
    for (uint16_t i = 0U; i < frame->count; ++i)
    {
        uint16_t raw = ScopeFrame_GetSample(frame, i);
        if (raw > 4095U) return false;
        if (raw < m.raw_min) m.raw_min = raw;
        if (raw > m.raw_max) m.raw_max = raw;
        sum += raw;
    }
    m.raw_mean = (uint16_t)((sum + frame->count / 2U) / frame->count);
    /* AFE 是反相的，所以 raw 最大值对应外部输入最小值。 */
    m.min_mv = ScopeCalibration_RawToMv(&frame->calibration, m.raw_max);
    m.max_mv = ScopeCalibration_RawToMv(&frame->calibration, m.raw_min);
    m.vpp_mv = ((uint32_t)(m.raw_max - m.raw_min) * frame->calibration.uv_per_code + 500U) / 1000U;
    int64_t delta_sum = (int64_t)frame->calibration.zero_raw * frame->count - sum;
    m.mean_mv = RoundedDiv(delta_sum * frame->calibration.uv_per_code, (int64_t)frame->count * 1000);
    m.clipped = m.raw_min <= 3U || m.raw_max >= 4092U || m.min_mv < -SCOPE_INPUT_LIMIT_MV || m.max_mv > SCOPE_INPUT_LIMIT_MV;
    Frequency(frame, &m);
    *result = m;
    return true;
}
