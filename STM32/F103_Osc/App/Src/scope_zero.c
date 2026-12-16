/* 零点统计纯算法：只读取冻结帧，不操作 ADC、屏幕或 Flash。 */
#include "scope_zero.h"
#include <stddef.h>

_Static_assert(SCOPE_ZERO_FRAME_COUNT * SCOPE_FRAME_SAMPLE_COUNT * 4095U <= UINT32_MAX,
               "zero sum must fit uint32_t");

void ScopeZero_Begin(ScopeZeroCal *state)
{
    *state = (ScopeZeroCal){0};
}

bool ScopeZero_IsPlausible(uint16_t raw)
{
    return raw >= SCOPE_NOMINAL_ZERO_RAW - SCOPE_ZERO_MAX_OFFSET_CODES &&
           raw <= SCOPE_NOMINAL_ZERO_RAW + SCOPE_ZERO_MAX_OFFSET_CODES;
}

ScopeZeroResult ScopeZero_Accept(ScopeZeroCal *state, const ScopeFrame *frame)
{
    if (state == NULL || frame == NULL || frame->ring == NULL || frame->reason != SCOPE_FRAME_PROBE ||
        frame->sample_rate_hz != SCOPE_ZERO_RATE_HZ || frame->count != SCOPE_FRAME_SAMPLE_COUNT ||
        state->frames >= SCOPE_ZERO_FRAME_COUNT) return SCOPE_ZERO_INVALID;

    uint32_t sum = 0U;
    uint16_t lo = 4095U, hi = 0U;
    for (uint16_t i = 0U; i < frame->count; ++i)
    {
        uint16_t raw = ScopeFrame_GetSample(frame, i);
        if (raw > 4095U) return SCOPE_ZERO_INVALID;
        if (raw < lo) lo = raw;
        if (raw > hi) hi = raw;
        sum += raw;
    }
    uint16_t mean = (uint16_t)((sum + frame->count / 2U) / frame->count);
    state->last_min = lo;
    state->last_max = hi;
    state->last_mean = mean;
    if (!ScopeZero_IsPlausible(mean)) return SCOPE_ZERO_RANGE;
    if ((uint16_t)(hi - lo) > SCOPE_ZERO_MAX_SPAN_CODES) return SCOPE_ZERO_NOISE;

    uint16_t all_lo = state->frames != 0U && state->min_raw < lo ? state->min_raw : lo;
    uint16_t all_hi = state->frames != 0U && state->max_raw > hi ? state->max_raw : hi;
    uint16_t mean_lo = state->frames != 0U && state->mean_min < mean ? state->mean_min : mean;
    uint16_t mean_hi = state->frames != 0U && state->mean_max > mean ? state->mean_max : mean;
    if ((uint16_t)(mean_hi - mean_lo) > SCOPE_ZERO_MAX_DRIFT_CODES) return SCOPE_ZERO_DRIFT;
    if ((uint16_t)(all_hi - all_lo) > SCOPE_ZERO_MAX_SPAN_CODES) return SCOPE_ZERO_NOISE;

    state->min_raw = all_lo;
    state->max_raw = all_hi;
    state->mean_min = mean_lo;
    state->mean_max = mean_hi;
    state->sum += sum;
    if (++state->frames < SCOPE_ZERO_FRAME_COUNT) return SCOPE_ZERO_MORE;
    const uint32_t count = SCOPE_FRAME_SAMPLE_COUNT * SCOPE_ZERO_FRAME_COUNT;
    state->zero_raw = (uint16_t)((state->sum + count / 2U) / count);
    return SCOPE_ZERO_DONE;
}

const char *ScopeZero_ResultName(ScopeZeroResult result)
{
    switch (result)
    {
        case SCOPE_ZERO_MORE: return "MORE";
        case SCOPE_ZERO_DONE: return "DONE";
        case SCOPE_ZERO_RANGE: return "RANGE";
        case SCOPE_ZERO_NOISE: return "NOISE";
        case SCOPE_ZERO_DRIFT: return "DRIFT";
        case SCOPE_ZERO_STORAGE: return "FLASH";
        case SCOPE_ZERO_CAPTURE: return "CAPTURE";
        default: return "INVALID";
    }
}
