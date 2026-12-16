#ifndef SCOPE_ZERO_H
#define SCOPE_ZERO_H

#include "scope_frame.h"

/* 短地校零：始终独立使用 50k 档，不覆盖用户正常采样率/时基。
   范围与稳定性是初始保护条件，不代表能自动识别 VIN 是否真的短地。 */
#define SCOPE_ZERO_RATE_HZ 50000U
#define SCOPE_ZERO_FRAME_COUNT 5U
#define SCOPE_ZERO_MAX_OFFSET_CODES 64U
#define SCOPE_ZERO_MAX_SPAN_CODES 16U
#define SCOPE_ZERO_MAX_DRIFT_CODES 4U

typedef enum
{
    SCOPE_ZERO_MORE,
    SCOPE_ZERO_DONE,
    SCOPE_ZERO_RANGE,
    SCOPE_ZERO_NOISE,
    SCOPE_ZERO_DRIFT,
    SCOPE_ZERO_INVALID,
    SCOPE_ZERO_STORAGE,
    SCOPE_ZERO_CAPTURE
} ScopeZeroResult;

typedef struct
{
    uint32_t sum;             /* 全部已通过帧的 raw 总和，末尾统一四舍五入。 */
    uint16_t min_raw, max_raw;
    uint16_t mean_min, mean_max;
    uint16_t last_min, last_max, last_mean; /* 最近一帧诊断值，包括被拒绝的帧。 */
    uint16_t zero_raw;
    uint8_t frames;
} ScopeZeroCal;

/** @brief 重置多帧统计；不改动现有校准和 Flash。 */
void ScopeZero_Begin(ScopeZeroCal *state);
/** @brief 检查已停稳的 2048 点探测帧；只有 DONE 才可采用 zero_raw。 */
ScopeZeroResult ScopeZero_Accept(ScopeZeroCal *state, const ScopeFrame *frame);
/** @brief 校准结果和 Flash 记录都必须在名义零码附近。 */
bool ScopeZero_IsPlausible(uint16_t raw);
const char *ScopeZero_ResultName(ScopeZeroResult result);

#endif
