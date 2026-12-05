#ifndef SCOPE_MEASURE_H
#define SCOPE_MEASURE_H

#include "scope_frame.h"

typedef struct
{
    int32_t min_mv, max_mv, mean_mv;
    uint32_t vpp_mv;
    uint16_t raw_min, raw_max, raw_mean;
    uint32_t frequency_mhz;    /* 频率单位 mHz，避免 float/printf 小数。 */
    uint16_t periods;          /* 用于估频的完整周期数。 */
    bool frequency_valid;
    bool clipped;              /* ADC 近轨或超出设计的输入范围。 */
} ScopeMeasurements;

/** @brief 在完整冻结帧计算幅度、均值和可信周期频率；没有足够周期时频率无效。 */
bool ScopeMeasure_Compute(const ScopeFrame *frame, ScopeMeasurements *result);

#endif
