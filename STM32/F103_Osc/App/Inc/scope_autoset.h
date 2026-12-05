#ifndef SCOPE_AUTOSET_H
#define SCOPE_AUTOSET_H

#include "scope_measure.h"

typedef struct
{
    uint8_t rate_index; /* 使用菜单固定档下标 1..6。 */
    bool fixed_rate;    /* 自动设置期间尊重开始时的手动采样率锁定。 */
    bool seen;
    int32_t min_mv, max_mv;
} ScopeAutoSet;

/** @brief 自动采样率时从最高档逐级探测；固定率时只探测所选档。 */
void ScopeAutoSet_Begin(ScopeAutoSet *state, const ScopeSettings *settings);
uint32_t ScopeAutoSet_Rate(const ScopeAutoSet *state);
/** @brief 接收一次冻结探测帧的测量。true 完成并更新设置，false 继续下一档。 */
bool ScopeAutoSet_Accept(ScopeAutoSet *state, const ScopeMeasurements *measurement, ScopeSettings *settings);

#endif
