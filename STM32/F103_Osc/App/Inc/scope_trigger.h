#ifndef SCOPE_TRIGGER_H
#define SCOPE_TRIGGER_H

#include "scope_settings.h"

typedef struct { uint16_t low; uint16_t high; } ScopeTriggerBand;

typedef struct
{
    ScopeTriggerBand band;
    ScopeTriggerEdge edge;
    bool primed;  /* 已经到过布防侧，之后首次达到另一侧才算合格边沿。 */
} ScopeTrigger;

typedef enum { SCOPE_SCAN_NONE, SCOPE_SCAN_FOUND, SCOPE_SCAN_INVALID } ScopeScanResult;

/** @brief 将外部 mV 迟滞阈值换算为反相 ADC 的 high/low，清除上一轮布防。 */
bool ScopeTrigger_Init(ScopeTrigger *detector, const ScopeTriggerSettings *settings, const ScopeCalibration *cal);

/** @brief 顺序扫描已提交的一段样本。允许候选的最早偏移为 min_offset。
 *  之前的合格边沿仍消费并解除本次布防，避免历史不足时把旧边沿伪造成新边沿。
 *  FOUND 时返回首次合格的偏移；NONE 表示消费了整个 span，INVALID 表示 raw 不合法。
 *  调用者在扫描前后验证 DMA 窗口，检测器应使用临时副本，确认未覆盖后才提交。
 */
ScopeScanResult ScopeTrigger_Scan(ScopeTrigger *detector, const volatile uint16_t *samples,
                                  uint16_t count, uint16_t min_offset, uint16_t *at);

/** @brief 验证冻结帧中触发样本仍满足原边沿判据。 */
bool ScopeTrigger_AtThreshold(ScopeTriggerEdge edge, ScopeTriggerBand band, uint16_t previous, uint16_t raw);

#endif
