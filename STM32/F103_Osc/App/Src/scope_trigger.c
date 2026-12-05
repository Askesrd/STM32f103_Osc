/* 纯软件迟滞边沿检测，不依赖 HAL。一次扫描一个连续小块，避免逐样本函数调用。 */
#include "scope_trigger.h"
#include <stddef.h>

bool ScopeTrigger_Init(ScopeTrigger *detector, const ScopeTriggerSettings *settings, const ScopeCalibration *cal)
{
    if (detector == NULL || settings == NULL || settings->level_mv < -SCOPE_INPUT_LIMIT_MV ||
        settings->level_mv > SCOPE_INPUT_LIMIT_MV || settings->hysteresis_mv == 0U ||
        settings->hysteresis_mv > 1000U || (settings->edge != SCOPE_EDGE_RISING && settings->edge != SCOPE_EDGE_FALLING) ||
        (settings->mode != SCOPE_MODE_AUTO && settings->mode != SCOPE_MODE_NORMAL && settings->mode != SCOPE_MODE_SINGLE)) return false;
    uint16_t low, high;
    if (!ScopeCalibration_MvToRaw(cal, settings->level_mv + (int32_t)settings->hysteresis_mv, &low) ||
        !ScopeCalibration_MvToRaw(cal, settings->level_mv - (int32_t)settings->hysteresis_mv, &high) ||
        high <= low) return false;
    *detector = (ScopeTrigger){.band = {.low = low, .high = high}, .edge = settings->edge, .primed = false};
    return true;
}

ScopeScanResult ScopeTrigger_Scan(ScopeTrigger *detector, const volatile uint16_t *samples,
                                  uint16_t count, uint16_t min_offset, uint16_t *at)
{
    bool primed = detector->primed;
    uint16_t low = detector->band.low, high = detector->band.high;
    /* 将边沿方向分支放在循环外，降低 500 kSa/s 时每个样本的 CPU 开销。 */
    if (detector->edge == SCOPE_EDGE_RISING)
    {
        for (uint16_t i = 0U; i < count; ++i)
        {
            uint16_t raw = samples[i];
            if (raw > 4095U) return SCOPE_SCAN_INVALID;
            if (!primed) { if (raw >= high) primed = true; }
            else if (raw <= low)
            {
                primed = false;
                if (i >= min_offset) { detector->primed = false; *at = i; return SCOPE_SCAN_FOUND; }
            }
        }
    }
    else
    {
        for (uint16_t i = 0U; i < count; ++i)
        {
            uint16_t raw = samples[i];
            if (raw > 4095U) return SCOPE_SCAN_INVALID;
            if (!primed) { if (raw <= low) primed = true; }
            else if (raw >= high)
            {
                primed = false;
                if (i >= min_offset) { detector->primed = false; *at = i; return SCOPE_SCAN_FOUND; }
            }
        }
    }
    detector->primed = primed;
    return SCOPE_SCAN_NONE;
}

bool ScopeTrigger_AtThreshold(ScopeTriggerEdge edge, ScopeTriggerBand band, uint16_t previous, uint16_t raw)
{
    if (previous > 4095U || raw > 4095U) return false;
    return edge == SCOPE_EDGE_RISING ? (previous > band.low && raw <= band.low) :
                                      (previous < band.high && raw >= band.high);
}
