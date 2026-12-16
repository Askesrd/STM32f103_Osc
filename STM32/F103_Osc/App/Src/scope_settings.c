/* 共享参数与单位转换，避免触发、测量、绘图各使用不同的极性或比例。 */
#include "scope_settings.h"
#include <stddef.h>

static const ScopeTimebase timebases[SCOPE_TIMEBASE_COUNT] = {
    {20U, 500000U, 100U}, {50U, 500000U, 250U}, {100U, 500000U, 500U},
    {200U, 500000U, 1000U}, {400U, 500000U, 2000U}, {500U, 200000U, 1000U},
    {1000U, 200000U, 2000U}, {2000U, 100000U, 2000U}, {4000U, 50000U, 2000U},
    {5000U, 20000U, 1000U}, {10000U, 20000U, 2000U}, {20000U, 10000U, 2000U}
};
/* 菜单支持的六个固定档必须与 adc_acq 的硬件档位一致，主机回归逐档验证。 */
static const uint32_t rates[SCOPE_RATE_OPTION_COUNT] = {0U, 10000U, 20000U, 50000U, 100000U, 200000U, 500000U};
static const uint16_t vdivs[SCOPE_VDIV_COUNT] = {100U, 200U, 500U, 1000U, 2000U};
static const uint16_t hysts[SCOPE_HYST_COUNT] = {10U, 20U, 40U, 80U, 160U};

void ScopeSettings_Default(ScopeSettings *settings)
{
    *settings = (ScopeSettings){.time_index = 8U, .vdiv_index = 4U, .rate_index = SCOPE_RATE_AUTO, .y_offset_mv = 0,
        .trigger = {.level_mv = 0, .hysteresis_mv = 20U, .mode = SCOPE_MODE_AUTO, .edge = SCOPE_EDGE_RISING}};
}
const ScopeTimebase *ScopeSettings_Timebase(uint8_t index) { return index < SCOPE_TIMEBASE_COUNT ? &timebases[index] : NULL; }
uint32_t ScopeSettings_RateAt(uint8_t option) { return option < SCOPE_RATE_OPTION_COUNT ? rates[option] : 0U; }

bool ScopeSettings_ResolveTimebase(const ScopeSettings *settings, ScopeTimebase *out)
{
    if (settings == NULL || out == NULL || settings->time_index >= SCOPE_TIMEBASE_COUNT ||
        settings->rate_index >= SCOPE_RATE_OPTION_COUNT) return false;
    const ScopeTimebase *base = &timebases[settings->time_index];
    uint32_t rate = settings->rate_index == SCOPE_RATE_AUTO ? base->sample_rate_hz : rates[settings->rate_index];
    /* 十格 K = fs * us_per_div * 10 / 1e6 = (fs/1000) * us_per_div / 100。
       当前档位 fs 为整数 kSa/s，最大乘积 500 * 20000，可用 32 位计算。
       必须是整数间隔且 K+1 <= 2048，不准靠截断或拉伸虚构时基。 */
    uint32_t product = (rate / 1000U) * base->us_per_div;
    uint32_t intervals = product / 100U;
    if (rate == 0U || rate % 1000U != 0U || product % 100U != 0U ||
        intervals == 0U || intervals >= SCOPE_FRAME_SAMPLE_COUNT) return false;
    *out = (ScopeTimebase){.us_per_div = base->us_per_div, .sample_rate_hz = rate, .intervals = (uint16_t)intervals};
    return true;
}

uint8_t ScopeSettings_MaxTimeIndex(uint8_t option)
{
    if (option == SCOPE_RATE_AUTO) return SCOPE_TIMEBASE_COUNT - 1U;
    ScopeSettings probe = {.rate_index = option};
    ScopeTimebase tb;
    for (uint8_t i = SCOPE_TIMEBASE_COUNT; i > 0U; --i)
    {
        probe.time_index = i - 1U;
        if (ScopeSettings_ResolveTimebase(&probe, &tb)) return probe.time_index;
    }
    return 0U;
}

bool ScopeSettings_SetRate(ScopeSettings *settings, uint8_t option)
{
    if (settings == NULL || option >= SCOPE_RATE_OPTION_COUNT) return false;
    settings->rate_index = option;
    uint8_t max_index = ScopeSettings_MaxTimeIndex(option);
    if (settings->time_index > max_index) settings->time_index = max_index;
    return true;
}

uint16_t ScopeSettings_Vdiv(uint8_t index) { return index < SCOPE_VDIV_COUNT ? vdivs[index] : 0U; }
uint16_t ScopeSettings_HystAt(uint8_t index) { return index < SCOPE_HYST_COUNT ? hysts[index] : 0U; }

uint8_t ScopeSettings_HystIndex(uint16_t mv)
{
    for (uint8_t i = 0U; i < SCOPE_HYST_COUNT; ++i) if (hysts[i] >= mv) return i;
    return SCOPE_HYST_COUNT - 1U;
}

ScopeCalibration ScopeCalibration_Nominal(void)
{
    /* 3.3 V / 4096 / 0.25 = 3222.656 uV/码，四舍五入为 3223。 */
    return (ScopeCalibration){.zero_raw = SCOPE_NOMINAL_ZERO_RAW, .uv_per_code = SCOPE_NOMINAL_UV_PER_CODE,
        .calibrated = false, .zero_calibrated = false};
}

bool ScopeCalibration_IsValid(const ScopeCalibration *cal)
{
    /* 限制到适合当前固定量程的斜率，保证画面整数运算的范围。 */
    return cal != NULL && cal->zero_raw <= 4095U && cal->uv_per_code >= 1000U && cal->uv_per_code <= 10000U;
}

int32_t ScopeCalibration_RawToMv(const ScopeCalibration *cal, uint16_t raw)
{
    int32_t uv = ((int32_t)cal->zero_raw - (int32_t)raw) * (int32_t)cal->uv_per_code;
    return uv >= 0 ? (uv + 500) / 1000 : (uv - 500) / 1000;
}

bool ScopeCalibration_MvToRaw(const ScopeCalibration *cal, int32_t mv, uint16_t *raw)
{
    if (!ScopeCalibration_IsValid(cal) || raw == NULL) return false;
    int64_t uv = (int64_t)mv * 1000;
    int64_t gain = cal->uv_per_code;
    int64_t delta = uv >= 0 ? (uv + gain / 2) / gain : (uv - gain / 2) / gain;
    int64_t value = (int64_t)cal->zero_raw - delta;
    if (value < 0 || value > 4095) return false;
    *raw = (uint16_t)value;
    return true;
}

const char *ScopeSettings_ModeName(ScopeTriggerMode mode)
{
    switch (mode) { case SCOPE_MODE_AUTO: return "AUTO"; case SCOPE_MODE_NORMAL: return "NORMAL"; case SCOPE_MODE_SINGLE: return "SINGLE"; default: return "ERR"; }
}
const char *ScopeSettings_EdgeName(ScopeTriggerEdge edge) { return edge == SCOPE_EDGE_RISING ? "RISE" : "FALL"; }
