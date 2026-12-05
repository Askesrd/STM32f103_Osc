/* Auto Set 是有限次自由采集，不是 Auto 触发模式本身；逐帧推进，可被 UI 取消。 */
#include "scope_autoset.h"

void ScopeAutoSet_Begin(ScopeAutoSet *state, const ScopeSettings *settings)
{
    bool fixed = settings->rate_index != SCOPE_RATE_AUTO;
    *state = (ScopeAutoSet){.rate_index = fixed ? settings->rate_index : SCOPE_RATE_OPTION_COUNT - 1U,
        .fixed_rate = fixed};
}

uint32_t ScopeAutoSet_Rate(const ScopeAutoSet *state) { return ScopeSettings_RateAt(state->rate_index); }

static int32_t Clamp(int32_t v, int32_t low, int32_t high) { return v < low ? low : v > high ? high : v; }

static uint8_t ChooseTime(const ScopeSettings *settings, uint32_t freq_mhz)
{
    /* 十格尽量显示 4 周期，同时给每周期保留至少 5 个已采样点。 */
    ScopeSettings probe = *settings;
    uint8_t best = settings->time_index;
    uint64_t best_cost = UINT64_MAX;
    for (uint8_t i = 0U; i < SCOPE_TIMEBASE_COUNT; ++i)
    {
        ScopeTimebase tb;
        probe.time_index = i;
        if (!ScopeSettings_ResolveTimebase(&probe, &tb) ||
            (uint64_t)tb.sample_rate_hz * 1000U < (uint64_t)freq_mhz * 5U) continue;
        uint64_t cycles = (uint64_t)freq_mhz * tb.us_per_div * 10U;
        uint64_t target = 4000000000ULL; /* mHz * us: 1 周期缩放为 1e9。 */
        uint64_t cost = cycles > target ? cycles - target : target - cycles;
        if (cost < best_cost) { best_cost = cost; best = i; }
    }
    return best;
}

bool ScopeAutoSet_Accept(ScopeAutoSet *state, const ScopeMeasurements *measurement, ScopeSettings *settings)
{
    if (!state->seen) { state->min_mv = measurement->min_mv; state->max_mv = measurement->max_mv; state->seen = true; }
    else
    {
        if (measurement->min_mv < state->min_mv) state->min_mv = measurement->min_mv;
        if (measurement->max_mv > state->max_mv) state->max_mv = measurement->max_mv;
    }
    if (!measurement->frequency_valid && !state->fixed_rate && state->rate_index > 1U)
    {
        --state->rate_index;
        return false;
    }
    /* 优先采用最高档能可靠估计的周期；频率无效时不从噪声猜测。 */
    if (measurement->frequency_valid) settings->time_index = ChooseTime(settings, measurement->frequency_mhz);
    else if (state->max_mv - state->min_mv > 50) settings->time_index = ScopeSettings_MaxTimeIndex(settings->rate_index);

    uint32_t span = (uint32_t)(state->max_mv - state->min_mv);
    int32_t middle = (state->min_mv + state->max_mv) / 2;
    if (span > 50U)
    {
        settings->vdiv_index = SCOPE_VDIV_COUNT - 1U;
        for (uint8_t i = 0U; i < SCOPE_VDIV_COUNT; ++i)
            if (span <= (uint32_t)ScopeSettings_Vdiv(i) * 6U) { settings->vdiv_index = i; break; }
    }
    settings->y_offset_mv = Clamp(-middle, -SCOPE_Y_LIMIT_MV, SCOPE_Y_LIMIT_MV);
    settings->trigger.level_mv = Clamp(middle, -SCOPE_INPUT_LIMIT_MV, SCOPE_INPUT_LIMIT_MV);
    uint16_t hyst = span > 50U ? (uint16_t)Clamp((int32_t)(span / 50U), 10, 80) : 20U;
    settings->trigger.hysteresis_mv = ScopeSettings_HystAt(ScopeSettings_HystIndex(hyst));
    settings->trigger.mode = SCOPE_MODE_AUTO;
    return true;
}
