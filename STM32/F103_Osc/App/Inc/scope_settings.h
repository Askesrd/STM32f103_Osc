#ifndef SCOPE_SETTINGS_H
#define SCOPE_SETTINGS_H

#include <stdint.h>
#include <stdbool.h>

#define SCOPE_TIMEBASE_COUNT 12U
#define SCOPE_RATE_OPTION_COUNT 7U /* 自动随时基 + 六个固定采样率。 */
#define SCOPE_RATE_AUTO 0U
#define SCOPE_FRAME_SAMPLE_COUNT 2048U /* 完整冻结记录的点数，最多 2047 个采样间隔。 */
#define SCOPE_VDIV_COUNT 5U
#define SCOPE_HYST_COUNT 5U
#define SCOPE_INPUT_LIMIT_MV 5000
#define SCOPE_Y_LIMIT_MV 10000
#define SCOPE_NOMINAL_ZERO_RAW 2048U
#define SCOPE_NOMINAL_UV_PER_CODE 3223U

typedef enum { SCOPE_MODE_AUTO, SCOPE_MODE_NORMAL, SCOPE_MODE_SINGLE } ScopeTriggerMode;
/* 这里的方向始终指外部 VIN；前端反相，由触发模块解释 raw 方向。 */
typedef enum { SCOPE_EDGE_RISING, SCOPE_EDGE_FALLING } ScopeTriggerEdge;

typedef struct
{
    int32_t level_mv;
    uint16_t hysteresis_mv;    /* 迟滞半宽，阈值为 level +/- hysteresis。 */
    ScopeTriggerMode mode;
    ScopeTriggerEdge edge;
} ScopeTriggerSettings;

/* 统一的输入换算：Vin = (zero_raw - raw) * uv_per_code（微伏）。
   zero_calibrated 表示已短地校零；calibrated 保留给未来完整零点/增益校准。 */
typedef struct
{
    uint16_t zero_raw;
    uint32_t uv_per_code;
    bool calibrated;
    bool zero_calibrated;
} ScopeCalibration;

typedef struct
{
    uint32_t us_per_div;
    uint32_t sample_rate_hz;
    uint16_t intervals;       /* 十格包含的采样间隔数，显示 intervals+1 个端点。 */
} ScopeTimebase;

typedef struct
{
    uint8_t time_index;
    uint8_t vdiv_index;
    uint8_t rate_index;       /* 0 随时基自动选择；其余为固定采样率菜单档。 */
    int32_t y_offset_mv;      /* 加在显示的输入电压上，正值使波形向上移动。 */
    ScopeTriggerSettings trigger;
} ScopeSettings;

void ScopeSettings_Default(ScopeSettings *settings);
/** @brief 获取自动档的默认时基/采样率配对，不包含手动覆盖。 */
const ScopeTimebase *ScopeSettings_Timebase(uint8_t index);
/** @brief 返回菜单档对应的固定采样率（Hz）；自动或越界返回 0。 */
uint32_t ScopeSettings_RateAt(uint8_t option);
/** @brief 根据设置得到实际采样率和十格的精确采样间隔，非法组合返回 false。 */
bool ScopeSettings_ResolveTimebase(const ScopeSettings *settings, ScopeTimebase *out);
/** @brief 指定采样率档允许的最长时基索引。 */
uint8_t ScopeSettings_MaxTimeIndex(uint8_t option);
/** @brief 确认采样率档；保留原时基，若超出记录容量则缩短到最大允许值。 */
bool ScopeSettings_SetRate(ScopeSettings *settings, uint8_t option);
uint16_t ScopeSettings_Vdiv(uint8_t index);
uint16_t ScopeSettings_HystAt(uint8_t index);
uint8_t ScopeSettings_HystIndex(uint16_t mv);
bool ScopeCalibration_IsValid(const ScopeCalibration *cal);
ScopeCalibration ScopeCalibration_Nominal(void);
int32_t ScopeCalibration_RawToMv(const ScopeCalibration *cal, uint16_t raw);
bool ScopeCalibration_MvToRaw(const ScopeCalibration *cal, int32_t mv, uint16_t *raw);
const char *ScopeSettings_ModeName(ScopeTriggerMode mode);
const char *ScopeSettings_EdgeName(ScopeTriggerEdge edge);

#endif
