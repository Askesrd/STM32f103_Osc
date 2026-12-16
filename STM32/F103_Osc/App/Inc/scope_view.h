#ifndef SCOPE_VIEW_H
#define SCOPE_VIEW_H

#include "scope_measure.h"
#include "scope_ui.h"
#include "scope_zero.h"

typedef enum { VIEW_POWER_WAIT, VIEW_READY, VIEW_RUNNING, VIEW_HOLD, VIEW_AUTOSET, VIEW_ZERO, VIEW_ERROR } ScopeViewPhase;
typedef enum { ZERO_VIEW_NONE, ZERO_VIEW_CONFIRM, ZERO_VIEW_COLLECT, ZERO_VIEW_SAVE, ZERO_VIEW_SUCCESS, ZERO_VIEW_FAILED } ScopeZeroViewPhase;

typedef struct
{
    ScopeSettings settings; /* 下一次采集参数、当前显示纵轴。 */
    ScopeUi ui;
    ScopeViewPhase phase;
    bool afe_on;
    bool has_frame;
    bool calibrated;
    bool zero_calibrated;
    ScopeZeroViewPhase zero_phase; /* 校准确认、进度、保存及结果窗口。 */
    ScopeZeroResult zero_result;
    uint8_t zero_frames;
    uint16_t zero_old_raw, zero_new_raw;
    ScopeMeasurements measurement;
    uint32_t frame_sequence;
    uint32_t frame_rate_hz;
    uint32_t frame_time_div_us;
    ScopeFrameReason frame_reason;
    ScopeTriggerEdge frame_edge;
    int32_t frame_level_mv;
    uint32_t overruns;
    char last_event[24];
} ScopeViewStatus;

enum
{
    SCOPE_VIEW_HEADER = 1U << 0,
    SCOPE_VIEW_PLOT   = 1U << 1,
    SCOPE_VIEW_MEAS   = 1U << 2,
    SCOPE_VIEW_FOOTER = 1U << 3,
    SCOPE_VIEW_ALL    = 15U
};

/** @brief 用冻结帧构建 300 列的上下边界；不复制 raw 帧。
 *  仅在无绘图任务时调用，后续 DMA 传输只使用这份列缓存。
 */
bool ScopeView_PrepareFrame(const ScopeFrame *frame, const ScopeSettings *settings);
void ScopeView_ClearWave(void);

/** @brief 首次全屏绘制，以及多块局部刷新；成功只表示任务已创建。 */
HAL_StatusTypeDef ScopeView_BeginInitial(const ScopeViewStatus *status);
HAL_StatusTypeDef ScopeView_BeginUpdate(const ScopeViewStatus *status, uint8_t regions);
HAL_StatusTypeDef ScopeView_Poll(void);

#endif
