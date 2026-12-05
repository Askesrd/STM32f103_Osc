#ifndef SCOPE_CAPTURE_H
#define SCOPE_CAPTURE_H

#include "scope_frame.h"

typedef enum
{
    SCOPE_CAPTURE_IDLE,
    SCOPE_CAPTURE_PREFILL,      /* 建立 512 点历史，同时消费过早边沿。 */
    SCOPE_CAPTURE_ARMED,        /* 按时间顺序寻找迟滞边沿。 */
    SCOPE_CAPTURE_POST_TRIGGER, /* 已找到触发点，等待其后 1535 点。 */
    SCOPE_CAPTURE_FREE_WAIT,    /* 主动停止/探测时等待至少 2048 点。 */
    SCOPE_CAPTURE_STOPPING,     /* TIM3 已停，等待 ADC/DMA 静止或丢弃。 */
    SCOPE_CAPTURE_FRAME_READY,
    SCOPE_CAPTURE_ERROR
} ScopeCaptureState;

enum
{
    SCOPE_CAPTURE_ERR_ACQ     = 1U << 0,
    SCOPE_CAPTURE_ERR_TIMEOUT = 1U << 1,
    SCOPE_CAPTURE_ERR_FRAME   = 1U << 2,
    SCOPE_CAPTURE_ERR_ABORT   = 1U << 3
};

typedef struct
{
    uint32_t sample_rate_hz;
    uint32_t time_div_us;
    uint16_t visible_intervals;
    ScopeTriggerSettings trigger;
    ScopeCalibration calibration;
    bool free_probe; /* Auto Set 只采一帧固定长度，不等待阈值。 */
} ScopeCaptureConfig;

typedef struct
{
    AdcAcqProgress progress;
    uint64_t scanned;       /* 已验证并消费的逻辑样本数。 */
    uint64_t target_written;/* 需要的最后一次写入总数。 */
    uint32_t peak_backlog;  /* 扫描开始/结束时最老待验证样本与写指针之差。 */
    uint32_t scan_retries;
    uint32_t elapsed_us;
    bool timing_valid;
} ScopeCaptureStats;

typedef struct
{
    uint32_t overruns;          /* 读窗口覆盖或序号不可信导致丢帧。 */
    uint32_t continuity_losses; /* 底层 HT/TC 序号/进度故障（可安全重启时）。 */
    uint32_t cancelled;         /* 参数改变等正常取消，不是 overrun。 */
    uint32_t last_adc_faults;
} ScopeCaptureDiagnostics;

HAL_StatusTypeDef ScopeCapture_Init(void);
/** @brief 布防前复制采集参数及校准；仅 IDLE 可启动。 */
HAL_StatusTypeDef ScopeCapture_Arm(const ScopeCaptureConfig *config);
/** @brief 高频调用：实时扫描、保护历史、停采并发布固定帧。 */
void ScopeCapture_Poll(void);
bool ScopeCapture_IsActive(void);
/** @brief 停止等待：已有真触发则保留后史，否则冻结最近的完整 2048 点。 */
void ScopeCapture_RequestStop(void);
/** @brief 改参数/进入菜单时正常取消，无需收齐，停稳后丢弃并返回 IDLE。 */
void ScopeCapture_Cancel(void);
const ScopeFrame *ScopeCapture_GetFrame(void);
const ScopeCaptureStats *ScopeCapture_GetStats(void);
const ScopeCaptureDiagnostics *ScopeCapture_GetDiagnostics(void);
HAL_StatusTypeDef ScopeCapture_Release(void);
void ScopeCapture_Abort(void);
ScopeCaptureState ScopeCapture_GetState(void);
uint32_t ScopeCapture_GetFaults(void);

#endif
