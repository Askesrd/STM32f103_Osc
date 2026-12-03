#ifndef SCOPE_CAPTURE_H
#define SCOPE_CAPTURE_H

#include "scope_frame.h"

typedef enum
{
    SCOPE_CAPTURE_IDLE,
    SCOPE_CAPTURE_COLLECTING, /* DMA 循环填充，等待达到本次目标写入总数。 */
    SCOPE_CAPTURE_STOPPING,   /* 停止 TIM3 后，等待并确认最终 DMA 位置。 */
    SCOPE_CAPTURE_FRAME_READY,
    SCOPE_CAPTURE_ERROR
} ScopeCaptureState;

enum
{
    SCOPE_CAPTURE_ERR_ACQ     = 1U << 0, /* 下层 ADC/TIM/DMA 故障。 */
    SCOPE_CAPTURE_ERR_TIMEOUT = 1U << 1, /* 未在预计时间内取得足量样本。 */
    SCOPE_CAPTURE_ERR_FRAME   = 1U << 2, /* 冻结数据不满足帧的约束。 */
    SCOPE_CAPTURE_ERR_ABORT   = 1U << 3
};

/* 阶段 2 的调试信息：记录最终写入进度、此次目标及计时，非产品测量结果。 */
typedef struct
{
    AdcAcqProgress progress;
    uint32_t target_samples;
    uint32_t elapsed_us;
    bool timing_valid;
} ScopeCaptureStats;

/** @brief 校准 ADC 并建立采集状态机。AFE 必须关闭。 */
HAL_StatusTypeDef ScopeCapture_Init(void);

/** @brief 从 IDLE 布防一次定长采集：达到目标总数后冻结最近 2048 点。
 *  @param rate_hz 支持的采样率（Hz）。
 *  @param target_samples 本次至少要写入的点数，可以大于物理环长度来验证回绕。
 */
HAL_StatusTypeDef ScopeCapture_Arm(uint32_t rate_hz, uint32_t target_samples);

/** @brief 主循环调用；主动检查写入进度、达到目标时停采，静止后发布冻结帧。 */
void ScopeCapture_Poll(void);

/** @brief 正在采集时请求尽早冻结一个完整帧；不满 2048 点时等到收齐。 */
void ScopeCapture_RequestStop(void);

/** @brief 获取已冻结帧及该次采集诊断信息；非 FRAME_READY 状态返回 NULL。 */
const ScopeFrame *ScopeCapture_GetFrame(void);
const ScopeCaptureStats *ScopeCapture_GetStats(void);

/** @brief 测量/显示/发送均不再使用该帧时调用，交还 DMA 缓冲。 */
HAL_StatusTypeDef ScopeCapture_Release(void);

/** @brief 异常退出并丢弃数据，停止 ADC 和 TIM3，保持故障状态。 */
void ScopeCapture_Abort(void);

ScopeCaptureState ScopeCapture_GetState(void);
uint32_t ScopeCapture_GetFaults(void);

#endif
