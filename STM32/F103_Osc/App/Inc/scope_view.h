#ifndef SCOPE_VIEW_H
#define SCOPE_VIEW_H

#include "stm32f1xx_hal.h"
#include <stdbool.h>

typedef enum
{
    VIEW_CAPTURE_WAIT,  /* 等待上电稳定及 AFE 接通。 */
    VIEW_CAPTURE_READY,
    VIEW_CAPTURE_ARM,   /* 正在准备/采集；采集期间不提交 LCD 绘制。 */
    VIEW_CAPTURE_HOLD,  /* 有一帧有效冻结数据。 */
    VIEW_CAPTURE_ERROR
} ScopeViewCaptureState;

/* 阶段 2 自检界面。显示层只接收数值快照，不访问采集缓冲，也不修改参数。 */
typedef struct
{
    uint32_t rate_hz;             /* 下一次采集选定的标称采样率。 */
    uint32_t frame_rate_hz;       /* 已冻结帧的实际配置采样率，不因旋钮改变。 */
    uint16_t frame_count;         /* 0 代表当前无有效冻结帧。 */
    uint16_t frame_avg;           /* 冻结 2048 点的平均 raw，不是输入电压。 */
    uint8_t held_keys;            /* INPUT_KEY_* 位掩码，决定三个按键标签是否高亮。 */
    bool test_selected;           /* false 选 RATE，true 选 TEST。 */
    bool wrap_test;               /* 是否故意采集超过物理环长度。 */
    bool afe_on;
    ScopeViewCaptureState phase;
    char last_event[20];          /* 最近一次有效操作或状态提示。 */
} ScopeViewStatus;

/** @brief 启动 320×240 全屏首帧绘制，传入当前界面状态的地址。
 *  @return HAL_OK 表示已创建绘制任务，而非全部像素发送完毕。
 */
HAL_StatusTypeDef ScopeView_BeginInitial(const ScopeViewStatus *status);

/** @brief 启动底部 60 行状态区域的局部刷新；上方网格保持原样。 */
HAL_StatusTypeDef ScopeView_BeginStatus(const ScopeViewStatus *status);

/**
 * @brief 主循环反复调用，推进当前绘图任务；不阻塞等待整个画面结束。
 * @return HAL_BUSY 仍在绘制；HAL_OK 全部发送完成或无任务；其他值为故障。
 * @note  故障时取消绘制，进一步绘图前必须重新初始化 LCD。
 */
HAL_StatusTypeDef ScopeView_Poll(void);

#endif
