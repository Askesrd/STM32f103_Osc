#ifndef SCOPE_VIEW_H
#define SCOPE_VIEW_H

#include "stm32f1xx_hal.h"

/* 阶段 1 界面数据模型：应用层持有并更新，绘图任务启动时会复制一份快照。 */
typedef struct
{
    int32_t encoder_steps; /* 编码器自启动以来的累计机械格数。 */
    uint8_t held_keys;     /* INPUT_KEY_* 位掩码，决定三个按键标签是否高亮。 */
    char last_event[20];   /* 最近一次短/长按或旋转事件的文字。 */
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
