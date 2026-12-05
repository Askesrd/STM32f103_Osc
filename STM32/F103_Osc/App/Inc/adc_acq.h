#ifndef ADC_ACQ_H
#define ADC_ACQ_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"

#define ADC_ACQ_RING_COUNT 4096U /* DMA 环中的 uint16_t 样本数，不是字节数。 */
#define ADC_ACQ_HALF_COUNT (ADC_ACQ_RING_COUNT / 2U)
#define ADC_ACQ_RATE_COUNT 6U

typedef enum
{
    ADC_ACQ_UNINITIALIZED,
    ADC_ACQ_IDLE,     /* 已校准、停止采样，可启动。 */
    ADC_ACQ_RUNNING,
    ADC_ACQ_STOPPING, /* TIM3 已停，等待最后一次转换/DMA 完成。 */
    ADC_ACQ_FROZEN,   /* DMA 已停，环归帧消费者所有，不能直接重启。 */
    ADC_ACQ_FAULT
} AdcAcqState;

/* 本次故障位，可同时出现多项。SEQUENCE/PROGRESS 表示写入历史不能被信任。 */
enum
{
    ADC_ACQ_ERR_CONFIG   = 1U << 0,
    ADC_ACQ_ERR_CAL      = 1U << 1,
    ADC_ACQ_ERR_START    = 1U << 2,
    ADC_ACQ_ERR_DMA      = 1U << 3,
    ADC_ACQ_ERR_SEQUENCE = 1U << 4,
    ADC_ACQ_ERR_PROGRESS = 1U << 5,
    ADC_ACQ_ERR_STOP     = 1U << 6,
    ADC_ACQ_ERR_ABORT    = 1U << 7
};

typedef struct
{
    uint64_t written;     /* 从本次启动起已写入环中的样本总数，包括已绕过的样本。 */
    uint32_t half_events; /* 已确认的 HT+TC 半环事件总数。 */
    uint16_t next_index;  /* 下一次 DMA 写入的物理下标，0..4095。 */
} AdcAcqProgress;

typedef struct
{
    const uint16_t *ring;     /* 仅冻结期间可读取；释放后失效。 */
    AdcAcqProgress progress; /* 停采后的最终可信写入位置。 */
    uint32_t elapsed_us;      /* TIM3 运行时长的近似微秒数（DWT 内核时钟计数）。 */
    bool timing_valid;       /* 不可用或计时跨度过长时，不报告估计采样率。 */
} AdcAcqFrozen;

/* 运行中一个物理连续的只读小块，仅在本轮主循环同步扫描。DMA 仍可能覆盖它。 */
typedef struct { const volatile uint16_t *samples; uint16_t count; } AdcAcqSpan;

/** @brief ADC1 内部校准与驱动初始化。调用前必须关闭板级 AFE。 */
HAL_StatusTypeDef AdcAcq_Init(void);

/** @brief 获取从慢到快的标称采样率（Hz），非法下标返回 0。 */
uint32_t AdcAcq_RateAt(uint8_t index);

/** @brief 按指定支持档位启动 ADC DMA，再启动 TIM3。仅 IDLE 状态允许。 */
HAL_StatusTypeDef AdcAcq_Start(uint32_t rate_hz);

/**
 * @brief 读取一次一致的逻辑写入位置。不停止 DMA，不读取样本。
 * @return HAL_OK 时 progress 有效；HAL_BUSY 时遇到半环切换，主循环稍后重试；
 *         HAL_ERROR 表示状态非法或写入进度不可信。
 */
HAL_StatusTypeDef AdcAcq_GetProgress(AdcAcqProgress *progress);

/** @brief 按一个可信进度快照访问尚在环中的已提交样本，最多 max_count 个，且不跨物理末尾。
 *  必须在同一主循环先扫描，再获取新进度验证新 written-first <= 4096，成功后才提交扫描结果。
 *  不能把此指针交给显示/测量/异步发送；冻结后使用 GetFrozen。
 */
bool AdcAcq_GetSpan(const AdcAcqProgress *snapshot, uint64_t first, uint16_t max_count, AdcAcqSpan *span);

/** @brief 先停止 TIM3，不立即关闭 ADC/DMA；随后由 Poll 等待余下数据。 */
HAL_StatusTypeDef AdcAcq_RequestStop(void);

/** @brief 主循环推进停采与故障状态机；不调用 HAL_Delay。 */
void AdcAcq_Poll(void);

/** @brief 仅在 FROZEN 时返回有效的只读缓冲及进度；其他状态返回 NULL。 */
const AdcAcqFrozen *AdcAcq_GetFrozen(void);

/** @brief 放弃冻结缓冲的所有权，允许下一次 DMA 启动。 */
HAL_StatusTypeDef AdcAcq_Release(void);

/** @brief 异常终止、停外设并丢弃本次数据；故障保持至复位。 */
void AdcAcq_Abort(void);

/** @brief 仅在序号/进度不可信且 HAL 停采清理已验证时，复位驱动状态以丢帧重布防。
 *  DMA 传输错误、启动/停采故障等仍保持 FAULT，需复位。
 */
HAL_StatusTypeDef AdcAcq_TryRecover(void);

AdcAcqState AdcAcq_GetState(void);
uint32_t AdcAcq_GetFaults(void);

#endif
