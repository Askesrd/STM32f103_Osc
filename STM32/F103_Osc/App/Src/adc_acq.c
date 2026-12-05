/* 硬件采集层：TIM3 决定采样节拍，ADC1 完成转换，DMA1_CH1 写入唯一的环形缓冲。
   中断只记录半环事件；主循环恢复连续的写入序号并负责安全停采。 */
#include "adc_acq.h"
#include "adc.h"
#include "tim.h"
#include <stddef.h>

#define TIMER_CLOCK_HZ      72000000U
#define TIMER_PRESCALER     71U      /* TIM3 的 CNT 频率为 1 MHz。 */
#define SNAPSHOT_TIMEOUT_MS 3U
#define DRAIN_WAIT_TICKS    2U       /* 至少经过两个 SysTick 边界（实际 >= 1 ms）。 */
#define DRAIN_TIMEOUT_MS   10U
#define DMA_BOUNDARIES     (DMA_ISR_HTIF1 | DMA_ISR_TCIF1)
#define DMA_FLAGS          (DMA_BOUNDARIES | DMA_ISR_TEIF1)
#define DMA_ENABLE_BITS    (DMA_CCR_EN | DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_TEIE)
#define DMA_LAYOUT_BITS    (DMA_CCR_DIR | DMA_CCR_CIRC | DMA_CCR_PINC | DMA_CCR_MINC | DMA_CCR_PSIZE | DMA_CCR_MSIZE | DMA_CCR_MEM2MEM)
#define DMA_LAYOUT_EXPECTED (DMA_CCR_CIRC | DMA_CCR_MINC | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0)

/* 2 的幂次长度可用掩码计算环下标；DMA 配置为 16 bit 半字宽度。 */
_Static_assert((ADC_ACQ_RING_COUNT & (ADC_ACQ_RING_COUNT - 1U)) == 0U,
               "DMA ring must have a power-of-two length");
static _Alignas(4) uint16_t adc_ring[ADC_ACQ_RING_COUNT];

static const uint32_t rates[ADC_ACQ_RATE_COUNT] = {10000U, 20000U, 50000U, 100000U, 200000U, 500000U};

static struct
{
    AdcAcqState state;          /* 主循环独占的状态。 */
    volatile bool accept_irq;  /* 只有本次 DMA 已布防时才接收 ADC 回调。 */
    volatile uint32_t epochs;  /* HT、TC 依次加 1；一个 epoch 表示 2048 点。 */
    volatile uint32_t faults;  /* ISR 和主循环共享，只在受保护的操作中置位。 */
    uint64_t last_written;     /* 上一次成功快照，不允许逻辑写入序号倒退。 */
    uint32_t snapshot_since;
    bool snapshot_waiting;
    bool cleanup_ok;          /* 故障后 HAL 是否完成干净收尾，决定是否允许丢帧重启。 */
    bool cycle_counter;
    uint32_t start_tick;
    uint32_t start_cycle;
    uint32_t stop_tick;
    AdcAcqFrozen frozen;
} acq;

/* 保存进入前的 PRIMASK；退出临界区时恢复原来状态，而非无条件开中断。 */
static uint32_t LockIrq(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return saved;
}

static void UnlockIrq(uint32_t saved)
{
    __DMB();
    __set_PRIMASK(saved);
}

/* 出现错误时先在极短临界区停止新触发，随后主循环负责 HAL 停采与清理。
   不在 ISR 中调用阻塞式 HAL API，也不在 ISR 中处理任何数组/显示/串口。 */
static void SignalFault(uint32_t reason)
{
    uint32_t saved = LockIrq();
    acq.faults |= reason;
    TIM3->CR1 &= ~TIM_CR1_CEN;
    UnlockIrq(saved);
}

/* 主循环故障出口；不可信的数据绝不变成冻结帧。借助 HAL 正常收尾，
   若 HAL 本身失败，再直接确保 TIM3/ADC/DMA 禁用；保持故障，需复位重启。 */
static void Fail(uint32_t reason)
{
    SignalFault(reason);
    uint32_t saved = LockIrq();
    acq.accept_irq = false;
    UnlockIrq(saved);

    HAL_StatusTypeDef timer_status = HAL_TIM_Base_Stop(&htim3);
    HAL_StatusTypeDef adc_status = HAL_ADC_Stop_DMA(&hadc1);
    ADC1->CR2 &= ~(ADC_CR2_EXTTRIG | ADC_CR2_DMA | ADC_CR2_ADON);
    DMA1_Channel1->CCR &= ~DMA_ENABLE_BITS;
    __HAL_DMA_CLEAR_FLAG(hadc1.DMA_Handle, DMA_FLAG_GL1);
    HAL_NVIC_ClearPendingIRQ(DMA1_Channel1_IRQn);
    acq.cleanup_ok = timer_status == HAL_OK && adc_status == HAL_OK &&
                     hadc1.DMA_Handle->State == HAL_DMA_STATE_READY;
    acq.frozen.ring = NULL;
    acq.state = ADC_ACQ_FAULT;
}

uint32_t AdcAcq_RateAt(uint8_t index)
{
    return index < ADC_ACQ_RATE_COUNT ? rates[index] : 0U;
}

HAL_StatusTypeDef AdcAcq_Init(void)
{
    if (acq.state != ADC_ACQ_UNINITIALIZED) return HAL_ERROR;

    /* 当前 CubeMX 将时钟配置为 APB1 36 MHz，定时器取两倍 72 MHz。
       防止以后改动时钟树后仍默默按旧采样率标称数据。 */
    uint32_t pclk = HAL_RCC_GetPCLK1Freq();
    uint32_t timclk = pclk == HAL_RCC_GetHCLKFreq() ? pclk : 2U * pclk;
    if (timclk != TIMER_CLOCK_HZ || hadc1.Instance != ADC1 || htim3.Instance != TIM3 ||
        hadc1.DMA_Handle == NULL || hadc1.DMA_Handle->Instance != DMA1_Channel1 ||
        (DMA1_Channel1->CCR & DMA_LAYOUT_BITS) != DMA_LAYOUT_EXPECTED)
    {
        /* DMA 必须为外设到内存、地址仅在内存端自增、两端半字宽度；否则会错写数组。
           若句柄未正确链接，不调用依赖该句柄的 HAL 停止函数。 */
        SignalFault(ADC_ACQ_ERR_CONFIG);
        ADC1->CR2 &= ~(ADC_CR2_EXTTRIG | ADC_CR2_DMA | ADC_CR2_ADON);
        DMA1_Channel1->CCR &= ~DMA_ENABLE_BITS;
        acq.state = ADC_ACQ_FAULT;
        return HAL_ERROR;
    }

    if (HAL_TIM_Base_Stop(&htim3) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK || HAL_ADC_Stop(&hadc1) != HAL_OK)
    {
        Fail(ADC_ACQ_ERR_CAL);
        return HAL_ERROR;
    }

    /* 校准结束后 ADC 已禁用，后续写 TIM3 UG（产生 TRGO）也不会错误采样。 */
    ADC1->CR2 &= ~ADC_CR2_EXTTRIG;

    /* Cortex-M3 的 DWT 周期计数仅用于自检估计采样速率，不参与触发或采样。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) == 0U)
    {
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        acq.cycle_counter = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U;
    }
    acq.state = ADC_ACQ_IDLE;
    return HAL_OK;
}

HAL_StatusTypeDef AdcAcq_Start(uint32_t rate_hz)
{
    if (acq.state != ADC_ACQ_IDLE) return HAL_BUSY;
    bool legal = false;
    for (uint8_t i = 0U; i < ADC_ACQ_RATE_COUNT; ++i)
        if (rates[i] == rate_hz) legal = true;
    if (!legal) return HAL_ERROR;

    /* 先停硬件并设定分频与重装载值。UG 会立即更新 PSC、清除预分频器
       并发出 TRGO，因此此刻一定不能让 ADC 处于外部触发使能状态。 */
    if (HAL_TIM_Base_Stop(&htim3) != HAL_OK || (ADC1->CR2 & ADC_CR2_ADON) != 0U ||
        (DMA1_Channel1->CCR & DMA_CCR_EN) != 0U ||
        (DMA1_Channel1->CCR & DMA_LAYOUT_BITS) != DMA_LAYOUT_EXPECTED)
    {
        Fail(ADC_ACQ_ERR_START);
        return HAL_ERROR;
    }
    ADC1->CR2 &= ~ADC_CR2_EXTTRIG;
    TIM3->PSC = TIMER_PRESCALER;
    htim3.Init.Period = 1000000U / rate_hz - 1U;
    TIM3->ARR = htim3.Init.Period;
    TIM3->CNT = 0U;
    TIM3->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
    __HAL_DMA_CLEAR_FLAG(hadc1.DMA_Handle, DMA_FLAG_GL1);
    HAL_NVIC_ClearPendingIRQ(DMA1_Channel1_IRQn);

    uint32_t saved = LockIrq();
    acq.epochs = 0U;
    acq.faults = 0U;
    acq.accept_irq = true;
    UnlockIrq(saved);
    acq.last_written = 0U;
    acq.snapshot_waiting = false;
    acq.cleanup_ok = false;
    acq.frozen = (AdcAcqFrozen){0};

    /* HAL 的 pData 参数虽为 uint32_t*，但实际搬运宽度由 DMA 半字配置决定。
       本版 F1 HAL_ADC_Start_DMA 内部未传播 HAL_DMA_Start_IT 的返回值，
       所以额外核对 DMA 已经真正就绪，避免只有 TIM3 在跑。 */
    HAL_StatusTypeDef status = HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_ring, ADC_ACQ_RING_COUNT);
    if (status != HAL_OK || hadc1.DMA_Handle->State != HAL_DMA_STATE_BUSY ||
        (DMA1_Channel1->CCR & DMA_ENABLE_BITS) != DMA_ENABLE_BITS ||
        DMA1_Channel1->CNDTR != ADC_ACQ_RING_COUNT ||
        (ADC1->CR2 & (ADC_CR2_ADON | ADC_CR2_EXTTRIG | ADC_CR2_DMA)) !=
        (ADC_CR2_ADON | ADC_CR2_EXTTRIG | ADC_CR2_DMA) || acq.faults != 0U)
    {
        Fail(ADC_ACQ_ERR_START);
        return HAL_ERROR;
    }

    /* 最后才启动计时器。每一次 CNT 溢出更新事件对应一次 ADC 规则组转换。 */
    acq.start_tick = HAL_GetTick();
    acq.start_cycle = DWT->CYCCNT;
    if (HAL_TIM_Base_Start(&htim3) != HAL_OK || (TIM3->CR1 & TIM_CR1_CEN) == 0U)
    {
        Fail(ADC_ACQ_ERR_START);
        return HAL_ERROR;
    }
    acq.state = ADC_ACQ_RUNNING;
    return HAL_OK;
}

/* HAL 已清除触发本回调的 HT/TC 标志；若还有另外一个待处理标志，
   可能已漏数或次序不明。保守丢帧，而不是把两个布尔标志猜成连续数据。 */
static void Boundary(ADC_HandleTypeDef *adc, bool is_full)
{
    if (adc != &hadc1 || !acq.accept_irq || acq.faults != 0U) return;
    uint32_t pending = DMA1->ISR & DMA_FLAGS;
    if ((pending & DMA_ISR_TEIF1) != 0U)
    {
        SignalFault(ADC_ACQ_ERR_DMA);
        return;
    }
    if ((pending & DMA_BOUNDARIES) != 0U ||
        ((acq.epochs & 1U) != (is_full ? 1U : 0U)) || acq.epochs == UINT32_MAX)
    {
        SignalFault(ADC_ACQ_ERR_SEQUENCE);
        return;
    }
    ++acq.epochs;
}

/* 半传输中断：第 2048、6144... 个样本已经写入。 */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    Boundary(hadc, false);
}

/* 全传输中断：第 4096、8192... 个样本已经写入，DMA 即将/已回绕。 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    Boundary(hadc, true);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1 && acq.accept_irq) SignalFault(ADC_ACQ_ERR_DMA);
}

HAL_StatusTypeDef AdcAcq_GetProgress(AdcAcqProgress *progress)
{
    if (progress == NULL || (acq.state != ADC_ACQ_RUNNING && acq.state != ADC_ACQ_STOPPING))
        return HAL_ERROR;

    /* 关闭 CPU 中断并不会停止 DMA！同时抓取 ISR 序号、CNDTR 及其前后的
       硬件标志，确保序号与 DMA 的当前半环相符。临界区只有少量寄存器读取。 */
    uint32_t saved = LockIrq();
    uint32_t epochs = acq.epochs;
    uint32_t pending = DMA1->ISR & DMA_FLAGS;
    uint32_t remaining = DMA1_Channel1->CNDTR;
    pending |= DMA1->ISR & DMA_FLAGS;
    uint32_t faults = acq.faults;
    UnlockIrq(saved);

    if (faults != 0U || (pending & DMA_ISR_TEIF1) != 0U || (pending & DMA_BOUNDARIES) == DMA_BOUNDARIES)
    {
        Fail(((pending & DMA_ISR_TEIF1) != 0U ? ADC_ACQ_ERR_DMA : 0U) |
             ((pending & DMA_BOUNDARIES) == DMA_BOUNDARIES ? ADC_ACQ_ERR_SEQUENCE : 0U));
        return HAL_ERROR;
    }
    if (remaining > ADC_ACQ_RING_COUNT || (DMA1_Channel1->CCR & DMA_CCR_EN) == 0U)
    {
        Fail(ADC_ACQ_ERR_PROGRESS);
        return HAL_ERROR;
    }

    /* CNDTR 从 4096 递减到 0 后重装。边界标志尚未被 ISR 消费或
       CNDTR 正在重装时不能配对，立即返回，给中断机会，再重新抓取。 */
    uint32_t index = ADC_ACQ_RING_COUNT - remaining;
    bool coherent = pending == 0U && remaining != 0U && (index / ADC_ACQ_HALF_COUNT) == (epochs & 1U);
    if (coherent)
    {
        uint64_t written = (uint64_t)epochs * ADC_ACQ_HALF_COUNT + (index & (ADC_ACQ_HALF_COUNT - 1U));
        if (written >= acq.last_written)
        {
            acq.last_written = written;
            acq.snapshot_waiting = false;
            *progress = (AdcAcqProgress){.written = written, .half_events = epochs, .next_index = (uint16_t)index};
            return HAL_OK;
        }
    }

    uint32_t now = HAL_GetTick();
    if (!acq.snapshot_waiting)
    {
        acq.snapshot_waiting = true;
        acq.snapshot_since = now;
    }
    else if ((uint32_t)(now - acq.snapshot_since) >= SNAPSHOT_TIMEOUT_MS)
    {
        Fail(ADC_ACQ_ERR_PROGRESS);
        return HAL_ERROR;
    }
    return HAL_BUSY;
}

bool AdcAcq_GetSpan(const AdcAcqProgress *snapshot, uint64_t first, uint16_t max_count, AdcAcqSpan *span)
{
    if (span == NULL || snapshot == NULL || max_count == 0U || acq.state != ADC_ACQ_RUNNING ||
        first >= snapshot->written || snapshot->written - first > ADC_ACQ_RING_COUNT) return false;
    uint16_t index = (uint16_t)(first & (ADC_ACQ_RING_COUNT - 1U));
    uint32_t available = (uint32_t)(snapshot->written - first);
    uint32_t contiguous = ADC_ACQ_RING_COUNT - index;
    if (available > contiguous) available = contiguous;
    if (available > max_count) available = max_count;
    __DMB(); /* 在寄存器进度已确认后，才允许执行对 SRAM 的 volatile 样本读。 */
    span->samples = &adc_ring[index];
    span->count = (uint16_t)available;
    return true;
}

HAL_StatusTypeDef AdcAcq_RequestStop(void)
{
    if (acq.state != ADC_ACQ_RUNNING) return HAL_BUSY;
    if (HAL_TIM_Base_Stop(&htim3) != HAL_OK || (TIM3->CR1 & TIM_CR1_CEN) != 0U)
    {
        Fail(ADC_ACQ_ERR_STOP);
        return HAL_ERROR;
    }

    /* DWT 与 TIM3 都由同一晶振派生，只能自检节拍，不能校准晶振绝对误差。
       采样计时只覆盖 TIM3 运行时间，不把后面等待 DMA 静止的时间算进去。 */
    uint32_t cycles = DWT->CYCCNT - acq.start_cycle;
    acq.stop_tick = HAL_GetTick();
    uint32_t hclk = HAL_RCC_GetHCLKFreq();
    uint32_t clocks_per_us = hclk / 1000000U;
    const uint32_t elapsed_ms = acq.stop_tick - acq.start_tick;
    if (acq.cycle_counter && clocks_per_us != 0U && cycles != 0U &&
        ((uint64_t)elapsed_ms + 2U) * (hclk / 1000U) < UINT32_MAX)
    {
        acq.frozen.elapsed_us = cycles / clocks_per_us;
        acq.frozen.timing_valid = acq.frozen.elapsed_us != 0U;
    }
    acq.state = ADC_ACQ_STOPPING;
    return HAL_OK;
}

void AdcAcq_Poll(void)
{
    if (acq.state != ADC_ACQ_RUNNING && acq.state != ADC_ACQ_STOPPING) return;
    if (acq.faults != 0U)
    {
        Fail(0U);
        return;
    }
    if (acq.state == ADC_ACQ_RUNNING) return;

    /* 停 TIM3 后可能还有一个正在转换的样本。ADC 转换约 1.67 us；
       不阻塞地等待 >= 1ms，再核对最终 CNDTR 没有继续变化。 */
    uint32_t elapsed = HAL_GetTick() - acq.stop_tick;
    if (elapsed < DRAIN_WAIT_TICKS) return;
    if (elapsed >= DRAIN_TIMEOUT_MS)
    {
        Fail(ADC_ACQ_ERR_STOP);
        return;
    }

    AdcAcqProgress progress;
    if (AdcAcq_GetProgress(&progress) != HAL_OK) return;
    uint32_t expected = ADC_ACQ_RING_COUNT - progress.next_index;
    uint32_t saved = LockIrq();
    bool stationary = acq.faults == 0U && acq.epochs == progress.half_events &&
                      DMA1_Channel1->CNDTR == expected && (DMA1->ISR & DMA_FLAGS) == 0U &&
                      (TIM3->CR1 & TIM_CR1_CEN) == 0U;
    if (stationary) acq.accept_irq = false;
    UnlockIrq(saved);
    if (!stationary) return; /* 主循环稍后复查，超时进入故障。 */

    /* 确认可停后关闭 ADC DMA；F1 HAL 的 DMA Abort 不重置 CNDTR。
       再次验证 DMA 禁用且没有写入新位置，才正式交出缓冲的只读所有权。 */
    HAL_StatusTypeDef status = HAL_ADC_Stop_DMA(&hadc1);
    ADC1->CR2 &= ~ADC_CR2_EXTTRIG;
    if (status != HAL_OK || (DMA1_Channel1->CCR & DMA_CCR_EN) != 0U ||
        (ADC1->CR2 & (ADC_CR2_ADON | ADC_CR2_DMA)) != 0U ||
        DMA1_Channel1->CNDTR != expected || acq.faults != 0U)
    {
        Fail(ADC_ACQ_ERR_STOP);
        return;
    }
    __DMB();
    acq.frozen.progress = progress;
    acq.frozen.ring = adc_ring;
    acq.state = ADC_ACQ_FROZEN;
}

const AdcAcqFrozen *AdcAcq_GetFrozen(void)
{
    return acq.state == ADC_ACQ_FROZEN ? &acq.frozen : NULL;
}

HAL_StatusTypeDef AdcAcq_Release(void)
{
    if (acq.state != ADC_ACQ_FROZEN) return HAL_ERROR;
    acq.frozen.ring = NULL;
    acq.state = ADC_ACQ_IDLE;
    return HAL_OK;
}

void AdcAcq_Abort(void)
{
    if (acq.state == ADC_ACQ_RUNNING || acq.state == ADC_ACQ_STOPPING || acq.state == ADC_ACQ_FROZEN)
        Fail(ADC_ACQ_ERR_ABORT);
}

HAL_StatusTypeDef AdcAcq_TryRecover(void)
{
    const uint32_t recoverable = ADC_ACQ_ERR_SEQUENCE | ADC_ACQ_ERR_PROGRESS;
    if (acq.state != ADC_ACQ_FAULT || !acq.cleanup_ok || acq.faults == 0U ||
        (acq.faults & ~recoverable) != 0U || (TIM3->CR1 & TIM_CR1_CEN) != 0U ||
        (ADC1->CR2 & (ADC_CR2_ADON | ADC_CR2_EXTTRIG | ADC_CR2_DMA)) != 0U ||
        (DMA1_Channel1->CCR & DMA_CCR_EN) != 0U || hadc1.DMA_Handle->State != HAL_DMA_STATE_READY)
        return HAL_ERROR;
    /* 上一次缓冲及结果全部无效，错误位供上层记录；Start 会重置本次计算。 */
    acq.frozen.ring = NULL;
    acq.state = ADC_ACQ_IDLE;
    return HAL_OK;
}

AdcAcqState AdcAcq_GetState(void) { return acq.state; }
uint32_t AdcAcq_GetFaults(void) { return acq.faults; }
