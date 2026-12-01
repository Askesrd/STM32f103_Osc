/* 输入驱动层：读取 TIM4 和三路 GPIO，生成与具体菜单功能无关的输入事件。
   本模块不直接修改采集参数或绘制屏幕，统一把事件返回给 scope_app。 */
#include "input.h"
#include "main.h"
#include "tim.h"

#define INPUT_POLL_MS        5U /* 主循环轮询的最小输入采样间隔（ms）。 */
#define DEBOUNCE_MS         20U /* 原始 GPIO 状态持续稳定的最短时间（ms）。 */
#define LONG_PRESS_MS      650U /* 由按下开始计时，达到此时间判定长按（ms）。 */
#define COUNTS_PER_STEP      2L /* 本板编码器实测约 2 个 TIM4 计数对应一格。 */

/* 不变的硬件描述：将三个按键映射到 GPIO 及其事件位。 */
typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t mask;
} KeyPin;

/* 每个按键独立的消抖/长按状态机；candidate 与 stable 不能混为一谈。 */
typedef struct
{
    bool candidate;           /* 最近看到的原始按下状态，尚可能是抖动。 */
    bool stable;              /* 连续稳定 DEBOUNCE_MS 后确认的按下状态。 */
    bool tracking_press;      /* 本次按下已被确认，可用于短/长按计时。 */
    bool long_sent;           /* 本次长按事件是否已经发出，防止重复。 */
    uint32_t candidate_since; /* 当前候选状态开始保持的时间。 */
    uint32_t pressed_at;      /* 此次有效按下对应的候选变化时间。 */
} KeyState;

static const KeyPin key_pins[] = {
    {ENC_KEY_N_GPIO_Port,  ENC_KEY_N_Pin,  INPUT_KEY_ENC},
    {RUN_KEY_N_GPIO_Port,  RUN_KEY_N_Pin,  INPUT_KEY_RUN},
    {AUTO_KEY_N_GPIO_Port, AUTO_KEY_N_Pin, INPUT_KEY_AUTO}
};

#define KEY_COUNT (sizeof(key_pins) / sizeof(key_pins[0]))

/* static 使驱动状态只存在本文件内，并在多次 Input_Poll 调用之间保留。 */
static KeyState keys[KEY_COUNT];
static uint32_t last_poll;      /* 上一次实际轮询时刻。 */
static uint16_t previous_count; /* 上次读取的 TIM4_CNT，用于计算增量。 */
static int32_t remainder;       /* 尚未转换为完整机械格的有符号余数。 */
static uint8_t held_keys;        /* 最近确认的按住状态，用于初始化界面等。 */
static bool initialized;         /* TIM4 成功启动后才允许轮询。 */

/* 读取某个按键并统一成布尔含义：true 表示按下。 */
static bool ReadKey(const KeyPin *key)
{
    /* GPIO 有外部上拉，按下时开关接地，所以物理低电平对应逻辑 true。 */
    return HAL_GPIO_ReadPin(key->port, key->pin) == GPIO_PIN_RESET;
}

/* 计算 16 位编码器计数的有符号变化量，自动处理计数器回绕。 */
static int32_t EncoderDelta(uint16_t current, uint16_t previous)
{
    /* uint16_t 转换先把差值限制在模 65536 的范围，再选择最短的有符号差。
       例：65535 -> 1 得到 +2，1 -> 65535 得到 -2。
       成立条件是两次轮询之间的实际计数变化绝对值小于 32768。 */
    uint16_t difference = (uint16_t)(current - previous);
    return (difference <= 32767U) ? (int32_t)difference
                                  : (int32_t)difference - 65536L;
}

/* 更新单个按键的状态机，并将事件 OR 到本轮公共 events 中。
   pin 描述硬件，key 保存历史状态，now 是当前毫秒时间。 */
static void UpdateKey(const KeyPin *pin, KeyState *key,
                      uint32_t now, InputEvents *events)
{
    bool raw = ReadKey(pin);

    /* 原始状态发生变化就重新计时；接触抖动不会立即改变 stable。 */
    if (raw != key->candidate)
    {
        key->candidate = raw;
        key->candidate_since = now;
    }

    /* 候选状态保持足够久，才认为真的发生按下/释放。
       使用无符号时间差，以便 HAL_GetTick() 回绕时仍能判断短时间间隔。 */
    if (key->candidate != key->stable &&
        (uint32_t)(now - key->candidate_since) >= DEBOUNCE_MS)
    {
        key->stable = key->candidate;
        if (key->stable)
        {
            /* 按下事件使用位或，保留同一轮其他按键已经产生的事件。 */
            events->pressed |= pin->mask;
            key->tracking_press = true;
            key->long_sent = false;
            key->pressed_at = key->candidate_since;
        }
        else
        {
            events->released |= pin->mask;
            /* 已经报告过长按的按键，释放时不能再产生 SHORT。 */
            if (key->tracking_press && !key->long_sent)
            {
                /* 用开始释放的时刻而非消抖结束时刻计算按住时长。
                   若轮询间隔内跨过长按阈值，也可以在此补发一次 LONG。 */
                if ((uint32_t)(key->candidate_since - key->pressed_at) >= LONG_PRESS_MS)
                {
                    events->long_press |= pin->mask;
                }
                else
                {
                    events->short_press |= pin->mask;
                }
            }
            key->tracking_press = false;
        }
    }

    /* 连续按住达到阈值时立即产生一次长按，不必等松手；已观察到释放时暂不触发。 */
    if (key->stable && key->candidate && key->tracking_press && !key->long_sent &&
        (uint32_t)(now - key->pressed_at) >= LONG_PRESS_MS)
    {
        events->long_press |= pin->mask;
        key->long_sent = true;
    }

    if (key->stable)
    {
        /* 与一次性事件不同，held 每轮都反映已确认的当前按住状态。 */
        events->held |= pin->mask;
    }
}

/* 由 ScopeApp_Init 调用：启动已经由 CubeMX 配置好的 TIM4 硬件编码器模式。 */
HAL_StatusTypeDef Input_Init(void)
{
    initialized = false;
    HAL_StatusTypeDef status = HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    if (status != HAL_OK)
    {
        return status;
    }

    uint32_t now = HAL_GetTick();
    /* 不强制清零硬件计数器，记录起始值即可从下一轮算出相对变化。 */
    previous_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    remainder = 0;
    held_keys = 0U;
    for (unsigned int i = 0U; i < KEY_COUNT; ++i)
    {
        bool held = ReadKey(&key_pins[i]);
        /* 上电时若某键已经按住，只记录状态；不把它算作新发生的短/长按。 */
        keys[i] = (KeyState){.candidate = held, .stable = held,
                             .candidate_since = now};
        if (held)
        {
            held_keys |= key_pins[i].mask;
        }
    }
    last_poll = now;
    initialized = true;
    return HAL_OK;
}

/* 主循环每轮均可调用，由本模块自行限制输入采样频率。 */
bool Input_Poll(uint32_t now_ms, InputEvents *events)
{
    if (!initialized || events == NULL ||
        (uint32_t)(now_ms - last_poll) < INPUT_POLL_MS)
    {
        return false;
    }
    last_poll = now_ms;
    /* 一次性事件只属于本轮，将输出结构体清零后重新组装。 */
    *events = (InputEvents){0};

    /* 硬件独立累加 A/B 相边沿；软件只需要周期性读取 CNT，而不是轮询 A/B。 */
    uint16_t current = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    int32_t delta = EncoderDelta(current, previous_count);
    previous_count = current;

    /* 原始计数先加到余数中，再用整数除法取完整机械格。
       余数为 -1、0 或 +1；例如两轮各 +1 得到 +1 格，+1 后 -1 则抵消。 */
    remainder += delta;
    events->encoder_steps = remainder / COUNTS_PER_STEP;
    remainder %= COUNTS_PER_STEP;
    events->encoder_raw_delta = delta;
    events->encoder_count = current;
    events->encoder_remainder = (int8_t)remainder;

    /* 每个键有自己的 KeyState，允许同时按下多个按键。 */
    for (unsigned int i = 0U; i < KEY_COUNT; ++i)
    {
        UpdateKey(&key_pins[i], &keys[i], now_ms, events);
    }
    held_keys = events->held;
    return true;
}

/* 向外只提供最近确认的状态，不暴露内部消抖变量。 */
uint8_t Input_HeldKeys(void)
{
    return held_keys;
}
