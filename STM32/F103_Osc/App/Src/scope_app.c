/* 应用调度层：唯一负责协调 board、input、ili9341 和 scope_view。
   阶段 1 只验证输入与 LCD；后续采集、触发、测量和菜单也从此处调度。 */
#include "scope_app.h"
#include "board.h"
#include "input.h"
#include "ili9341.h"
#include "scope_view.h"
#include "spi.h"
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#define UART_LOG_TIMEOUT_MS 20U    /* 一条串口日志的阻塞发送超时（ms）。 */
#define HEARTBEAT_MS        2000U  /* 每 2 秒输出一次总体状态。 */

/* 应用层显示状态机；底层另有单次 DMA 与单个绘制任务的状态。 */
typedef enum
{
    DISPLAY_FAULT,        /* 故障，或尚未准备好显示；保持背光关闭。 */
    DISPLAY_FIRST_FRAME,  /* 首次全屏绘制中，完成后才点亮背光。 */
    DISPLAY_IDLE,         /* 当前无绘制任务，可接受下一次局部刷新。 */
    DISPLAY_STATUS_FRAME /* 正在更新底部状态栏。 */
} DisplayState;

/* 应用独享的状态变量。静态存储期，程序启动时自动清零（FAULT 为 0）。 */
static struct
{
    bool input_ok;            /* 输入模块是否启动成功。 */
    bool status_dirty;        /* 界面数据发生变化，需要再刷新一次状态栏。 */
    DisplayState display;     /* 当前显示状态。 */
    ScopeViewStatus view;     /* 应用层实时界面模型；绘图层每次复制其快照。 */
    uint32_t frame_started;   /* 首帧开始时刻，用于统计发送耗时。 */
    uint32_t last_heartbeat;  /* 最近一次状态日志的时间。 */
    uint32_t uart_errors;     /* 日志格式化或发送失败次数。 */
} app;

/* 类似 printf 的格式化诊断输出：把可变参数整理成字符串后通过 USART1 发送。
   目前 ADC 未启动，允许短时阻塞；后续 scope_protocol 将负责非阻塞通信。 */
static void Log(const char *format, ...)
{
    char message[112];
    va_list args;
    va_start(args, format);
    /* 限定输出缓冲区大小，返回值可用于判断格式化失败或字符串被截断。 */
    int length = vsnprintf(message, sizeof(message), format, args);
    va_end(args);

    if (length <= 0 || (unsigned int)length >= sizeof(message) ||
        HAL_UART_Transmit(&huart1, (const uint8_t *)message,
                          (uint16_t)length, UART_LOG_TIMEOUT_MS) != HAL_OK)
    {
        ++app.uart_errors;
    }
}

/* LCD 初始化/绘制出错时统一调用：关闭背光、隔离 LCD/AFE、取消传输并报告位置。
   此后不再启动显示任务；若输入已正常初始化，主循环仍可处理输入和日志。 */
static void DisplayFault(const char *where, HAL_StatusTypeDef status)
{
    Board_Safe();
    ILI9341_AbortWrite();
    app.display = DISPLAY_FAULT;
    Log("LCD ERROR %s hal=%u; BL/OE safe, AFE OFF\r\n", where, (unsigned int)status);
}

/* main 完成所有 MX_*_Init 后调用一次，建立阶段 1 的应用初始状态。 */
void ScopeApp_Init(void)
{
    /* 1. 明确保持 AFE 和背光关闭，输出启动信息。 */
    Board_Safe();
    Log("\r\nBOOT F103_Osc stage1; AFE=OFF ADC=OFF SYSCLK=%lu\r\n",
        (unsigned long)HAL_RCC_GetSysClockFreq());

    /* 2. 先处理屏幕 GPIO 和复位，再写 ILI9341 控制器的初始化命令。 */
    Board_PrepareLcd();
    HAL_StatusTypeDef lcd_status = ILI9341_Init(&hspi1);
    if (lcd_status != HAL_OK)
    {
        DisplayFault("init", lcd_status);
    }

    /* 3. 阻塞式屏幕上电时序结束后启动输入；LCD 失败仍尝试输入测试。 */
    HAL_StatusTypeDef input_status = Input_Init();
    app.input_ok = input_status == HAL_OK;
    if (!app.input_ok)
    {
        /* TIM4 启动错误：撤销显示准备，不进入正常绘制流程。 */
        Board_Safe();
        ILI9341_AbortWrite();
        Log("INPUT ERROR TIM4 start hal=%u\r\n", (unsigned int)input_status);
        return;
    }
    app.view.held_keys = Input_HeldKeys();
    (void)snprintf(app.view.last_event, sizeof(app.view.last_event), "READY");
    Log("INPUT OK; 2 counts/step; debounce 20ms; long 650ms\r\n");

    /* 4. LCD 初始化成功才建立首帧任务；像素由后续 ScopeApp_Poll 逐步发送。 */
    if (lcd_status == HAL_OK)
    {
        app.frame_started = HAL_GetTick();
        HAL_StatusTypeDef status = ScopeView_BeginInitial(&app.view);
        if (status == HAL_OK)
        {
            app.display = DISPLAY_FIRST_FRAME;
        }
        else
        {
            DisplayFault("first window", status);
        }
    }
    app.last_heartbeat = HAL_GetTick();
}

/* 处理某一个按键本轮的事件。mask 用于取相应位，name 用于组成诊断文字。 */
static void HandleKey(const InputEvents *events, uint8_t mask, const char *name)
{
    if ((events->pressed & mask) != 0U)
    {
        Log("KEY %s DOWN\r\n", name);
    }
    if ((events->released & mask) != 0U)
    {
        Log("KEY %s UP\r\n", name);
    }

    /* DOWN/UP 只打印物理事件；LAST 只保存有实际操作含义的短按或长按。 */
    const char *action = NULL;
    if ((events->long_press & mask) != 0U) action = "LONG";
    else if ((events->short_press & mask) != 0U) action = "SHORT";

    if (action != NULL)
    {
        Log("KEY %s %s\r\n", name, action);
        (void)snprintf(app.view.last_event, sizeof(app.view.last_event), "%s %s", name, action);
        app.status_dirty = true;
    }
}

/* 将输入模块的一轮事件转换成应用层状态变化；阶段 1 不改变 ADC 或触发参数。 */
static void ProcessInput(const InputEvents *events)
{
    if (app.view.held_keys != events->held)
    {
        /* 已消抖的按住状态改变时，按钮高亮需要重新绘制。 */
        app.view.held_keys = events->held;
        app.status_dirty = true;
    }

    if (events->encoder_steps != 0)
    {
        /* 事件仅携带本轮机械格增量；应用负责累计。
           使用 64 位中间值并限制到 int32_t 范围，避免长期旋转时有符号溢出。 */
        int64_t total = (int64_t)app.view.encoder_steps + events->encoder_steps;
        if (total > INT32_MAX) total = INT32_MAX;
        if (total < INT32_MIN) total = INT32_MIN;
        app.view.encoder_steps = (int32_t)total;
        (void)snprintf(app.view.last_event, sizeof(app.view.last_event), "ROT %+ld",
                       (long)events->encoder_steps);
        app.status_dirty = true;
    }
    if (events->encoder_raw_delta != 0)
    {
        /* 即使机械格增量为 0，原始计数变化也输出，便于检查编码器余数。 */
        Log("ENC cnt=%u raw=%+ld rem=%d step=%+ld total=%ld\r\n",
            (unsigned int)events->encoder_count, (long)events->encoder_raw_delta,
            (int)events->encoder_remainder, (long)events->encoder_steps,
            (long)app.view.encoder_steps);
    }

    /* 使用同一处理函数分别解释三个键的事件位。 */
    HandleKey(events, INPUT_KEY_ENC, "ENC");
    HandleKey(events, INPUT_KEY_RUN, "RUN");
    HandleKey(events, INPUT_KEY_AUTO, "AUTO");
}

/* 显示任务调度：先推进已经开始的绘制，再在空闲且有新状态时创建局部刷新。 */
static void PollDisplay(void)
{
    if (app.display == DISPLAY_FIRST_FRAME || app.display == DISPLAY_STATUS_FRAME)
    {
        /* HAL_BUSY 是正常等待状态，不能当成错误，也不能在此循环阻塞等待。 */
        HAL_StatusTypeDef status = ScopeView_Poll();
        if (status == HAL_BUSY) return;
        if (status != HAL_OK)
        {
            DisplayFault("pixel DMA", status);
            return;
        }

        if (app.display == DISPLAY_FIRST_FRAME)
        {
            /* MCU 确认全帧发送完才开启背光；只写 LCD，无法得到面板的应答。 */
            uint32_t elapsed = HAL_GetTick() - app.frame_started;
            Board_SetBacklight(true);
            Log("LCD first frame sent in %lu ms; MADCTL=68 SPI=9MHz\r\n", (unsigned long)elapsed);
            Log("STAGE1 READY; turn encoder or press/hold ENC RUN AUTO\r\n");
        }
        app.display = DISPLAY_IDLE;
    }

    if (app.display == DISPLAY_IDLE && app.status_dirty)
    {
        /* 绘图层复制界面状态后，DMA 发送期间仍允许 input 更新应用模型。
           新输入再将 status_dirty 置位，等当前绘制完成，把多次变化合并到下一次刷新。 */
        HAL_StatusTypeDef status = ScopeView_BeginStatus(&app.view);
        if (status != HAL_OK)
        {
            DisplayFault("status window", status);
            return;
        }
        app.display = DISPLAY_STATUS_FRAME;
        app.status_dirty = false;
    }
}

/* main 的每一轮循环调用一次。没有固定 HAL_Delay；输入模块自行控制轮询频率。 */
void ScopeApp_Poll(void)
{
    uint32_t now = HAL_GetTick();
    InputEvents events;
    /* 先响应用户输入（每隔至少 5 ms 才真正读取），再推进一小步显示任务。 */
    if (app.input_ok && Input_Poll(now, &events))
    {
        ProcessInput(&events);
    }

    PollDisplay();

    /* 非阻塞的时间条件用于节流状态日志，串口发送本身在阶段 1 仍是短时阻塞。 */
    if ((uint32_t)(now - app.last_heartbeat) >= HEARTBEAT_MS)
    {
        app.last_heartbeat = now;
        const char *lcd = app.display == DISPLAY_FAULT ? "FAULT" :
                          app.display == DISPLAY_FIRST_FRAME ? "INIT" : "SENT";
        Log("STAGE1 AFE=OFF ADC=OFF LCD=%s input=%s held=%u total=%ld uart_err=%lu\r\n",
            lcd, app.input_ok ? "OK" : "ERR", (unsigned int)app.view.held_keys,
            (long)app.view.encoder_steps, (unsigned long)app.uart_errors);
    }
}
