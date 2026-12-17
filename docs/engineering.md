# 硬件接口与固件构建

[返回首页](../README.md) · [操作与校准](guide.md) · [样机实测](measurements.md)

## 底板和核心板

样机采用插座式 STM32F103C8T6 核心板，8 MHz 外部晶振，系统时钟 72 MHz。100 × 100 mm 四层底板集成输入调理、供电、显示接口、按键和编码器。用嘉立创 EDA 专业版打开[工程索引](../PCB/New%20Project_2026-10-14_20-59-32/New%20Project_2026-10-14_20-59-32.eprj3) 时，保留同目录的库数据、[原理图](../PCB/New%20Project_2026-10-14_20-59-32/sch/Schematic1/P1.esch2) 和 [PCB](../PCB/New%20Project_2026-10-14_20-59-32/pcb/PCB1.epcb2)。

| 接口 | 接法 |
| --- | --- |
| DC1、SW1、H1 | DC1 接中心正极的 5 V 稳压电源，SW1 控制总电源。断电时给 H1 装上 2.54 mm 短路帽，接通核心板的 5 V 支路。核心板 Type-C 保持断开 |
| RF1、H4 | BNC 中心导体与 H4.1（VIN）相连，外壳与 H4.2（GND）共地。输入仅用于 ±5 V 范围内的低压共地信号 |
| FPC2 | CL28CK231-18A，ILI9341V，320 × 240，RGB565。排线穿槽后接底面 FH12A-18S-0.5SH(55) 上接点座，金手指朝远离 PCB 的一面 |
| H2 | 1 为 GND，2 为 MCU TX，3 为 MCU RX。使用 3.3 V 逻辑的 USB 转串口模块，TX/RX 交叉接线，VCC 留空 |
| H3 | 3.3 V GPIO 扩展排针，仅供板内共地短线扩展。引脚按 1 至 10 依次为 GND、PB12、PB13、PB14、PB15、GND、PB5、PA3、PA2、PA1 |
| 核心板 SWD | SWDIO、SWCLK 和 GND 接调试器，按调试器要求接目标电压检测端。底板供电时避免再从调试器送电 |

接入信号发生器时使用 HiZ 幅度设置。若发生器仍按 50 Ω 负载显示幅度，先用参考仪器核实输入端实际电压。正弦波应满足 `|直流偏置| + Vpp / 2 ≤ 5 V`。关机前先关闭外部信号输出。

## 构建与下载

仓库已包含 STM32 HAL、CMSIS、启动文件和生成的外设初始化代码。可直接使用 CMake 3.22 或更高版本、Ninja 和 Arm GNU 工具链。终端需要能找到 `cmake`、`ninja`、`arm-none-eabi-gcc` 和 `arm-none-eabi-objcopy`。使用 VS Code 时，可打开 [F103_Osc](../STM32/F103_Osc/) 目录，通过 STM32 扩展提供的工具链选择同名预设。

从仓库根目录构建适合上板的 Release 版本。

```sh
cd STM32/F103_Osc
cmake --preset Release
cmake --build --preset Release
```

链接成功后，`build/Release/` 中会生成同一版本的 `F103_Osc.elf`、`F103_Osc.hex` 和 `F103_Osc.bin`。需要断点调试时，在固件目录执行以下命令。

```sh
cmake --preset Debug
cmake --build --preset Debug
```

1. 确认核心板从主 Flash 启动（BOOT0 置低）。断电接好 SWD，按上表接通底板电源。
2. 在 STM32CubeProgrammer 中选择 ST-LINK / SWD，连接目标芯片。在下载页面选择 `build/Release/F103_Osc.hex`，启用写入校验并下载。HEX 自带地址，若改用 BIN，起始地址为 `0x08000000`。
3. 下载校验成功后复位，等待 `READY`。短按 AUTO 即可按[首页示例](../README.md#第一次看波形)检查采集和显示。

**保留零点记录**　下载时选择只擦除程序涉及的页。整片擦除会同时清除两个校准页，需要重新[校零](guide.md#零点校准)。固件映像本身只覆盖程序区。

### 存储布局与构建结果

[链接脚本](../STM32/F103_Osc/STM32F103xx_FLASH.ld) 将 64 KiB Flash 的前 62 KiB 分配给程序，最后两个 1 KiB 页分别从 `0x0800F800`、`0x0800FC00` 开始。可用 SRAM 为 20 KiB。

在提交 `f5445a5` 的干净源码副本上，使用 Arm GNU GCC 15.3.1、CMake 4.4.3 和 Ninja 1.13.2 构建得到以下结果。

| 预设 | 应用 Flash / 63488 B | 剩余应用空间 | SRAM / 20480 B |
| --- | ---: | ---: | ---: |
| Release（`-Os`） | 40148 B | 23340 B | 17240 B |
| Debug（`-O0`） | 63168 B | 320 B | 17240 B |

SRAM 数值包含链接时预留的堆和栈。增加调试代码时需留意 Debug 的剩余空间。若要重新生成外设代码，原 [CubeMX 工程](../STM32/F103_Osc/F103_Osc.ioc) 使用 CubeMX 6.18.1 和 STM32Cube FW_F1 V1.8.7。重新生成后检查 `USER CODE` 中的应用入口、[CMake 的 App 源文件和映像生成规则](../STM32/F103_Osc/CMakeLists.txt)，以及链接脚本中的 `CALIBRATION` 区和页地址符号。

## 引脚速查

| 功能 | MCU 引脚 | 配置 |
| --- | --- | --- |
| 模拟采样 | PA0 | ADC1_IN0，12 MHz ADC 时钟，7.5 周期采样时间 |
| 模拟通路使能 | PA6 | 高有效。SPI1 为单线发送，PA6 专用于模拟通路 |
| LCD 时钟、数据 | PA5、PA7 | SPI1 SCK、MOSI，模式 0，9 MHz，只写 |
| LCD 控制 | PA4、PB0、PB1 | CS、D/C、RST |
| LCD 缓冲使能、背光 | PB11、PA8 | /OE 低有效，背光高有效 |
| 旋钮 | PB6、PB7、PB8 | TIM4 编码器 A/B，按压低有效 |
| AUTO、RUN | PB10、PB9 | SW3、SW4，按下为低电平 |
| 串口 | PA9、PA10 | USART1 TX、RX |
| 调试 | PA13、PA14 | SWDIO、SWCLK |

## 从采集到显示

[main.c](../STM32/F103_Osc/Core/Src/main.c) 完成外设初始化后调用 `ScopeApp_Init()`，主循环反复调用 [ScopeApp_Poll()](../STM32/F103_Osc/App/Src/scope_app.c)。启动时先关闭模拟通路，完成 ADC 内部校准和 LCD 首帧显示，等待至少 500 ms 再使能前端，随后留出 20 ms 稳定时间。

1. **采样**　模拟前端将输入反相并移到 ADC 可测的电压范围，名义关系为 `VADC ≈ 1.65 V − 0.25 × VIN`。TIM3 更新事件触发 ADC1，[adc_acq.c](../STM32/F103_Osc/App/Src/adc_acq.c) 让 DMA1 通道 1 将结果写入 4096 个 16 位样本组成的环形缓冲区。
2. **触发与冻结**　[scope_trigger.c](../STM32/F103_Osc/App/Src/scope_trigger.c) 按外部输入极性检查迟滞交越，VIN 上升对应 ADC 码下降。[scope_capture.c](../STM32/F103_Osc/App/Src/scope_capture.c) 保留触发前 512 点、触发点和之后 1535 点。停采后通过[冻结帧](../STM32/F103_Osc/App/Inc/scope_frame.h) 读取环内数据，避免再复制一份样本。
3. **测量与显示**　[scope_measure.c](../STM32/F103_Osc/App/Src/scope_measure.c) 统计整帧电压并估算频率。[scope_view.c](../STM32/F103_Osc/App/Src/scope_view.c) 把可见数据映射到 300 列，保留每列极值，在稀疏采样点之间连线。屏幕每次最多绘制四行，通过 [SPI DMA](../STM32/F103_Osc/App/Src/ili9341.c) 送出，像素缓冲只需 2560 B。
4. **设置与校准**　[scope_ui.c](../STM32/F103_Osc/App/Src/scope_ui.c) 处理按键和旋钮，[scope_autoset.c](../STM32/F103_Osc/App/Src/scope_autoset.c) 选择显示参数。[scope_settings.c](../STM32/F103_Osc/App/Src/scope_settings.c) 统一约束时基、采样率和电压换算。输入端短接校零后更新 `N0`，输入电压按 `VIN(mV) ≈ (N0 − 原始码) × 3.223` 计算。

[校零算法](../STM32/F103_Osc/App/Src/scope_zero.c) 要求 5 帧均值都在 1984～2112 码间，全部样本极差不超过 16 码，各帧均值极差不超过 4 码。通过后取所有样本的总平均。[存储逻辑](../STM32/F103_Osc/App/Src/scope_cal_store.c) 与 [Flash 驱动](../STM32/F103_Osc/App/Src/scope_cal_flash.c) 交替使用两页，先写数据并回读，再写提交标志。启动时选取序号最新且校验通过的记录。零码与已保存值相同时跳过擦写。

## 串口诊断

H2 使用 **115200、8N1、3.3 V 逻辑**。只查看日志时，接 GND 和 MCU TX 到转接器的 GND 和 RX 即可。上电前打开串口，依次查看以下信息。

| 字段 | 含义 |
| --- | --- |
| `BOOT F103_Osc stage5-zero` | 确认运行的固件版本 |
| `ZERO LOAD` | `source=NOMINAL n0=2048` 使用默认零点，`source=FLASH` 使用保存的零码 |
| `ADC CAL OK`、`STAGE5 READY` | ADC 内部校准通过、系统准备就绪。输入端校零另由长按 RUN 启动 |
| `FRAME`、`TRIG` | 真实触发帧的 `trig=512`，自由帧为 `65535`。采样率 `fs` 的单位为 Sa/s |
| `MEAS` | `f_mhz` 是毫赫兹，除以 1000 得 Hz。`valid` 表示测频是否有效，`ovr` 对应屏幕 `CLIP` |
| `TIMING` | `overrun` 对应屏幕 `OVR`，`period_ms` 表示相邻普通帧完成间隔，`draw_ms` 是上次波形绘制耗时 |
| `ZERO SAVE OK`、`ZERO FAIL` | 校准成功时显示旧码、新码和样本数。失败时查看 `reason` 与保留值 `kept` |

## 第三方组件

[STM32F1 HAL](../STM32/F103_Osc/Drivers/STM32F1xx_HAL_Driver/LICENSE.txt)、[CMSIS](../STM32/F103_Osc/Drivers/CMSIS/LICENSE.txt) 和 [STM32F1 设备支持文件](../STM32/F103_Osc/Drivers/CMSIS/Device/ST/STM32F1xx/LICENSE.txt) 随各自许可提供。中文点阵字形取自 Noto Sans SC，见[字形版权与 SIL OFL 1.1](../STM32/F103_Osc/App/Inc/scope_font_zh_OFL.txt)。
