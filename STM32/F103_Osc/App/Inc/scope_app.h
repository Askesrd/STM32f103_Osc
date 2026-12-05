#ifndef SCOPE_APP_H
#define SCOPE_APP_H

/** @brief CubeMX 外设初始化完成后调用一次，建立安全状态、校准 ADC、初始化输入和显示。 */
void ScopeApp_Init(void);

/** @brief main 的 while(1) 中调用，推进触发采集、操作、自动设置；停采后才测量/绘图/输出日志。 */
void ScopeApp_Poll(void);

#endif
