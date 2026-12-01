#ifndef SCOPE_APP_H
#define SCOPE_APP_H

/** @brief 在 CubeMX 外设初始化完成后调用一次，建立应用的安全状态、输入和显示。 */
void ScopeApp_Init(void);

/** @brief 在 main 的 while(1) 中反复调用，处理输入、推进显示并输出阶段状态。 */
void ScopeApp_Poll(void);

#endif
