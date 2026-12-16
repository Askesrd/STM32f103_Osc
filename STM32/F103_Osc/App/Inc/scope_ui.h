#ifndef SCOPE_UI_H
#define SCOPE_UI_H

#include "scope_settings.h"
#include "input.h"

typedef enum { SCOPE_FIELD_TIME, SCOPE_FIELD_VDIV, SCOPE_FIELD_Y, SCOPE_FIELD_LEVEL, SCOPE_FIELD_EDGE, SCOPE_FIELD_COUNT } ScopeField;
typedef enum { SCOPE_MENU_MODE, SCOPE_MENU_RATE, SCOPE_MENU_HYST, SCOPE_MENU_DEFAULTS, SCOPE_MENU_EXIT, SCOPE_MENU_COUNT } ScopeMenuItem;

typedef struct
{
    ScopeField selected;
    bool menu_open;
    bool menu_edit;
    ScopeMenuItem menu_item;
    uint8_t edit_index;
    uint8_t held_keys;
} ScopeUi;

enum
{
    SCOPE_UI_STATUS   = 1U << 0, /* 按钮高亮、选择或标签变化。 */
    SCOPE_UI_PLOT     = 1U << 1, /* 纵轴或菜单覆盖区需要重绘。 */
    SCOPE_UI_REARM    = 1U << 2, /* 活跃采集时需安全取消，从最新参数重新布防。 */
    SCOPE_UI_SETTINGS = 1U << 3,
    SCOPE_UI_RUN      = 1U << 4,
    SCOPE_UI_AUTOSET  = 1U << 5,
    SCOPE_UI_MENU     = 1U << 6,
    SCOPE_UI_ZERO     = 1U << 7  /* 长按 RUN 请求零点校准；本模块不写 Flash。 */
};

void ScopeUi_Init(ScopeUi *ui);
/** @brief 解释去抖后的事件，只改设置/菜单状态并返回请求，不接触 ADC、SPI 或 HAL 时序。 */
uint32_t ScopeUi_HandleEvents(ScopeUi *ui, ScopeSettings *settings, const InputEvents *events);

#endif
