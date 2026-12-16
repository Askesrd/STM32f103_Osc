/* 三键操作规格集中于此，程序调度层只消费操作请求。 */
#include "scope_ui.h"

static int32_t Clamp(int64_t v, int32_t low, int32_t high) { return v < low ? low : v > high ? high : (int32_t)v; }
static uint8_t StepIndex(uint8_t value, int32_t steps, uint8_t count) { return (uint8_t)Clamp((int64_t)value + steps, 0, count - 1); }

void ScopeUi_Init(ScopeUi *ui) { *ui = (ScopeUi){.selected = SCOPE_FIELD_TIME}; }

static uint32_t StepField(ScopeUi *ui, ScopeSettings *s, int32_t steps)
{
    uint32_t action = SCOPE_UI_STATUS | SCOPE_UI_SETTINGS | SCOPE_UI_REARM;
    uint16_t vdiv = ScopeSettings_Vdiv(s->vdiv_index);
    switch (ui->selected)
    {
        case SCOPE_FIELD_TIME:
        {
            /* 手动 FS 时只能走到 2048 点容得下的最大时基，不能改变锁定采样率。 */
            uint8_t value = StepIndex(s->time_index, steps, ScopeSettings_MaxTimeIndex(s->rate_index) + 1U);
            if (value == s->time_index) return 0U;
            s->time_index = value; break;
        }
        case SCOPE_FIELD_VDIV:
        {
            uint8_t value = StepIndex(s->vdiv_index, steps, SCOPE_VDIV_COUNT);
            if (value == s->vdiv_index) return 0U;
            s->vdiv_index = value; action |= SCOPE_UI_PLOT; break;
        }
        case SCOPE_FIELD_Y:
        {
            int32_t value = Clamp((int64_t)s->y_offset_mv + (int64_t)steps * (vdiv / 5U), -SCOPE_Y_LIMIT_MV, SCOPE_Y_LIMIT_MV);
            if (value == s->y_offset_mv) return 0U;
            s->y_offset_mv = value; action |= SCOPE_UI_PLOT; break;
        }
        case SCOPE_FIELD_LEVEL:
        {
            int32_t value = Clamp((int64_t)s->trigger.level_mv + (int64_t)steps * (vdiv / 10U), -SCOPE_INPUT_LIMIT_MV, SCOPE_INPUT_LIMIT_MV);
            if (value == s->trigger.level_mv) return 0U;
            s->trigger.level_mv = value; action |= SCOPE_UI_PLOT; break;
        }
        case SCOPE_FIELD_EDGE:
        {
            ScopeTriggerEdge value = steps > 0 ? SCOPE_EDGE_FALLING : SCOPE_EDGE_RISING;
            if (value == s->trigger.edge) return 0U;
            s->trigger.edge = value; break;
        }
        default: return 0U;
    }
    return action;
}

static uint32_t InMenu(ScopeUi *ui, ScopeSettings *s, const InputEvents *events)
{
    const uint32_t redraw = SCOPE_UI_STATUS | SCOPE_UI_PLOT;
    uint32_t result = 0U;
    if (events->encoder_steps != 0)
    {
        if (ui->menu_edit)
        {
            if (ui->menu_item == SCOPE_MENU_MODE) ui->edit_index = StepIndex(ui->edit_index, events->encoder_steps, 3U);
            else if (ui->menu_item == SCOPE_MENU_RATE) ui->edit_index = StepIndex(ui->edit_index, events->encoder_steps, SCOPE_RATE_OPTION_COUNT);
            else if (ui->menu_item == SCOPE_MENU_HYST) ui->edit_index = StepIndex(ui->edit_index, events->encoder_steps, SCOPE_HYST_COUNT);
        }
        else ui->menu_item = (ScopeMenuItem)StepIndex((uint8_t)ui->menu_item, events->encoder_steps, SCOPE_MENU_COUNT);
        result |= redraw;
    }
    if ((events->short_press & INPUT_KEY_ENC) != 0U)
    {
        result |= redraw;
        if (ui->menu_edit)
        {
            if (ui->menu_item == SCOPE_MENU_MODE) s->trigger.mode = (ScopeTriggerMode)ui->edit_index;
            else if (ui->menu_item == SCOPE_MENU_RATE) (void)ScopeSettings_SetRate(s, ui->edit_index);
            else if (ui->menu_item == SCOPE_MENU_HYST) s->trigger.hysteresis_mv = ScopeSettings_HystAt(ui->edit_index);
            else if (ui->menu_item == SCOPE_MENU_DEFAULTS) ScopeSettings_Default(s);
            ui->menu_edit = false;
            result |= SCOPE_UI_SETTINGS | SCOPE_UI_REARM;
        }
        else if (ui->menu_item == SCOPE_MENU_EXIT)
        {
            ui->menu_open = false;
            result |= SCOPE_UI_MENU | SCOPE_UI_REARM;
        }
        else
        {
            ui->menu_edit = true;
            switch (ui->menu_item)
            {
                case SCOPE_MENU_MODE: ui->edit_index = (uint8_t)s->trigger.mode; break;
                case SCOPE_MENU_RATE: ui->edit_index = s->rate_index; break;
                case SCOPE_MENU_HYST: ui->edit_index = ScopeSettings_HystIndex(s->trigger.hysteresis_mv); break;
                default: ui->edit_index = 0U; break;
            }
        }
    }
    return result;
}

uint32_t ScopeUi_HandleEvents(ScopeUi *ui, ScopeSettings *settings, const InputEvents *events)
{
    uint32_t action = 0U;
    if (ui->held_keys != events->held) { ui->held_keys = events->held; action |= SCOPE_UI_STATUS; }

    /* 长按 ENC 优先：主界面进入菜单；编辑中返回列表；列表中退出菜单。 */
    if ((events->long_press & INPUT_KEY_ENC) != 0U)
    {
        if (ui->menu_open && ui->menu_edit) ui->menu_edit = false;
        else
        {
            ui->menu_open = !ui->menu_open;
            ui->menu_item = SCOPE_MENU_MODE;
            action |= SCOPE_UI_MENU | SCOPE_UI_REARM;
        }
        return action | SCOPE_UI_STATUS | SCOPE_UI_PLOT;
    }
    if (ui->menu_open) return action | InMenu(ui, settings, events);
    /* 主界面长按 RUN 只请求确认窗口，不同时改设置、不直接校准。 */
    if ((events->long_press & INPUT_KEY_RUN) != 0U) return action | SCOPE_UI_ZERO;

    if ((events->short_press & INPUT_KEY_ENC) != 0U)
    {
        ui->selected = (ScopeField)(((uint8_t)ui->selected + 1U) % SCOPE_FIELD_COUNT);
        action |= SCOPE_UI_STATUS | SCOPE_UI_REARM;
    }
    if (events->encoder_steps != 0) action |= StepField(ui, settings, events->encoder_steps);
    if ((events->short_press & INPUT_KEY_AUTO) != 0U) action |= SCOPE_UI_AUTOSET;
    if ((events->short_press & INPUT_KEY_RUN) != 0U) action |= SCOPE_UI_RUN;
    /* AUTO 长按保留；触发模式只在设置菜单中手动选择。 */
    return action;
}
