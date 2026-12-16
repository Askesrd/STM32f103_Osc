#ifndef SCOPE_CAL_FLASH_H
#define SCOPE_CAL_FLASH_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 上电只读加载已保存的零码；无有效记录返回 false。 */
bool ScopeCalFlash_Load(uint16_t *zero_raw);
/** @brief 仅在 ADC、SPI 均停稳且用户确认后调用；回读验证后才返回成功。 */
bool ScopeCalFlash_Save(uint16_t zero_raw);

#endif
