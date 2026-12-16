/* STM32F103C8 专用校准页访问。擦除地址来自链接脚本，并进行固定边界复核。 */
#include "scope_cal_flash.h"
#include "scope_cal_store.h"
#include "stm32f1xx_hal.h"
#include <stddef.h>

extern const uint8_t __scope_cal_page_a[];
extern const uint8_t __scope_cal_page_b[];
extern const uint8_t __scope_cal_end[];

_Static_assert(FLASH_PAGE_SIZE == 1024U, "F103C8 calibration expects 1KiB Flash pages");
_Static_assert(SCOPE_CAL_RECORD_WORDS * sizeof(uint16_t) <= FLASH_PAGE_SIZE, "record exceeds page");

static bool LayoutOk(void)
{
    uint16_t size_kib = *(volatile const uint16_t *)(uintptr_t)FLASH_SIZE_DATA_REGISTER;
    /* 即使芯片读出 128 KiB，也只使用官方 C8 的 64 KiB 地址范围。 */
    return (size_kib == 64U || size_kib == 128U) &&
        (uintptr_t)__scope_cal_page_a == 0x0800F800U &&
        (uintptr_t)__scope_cal_page_b == 0x0800FC00U &&
        (uintptr_t)__scope_cal_end == 0x08010000U;
}

static uintptr_t PageAddress(uint8_t page)
{
    return page == 0U ? (uintptr_t)__scope_cal_page_a : (uintptr_t)__scope_cal_page_b;
}

static bool Read(void *context, uint8_t page, uint16_t words[SCOPE_CAL_RECORD_WORDS])
{
    (void)context;
    if (page >= SCOPE_CAL_PAGE_COUNT) return false;
    const volatile uint16_t *source = (const volatile uint16_t *)PageAddress(page);
    for (uint8_t i = 0U; i < SCOPE_CAL_RECORD_WORDS; ++i) words[i] = source[i];
    return true;
}

static bool Erase(void *context, uint8_t page)
{
    (void)context;
    if (page >= SCOPE_CAL_PAGE_COUNT) return false;
    FLASH_EraseInitTypeDef request = {.TypeErase = FLASH_TYPEERASE_PAGES,
        .PageAddress = (uint32_t)PageAddress(page), .NbPages = 1U};
    uint32_t page_error = UINT32_MAX;
    return HAL_FLASHEx_Erase(&request, &page_error) == HAL_OK && page_error == UINT32_MAX;
}

static bool Program(void *context, uint8_t page, uint8_t word, uint16_t value)
{
    (void)context;
    if (page >= SCOPE_CAL_PAGE_COUNT || word >= SCOPE_CAL_RECORD_WORDS) return false;
    uintptr_t address = PageAddress(page) + (uintptr_t)word * sizeof(uint16_t);
    return HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, (uint32_t)address, value) == HAL_OK &&
           *(volatile const uint16_t *)address == value;
}

static const ScopeCalStoreIo flash_io = {.context = NULL, .read = Read, .erase = Erase, .program = Program};

bool ScopeCalFlash_Load(uint16_t *zero_raw)
{
    return LayoutOk() && ScopeCalStore_Load(&flash_io, zero_raw);
}

bool ScopeCalFlash_Save(uint16_t zero_raw)
{
    if (!LayoutOk() || HAL_FLASH_Unlock() != HAL_OK) return false;
    bool saved = ScopeCalStore_Save(&flash_io, zero_raw);
    HAL_StatusTypeDef locked = HAL_FLASH_Lock();
    return saved && locked == HAL_OK;
}
