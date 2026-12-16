#ifndef SCOPE_CAL_STORE_H
#define SCOPE_CAL_STORE_H

#include <stdbool.h>
#include <stdint.h>

/* 两个 1 KiB 校准页，每页只存一个 16 字节记录。字序显式定义而非直接写 C 结构体。 */
#define SCOPE_CAL_RECORD_WORDS 8U
#define SCOPE_CAL_PAGE_COUNT 2U

typedef struct
{
    void *context;
    bool (*read)(void *context, uint8_t page, uint16_t words[SCOPE_CAL_RECORD_WORDS]);
    bool (*erase)(void *context, uint8_t page);
    bool (*program)(void *context, uint8_t page, uint8_t word, uint16_t value);
} ScopeCalStoreIo;

/** @brief 检查版本、CRC、最终提交标志和零码范围，选取最新有效记录。 */
bool ScopeCalStore_Load(const ScopeCalStoreIo *io, uint16_t *zero_raw);
/** @brief 保存到另一页，先验证数据再提交，失败时原有效页不被擦除。 */
bool ScopeCalStore_Save(const ScopeCalStoreIo *io, uint16_t zero_raw);

#endif
