/* 零点记录格式与双页提交协议，与 STM32 HAL 解耦，便于模拟断电/损坏测试。 */
#include "scope_cal_store.h"
#include "scope_zero.h"
#include <stddef.h>

#define RECORD_MAGIC 0x5A43U
#define RECORD_VERSION 1U
#define RECORD_COMMIT 0xA55AU
enum { W_MAGIC, W_VERSION, W_SEQ_LO, W_SEQ_HI, W_ZERO, W_CRC_LO, W_CRC_HI, W_COMMIT };
_Static_assert(W_COMMIT + 1U == SCOPE_CAL_RECORD_WORDS, "record layout mismatch");

typedef struct { uint32_t sequence; uint16_t zero_raw; uint8_t page; bool valid; } Record;

/* CRC32 IEEE，对负载半字按低字节在前逐字节计算；不包含 CRC 自身和提交标志。 */
static uint32_t PayloadCrc(const uint16_t *words)
{
    uint32_t crc = UINT32_MAX;
    for (uint8_t i = 0U; i < W_CRC_LO; ++i)
        for (uint8_t j = 0U; j < 2U; ++j)
        {
            crc ^= (uint8_t)(words[i] >> (8U * j));
            for (uint8_t bit = 0U; bit < 8U; ++bit)
                crc = (crc >> 1U) ^ ((crc & 1U) != 0U ? 0xEDB88320U : 0U);
        }
    return ~crc;
}

static bool Decode(const uint16_t *w, Record *record)
{
    uint32_t crc = (uint32_t)w[W_CRC_LO] | ((uint32_t)w[W_CRC_HI] << 16U);
    if (w[W_MAGIC] != RECORD_MAGIC || w[W_VERSION] != RECORD_VERSION || w[W_COMMIT] != RECORD_COMMIT ||
        !ScopeZero_IsPlausible(w[W_ZERO]) || crc != PayloadCrc(w)) return false;
    record->sequence = (uint32_t)w[W_SEQ_LO] | ((uint32_t)w[W_SEQ_HI] << 16U);
    record->zero_raw = w[W_ZERO];
    record->valid = true;
    return true;
}

static bool Newer(uint32_t a, uint32_t b)
{
    uint32_t distance = a - b;
    return distance != 0U && distance < 0x80000000U; /* 允许序号自然回绕。 */
}

/* 读取失败不同于记录无效：若某页无法读取，不能贸然擦掉可能唯一的旧记录。 */
static bool Latest(const ScopeCalStoreIo *io, Record *latest)
{
    if (io == NULL || io->read == NULL) return false;
    *latest = (Record){0};
    for (uint8_t page = 0U; page < SCOPE_CAL_PAGE_COUNT; ++page)
    {
        uint16_t words[SCOPE_CAL_RECORD_WORDS];
        if (!io->read(io->context, page, words)) return false;
        Record candidate = {.page = page};
        if (Decode(words, &candidate) && (!latest->valid || Newer(candidate.sequence, latest->sequence)))
            *latest = candidate;
    }
    return true;
}

bool ScopeCalStore_Load(const ScopeCalStoreIo *io, uint16_t *zero_raw)
{
    Record latest;
    if (zero_raw == NULL || !Latest(io, &latest) || !latest.valid) return false;
    *zero_raw = latest.zero_raw;
    return true;
}

bool ScopeCalStore_Save(const ScopeCalStoreIo *io, uint16_t zero_raw)
{
    Record latest;
    if (io == NULL || io->erase == NULL || io->program == NULL || !ScopeZero_IsPlausible(zero_raw) ||
        !Latest(io, &latest)) return false;
    if (latest.valid && latest.zero_raw == zero_raw) return true; /* 相同零码不再擦写。 */

    uint8_t page = latest.valid ? (uint8_t)(latest.page ^ 1U) : 0U;
    uint32_t sequence = latest.valid ? latest.sequence + 1U : 1U;
    uint16_t w[SCOPE_CAL_RECORD_WORDS] = {RECORD_MAGIC, RECORD_VERSION, (uint16_t)sequence,
        (uint16_t)(sequence >> 16U), zero_raw, 0U, 0U, RECORD_COMMIT};
    uint32_t crc = PayloadCrc(w);
    w[W_CRC_LO] = (uint16_t)crc;
    w[W_CRC_HI] = (uint16_t)(crc >> 16U);

    /* 只擦除另一页；任一步骤失败均不擦除旧有效页。 */
    if (!io->erase(io->context, page)) return false;
    for (uint8_t i = 0U; i < W_COMMIT; ++i)
        if (w[i] != UINT16_MAX && !io->program(io->context, page, i, w[i])) return false;

    uint16_t check[SCOPE_CAL_RECORD_WORDS];
    if (!io->read(io->context, page, check) || check[W_COMMIT] != UINT16_MAX) return false;
    for (uint8_t i = 0U; i < W_COMMIT; ++i)
        if (check[i] != w[i]) return false;
    /* 确认完整负载后才写入提交半字；断电时不会把半写记录当成有效数据。 */
    (void)io->program(io->context, page, W_COMMIT, w[W_COMMIT]);
    Record verify = {0};
    return io->read(io->context, page, check) && Decode(check, &verify) &&
           verify.sequence == sequence && verify.zero_raw == zero_raw;
}
