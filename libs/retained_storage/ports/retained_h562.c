#include "retained_h562.h"
#include "main.h"
#include "stm32h5xx_ll_icache.h"
#include <string.h>

static volatile uintptr_t read_start, read_end;
static volatile bool read_failed;

static bool wait_cache(void)
{
    const uint32_t start = HAL_GetTick();
    unsigned budget = 10000000u;
    while ((ICACHE->SR & ICACHE_SR_BUSYF) != 0u)
        if (--budget == 0 || (uint32_t)(HAL_GetTick() - start) >= 100u) return false;
    return true;
}

bool retained_h562_uid(uint8_t uid[12])
{
    if (uid == NULL) return false;
    const bool enabled = LL_ICACHE_IsEnabled() != 0u;
    LL_ICACHE_Disable();
    __DSB(); __ISB();
    if (!wait_cache()) { if (enabled) LL_ICACHE_Enable(); return false; }
    for (unsigned i = 0; i < 3; ++i) {
        const uint32_t word = ((const volatile uint32_t *)UID_BASE)[i];
        for (unsigned j = 0; j < 4; ++j) uid[i * 4 + j] = (uint8_t)(word >> (j * 8));
    }
    __DSB();
    if (enabled) LL_ICACHE_Enable();
    __ISB();
    bool zero = true, erased = true;
    for (unsigned i = 0; i < 12; ++i) { zero &= uid[i] == 0; erased &= uid[i] == 255; }
    return !zero && !erased;
}

static bool range(uintptr_t address, uint32_t length, uintptr_t base)
{
    return address >= base && address <= base + RETAINED_PARTITION_SIZE &&
        length <= base + RETAINED_PARTITION_SIZE - address;
}

bool retained_h562_ecc_nmi(uint32_t rcc_cifr, uint32_t ecc)
{
    if (read_end == 0 || (rcc_cifr & RCC_CIFR_HSECSSF) != 0 ||
        (ecc & FLASH_ECCR_ECCD) == 0 ||
        (ecc & (FLASH_ECCR_OBK_ECC | FLASH_ECCR_DATA_ECC | FLASH_ECCR_SYSF_ECC |
                FLASH_ECCR_OTP_ECC)) != 0) return false;
    const uintptr_t address = FLASH_BASE + ((ecc & FLASH_ECCR_BK_ECC) ? 0x80000u : 0u) +
        ((uintptr_t)(ecc & FLASH_ECCR_ADDR_ECC) << 4u);
    if (address < (read_start & ~(uintptr_t)15u) || address >= read_end) return false;
    read_failed = true;
    SET_BIT(FLASH->ECCDETR, FLASH_ECCR_ECCD);
    __DSB();
    return true;
}

static bool read_flash(uintptr_t address, void *data, uint32_t length, void *user)
{
    (void)user;
    bool allowed = range(address, length, RETAINED_FACTORY_BASE);
#if ICM_PERSIST_DEDICATED_BACKUP
    allowed = allowed || range(address, length, RETAINED_CAL_BASE);
#endif
    if (data == NULL || length == 0 || read_end != 0 || !allowed) return false;
    read_failed = false;
    read_start = address;
    read_end = address + length;
    __DSB();
    memcpy(data, (const void *)address, length);
    __DSB();
    read_end = 0;
    return !read_failed;
}

/* Only the IMU maintenance path references these writers. Factory Data has
 * no application writer; production tooling programs it over SWD. */
#if ICM_PERSIST_DEDICATED_BACKUP
static bool erase_cal(uintptr_t address, uint32_t length, void *user)
{
    (void)user;
    if (length != RETAINED_PAGE_SIZE || address % RETAINED_PAGE_SIZE != 0 ||
        !range(address, length, RETAINED_CAL_BASE)) return false;
    const bool enabled = LL_ICACHE_IsEnabled() != 0u;
    LL_ICACHE_Disable();
    __DSB(); __ISB();
    if (!wait_cache()) { if (enabled) LL_ICACHE_Enable(); return false; }
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t error;
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_2;
    erase.Sector = (uint32_t)(address - FLASH_BASE - 0x80000u) / RETAINED_PAGE_SIZE;
    erase.NbSectors = 1;
    HAL_StatusTypeDef rc = HAL_ERROR;
    if (HAL_FLASH_Unlock() == HAL_OK) {
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
        rc = HAL_FLASHEx_Erase(&erase, &error);
        (void)HAL_FLASH_Lock();
    }
    LL_ICACHE_Invalidate();
    if (enabled) LL_ICACHE_Enable();
    __DSB(); __ISB();
    return rc == HAL_OK;
}

static bool program_cal(uintptr_t address, const void *data, uint32_t length, void *user)
{
    (void)user;
    if (data == NULL || length != 16 || address % 16 != 0 ||
        !range(address, length, RETAINED_CAL_BASE)) return false;
    uint32_t words[4] __attribute__((aligned(16)));
    memcpy(words, data, sizeof(words));
    const bool enabled = LL_ICACHE_IsEnabled() != 0u;
    LL_ICACHE_Disable();
    __DSB(); __ISB();
    if (!wait_cache()) { if (enabled) LL_ICACHE_Enable(); return false; }
    HAL_StatusTypeDef rc = HAL_ERROR;
    if (HAL_FLASH_Unlock() == HAL_OK) {
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
        rc = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, (uint32_t)address,
                               (uint32_t)(uintptr_t)words);
        (void)HAL_FLASH_Lock();
    }
    LL_ICACHE_Invalidate();
    if (enabled) LL_ICACHE_Enable();
    __DSB(); __ISB();
    return rc == HAL_OK;
}

retained_store_t retained_h562_cal_store(void)
{
    const retained_store_t store = {.base = RETAINED_CAL_BASE,
        .kind = RETAINED_KIND_CALIBRATION, .read = read_flash,
        .erase = erase_cal, .program = program_cal};
    return store;
}
#endif

void retained_h562_factory_snapshot(uint16_t model, uint8_t ct[FACTORY_DATA_CT_SIZE])
{
    uint8_t uid[12] = {0};
    const retained_store_t store = {.base = RETAINED_FACTORY_BASE,
        .kind = RETAINED_KIND_FACTORY, .read = read_flash};
    if (!retained_h562_uid(uid)) {
        memset(ct, 0, FACTORY_DATA_CT_SIZE);
        ct[0] = 1; ct[1] = 5;
        return;
    }
    factory_data_snapshot(&store, uid, model, ct);
}
