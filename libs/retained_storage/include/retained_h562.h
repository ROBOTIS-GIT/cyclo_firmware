#ifndef RETAINED_H562_H
#define RETAINED_H562_H
#include "factory_data.h"

bool retained_h562_uid(uint8_t uid[12]);
bool retained_h562_ecc_nmi(uint32_t rcc_cifr, uint32_t ecc);
#if ICM_PERSIST_DEDICATED_BACKUP
retained_store_t retained_h562_cal_store(void);
#endif
void retained_h562_factory_snapshot(uint16_t model, uint8_t ct[FACTORY_DATA_CT_SIZE]);
#endif
