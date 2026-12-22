#ifndef H5_FMC_EXPERIMENT_H_
#define H5_FMC_EXPERIMENT_H_
#include <stdint.h>

#define FMC_EXPERIMENT_BASE 8192u
#define FMC_EXPERIMENT_MAGIC 0x50434d46u /* FMCP */
#define FMC_EXPERIMENT_ABI 1u
#define FMC_EXPERIMENT_SECTIONS 9u
#define FMC_EXPERIMENT_PATTERNS 38u
#define FMC_EXPERIMENT_READS 16u

typedef struct {
  uint32_t expected, first_actual, errors, xor_mask, variation_mask;
} fmc_pattern_result_t;

typedef struct {
  uint32_t order, profile, status, idr, mr, saved_rtr, restored_rtr, restore_ok;
  uint32_t writes, reads, errors, xor_mask;
  uint32_t read_timing[4], write_timing[4]; /* AS, DS, DH, turnaround */
  uint32_t bcr, btr, bwtr, elapsed_ms;
  fmc_pattern_result_t patterns[FMC_EXPERIMENT_PATTERNS];
} fmc_section_result_t;

typedef struct {
  uint32_t magic, abi, header_size, total_size, complete;
  uint32_t sections, patterns, reads_per_pattern, hclk_hz;
  uint32_t original_bcr, original_btr, original_bwtr;
  uint32_t final_bcr, final_btr, final_bwtr, reserved;
  fmc_section_result_t section[FMC_EXPERIMENT_SECTIONS];
} fmc_experiment_report_t;

#define FMC_EXPERIMENT_SIZE ((uint32_t)sizeof(fmc_experiment_report_t))
#define FMC_EXPERIMENT_END (FMC_EXPERIMENT_BASE + FMC_EXPERIMENT_SIZE)
_Static_assert(sizeof(fmc_pattern_result_t) == 20u, "FMC pattern ABI");
_Static_assert(sizeof(fmc_section_result_t) == 856u, "FMC section ABI");
_Static_assert(sizeof(fmc_experiment_report_t) == 7768u, "FMC report ABI");
_Static_assert(FMC_EXPERIMENT_END <= 65535u, "DXL address range");

void H5_FmcExperiment_Run(void);
uint8_t H5_FmcExperiment_Read(uint16_t address, uint8_t *data, uint16_t length);
#endif
