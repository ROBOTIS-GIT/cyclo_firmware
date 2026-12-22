#ifndef CYCLO_PROJECT_H_
#define CYCLO_PROJECT_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CYCLO_PROJECT_NAME_MAX 32u

typedef struct {
  const char *name;
  uint16_t model_number;
  uint8_t firmware_version;
  uint8_t default_id;
  uint8_t default_baud_rate;
  uint16_t control_table_size;
} cyclo_project_descriptor_t;

int cyclo_project_validate_descriptor(const cyclo_project_descriptor_t *descriptor);

#ifdef __cplusplus
}
#endif

#endif
