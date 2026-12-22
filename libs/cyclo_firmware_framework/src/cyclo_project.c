#include "cyclo_project.h"

#include <stddef.h>

int cyclo_project_validate_descriptor(const cyclo_project_descriptor_t *descriptor)
{
  uint32_t len = 0u;

  if (descriptor == NULL ||
      descriptor->name == NULL ||
      descriptor->model_number == 0u ||
      descriptor->control_table_size == 0u ||
      descriptor->default_id > 252u) {
    return 0;
  }

  while (descriptor->name[len] != '\0') {
    len++;
    if (len > CYCLO_PROJECT_NAME_MAX) {
      return 0;
    }
  }

  return len > 0u ? 1 : 0;
}
