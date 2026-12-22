#ifndef REMOTE_CRSF_INPUT_H
#define REMOTE_CRSF_INPUT_H
#include <stdbool.h>
#include <stdint.h>
#define REMOTE_CHANNEL_COUNT 16u
#define REMOTE_RC_TIMEOUT_MS 100u
#define REMOTE_LINK_TIMEOUT_MS 1000u
/* Hardware-independent stream state; never shared between UARTs. */
typedef struct {
  uint8_t frame[64], state, length, index;
  uint8_t active, seen_rc, seen_link, faulted;
  uint16_t channels[16], rc_age_ms, link_age_ms;
  uint8_t link[10];
  uint32_t last_rc_ms, last_link_ms;
  uint32_t frames, crc_errors, bytes, generation;
} remote_crsf_input_t;
void remote_crsf_input_init(remote_crsf_input_t *input);
void remote_crsf_input_reset_parser(remote_crsf_input_t *input);
void remote_crsf_input_invalidate(remote_crsf_input_t *input);
/* Returns true only on a complete, validated RC frame. */
bool remote_crsf_input_feed(remote_crsf_input_t *input, uint8_t byte,
                            uint32_t now_ms);
void remote_crsf_input_tick(remote_crsf_input_t *input, uint32_t now_ms);
bool remote_crsf_input_valid(const remote_crsf_input_t *input);
uint8_t remote_crsf_crc(const uint8_t *data, uint8_t length);
#endif
