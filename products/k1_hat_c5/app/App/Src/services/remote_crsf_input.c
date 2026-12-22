#include "services/remote_crsf_input.h"
#include <string.h>
uint8_t remote_crsf_crc(const uint8_t *data, uint8_t length)
{
  uint8_t crc = 0u;
  for (uint8_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b)
      crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0xd5u) : (uint8_t)(crc << 1);
  }
  return crc;
}
void remote_crsf_input_init(remote_crsf_input_t *r)
{
  memset(r, 0, sizeof(*r));
  r->rc_age_ms = r->link_age_ms = UINT16_MAX;
  for (unsigned i = 0; i < 16; ++i) r->channels[i] = 1500u;
}
void remote_crsf_input_reset_parser(remote_crsf_input_t *r)
{
  r->state = r->length = r->index = 0;
}
void remote_crsf_input_invalidate(remote_crsf_input_t *r)
{
  remote_crsf_input_reset_parser(r);
  r->faulted = 1;
  ++r->generation;
}
static uint16_t age(uint32_t now, uint32_t last, uint16_t previous)
{
  uint32_t elapsed = now - last;
  uint16_t value = elapsed > UINT16_MAX ? UINT16_MAX : (uint16_t)elapsed;
  return value > previous ? value : previous;
}
void remote_crsf_input_tick(remote_crsf_input_t *r, uint32_t now)
{
  if (r->seen_rc) r->rc_age_ms = age(now, r->last_rc_ms, r->rc_age_ms);
  if (r->seen_link) r->link_age_ms = age(now, r->last_link_ms, r->link_age_ms);
}
bool remote_crsf_input_valid(const remote_crsf_input_t *r)
{
  return r->active && r->seen_rc && !r->faulted && r->rc_age_ms <= REMOTE_RC_TIMEOUT_MS;
}
static uint16_t scale(uint16_t raw)
{
  if (raw <= 172) return 1000;
  if (raw >= 1811) return 2000;
  return (uint16_t)(1000u + ((uint32_t)(raw - 172) * 1000u) / 1639u);
}
bool remote_crsf_input_feed(remote_crsf_input_t *r, uint8_t byte, uint32_t now)
{
  ++r->bytes;
  if (r->state == 0) {
    if (byte == 0xc8u) r->state = 1;
    return false;
  }
  if (r->state == 1) {
    r->length = byte;
    r->index = 0;
    r->state = (byte >= 2u && byte <= 62u) ? 2u : 0u;
    return false;
  }
  r->frame[r->index++] = byte;
  if (r->index < r->length) return false;
  r->state = 0;
  if (remote_crsf_crc(r->frame, (uint8_t)(r->length - 1u)) != byte) {
    ++r->crc_errors;
    return false;
  }
  const uint8_t *p = &r->frame[1];
  if (r->frame[0] == 0x16u && r->length == 24u) {
    if (!r->seen_rc || r->faulted || (uint32_t)(now - r->last_rc_ms) > REMOTE_RC_TIMEOUT_MS)
      ++r->generation;
    for (unsigned i = 0; i < 16; ++i) {
      unsigned bit = i * 11u, n = bit / 8u, shift = bit % 8u;
      uint32_t v = p[n] | ((uint32_t)p[n + 1] << 8);
      if (n + 2 < 22u) v |= (uint32_t)p[n + 2] << 16;
      r->channels[i] = scale((uint16_t)((v >> shift) & 0x7ffu));
    }
    r->seen_rc = 1;
    r->faulted = 0;
    r->last_rc_ms = now;
    r->rc_age_ms = 0;
    ++r->frames;
    return true;
  }
  if (r->frame[0] == 0x14u && r->length == 12u) {
    memcpy(r->link, p, 10);
    r->seen_link = 1;
    r->last_link_ms = now;
    r->link_age_ms = 0;
  }
  return false;
}
