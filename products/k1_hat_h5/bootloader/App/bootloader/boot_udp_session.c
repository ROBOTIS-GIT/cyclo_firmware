#include "boot_udp_session.h"
#include <string.h>

uint16_t boot_udp_packet(boot_udp_session_t *s, bl_context_t *bl, uint64_t peer,
                         const uint8_t *rx, uint16_t size, uint16_t remaining, uint8_t *tx)
{
    /* Discard every fragment of an oversized W5300 datagram, including the tail. */
    bool reject = s->draining || remaining;
    s->draining = remaining != 0;
    if (reject || !peer || size < 10 || size > BL_MAX_PACKET_SIZE ||
        rx[4] != BL_RECOVERY_ID) return 0;

    uint8_t op = rx[7];
    if (s->locked && s->peer != peer) return 0;
    if (op != BL_INSTR_INFO && peer != s->peer) return 0;
    if (op == BL_INSTR_SET_BAUD || (op == BL_INSTR_BEGIN && s->locked)) return 0;
    if (op == BL_INSTR_VERIFY && s->next != bl->expected_size) return 0;
    if (!bl->update_started && op != BL_INSTR_INFO && op != BL_INSTR_BEGIN &&
        op != BL_INSTR_RUN_APP) return 0;

    if (op == BL_INSTR_WRITE) {
        if (size <= 20 || size > 20 + BL_MAX_CHUNK_SIZE || bl->verified) return 0;
        uint32_t offset = (uint32_t)rx[8] | ((uint32_t)rx[9] << 8) |
                          ((uint32_t)rx[10] << 16) | ((uint32_t)rx[11] << 24);
        if (offset != s->next) {
            /* Lost ACK. The loader retains the last programmed bytes.
             * Never program the same flash word twice. */
            if (size != s->last_size || memcmp(rx, s->last_header, 18) ||
                memcmp(rx + 18, bl->chunk_buf, size - 20) ||
                bl_crc16(rx, size - 2) != (uint16_t)(rx[size-2] | (rx[size-1] << 8))) return 0;
            const uint8_t ok = BL_RESULT_OK;
            return bl_build_packet(rx[4], BL_INSTR_STATUS, &ok, 1, tx, BL_MAX_PACKET_SIZE);
        }
    }
    uint16_t len = 0;
    uint8_t result = bl_process_packet(bl, rx, size, tx, &len, BL_MAX_PACKET_SIZE);
    if (result != BL_RESULT_OK) {
        if (op == BL_INSTR_WRITE && result == BL_RESULT_FLASH_ERROR) {
            /* A prefix may already be programmed. Require a fresh INFO and
             * BEGIN (erase) before accepting another write at this offset. */
            bl->update_started = false;
            *s = (boot_udp_session_t){0};
        }
        return len;
    }
    if (op == BL_INSTR_INFO) s->peer = peer;
    if (op == BL_INSTR_BEGIN) s->locked = true;
    if (op == BL_INSTR_WRITE) {
        s->next += size - 20;
        s->last_size = size;
        memcpy(s->last_header, rx, sizeof(s->last_header));
    }
    if (op == BL_INSTR_ABORT || op == BL_INSTR_COMMIT) *s = (boot_udp_session_t){0};
    return len;
}
