#ifndef TEST_REMOTE_BOARD_H
#define TEST_REMOTE_BOARD_H
#include <stdint.h>
uint8_t board_estop1_read(void);
uint8_t board_remote_stop_read(void);
void board_remote_stop_store(uint8_t active);
uint8_t board_estop2_read(void);
void board_rc_estop_set_pulse(uint32_t counts);
#endif
