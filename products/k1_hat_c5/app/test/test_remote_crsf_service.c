/* Test real transport/publish/legacy stop code with modeled UART/DMA registers.
 * Electrical behavior, interrupt latency and DMA timing need hardware tests. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "stm32_hal.h"
#include "services/remote_control_service.h"
#include "services/estop_service.h"
#include "services/bms_service.h"
#include "services/remote_passthrough_service.h"
#include "../App/Src/services/remote_crsf_service.c"

/* Check the electrical assignment independently of the GPIO init routine. */
#if K1_HAT_BOARD_REVISION == 5
_Static_assert(K1_REMOTE2_GPIO_PINS == (HAL_GPIO_PIN_12 | HAL_GPIO_PIN_13), "REV05 Remote2 pins");
#elif K1_HAT_BOARD_REVISION == 7
_Static_assert(K1_REMOTE2_GPIO_PINS == (HAL_GPIO_PIN_5 | HAL_GPIO_PIN_6), "REV07 Remote2 pins");
#else
#error "Add a Remote2 pin check for this board"
#endif

bool test_uart5_fail;
uint32_t test_uart5_inits;
USART_TypeDef test_uarts[3];
DMA_Channel_TypeDef test_dma[3];
void (*test_dma_enable_hook)(DMA_Channel_TypeDef *);
test_dwt_t test_dwt;
uint32_t SystemCoreClock=144000000, test_tick, test_dma_clocks, test_gpio_pins, test_gpio_af;
static uint32_t clock_step;
uint32_t cyclo_stm32_timebase_cycles_now(void) {
  uint32_t value = DWT->CYCCNT;
  DWT->CYCCNT += clock_step;
  return value;
}
static hal_uart_handle_t personal_handle;
static bool maintenance;
static uint8_t ct[K1_CT_SIZE];
static unsigned ct_writes, ct_buffer_lookups;
static unsigned bms_fault_publications;
void k1_dxl_table_publish_bms_fault(void) { ++bms_fault_publications; }
uint8_t *k1_dxl_table_data(void) { ++ct_buffer_lookups; return ct; }
static uint8_t physical_released = 1;
static uint32_t fet_duty;
static uint8_t stop_led;
void board_rc_estop_set_pulse(uint32_t counts) {fet_duty=counts;}
void led_service_set_estop_active(uint8_t active) {stop_led=active;}
static uint8_t retained_stop;
uint8_t board_remote_stop_read(void) {return retained_stop;}
void board_remote_stop_store(uint8_t value) {retained_stop=value;}
uint8_t board_estop1_read(void) {return physical_released;}
uint8_t board_estop2_read(void) {return 1;}
bool remote_passthrough_service_is_active(void) {return maintenance;}
hal_uart_handle_t *mx_usart1_uart_gethandle(void) {return &personal_handle;}
uint8_t k1_dxl_table_read8(uint16_t a) {assert(a<sizeof(ct));return ct[a];}
uint16_t k1_dxl_table_read16(uint16_t a) {return (uint16_t)(k1_dxl_table_read8(a)|((uint16_t)k1_dxl_table_read8(a+1)<<8));}
uint32_t k1_dxl_table_read32(uint16_t a) {return k1_dxl_table_read16(a)|((uint32_t)k1_dxl_table_read16(a+2)<<16);}
void k1_dxl_table_write8(uint16_t a,uint8_t v) {assert(a<sizeof(ct));++ct_writes;ct[a]=v;}
void k1_dxl_table_write16(uint16_t a,uint16_t v) {k1_dxl_table_write8(a,(uint8_t)v);k1_dxl_table_write8(a+1,(uint8_t)(v>>8));}
void k1_dxl_table_write32(uint16_t a,uint32_t v) {k1_dxl_table_write16(a,(uint16_t)v);k1_dxl_table_write16(a+2,(uint16_t)(v>>16));}
static void inject(unsigned source,const uint8_t *bytes,unsigned length)
{
  remote_crsf_context_t *c=&s_remotes[source];
  assert(c->dma->enabled);
  for(unsigned i=0;i<length;i++) {
    unsigned pos=(CRSF_RX_BUFFER_SIZE-c->dma->remaining)&CRSF_RX_BUFFER_MASK;
    c->rx_ring[pos]=bytes[i];
    if(--c->dma->remaining==0) {
      c->dma->remaining=CRSF_RX_BUFFER_SIZE;c->dma->flags|=LL_DMA_FLAG_TC;
      if(source==0) LPDMA1_CH1_IRQHandler();else LPDMA2_CH0_IRQHandler();
    }
  }
}
static void rc(unsigned source,uint16_t *channels,uint32_t now)
{
  test_tick = now;
  uint8_t f[26]={0xc8,24,0x16};
  for(unsigned ch=0;ch<16;ch++) {
    uint32_t raw=172+((channels[ch]-1000u)*1639+999)/1000;
    for(unsigned b=0;b<11;b++) if(raw&(1u<<b)) f[3+(ch*11+b)/8]|=(uint8_t)(1u<<((ch*11+b)%8));
  }
  f[25]=remote_crsf_crc(f+2,23);
  /* Split every frame across foreground calls, as a real DMA stream can be. */
  uint32_t frames=s_remotes[source].input.frames;
  inject(source,f,13);remote_crsf_service_process_source((remote_crsf_source_t)source,now);
  assert(s_remotes[source].input.frames==frames);
  inject(source,f+13,13);remote_crsf_service_process_source((remote_crsf_source_t)source,now);
  assert(s_remotes[source].input.frames==frames+1);
}
static void make_rc(uint8_t frame[26], uint16_t ch12)
{
  memset(frame, 0, 26);
  frame[0] = 0xc8; frame[1] = 24; frame[2] = 0x16;
  for (unsigned ch = 0; ch < 16; ++ch) {
    uint16_t value = ch == 11 ? ch12 : 1500;
    uint32_t raw = 172u + ((uint32_t)(value - 1000u) * 1639u + 999u) / 1000u;
    for (unsigned bit = 0; bit < 11; ++bit)
      if (raw & (1u << bit)) frame[3 + (ch * 11 + bit) / 8] |= (uint8_t)(1u << ((ch * 11 + bit) % 8));
  }
  frame[25] = remote_crsf_crc(frame + 2, 23);
}

static void error_during_dma_enable(DMA_Channel_TypeDef *dma)
{
  if (dma == &test_dma[1]) {
    test_dma_enable_hook = NULL;
    dma->flags |= LL_DMA_FLAG_DTE;
    LPDMA2_CH0_IRQHandler();
  }
}

static bool test_edge(const char *mode)
{
  if (strcmp(mode, "budget-gap") && strcmp(mode, "cycle-wrap") &&
      strcmp(mode, "stuck-rx") && strcmp(mode, "frozen-clock") &&
      strcmp(mode, "partial-idle") && strcmp(mode, "restart-irq") &&
      strcmp(mode, "stale-release") && strcmp(mode, "startup-retry")) return false;
  if (!strcmp(mode, "startup-retry")) UART5->ISR = USART_ISR_RXNE_RXFNE;
  remote_control_service_init(); remote_crsf_service_init();
  if (!strcmp(mode, "startup-retry")) {
    assert(!s_remotes[1].input.active && !test_dma[1].enabled);
    UART5->ISR = 0;
    remote_crsf_service_process(49);
    assert(!test_dma[1].enabled);
    test_tick = 50;
    remote_crsf_service_process(50);
    assert(s_remotes[1].input.active && test_dma[1].enabled);
    assert(k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) == K1_REMOTE2_READY);
    remote_crsf_service_suspend();
    test_tick = 500;
    remote_crsf_service_process(500);
    assert(!s_remotes[0].input.active && !test_dma[0].enabled);
  } else if (!strcmp(mode, "stale-release")) {
    uint8_t frame[26];
    make_rc(frame, 2000); inject(0, frame, sizeof(frame));
    remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 1);
    assert(remote_control_service_stop_mask() == 2);
    make_rc(frame, 1000); inject(0, frame, sizeof(frame));
    remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 250);
    assert(remote_control_service_stop_mask() == 2);
    assert(!remote_crsf_input_valid(&s_remotes[0].input));
    assert(s_remotes[0].input.frames == 1);
    inject(0, frame, sizeof(frame));
    remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 251);
    assert(remote_control_service_stop_mask() == 0);
    assert(remote_crsf_input_valid(&s_remotes[0].input));
  } else if (!strcmp(mode, "budget-gap")) {
    uint8_t burst[156];
    for (unsigned i = 0; i < 6; ++i)
      make_rc(burst + i * 26, i == 4 ? 2000 : i == 5 ? 1500 : 1000);
    inject(0, burst, sizeof(burst));
    remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 1);
    assert(s_remotes[0].input.frames == 4 && s_remotes[0].input.index == 22);
    remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 4);
    assert(s_remotes[0].input.frames == 6 && !s_remotes[0].input.crc_errors);
    assert(remote_control_service_stop_mask() == 2);
  } else if (!strcmp(mode, "partial-idle")) {
    uint8_t frame[26]; make_rc(frame, 1000);
    inject(0, frame, 13); remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 1);
    assert(s_remotes[0].input.state != 0);
    remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 5);
    assert(s_remotes[0].input.state == 0);
    inject(0, frame, 26); remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 6);
    assert(s_remotes[0].input.frames == 1);
  } else if (!strcmp(mode, "cycle-wrap")) {
    uint8_t frame[26]; make_rc(frame, 2000);
    DWT->CYCCNT = UINT32_MAX - 10u * 144u;
    inject(0, frame, 13); remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 1);
    DWT->CYCCNT += 50u * 144u;
    inject(0, frame + 13, 13); remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 1);
    assert(s_remotes[0].input.frames == 1 && remote_control_service_stop_mask() == 2);
    USART1->CR1 |= USART_CR1_TCIE;
    DWT->CYCCNT = UINT32_MAX - 10u * 144u; clock_step = 144u;
    assert(!tx_wait_idle(&s_remotes[0]));
    assert(DWT->CYCCNT > 1900u * 144u);
  } else if (!strcmp(mode, "frozen-clock")) {
    USART1->CR1 |= USART_CR1_TCIE;
    assert(!tx_wait_idle(&s_remotes[0]));
    remote_crsf_service_suspend();
    assert(!remote_crsf_service_is_active() && test_dma[1].enabled);
  } else if (!strcmp(mode, "restart-irq")) {
    s_remotes[1].rx_restart_pending = 1;
    test_dma_enable_hook = error_during_dma_enable;
    remote_crsf_service_process(1);
    assert(s_remotes[1].rx_restart_pending == 1);
    assert(k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) == K1_REMOTE2_UNAVAILABLE);
    remote_crsf_service_process(2);
    assert(s_remotes[1].rx_restart_pending == 0 && test_dma[1].enabled);
    assert(k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) == K1_REMOTE2_READY);
  } else {
    UART5->ISR = USART_ISR_RXNE_RXFNE;
    s_remotes[1].rx_restart_pending = 1;
    remote_crsf_service_process(1);
    assert(!test_dma[1].enabled && test_dma[0].enabled);
    assert(k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) == K1_REMOTE2_UNAVAILABLE);
    uint32_t errors = s_remotes[1].uart_error_count;
    remote_crsf_service_process(2);
    assert(s_remotes[1].uart_error_count == errors);
    uint16_t ch[16]; for (unsigned i = 0; i < 16; ++i) ch[i] = 1500;
    ch[11] = 2000; rc(0, ch, 3);
    assert(remote_control_service_stop_mask() == 2);
    UART5->ISR = 0; remote_crsf_service_process(51);
    assert(test_dma[1].enabled && k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) == K1_REMOTE2_READY);
    ch[11] = 1000; rc(1, ch, 52);
    assert(remote_control_service_stop_mask() == 2);
  }
  printf("Remote regression passed: %s\n", mode);
  return true;
}

static void test_raw_passthrough(void)
{
  remote_control_service_init(); remote_crsf_service_init();
  assert(!remote_crsf_service_raw_rx_start()); /* Requires suspend first. */
  uint8_t stop[26]; make_rc(stop, 2000); inject(0, stop, sizeof(stop));
  remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 0);
  assert(remote_control_service_stop_mask() == 2);
  maintenance = true; remote_crsf_service_suspend();
  assert(remote_crsf_service_raw_rx_start());
  assert(!remote_crsf_service_is_active() && test_dma[0].enabled && test_dma[1].enabled);
  uint8_t burst[400], out[400]; uint16_t length;
  for (unsigned i = 0; i < sizeof(burst); ++i) burst[i] = (uint8_t)i;
  uint8_t frame[26]; make_rc(frame, 1000);
  memcpy(burst, frame, sizeof(frame)); /* Must never release a personal STOP. */
  uint32_t frames = s_remotes[0].input.frames;
  for (unsigned n = 0; n < 12; ++n) {
    inject(0, burst, sizeof(burst));
    remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, n + 1);
    assert(remote_crsf_service_raw_rx_read(out, 128, &length) && length == 128);
    assert(!memcmp(out, burst, 128));
    assert(remote_crsf_service_raw_rx_read(out, sizeof(out), &length) && length == 272);
    assert(!memcmp(out, burst + 128, length));
  }
  assert(s_remotes[0].input.frames == frames && !s_remotes[0].input.active);
  assert(remote_control_service_stop_mask() == 2);
  uint16_t group[16]; for (unsigned i = 0; i < 16; ++i) group[i] = 1500;
  rc(1, group, 20); assert(s_remotes[1].input.frames == 1);
  assert(remote_crsf_service_raw_rx_read(out, sizeof(out), &length) && !length);
  inject(0, burst, sizeof(burst)); inject(0, burst, 112);
  assert(!remote_crsf_service_raw_rx_read(out, sizeof(out), &length) && !length);
  remote_crsf_service_raw_rx_stop(); assert(!test_dma[0].enabled && test_dma[1].enabled);
  assert(remote_crsf_service_raw_rx_start());
  USART1->ISR |= USART_ISR_ORE;
  assert(!remote_crsf_service_raw_rx_read(out, sizeof(out), &length) && !length);
  USART1->ISR = 0;
  remote_crsf_service_raw_rx_stop(); assert(remote_crsf_service_raw_rx_start());
  test_dma[0].flags |= LL_DMA_FLAG_DTE;
  assert(!remote_crsf_service_raw_rx_read(out, sizeof(out), &length) && !length);
  remote_crsf_service_raw_rx_stop();
  assert(!remote_crsf_service_raw_rx_read(out, sizeof(out), &length));
  maintenance = false; assert(remote_crsf_service_resume());
  assert(remote_crsf_service_is_active() && test_dma[0].enabled && test_dma[1].enabled);
  make_rc(frame, 1000); inject(0, frame, sizeof(frame));
  remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, 21);
  assert(s_remotes[0].input.frames == frames + 1);
  assert(remote_control_service_stop_mask() == 0);
  puts("Raw passthrough DMA burst/wrap, isolation, faults and CRSF resume passed");
}

static void test_remote2_raw_passthrough(void)
{
  remote_control_service_init(); remote_crsf_service_init();
  assert(remote_uart5_gethandle() == s_remotes[1].handle);
  assert(remote_crsf_service_suspend_source(REMOTE_CRSF_GROUP));
  assert(k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) == K1_REMOTE2_UNAVAILABLE);
  assert(test_dma[0].enabled && !test_dma[1].enabled);
  assert(remote_crsf_service_raw_rx_start_source(REMOTE_CRSF_GROUP));
  UART5->CR1 |= USART_CR1_TE; /* Maintenance owner enables TX after taking ownership. */
  uint8_t burst[400], out[400]; uint16_t length = 0;
  for (unsigned i = 0; i < sizeof(burst); ++i) burst[i] = (uint8_t)i;
  for (unsigned n = 0; n < 12; ++n) {
    inject(1, burst, sizeof(burst));
    remote_crsf_service_process(n + 1); /* Suspended R2 parser must leave raw DMA untouched. */
    assert(remote_crsf_service_raw_rx_read_source(REMOTE_CRSF_GROUP, out, 73, &length) && length == 73);
    assert(!memcmp(out, burst, 73));
    assert(remote_crsf_service_raw_rx_read_source(REMOTE_CRSF_GROUP, out, sizeof(out), &length) && length == 327);
    assert(!memcmp(out, burst + 73, length));
  }
  assert(!s_remotes[1].input.active && !s_remotes[1].input.frames);
  assert(k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) == K1_REMOTE2_UNAVAILABLE);
  uint8_t frame[26]; make_rc(frame, 2000); inject(0, frame, sizeof(frame));
  remote_crsf_service_process(20); assert(remote_control_service_stop_mask() == 2);
  make_rc(frame, 1000); inject(0, frame, sizeof(frame));
  remote_crsf_service_process(21); assert(remote_control_service_stop_mask() == 0);
  assert(s_remotes[0].input.frames == 2 && test_dma[0].enabled);
  UART5->ISR |= USART_ISR_ORE;
  assert(!remote_crsf_service_raw_rx_read_source(REMOTE_CRSF_GROUP, out, sizeof(out), &length));
  UART5->ISR = 0;
  remote_crsf_service_raw_rx_stop_source(REMOTE_CRSF_GROUP);
  assert(!(UART5->CR1 & USART_CR1_TE));
  assert(remote_crsf_service_resume_source(REMOTE_CRSF_GROUP));
  assert(k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) == K1_REMOTE2_READY);
  assert(!(UART5->CR1 & USART_CR1_TE) && test_dma[0].enabled && test_dma[1].enabled);
  inject(1, frame, sizeof(frame)); remote_crsf_service_process(22);
  assert(s_remotes[1].input.frames == 1);
  puts("Remote 2 raw DMA, peer RC/STOP continuity and RX-only restoration passed");
}

bool test_bms_publish_current(int16_t raw_current, bool valid_crc);
bool test_bms_publish_values(int16_t, uint16_t, uint16_t, uint16_t, uint16_t, bool);
bool test_bms_publish_versions(uint16_t, uint16_t, bool);

static void test_bms_versions(void)
{
  bms_service_init();
  assert(k1_dxl_table_read16(290) == UINT16_MAX);
  assert(k1_dxl_table_read16(292) == UINT16_MAX);
  assert(test_bms_publish_versions(220u, 104u, true));
  assert(k1_dxl_table_read16(290) == 220u);
  assert(k1_dxl_table_read16(292) == 104u);
  assert(k1_dxl_table_read8(K1_CT_BMS_COMM_OK) == 1u);
  assert(!test_bms_publish_versions(0xabcdu, 0x1234u, false));
  assert(k1_dxl_table_read16(290) == 220u);
  assert(k1_dxl_table_read16(292) == 104u);
  assert(test_bms_publish_versions(0xabcdu, 0x1234u, true));
  assert(k1_dxl_table_read16(290) == 0xabcdu);
  assert(k1_dxl_table_read16(292) == 0x1234u);
  assert(test_bms_publish_versions(UINT16_MAX, UINT16_MAX, true));
  assert(k1_dxl_table_read16(290) == UINT16_MAX);
  assert(k1_dxl_table_read16(292) == UINT16_MAX);
  assert(k1_dxl_table_read8(K1_CT_BMS_COMM_OK) == 1u);
  puts("BMS raw versions: initialization, byte order, CRC rejection and unavailable values passed");
}

static void test_bms_current(void)
{
  /* Published wire contract, intentionally independent of implementation names. */
  enum { CURRENT32 = 278 };
  static const int16_t cases[] = {
    -800, INT16_MIN, -32767, -801, -656, -655, -328, -327, -1,
    0, 1, 100, 327, 328, INT16_MAX
  };
  remote_control_service_init();
  remote_crsf_service_init();
  k1_dxl_table_write8(K1_CT_BMS_CRSF_MIRROR_ENABLE, 1);
  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
    const int32_t ma = (int32_t)cases[i] * 100;
    const uint32_t draw = ma < 0 ? (uint32_t)-ma : 0u;
    assert(test_bms_publish_current(cases[i], true));
    assert(bms_fault_publications == i + 1u);
    s_remotes[0].tx_head = s_remotes[0].tx_tail = 0;
    send_battery_telemetry(&s_remotes[0]);
    assert(s_remotes[0].tx_head == CRSF_BATTERY_FRAME_SIZE);
    const uint8_t *frame = s_remotes[0].tx_ring;
    const uint16_t encoded = (uint16_t)((frame[5] << 8u) | frame[6]);
    if (encoded != draw / 100u) {
      fprintf(stderr, "BMS %d deciA: CRSF expected %u, got %u\n",
              cases[i], (unsigned)(draw / 100u), encoded);
      assert(encoded == draw / 100u);
    }
    assert(frame[11] == remote_crsf_crc(frame + 2, 9));
    assert((int32_t)k1_dxl_table_read32(CURRENT32) == ma);
    assert(k1_dxl_table_read8(282) == 37 && k1_dxl_table_read8(283) == 81);
    assert(k1_dxl_table_read16(K1_CT_CRSF_BATTERY_CURRENT_MA) ==
           (draw > UINT16_MAX ? UINT16_MAX : draw));
    assert(k1_dxl_table_read8(K1_CT_BMS_SOC) == 37);
    assert(k1_dxl_table_read8(K1_CT_BMS_SOH) == 81);
    assert(frame[3] == 2 && frame[4] == 21 && frame[10] == 37);
  }
  assert(!test_bms_publish_current(-800, false));
  assert(bms_fault_publications == sizeof(cases) / sizeof(cases[0]));
  assert((int32_t)k1_dxl_table_read32(CURRENT32) == 3276700);
  /* A corrupted internal value must not wrap the unsigned CRSF wire field. */
  for (unsigned i = 0; i < 2; ++i) {
    k1_dxl_table_write32(CURRENT32, (uint32_t)(i == 0 ? INT32_MIN : INT32_MAX));
    s_remotes[0].tx_head = s_remotes[0].tx_tail = 0;
    send_battery_telemetry(&s_remotes[0]);
    assert(s_remotes[0].tx_ring[5] == (i == 0 ? 255 : 0));
    assert(s_remotes[0].tx_ring[6] == (i == 0 ? 255 : 0));
  }
  /* The production scheduling path must preserve the mirrored freshness gate. */
  k1_dxl_table_write8(K1_CT_CRSF_TELEMETRY_ENABLE, 1);
  k1_dxl_table_write8(K1_CT_CRSF_TELEMETRY_FLAGS, K1_CRSF_TELEMETRY_FLAG_BATTERY);
  const uint8_t blocked[][4] = {
    {1, K1_BMS_STATE_IDLE, 0, 1}, /* No valid initial sample. */
    {0, K1_BMS_STATE_DISABLED, 1, 0},
    {1, K1_BMS_STATE_ONLINE, 1, 1},
    {1, K1_BMS_STATE_ERROR, 0, 0}
  };
  for (unsigned i = 0; i < sizeof(blocked) / sizeof(blocked[0]); ++i) {
    k1_dxl_table_write8(K1_CT_BMS_ENABLE, blocked[i][0]);
    k1_dxl_table_write8(K1_CT_BMS_STATE, blocked[i][1]);
    k1_dxl_table_write8(K1_CT_BMS_COMM_OK, blocked[i][2]);
    k1_dxl_table_write8(K1_CT_BMS_DATA_STALE, blocked[i][3]);
    s_remotes[0].tx_head = s_remotes[0].tx_tail = 0;
    process_telemetry(&s_remotes[0], 2000);
    assert(s_remotes[0].tx_head == 0);
  }
  k1_dxl_table_write8(K1_CT_BMS_ENABLE, 1);
  assert(test_bms_publish_current(-800, true));
  process_telemetry(&s_remotes[0], 2000);
  assert(s_remotes[0].tx_head == CRSF_BATTERY_FRAME_SIZE);
  assert(s_remotes[0].tx_ring[5] == 3 && s_remotes[0].tx_ring[6] == 32);
  assert(!test_bms_publish_current(100, false));
  s_remotes[0].tx_head = s_remotes[0].tx_tail = 0;
  process_telemetry(&s_remotes[0], 2100);
  assert(s_remotes[0].tx_head == 0);
  /* Unsupported fields must not manufacture health100 or mirrored SOC100. */
  assert(test_bms_publish_values(-800, 37, UINT16_MAX, UINT16_MAX, UINT16_MAX, true));
  assert(k1_dxl_table_read8(K1_CT_BMS_SOH) == UINT8_MAX);
  assert((k1_dxl_table_read16(K1_CT_BMS_VALID_MASK) & ((1u<<7)|(1u<<4)|(1u<<5))) == 0);
  assert((k1_dxl_table_read16(K1_CT_BMS_VALID_MASK) & (1u<<2)) != 0);
  for (unsigned i = 0; i < 2; i++) {
    assert(test_bms_publish_values(-800, i ? UINT16_MAX : 101, 101, 0, 65534, true));
    assert(k1_dxl_table_read8(K1_CT_BMS_SOC) == UINT8_MAX);
    assert(k1_dxl_table_read8(K1_CT_CRSF_BATTERY_REMAINING) == UINT8_MAX);
    assert((k1_dxl_table_read16(K1_CT_BMS_VALID_MASK) & ((1u<<2)|(1u<<7))) == 0);
    assert((k1_dxl_table_read16(K1_CT_BMS_VALID_MASK) & ((1u<<4)|(1u<<5))) == ((1u<<4)|(1u<<5)));
    s_remotes[0].tx_head = s_remotes[0].tx_tail = 0;
    process_telemetry(&s_remotes[0], 2100);
    assert(s_remotes[0].tx_head == 0);
    send_battery_telemetry(&s_remotes[0]);
    assert(s_remotes[0].tx_head == 0);
  }
  for (unsigned i = 0; i < 2; i++) {
    assert(test_bms_publish_values(-800, i ? 100 : 0, i ? 100 : 0, 0, 65534, true));
    assert((k1_dxl_table_read16(K1_CT_BMS_VALID_MASK) & ((1u<<2)|(1u<<7))) == ((1u<<2)|(1u<<7)));
    assert(k1_dxl_table_read8(K1_CT_BMS_SOC) == (i ? 100 : 0));
  }
  /* Mirror-off manual telemetry retains its unsigned mA units and rounding. */
  k1_dxl_table_write8(K1_CT_BMS_CRSF_MIRROR_ENABLE, 0);
  k1_dxl_table_write16(K1_CT_CRSF_BATTERY_CURRENT_MA, 12350);
  assert(test_bms_publish_current(-800, true));
  s_remotes[0].tx_head = s_remotes[0].tx_tail = 0;
  process_telemetry(&s_remotes[0], 2100);
  assert(s_remotes[0].tx_head == CRSF_BATTERY_FRAME_SIZE);
  assert(s_remotes[0].tx_ring[5] == 0 && s_remotes[0].tx_ring[6] == 124);
  puts("BMS response to signed32/legacy current and CRSF telemetry tests passed");
}

static void test_led_source(void)
{
  remote_crsf_status_t status;
  uint16_t channels[16];
  for (unsigned i = 0; i < 16; ++i) channels[i] = 1500u;
  remote_control_service_init();
  remote_crsf_service_init();

  /* The status consumed by the chest LEDs follows the personal receiver. */
  remote_crsf_service_process(50u);
  rc(REMOTE_CRSF_GROUP, channels, 101u);
  remote_crsf_service_get_status(101u, &status);
  assert(status.signal_known && !status.seen_rc);
  rc(REMOTE_CRSF_PERSONAL, channels, 102u);
  remote_crsf_service_process(150u);
  remote_crsf_service_get_status_source(REMOTE_CRSF_GROUP, 202u, &status);
  assert(status.seen_rc && status.failsafe);
  remote_crsf_service_get_status(202u, &status);
  assert(status.seen_rc && !status.failsafe);
  rc(REMOTE_CRSF_GROUP, channels, 203u);
  remote_crsf_service_get_status_source(REMOTE_CRSF_GROUP, 203u, &status);
  assert(status.seen_rc && !status.failsafe);
  remote_crsf_service_get_status(203u, &status);
  assert(status.seen_rc && status.failsafe);
  rc(REMOTE_CRSF_PERSONAL, channels, 204u);
  remote_crsf_service_get_status(204u, &status);
  assert(!status.failsafe);
  puts("Chest LED radio status follows Remote 1 only");
}

int main(int argc, char **argv)
{
  if (argc > 1 && !strcmp(argv[1], "led-source")) {
    test_led_source(); return 0;
  }
  if (argc > 1 && !strcmp(argv[1], "bms-version")) {
    test_bms_versions(); return 0;
  }
  if (argc > 1 && !strcmp(argv[1], "bms-current")) {
    test_bms_current(); return 0;
  }
  if (argc > 1 && !strcmp(argv[1], "remote2-raw")) {
    test_remote2_raw_passthrough(); return 0;
  }
  if (argc > 1 && !strcmp(argv[1], "raw-passthrough")) {
    test_raw_passthrough(); return 0;
  }
  if (argc > 1 && test_edge(argv[1])) return 0;
  if (argc > 1) {
    assert(strcmp(argv[1], "init-failed") == 0);
    test_uart5_fail = true;
    remote_control_service_init();remote_crsf_service_init();
    estop_service_init();
    assert(test_uart5_inits == 1u);
    assert(!test_gpio_pins && !test_dma[1].enabled && test_dma[0].enabled);
    assert(k1_dxl_table_read8(K1_CT_REMOTE2_APPLIED) == 1u);
    assert(k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) == K1_REMOTE2_UNAVAILABLE);
    uint16_t ch[16];for(unsigned i=0;i<16;i++)ch[i]=1500;
    ch[11]=2000;rc(0,ch,1);estop_service_process(1);
    assert(fet_duty==0 && stop_led);
    ch[11]=1000;rc(0,ch,2);estop_service_process(2);
    assert(fet_duty==65535 && !stop_led);
    physical_released=0;remote_control_service_process(3);estop_service_process(3);
    assert(fet_duty==0 && stop_led);
    test_uart5_fail = false;
    remote_crsf_service_process(49);
    assert(test_uart5_inits == 1u);
    assert(!test_dma[1].enabled && !test_gpio_pins);
    assert(k1_dxl_table_read16(K1_CT_REMOTE2_BASE)==0);
    assert(k1_dxl_table_read16(K1_CT_REMOTE2_BASE+K1_REMOTE_RC_AGE)==UINT16_MAX);
    const uint32_t clocks = test_dma_clocks;
    uint8_t byte;
    uint16_t length;
    assert(!remote_crsf_service_suspend_source(REMOTE_CRSF_GROUP));
    assert(!remote_crsf_service_raw_rx_start_source(REMOTE_CRSF_GROUP));
    remote_crsf_service_raw_rx_stop_source(REMOTE_CRSF_GROUP);
    assert(!remote_crsf_service_raw_rx_read_source(REMOTE_CRSF_GROUP, &byte, 1, &length));
    assert(clocks == test_dma_clocks && !test_gpio_pins);
    remote_crsf_service_process(50);
    assert(test_uart5_inits == 2u && test_dma[1].enabled && test_dma[0].enabled);
    assert(k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) == K1_REMOTE2_READY);
    assert(test_gpio_pins == K1_REMOTE2_GPIO_PINS);
    puts("Remote 2 startup recovery and legacy E-stop tests passed");
    return 0;
  }
  remote_control_service_init();remote_crsf_service_init();
  estop_service_init();
  assert(k1_dxl_table_read8(K1_CT_REMOTE2_APPLIED)==1);
  assert(k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE)==K1_REMOTE2_READY);
  assert(test_gpio_af==14 && test_gpio_pins==K1_REMOTE2_GPIO_PINS);
  assert(s_remotes[1].handle->config.baud_rate==420000);
  assert(s_remotes[1].handle->config.direction==HAL_UART_DIRECTION_RX);
  assert(!(UART5->CR1&USART_CR1_TE) && (USART1->CR1&USART_CR1_TE));
  assert(test_dma_clocks==3 && test_dma[0].request==11 && test_dma[1].request==25);
  uint16_t a[16],b[16];for(unsigned i=0;i<16;i++)a[i]=b[i]=1500;
  a[7]=b[7]=1000;a[8]=b[8]=1000;a[11]=b[11]=1000;
  b[0]=1800;
  rc(0,a,1);rc(1,b,1);
  assert(remote_crsf_service_get_channel(0)==1500);
  assert(remote_crsf_service_get_channel_source(REMOTE_CRSF_GROUP,0)==1800);
  assert(k1_dxl_table_read16(K1_CT_CRSF_CHANNELS)==1500);
  assert(k1_dxl_table_read32(K1_CT_REMOTE1_BASE+K1_REMOTE_FRAMES)==1);
  assert(k1_dxl_table_read32(K1_CT_REMOTE2_BASE+K1_REMOTE_FRAMES)==1);
  /* UART and DMA faults remain confined to Remote 2. */
  UART5->ISR=USART_ISR_FE;UART5_IRQHandler();UART5->ISR=0;
  remote_crsf_service_process(2);
  assert(remote_crsf_service_input(REMOTE_CRSF_PERSONAL,2)->faulted==0);
  assert(remote_crsf_service_input(REMOTE_CRSF_GROUP,2)->faulted==1);
  rc(1,b,3);test_dma[1].flags|=LL_DMA_FLAG_DTE;LPDMA2_CH0_IRQHandler();
  remote_crsf_service_process(4);
  assert(remote_crsf_service_input(REMOTE_CRSF_PERSONAL,4)->faulted==0);
  assert(remote_crsf_service_input(REMOTE_CRSF_GROUP,4)->faulted==1);
  rc(1,b,5);
  uint8_t noise[512]={0};inject(1,noise,sizeof(noise));remote_crsf_service_process(6);
  assert(k1_dxl_table_read32(K1_CT_REMOTE2_BASE+K1_REMOTE_OVERFLOWS)==1);
  assert(k1_dxl_table_read32(K1_CT_REMOTE1_BASE+K1_REMOTE_OVERFLOWS)==0);
  assert(remote_crsf_service_get_channel(0)==1500);
  /* Every channel, including old SE/mode/API/mimic/STOP fields, is forwarded.
   * No Ready Pose, neutral-stick or participation condition gates either RX. */
  for (unsigned i=0;i<16;i++) {a[i]=(uint16_t)(1000+i*60);b[i]=(uint16_t)(2000-i*50);}
  a[11]=1000;b[11]=2000;
  rc(0,a,7);rc(1,b,7);
  for(unsigned i=0;i<16;i++) {
    assert(k1_dxl_table_read16(K1_CT_REMOTE1_BASE+K1_REMOTE_CHANNELS+i*2)==a[i]);
    assert(k1_dxl_table_read16(K1_CT_REMOTE2_BASE+K1_REMOTE_CHANNELS+i*2)==b[i]);
  }
  assert(remote_control_service_stop_mask()==0);
  estop_service_process(7);assert(fet_duty==65535 && !stop_led);
  a[8]=2000;
  for(uint32_t t=10;t<=1010;t+=50) {rc(0,a,t);rc(1,b,t);}
  a[8]=1000;rc(0,a,1011);
  assert(k1_dxl_table_read16(K1_CT_REMOTE_FORMAT)==1);
  assert(k1_dxl_table_read16(K1_CT_REMOTE_CAPABILITIES)==33);
  for (uint16_t addr=1604;addr<=1610;addr++) assert(k1_dxl_table_read8(addr)==0);
  for (uint16_t base=K1_CT_REMOTE1_BASE;base<=K1_CT_REMOTE2_BASE;base+=96) {
    assert(k1_dxl_table_read8(base+K1_REMOTE_MODE)==0);
    assert(k1_dxl_table_read8(base+K1_REMOTE_API)==0);
    assert(k1_dxl_table_read16(base+K1_REMOTE_MIMIC_SLOT)==UINT16_MAX);
  }
  /* Personal STOP still latches; group release and link loss cannot clear it. */
  a[11]=2000;rc(0,a,1012);assert(remote_control_service_stop_mask()==2);
  estop_service_process(1012);assert(fet_duty==0 && stop_led);
  remote_control_service_init();
  estop_service_init();
  estop_service_process(1012);
  assert(retained_stop && fet_duty==0 && stop_led);
  b[11]=1000;rc(1,b,1013);assert(remote_control_service_stop_mask()==2);
  a[11]=1500;rc(0,a,1014);assert(remote_control_service_stop_mask()==2);
  maintenance=true;remote_crsf_service_suspend();remote_control_service_process(1015);
  assert(!remote_crsf_service_is_active() && test_dma[1].enabled);
  uint32_t before=k1_dxl_table_read32(K1_CT_REMOTE2_BASE+K1_REMOTE_FRAMES);
  b[8]=2000;rc(1,b,1016);
  assert(k1_dxl_table_read32(K1_CT_REMOTE2_BASE+K1_REMOTE_FRAMES)==before+1);
  assert(k1_dxl_table_read16(K1_CT_REMOTE2_BASE+K1_REMOTE_CHANNELS+16)==2000);
  remote_crsf_service_process_source(REMOTE_CRSF_GROUP,1200);remote_control_service_process(1200);
  assert(remote_control_service_stop_mask()==2);
  estop_service_process(1200);assert(fet_duty==0 && stop_led);
  /* Extended records retain last samples with invalid flags; legacy R1 remains neutral. */
  assert(!(k1_dxl_table_read16(K1_CT_REMOTE2_BASE)&4));
  assert(k1_dxl_table_read16(K1_CT_REMOTE2_BASE+K1_REMOTE_CHANNELS+16)==2000);
  assert(remote_crsf_service_get_channel(0)==1500);
  test_tick = 1200;
  assert(remote_crsf_service_resume());maintenance=false;
  a[11]=1000;rc(0,a,1201);assert(remote_control_service_stop_mask()==0);
  assert(!retained_stop);
  estop_service_process(1201);assert(fet_duty==65535 && !stop_led);
  physical_released=0;remote_control_service_process(1202);
  assert(remote_control_service_stop_mask()==1);
  estop_service_process(1202);assert(fet_duty==0 && stop_led);
  assert(ct[K1_CT_ESTOP_ACTIVE] && k1_dxl_table_read16(K1_CT_FET_PWM_DUTY) == 0u);
  b[11]=2000;rc(1,b,1203);assert(remote_control_service_stop_mask()==1);
  physical_released=1;remote_control_service_process(1204);
  assert(remote_control_service_stop_mask()==0);
  estop_service_process(1204);assert(fet_duty==65535 && !stop_led);
  assert(!ct[K1_CT_ESTOP_ACTIVE] && k1_dxl_table_read16(K1_CT_FET_PWM_DUTY) == UINT16_MAX);
  /* Legacy telemetry still uses USART1; UART5 remains receive-only. */
  k1_dxl_table_write8(K1_CT_CRSF_TELEMETRY_ENABLE,1);
  k1_dxl_table_write8(K1_CT_CRSF_TELEMETRY_FLAGS,K1_CRSF_TELEMETRY_FLAG_BATTERY);
  remote_crsf_service_process(2000);
  assert(s_remotes[0].tx_head>0 && s_remotes[1].tx_head==0);
  assert(!(UART5->CR1&USART_CR1_TE));
  /* A quiet timeout must neutralize the legacy view on the first expired
   * visit. The extended view keeps the physical sample and STOP stays latched. */
  a[0]=1800; a[11]=2000;
  rc(0,a,2100);
  remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL,2200);
  assert(k1_dxl_table_read16(K1_CT_CRSF_CHANNELS)==1800);
  remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL,2201);
  assert(k1_dxl_table_read16(K1_CT_CRSF_CHANNELS)==1500);
  assert(k1_dxl_table_read8(K1_CT_CRSF_FAILSAFE)==1);
  assert(k1_dxl_table_read16(K1_CT_REMOTE1_BASE+K1_REMOTE_CHANNELS)==1800);
  assert(remote_control_service_stop_mask()==2);
  uint8_t expected[84];
  memcpy(expected,ct+K1_CT_REMOTE1_BASE,sizeof(expected));
  memset(ct+K1_CT_REMOTE1_BASE,0,sizeof(expected));
  memset(ct+K1_CT_CRSF_CHANNELS,0,32);
  remote_crsf_service_republish();
  assert(!memcmp(expected,ct+K1_CT_REMOTE1_BASE,sizeof(expected)));
  assert(k1_dxl_table_read16(K1_CT_CRSF_CHANNELS)==1500);
  /* Split two link frames in the same millisecond. CRC failure advances
   * the counters without publishing the corrupt payload. */
  uint8_t link[14]={0xc8,12,0x14,20,21,22,23,24,25,26,27,28,29};
  for (unsigned i=0; i<3; ++i) {
    link[3]++;
    link[13]=remote_crsf_crc(link+2,11);
    if (i==2) link[13]^=1u;
    inject(0,link,6);
    remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL,2202);
    inject(0,link+6,8);
    remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL,2202);
    assert(k1_dxl_table_read8(K1_CT_CRSF_LINK_RSSI1)==(i==0 ? 21 : 22));
    assert(k1_dxl_table_read8(K1_CT_REMOTE1_BASE+K1_REMOTE_LINK)==(i==0 ? 21 : 22));
  }
  assert(k1_dxl_table_read32(K1_CT_CRSF_CRC_FAIL_COUNT)==s_remotes[0].input.crc_errors);
  remote_crsf_service_process(2203);
  ct_writes=0; ct_buffer_lookups=0;
  for (unsigned i=0; i<32; ++i) remote_crsf_service_process(2203);
  assert(ct_writes==0 && ct_buffer_lookups==0);
  puts("Dual UART transport, DMA faults/overflow, legacy API, passthrough and telemetry tests passed");
  return 0;
}
