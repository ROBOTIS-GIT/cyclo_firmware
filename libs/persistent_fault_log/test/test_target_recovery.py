"""Compile actual target read/NMI/crash glue with host register models."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def function_source(path, signature):
    source = path.read_text()
    start = source.index(signature)
    opening = source.index('{', start)
    depth, end = 1, opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


PREFIX = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "persistent_fault_log.h"
#include "persistent_fault_log_events.h"
#include "persistent_fault_log_recovery.h"
#define K1_FAULT_LOG_BASE 0x08010000u
#define H5_FAULT_LOG_BASE 0x080DA000u
#define K1_FAULT_LOG_SIZE (24u*1024u)
#define H5_FAULT_LOG_SIZE K1_FAULT_LOG_SIZE
#define FLASH_BASE 0x08000000u
#define K1_FIRMWARE_VERSION 41u
#define FW_VER 31u
#define RCC_CIFR_HSECSSF (1u<<10)
#define RCC_CIFR_LSECSSF (1u<<11)
#define FLASH_ECCR_ADDR_ECC 0xffffu
#define FLASH_ECCR_OBK_ECC (1u<<20)
#define FLASH_ECCR_DATA_ECC (1u<<21)
#define FLASH_ECCR_BK_ECC (1u<<22)
#define FLASH_ECCR_SYSF_ECC (1u<<23)
#define FLASH_ECCR_OTP_ECC (1u<<24)
#define FLASH_ECCR_ECCD (1u<<31)
#define SET_BIT(reg, bit) ((reg)|=(bit))
#define LL_DCACHE_COMMAND_CLEAN_BY_ADDR 1u
static struct { uint32_t ECCDETR, ECCDR; } flash_reg;
static struct { uint32_t CIFR; } rcc_reg;
static struct { uint32_t CFSR, HFSR, MMFAR, BFAR; } scb_reg;
#define FLASH (&flash_reg)
#define RCC (&rcc_reg)
#define SCB (&scb_reg)
static uint32_t stack_words[26];
#define __fault_sram_start ((uint8_t*)stack_words)
#define __fault_sram_end ((uint8_t*)(stack_words+26))
static persistent_fault_log_crash_capsule_t s_crash_capsule;
static persistent_fault_log_event_t captured;
static persistent_fault_log_read_guard_t s_read_guard;
static uint32_t error_address;
static unsigned fatal_count;
static jmp_buf reset_target;
static void __DSB(void) { }
static void __ISB(void) { }
static void __NOP(void) { }
static void __disable_irq(void) { }
static uint32_t HAL_GetTick(void) { return 42; }
static void NVIC_SystemReset(void) { ++fatal_count; longjmp(reset_target, 1); }
void persistent_fault_log_capture_crash(persistent_fault_log_crash_capsule_t *c,
                                       const persistent_fault_log_event_t *e)
{ (void)c; captured=*e; }
static void DYNAMIXEL_HUB_DCache_OpRangeOrReset(uint32_t c, const void *a, uint32_t s)
{ (void)c; (void)a; (void)s; }
static unsigned LL_FLASH_IsActiveFlag_ECCD(void *f) { (void)f; return flash_reg.ECCDETR >> 31; }
static unsigned LL_FLASH_IsActiveFlag_SYSF_ECCD(void *f) { (void)f; return 0; }
static unsigned LL_FLASH_IsActiveFlag_OTP_ECCD(void *f) { (void)f; return 0; }
static unsigned LL_FLASH_IsActiveFlag_EDATA_ECCD(void *f) { (void)f; return 0; }
static unsigned LL_FLASH_IsActiveFlag_BK_ECCD(void *f) { (void)f; return 0; }
static uint32_t LL_FLASH_GetECCDAddressOffset(void *f) { (void)f; return (error_address-FLASH_BASE)>>4; }
static void LL_FLASH_ClearFlag_ECCD(void *f) { (void)f; flash_reg.ECCDETR=0; }
static bool retained_h562_ecc_nmi(uint32_t a, uint32_t b) { (void)a; (void)b; return false; }
static bool stm32c5_eeprom_port_handle_flash_ecc_nmi(void) { return false; }
static void k1_fault_log_capture_nmi(uint32_t reason) { (void)reason; NVIC_SystemReset(); }
static void HAL_RCC_NMI_IRQHandler(void) { }
static void HAL_FLASHEx_ECCD_IRQHandler(void) { }
static void H5_FaultLog_CaptureNmi(uint32_t a,uint32_t b,uint32_t c)
{ (void)a; (void)b; (void)c; NVIC_SystemReset(); }
void NMI_Handler(void);
static void *guarded_memcpy(void *dst,const void *src,size_t n)
{
  uintptr_t address=(uintptr_t)src;
  if (error_address>=address && error_address<address+n) NMI_Handler();
  return memset(dst,255,n);
}
#define memcpy guarded_memcpy
'''


class TargetRecoveryTests(unittest.TestCase):
    def check_target(self, h5):
        folder = ROOT / 'products' / ('k1_hat_h5' if h5 else 'k1_hat_c5') / 'app'
        log = folder / ('Core/Src/h5_fault_log.c' if h5 else 'App/Src/services/k1_fault_log_service.c')
        irq = folder / ('Core/Src/stm32h5xx_it.c' if h5 else 'application/main.c')
        names = ['static bool range_valid(' if h5 else 'static bool flash_range_valid(',
                 'static bool flash_read(',
                 'bool H5_FaultLog_HandleEccNmi(' if h5 else 'bool k1_fault_log_handle_ecc_nmi(',
                 'static void capture(' if h5 else 'static void capture_exception(']
        glue = '\n'.join(function_source(log, name) for name in names)
        if h5:
            glue += '\n' + function_source(log, 'static void reset_after_capture(')
        glue += '\n' + function_source(log, 'void H5_FaultLog_CaptureHardFault(' if h5 else 'void k1_fault_log_capture_hardfault(')
        glue += '\n' + function_source(irq, 'void NMI_Handler(')
        base = 'H5_FAULT_LOG_BASE' if h5 else 'K1_FAULT_LOG_BASE'
        crash = 'H5_FaultLog_CaptureHardFault' if h5 else 'k1_fault_log_capture_hardfault'
        main = f'\n#define TEST_BASE {base}\n#define CRASH {crash}\n' + r'''
int main(void) {
  s_read_guard.base=TEST_BASE; s_read_guard.size=24u*1024u;
  uint8_t data[64];
  error_address=TEST_BASE;
  flash_reg.ECCDETR=FLASH_ECCR_ECCD | ((TEST_BASE-FLASH_BASE)>>4);
  if (TEST_BASE>=0x08080000u) flash_reg.ECCDETR=FLASH_ECCR_ECCD|FLASH_ECCR_BK_ECC|((TEST_BASE-0x08080000u)>>4);
  assert(!flash_read(TEST_BASE,data,64,0));
  assert(!fatal_count && !flash_read(TEST_BASE,data,64,0));
  assert(flash_read(TEST_BASE+64,data,64,0));
  persistent_fault_log_read_erased(&s_read_guard,TEST_BASE,8192);
  error_address=0;
  assert(flash_read(TEST_BASE,data,64,0));
  error_address=TEST_BASE; rcc_reg.CIFR=RCC_CIFR_HSECSSF;
  flash_reg.ECCDETR=FLASH_ECCR_ECCD|FLASH_ECCR_BK_ECC;
  if (!setjmp(reset_target)) { flash_read(TEST_BASE,data,64,0); assert(0); }
  assert(fatal_count==1); s_read_guard.active_length=0;
  rcc_reg.CIFR=0;
  if (!setjmp(reset_target)) { NMI_Handler(); assert(0); }
  assert(fatal_count==2);
  stack_words[5]=0x08020101; stack_words[6]=0x08020201; stack_words[7]=1u<<24;
  if (!setjmp(reset_target)) { CRASH(stack_words,0xfffffff9u); assert(0); }
  assert(captured.detail[0]==stack_words[6] && captured.flags==0);
  if (!setjmp(reset_target)) { CRASH((uint32_t*)1,0xfffffff9u); assert(0); }
  assert(captured.flags & PERSISTENT_FAULT_LOG_FLAG_STACK_UNAVAILABLE);
  assert(captured.detail[0]==UINT32_MAX);
  scb_reg.CFSR=PFL_CFSR_BAD_STACK;
  if (!setjmp(reset_target)) { CRASH(stack_words,0xfffffff9u); assert(0); }
  assert(captured.flags & PERSISTENT_FAULT_LOG_FLAG_STACK_UNAVAILABLE);
  assert(fatal_count==5);
}
'''
        with tempfile.TemporaryDirectory(prefix='k1-recovery-') as tmp:
            fixture, binary = Path(tmp) / 'test.c', Path(tmp) / 'test'
            fixture.write_text(PREFIX + glue + main)
            flags = shlex.split(os.environ.get('CFLAGS', '-std=c11 -O2 -Wall -Wextra -Werror'))
            subprocess.run([os.environ.get('CC', 'cc'), *flags, '-Wno-unused-function',
                            '-I', str(HERE.parent / 'include'), str(fixture),
                            str(HERE.parent / 'src/persistent_fault_log_recovery.c'),
                            '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

    def test_c5(self):
        self.check_target(False)

    def test_h5(self):
        self.check_target(True)


if __name__ == '__main__':
    unittest.main()
