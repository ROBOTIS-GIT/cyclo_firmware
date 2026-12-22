/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "crc.h"
#include "dcache.h"
#include "flash.h"
#include "gpdma.h"
#include "icache.h"
#include "rtc.h"
#include "tim.h"
#include "usart.h"
#include "usb.h"
#include "gpio.h"
#include "fmc.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "vcp.h"
#include "w5300_fmc_test.h"
#include "w5300.h"
#include "net_app.h"
#ifdef H5_FMC_EXPERIMENT
#include "fmc_experiment.h"
#endif
#include "hub_settings.h"
#include "cyclo_image_identity.h"
#ifndef K1_H5_APP_BASE
#define K1_H5_APP_BASE 0x08020000u
#define K1_H5_APP_SIZE (384u * 1024u)
#endif
CYCLO_IMAGE_IDENTITY(K1_HAT_H5_BOARD_ID, K1_H5_APP_BASE, K1_H5_APP_SIZE, FW_VER, MODEL_NUM);
#include "vcp_dxl_app.h"
#include "cdc_dxl_bridge.h"
#include "h5_fault_log.h"
#include "h5_watchdog.h"
#include "cyclo_startup_wait.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#ifdef H5_FMC_EXPERIMENT
#define W5300_HW_RESET_LOW_MS       10u
#define W5300_HW_RESET_RELEASE_MS   100u
#endif
#define USB_VBUS_DEBOUNCE_MS        20u
#define H5_STARTUP_WAIT_TIMEOUT_MS  100u
#define H5_STARTUP_WAIT_MAX_POLLS   5000000u
#define H5_WATCHDOG_REQUIRED_SERVICES                                 \
  (H5_WATCHDOG_SERVICE_USB_MODE | H5_WATCHDOG_SERVICE_NETWORK |       \
   H5_WATCHDOG_SERVICE_CDC_BRIDGE | H5_WATCHDOG_SERVICE_VCP_DXL |     \
   H5_WATCHDOG_SERVICE_FAULT_LOG)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
#ifdef H5_FMC_EXPERIMENT
static void W5300_HardwareReset(void);
#endif
static void UsbDebugMode_Init(void);
static void UsbDebugMode_Process(void);
static void H5_StartupWait(cyclo_startup_ready_fn ready,
                           h5_startup_failure_t reason);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint32_t H5_StartupNow(void *context)
{
  (void)context;
  return HAL_GetTick();
}

static void H5_StartupWait(cyclo_startup_ready_fn ready,
                           h5_startup_failure_t reason)
{
  const cyclo_startup_wait_config_t config = {
      .ready = ready,
      .ready_context = NULL,
      .now = H5_StartupNow,
      .now_context = NULL,
      .timeout_ticks = H5_STARTUP_WAIT_TIMEOUT_MS,
      .max_polls = H5_STARTUP_WAIT_MAX_POLLS,
  };

  if (cyclo_startup_wait_until(&config) != CYCLO_STARTUP_WAIT_READY) {
    H5_FaultLog_CaptureStartupFailure(reason);
  }
}

static bool H5_FlashLatencyReady(void *context)
{
  (void)context;
  return LL_FLASH_GetLatency() == LL_FLASH_LATENCY_5;
}

static bool H5_VoltageScaleReady(void *context)
{
  (void)context;
  return LL_PWR_IsActiveFlag_VOS() != 0u;
}

static bool H5_HseReady(void *context)
{
  (void)context;
  return LL_RCC_HSE_IsReady() == 1u;
}

static bool H5_Hsi48Ready(void *context)
{
  (void)context;
  return LL_RCC_HSI48_IsReady() == 1u;
}

static bool H5_LsiReady(void *context)
{
  (void)context;
  return LL_RCC_LSI_IsReady() == 1u;
}

static bool H5_CsiReady(void *context)
{
  (void)context;
  return LL_RCC_CSI_IsReady() == 1u;
}

static bool H5_Pll1Ready(void *context)
{
  (void)context;
  return LL_RCC_PLL1_IsReady() == 1u;
}

static bool H5_SystemClockReady(void *context)
{
  (void)context;
  return LL_RCC_GetSysClkSource() == LL_RCC_SYS_CLKSOURCE_STATUS_PLL1;
}

static bool H5_Pll2Ready(void *context)
{
  (void)context;
  return LL_RCC_PLL2_IsReady() == 1u;
}

#ifdef H5_FMC_EXPERIMENT
static void W5300_HardwareReset(void)
{
  LL_GPIO_ResetOutputPin(FMC_RST_GPIO_Port, FMC_RST_Pin);
  HAL_Delay(W5300_HW_RESET_LOW_MS);

  LL_GPIO_SetOutputPin(FMC_RST_GPIO_Port, FMC_RST_Pin);
  HAL_Delay(W5300_HW_RESET_RELEASE_MS);
  __DSB();
}
#endif
static uint8_t s_vbus_sample;
static uint8_t s_vbus_stable;
static uint32_t s_vbus_changed_ms;

static uint8_t UsbVbus_Read(void)
{
  return LL_GPIO_IsInputPinSet(VBUS_GPIO_Port, VBUS_Pin) ? 1U : 0U;
}

static void UsbDebugMode_Init(void)
{
  s_vbus_sample = UsbVbus_Read();
  s_vbus_stable = 0U;
  s_vbus_changed_ms = HAL_GetTick();
}

static void UsbDebugMode_Process(void)
{
  uint8_t sample = (UsbVbus_Read() && ucVCP_GetPortState()) ? 1U : 0U;
  uint32_t now = HAL_GetTick();
  if (sample != s_vbus_sample) {
    s_vbus_sample = sample;
    s_vbus_changed_ms = now;
  }
  if (sample != s_vbus_stable &&
      (uint32_t)(now - s_vbus_changed_ms) >= USB_VBUS_DEBOUNCE_MS) {
    s_vbus_stable = sample;
    CDC_Dxl_Init();
    net_app_set_usb_debug_mode(sample);
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  H5_FaultLog_CaptureResetFlags(RCC->RSR);
  HAL_Init();

  /* USER CODE BEGIN Init */
  __enable_irq();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_GPDMA1_Init();
  MX_GPDMA2_Init();
  MX_ADC1_Init();
  MX_FLASH_Init();
  MX_FMC_Init();
  MX_TIM17_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  MX_USART3_UART_Init();
  MX_CRC_Init();
  MX_USART6_UART_Init();
  MX_UART9_Init();
  VCP_Init();
  CDC_Dxl_Init();
  MX_USB_PCD_Init();
  MX_UART7_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_TIM8_Init();
  MX_TIM13_Init();
  MX_TIM14_Init();
  MX_TIM16_Init();
  MX_RTC_Init();
  net_app_capture_mac();
  MX_ICACHE_Init();
  MX_DCACHE1_Init();
  /* USER CODE BEGIN 2 */
  /* Restore CTBL from unified EEPROM and prime the slave's data buffer. Must
   * happen before the DXL slave attaches the bridge. */
  hub_settings_init();
  H5_FaultLog_Init();

#ifdef H5_FMC_EXPERIMENT
  W5300_HardwareReset();

  int32_t fmc_test_result = W5300_FmcTest_Run();
  H5_FaultLog_RecordFmcSelfTest(W5300_FmcTest_GetReport());
  if (fmc_test_result != 0) { H5_FaultLog_RecordEthernetInitFailure(1u); }
  H5_FmcExperiment_Run();
  /* Deliberately skip Ethernet and UART bridge initialization. */
#else
  net_app_init();
#endif

  /* Wire the USB VCP to the Dynamixel 2.0 slave so a host master can
   * read/write the CTBL via Protocol 2.0 on COMx. */
  VCP_Dxl_Init();
  UsbDebugMode_Init();
  if (!H5_Watchdog_Init()) {
    H5_FaultLog_CaptureStartupFailure(H5_STARTUP_FAILURE_IWDG);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    H5_Watchdog_Begin(H5_WATCHDOG_REQUIRED_SERVICES);
    UsbDebugMode_Process();
    H5_Watchdog_Heartbeat(H5_WATCHDOG_SERVICE_USB_MODE);
    net_app_run();
    /* Retry exhaustion keeps USB maintenance alive. Read readiness via CT. */
    H5_Watchdog_Heartbeat(H5_WATCHDOG_SERVICE_NETWORK);
    CDC_Dxl_Process();
    H5_Watchdog_Heartbeat(H5_WATCHDOG_SERVICE_CDC_BRIDGE);
    VCP_Dxl_Process();
    H5_Watchdog_Heartbeat(H5_WATCHDOG_SERVICE_VCP_DXL);
    H5_FaultLog_Process(HAL_GetTick());
    H5_Watchdog_Heartbeat(H5_WATCHDOG_SERVICE_FAULT_LOG);
    H5_Watchdog_Complete();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  LL_FLASH_SetLatency(LL_FLASH_LATENCY_5);
  H5_StartupWait(H5_FlashLatencyReady, H5_STARTUP_FAILURE_FLASH_LATENCY);

  LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE0);
  H5_StartupWait(H5_VoltageScaleReady, H5_STARTUP_FAILURE_VOLTAGE_SCALE);
  LL_RCC_HSE_Enable();

   /* Wait till HSE is ready */
  H5_StartupWait(H5_HseReady, H5_STARTUP_FAILURE_HSE);

  LL_RCC_HSI48_Enable();

   /* Wait till HSI48 is ready */
  H5_StartupWait(H5_Hsi48Ready, H5_STARTUP_FAILURE_HSI48);

  LL_RCC_LSI_Enable();

   /* Wait till LSI is ready */
  H5_StartupWait(H5_LsiReady, H5_STARTUP_FAILURE_LSI);

  LL_RCC_CSI_Enable();

   /* Wait till CSI is ready */
  H5_StartupWait(H5_CsiReady, H5_STARTUP_FAILURE_CSI);

  LL_RCC_CSI_SetCalibTrimming(32);
  LL_PWR_EnableBkUpAccess();
  LL_RCC_PLL1_SetSource(LL_RCC_PLL1SOURCE_HSE);
  LL_RCC_PLL1_SetVCOInputRange(LL_RCC_PLLINPUTRANGE_8_16);
  LL_RCC_PLL1_SetVCOOutputRange(LL_RCC_PLLVCORANGE_WIDE);
  LL_RCC_PLL1_SetM(1);
  LL_RCC_PLL1_SetN(31);
  LL_RCC_PLL1_SetP(2);
  LL_RCC_PLL1_SetQ(3);
  LL_RCC_PLL1_SetR(2);
  LL_RCC_PLL1P_Enable();
  LL_RCC_PLL1FRACN_Enable();
  LL_RCC_PLL1_SetFRACN(2048);
  LL_RCC_PLL1_Enable();

   /* Wait till PLL is ready */
  H5_StartupWait(H5_Pll1Ready, H5_STARTUP_FAILURE_PLL1);

  LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL1);

   /* Wait till System clock is ready */
  H5_StartupWait(H5_SystemClockReady, H5_STARTUP_FAILURE_SYSCLK);

  LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
  LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_1);
  LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);
  LL_RCC_SetAPB3Prescaler(LL_RCC_APB3_DIV_1);
  LL_SetSystemCoreClock(250000000);

   /* Update the time base */
  if (HAL_InitTick (TICK_INT_PRIORITY) != HAL_OK)
  {
    H5_FaultLog_CaptureStartupFailure(H5_STARTUP_FAILURE_HAL_TICK);
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  /* Drive PLL2 from HSE (16 MHz crystal) instead of CSI (~4 MHz RC) so
   * USART3 inherits crystal accuracy (~30 ppm) instead of RC drift
   * (~1 %). At 4 Mbps the half-bit sampling window is just 125 ns and
   * the receiver sees 11 bit-times worth of accumulated phase error
   * per byte; with CSI the late bits of a request reliably failed CRC
   * at the Dynamixel servo. HSE-driven PLL2: VCO = HSE/M * N
   * = 16/4 * 54 = 216 MHz, Q=1 -> PLL2Q = 216 MHz (same as before, but
   * crystal-locked). */
  LL_RCC_PLL2_SetSource(LL_RCC_PLL2SOURCE_HSE);
  LL_RCC_PLL2_SetVCOInputRange(LL_RCC_PLLINPUTRANGE_4_8);
  LL_RCC_PLL2_SetVCOOutputRange(LL_RCC_PLLVCORANGE_WIDE);
  LL_RCC_PLL2_SetM(4);
  LL_RCC_PLL2_SetN(54);
  LL_RCC_PLL2_SetP(2);
  LL_RCC_PLL2_SetQ(1);
  LL_RCC_PLL2_SetR(2);
  LL_RCC_PLL2Q_Enable();
  LL_RCC_PLL2_Enable();

   /* Wait till PLL is ready */
  H5_StartupWait(H5_Pll2Ready, H5_STARTUP_FAILURE_PLL2);

}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{

  /* Disables the MPU */
  LL_MPU_Disable();

  /** Initializes and configures the Region 0 and the memory to be protected
  */
  LL_MPU_ConfigRegion(LL_MPU_REGION_NUMBER0, LL_MPU_INSTRUCTION_ACCESS_DISABLE|LL_MPU_ACCESS_NOT_SHAREABLE, LL_MPU_ATTRIBUTES_NUMBER0, 0x08FFF800, 0x08FFFFFF);
  LL_MPU_EnableRegion(LL_MPU_REGION_NUMBER0);

  /** Initializes and configures the Region 1 and the memory to be protected
  */
  LL_MPU_ConfigRegion(LL_MPU_REGION_NUMBER1, LL_MPU_INSTRUCTION_ACCESS_DISABLE|LL_MPU_ACCESS_INNER_SHAREABLE, LL_MPU_ATTRIBUTES_NUMBER1, 0x20040000, 0x2004FFFF);
  LL_MPU_EnableRegion(LL_MPU_REGION_NUMBER1);

  /** Initializes and configures the Region 2 and the memory to be protected
  */
  LL_MPU_ConfigRegion(LL_MPU_REGION_NUMBER2, LL_MPU_INSTRUCTION_ACCESS_DISABLE|LL_MPU_ACCESS_INNER_SHAREABLE, LL_MPU_ATTRIBUTES_NUMBER2, 0x60000000, 0x6FFFFFFF);
  LL_MPU_EnableRegion(LL_MPU_REGION_NUMBER2);

  /** Initializes and configures the Attribute 0 and the memory to be protected
  */
  LL_MPU_ConfigAttributes(LL_MPU_ATTRIBUTES_NUMBER0, LL_MPU_NOT_CACHEABLE);

  /** Initializes and configures the Attribute 1 and the memory to be protected
  */
  LL_MPU_ConfigAttributes(LL_MPU_ATTRIBUTES_NUMBER1, LL_MPU_NOT_CACHEABLE);

  /** Initializes and configures the Attribute 2 and the memory to be protected
  */
  LL_MPU_ConfigAttributes(LL_MPU_ATTRIBUTES_NUMBER2, LL_MPU_NOT_CACHEABLE);
  /* Enables the MPU */
  LL_MPU_Enable(LL_MPU_CTRL_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  H5_FaultLog_CaptureErrorHandler(0u);
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
