#include <assert.h>
#include <string.h>
#define LL_GPIO_AF_5 5u
#define LL_GPIO_AF_8 8u
#define LL_GPIO_AF_14 14u
#include "icm_board_profile.h"

int main(void)
{
    const int8_t transform[3][3] = ICM_BOARD_SENSOR_TO_BODY_INITIALIZER;
    const int8_t expected[3][3] = {{0,0,-1},{-1,0,0},{0,1,0}};
    const unsigned pins[] = {
        ICM_BOARD_SPI1_SCK_PIN_KEY, ICM_BOARD_SPI1_MISO_PIN_KEY,
        ICM_BOARD_SPI1_MOSI_PIN_KEY, ICM_BOARD_SPI1_CS_PIN_KEY,
        ICM_BOARD_USART2_TX_PIN_KEY, ICM_BOARD_USART2_RX_PIN_KEY,
        ICM_BOARD_USART2_DE_PIN_KEY, ICM_BOARD_IMU_INT1_PIN_KEY,
        ICM_BOARD_LED_PIN_KEY, ICM_BOARD_ADC_PIN_KEY,
        ICM_BOARD_IMU_PIN9_PIN_KEY,
    };
    assert(ICM_BOARD_PROFILE_ID == 7u && ICM_BOARD_INTERRUPT_COUNT == 1u);
    assert(strcmp(ICM_BOARD_BOOTLOADER_ID, "k1_imu_rev07") == 0);
    assert(ICM_BOARD_HAS_IMU_PIN9 == 1);
    assert(ICM_BOARD_IMU_PIN9_PIN_KEY == 8u);
    assert(ICM_BOARD_SPI1_CS_PIN_KEY == 128u);
    assert(ICM_BOARD_SPI1_SCK_PIN_KEY == 129u);
    assert(ICM_BOARD_SPI1_MISO_PIN_KEY == 130u);
    assert(ICM_BOARD_SPI1_MOSI_PIN_KEY == 131u);
    assert(ICM_BOARD_USART2_TX_PIN_KEY == 29u);
    assert(ICM_BOARD_USART2_RX_PIN_KEY == 28u);
    assert(ICM_BOARD_USART2_DE_PIN_KEY == 40u);
    assert(ICM_BOARD_USART2_TX_AF == 14u && ICM_BOARD_USART2_RX_AF == 14u);
    assert(ICM_BOARD_USART2_DE_AF == 8u && ICM_BOARD_SPI1_SCK_AF == 5u);
    assert(ICM_BOARD_IMU_INT1_PIN_KEY == 18u);
    assert(ICM_BOARD_LED_PIN_KEY == 17u && ICM_BOARD_ADC_PIN_KEY == 1u);
    assert(memcmp(transform, expected, sizeof(expected)) == 0);
    for (unsigned i=0; i<sizeof(pins)/sizeof(pins[0]); ++i)
        for (unsigned j=i+1; j<sizeof(pins)/sizeof(pins[0]); ++j) assert(pins[i] != pins[j]);
    return 0;
}
