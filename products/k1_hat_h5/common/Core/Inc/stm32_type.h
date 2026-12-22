/*******************************************************************************
* File Name          : stm32h5xx_type.h
* Author             : sjh
* Version            : V1.0.0
* Date               : 09/23/2025
* Description        : This file contains all the common data types used for the
*                      STM32H5xx firmware library.
********************************************************************************
* THE PRESENT FIRMWARE WHICH IS FOR GUIDANCE ONLY AIMS AT PROVIDING CUSTOMERS
* WITH CODING INFORMATION REGARDING THEIR PRODUCTS IN ORDER FOR THEM TO SAVE TIME.
* AS A RESULT, STMICROELECTRONICS SHALL NOT BE HELD LIABLE FOR ANY DIRECT,
* INDIRECT OR CONSEQUENTIAL DAMAGES WITH RESPECT TO ANY CLAIMS ARISING FROM THE
* CONTENT OF SUCH FIRMWARE AND/OR THE USE MADE BY CUSTOMERS OF THE CODING
* INFORMATION CONTAINED HEREIN IN CONNECTION WITH THEIR PRODUCTS.
*******************************************************************************/

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __STM32H5xx_TYPE_H
#define __STM32H5xx_TYPE_H

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/
typedef int64_t	s64;
typedef int32_t	s32;
typedef int16_t	s16;
typedef int8_t	s8;

typedef int64_t const	sc64;  /* Read Only */
typedef int32_t const	sc32;  /* Read Only */
typedef int16_t const	sc16;  /* Read Only */
typedef int8_t const	sc8;   /* Read Only */

typedef volatile int64_t	vs64;
typedef volatile int32_t	vs32;
typedef volatile int16_t	vs16;
typedef volatile int8_t		vs8;

typedef volatile int64_t const	vsc64;  /* Read Only */
typedef volatile int32_t const	vsc32;  /* Read Only */
typedef volatile int16_t const	vsc16;  /* Read Only */
typedef volatile int8_t const	vsc8;   /* Read Only */

typedef uint64_t	u64;
typedef uint32_t	u32;
typedef uint16_t	u16;
typedef uint8_t		u8;

typedef uint64_t const	uc64;  /* Read Only */
typedef uint32_t const	uc32;  /* Read Only */
typedef uint16_t const	uc16;  /* Read Only */
typedef uint8_t const	uc8;   /* Read Only */

typedef volatile uint64_t	vu64;
typedef volatile uint32_t	vu32;
typedef volatile uint16_t	vu16;
typedef volatile uint8_t	vu8;

typedef volatile uint64_t const	vuc64;  /* Read Only */
typedef volatile uint32_t const	vuc32;  /* Read Only */
typedef volatile uint16_t const	vuc16;  /* Read Only */
typedef volatile uint8_t const	vuc8;   /* Read Only */

typedef float	f32;
typedef double	f64;

typedef float const		fc32;  /* Read Only */
typedef double const	fc64;  /* Read Only */

typedef volatile float	vf32;
typedef volatile double	vf64;

typedef volatile float const	vfc32;  /* Read Only */
typedef volatile double const	vfc64;  /* Read Only */

#define U8_MAX     ((u8)255)
#define S8_MAX     ((s8)127)
#define S8_MIN     ((s8)-128)
#define U16_MAX    ((u16)65535U)
#define S16_MAX    ((s16)32767)
#define S16_MIN    ((s16)-32768)
#define U32_MAX    ((u32)4294967295UL)
#define S32_MAX    ((s32)2147483647)
#define S32_MIN    ((s32)-2147483648)
#define U64_MAX    ((u64)18446744073709551615ULL)
#define S64_MAX    ((s32)9223372036854775807)
#define S64_MIN    ((s32)-9223372036854775808)

/* Exported constants --------------------------------------------------------*/
/* Exported macro ------------------------------------------------------------*/
/* Exported functions ------------------------------------------------------- */

#endif /* __STM32H5xx_TYPE_H */

/*********************************END OF FILE**********************************/
