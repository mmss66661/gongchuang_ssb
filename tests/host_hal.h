/* 仅供 -include 的主机测试，不能加入 STM32 构建。 */
#ifndef GC_TEST_HAL
#define GC_TEST_HAL
#define __MAIN_H
#include <stdint.h>
#include <stddef.h>
#define BUTTON_DEBOUNCE_MS 20u
#define HAL_GPIO_WritePin(a,b,c) ((void)0)
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY,HAL_TIMEOUT} HAL_StatusTypeDef;
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);

#ifdef TEST_GEOMETRY
#include "arm_config.h"
#undef ARM_YAW_ZERO_DEG
#undef ARM_YAW_MIN_DEG
#undef ARM_YAW_MAX_DEG
#undef ARM_GRIP_OFFSET_MM
#undef ARM_CLEAR_Z_MM
#undef ARM_PARK_RADIUS_MM
#define ARM_YAW_ZERO_DEG (-180.f)
#define ARM_YAW_MIN_DEG (-150.f)
#define ARM_YAW_MAX_DEG 150.f
#define ARM_GRIP_OFFSET_MM 12.f
#define ARM_CLEAR_Z_MM 115.f
#define ARM_PARK_RADIUS_MM 130.f
#define trayPoint ((ArmPoint){165,32,55})
#endif
#endif
