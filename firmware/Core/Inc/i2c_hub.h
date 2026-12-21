#ifndef I2C_HUB_H
#define I2C_HUB_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define HUB_SWITCH_DELAY_MS  1   /* 채널 전환 후 대기 (PCA9548은 STOP 직후 바로 바뀜, 여유로 1ms) */

void              Hub_Init(I2C_HandleTypeDef *hi2c, uint8_t addr7);
int               Hub_IsReady(void);                /* 허브가 응답하면 1 */
HAL_StatusTypeDef Hub_SelectMask(uint8_t mask);     /* 0x00 = 모두 닫기, 비트 n = CHn 열기 */
HAL_StatusTypeDef Hub_SelectCh(uint8_t ch);         /* CHch 하나만 열기 (0~5) */

#endif
