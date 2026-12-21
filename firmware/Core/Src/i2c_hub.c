#include "i2c_hub.h"

static I2C_HandleTypeDef *s_hi2c;
static uint8_t s_addr8;
static uint8_t s_mask = 0xFF;    /* 지금 열려 있는 채널 (0xFF = 모름) */

void Hub_Init(I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
    s_hi2c = hi2c;
    s_addr8 = (uint8_t)(addr7 << 1);
    s_mask = 0xFF;
}

int Hub_IsReady(void)
{
    return HAL_I2C_IsDeviceReady(s_hi2c, s_addr8, 3, 10) == HAL_OK;
}

HAL_StatusTypeDef Hub_SelectMask(uint8_t mask)
{
    if (mask == s_mask) return HAL_OK;           /* 이미 열려 있으면 다시 쓰지 않음 */
    HAL_StatusTypeDef st = HAL_I2C_Master_Transmit(s_hi2c, s_addr8, &mask, 1, 20);
    if (st == HAL_OK) {
        s_mask = mask;
        HAL_Delay(HUB_SWITCH_DELAY_MS);
    } else {
        s_mask = 0xFF;                           /* 실패하면 상태를 모른다고 표시 */
    }
    return st;
}

HAL_StatusTypeDef Hub_SelectCh(uint8_t ch)
{
    return Hub_SelectMask((uint8_t)(1u << ch));
}
