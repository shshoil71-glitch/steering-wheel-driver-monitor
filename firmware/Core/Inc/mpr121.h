#ifndef MPR121_H
#define MPR121_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define MPR121_I2C_ADDR   0x5A   /* 7비트 주소 (ADDR 핀 GND 기준) */
#define MPR121_NUM_ZONES  4      /* 사용 전극: 0~3 (핸들 4구역) */

typedef enum {
    MPR121_OK = 0,
    MPR121_ERR_I2C,      /* I2C 통신 실패 */
    MPR121_ERR_ID        /* 리셋 후 기본값(0x5D=0x24)이 안 읽힘 -> 칩 없음/배선 문제 */
} Mpr121Status;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t  addr8;               /* HAL용 8비트 주소 (0x5A << 1 = 0xB4) */
    uint8_t  touch_mask;          /* 최근 읽은 접촉 상태: bit0~3 = 전극0~3 */
    bool     no_touch_active;     /* 4구역 모두 미접촉 상태가 진행 중인가 */
    uint32_t no_touch_since_ms;   /* 미접촉이 시작된 시각 */
} Mpr121;

/* 초기화: touch_th = 접촉 임계값, release_th = 해제 임계값 (예: 12, 6) */
Mpr121Status Mpr121_Init(Mpr121 *dev, I2C_HandleTypeDef *hi2c, uint8_t addr7,
                         uint8_t touch_th, uint8_t release_th);

/* 접촉 상태 읽기: mask의 bit0~3 */
Mpr121Status Mpr121_ReadTouch(Mpr121 *dev, uint8_t *mask);

/* 원시값 읽기: filtered = 필터링된 값, baseline = 기준값(<<2 적용 후) */
Mpr121Status Mpr121_ReadRaw(Mpr121 *dev, uint8_t zone,
                            uint16_t *filtered, uint16_t *baseline);

/* 시나리오 B용: 4구역 모두 미접촉이 이어진 시간(ms) 반환, 하나라도 닿으면 0 */
uint32_t Mpr121_UpdateNoTouch(Mpr121 *dev, uint32_t now_ms);

#endif
