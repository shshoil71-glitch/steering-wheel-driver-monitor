#ifndef MAX30102_H
#define MAX30102_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define MAX30102_ADDR7       0x57
#define MAX30102_PART_ID     0x15
#define MAX30102_FIFO_DEPTH  32

/* ---- 측정 설정 (100 Hz, IR 사용) ---- */
#define MAX_CFG_FIFO   0x1F   /* 평균 없음, FIFO 롤오버 켜기, almost-full 15 */
#define MAX_CFG_SPO2   0x27   /* ADC 4096nA, 100 sps, 펄스폭 411us(18비트) */
#define MAX_CFG_RED_PA 0x00   /* 빨간 LED 끔 (산소포화도는 안 씀) */
#define MAX_CFG_IR_PA  0x24   /* 적외선 LED 약 7mA (실측 후 조정) */

typedef enum {
    MAX_OK      =  0,
    MAX_ERR_I2C = -1,   /* 응답 없음 */
    MAX_ERR_ID  = -2    /* 응답은 하는데 PART ID가 0x15가 아님 */
} MaxStatus;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t  ch;           /* 허브 채널 (= 구역 번호) */
    uint8_t  ok;           /* 초기화 성공 여부 */
    uint8_t  err_streak;   /* 연속 I2C 오류 횟수 */
    uint32_t overflows;    /* FIFO 넘침(샘플 손실) 누적 */
} Max30102;

/* 채널을 열고 PART ID 확인 → 리셋 → 측정 설정 → 측정 시작 */
MaxStatus Max30102_Init(Max30102 *d, I2C_HandleTypeDef *hi2c, uint8_t ch);

/* FIFO에 쌓인 IR 샘플을 최대 max개 읽음. 반환: 읽은 개수(0~32), 오류면 -1 */
int Max30102_ReadIR(Max30102 *d, uint32_t *ir, int max);

#endif
