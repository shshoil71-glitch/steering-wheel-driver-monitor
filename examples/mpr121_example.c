/* mpr121_example.c
 * main.c에 붙여 쓰는 예제. CubeMX: I2C1(PB6/PB7, 100kHz), USART1(PA9/PA10, 115200)
 * 주의: 아래 "예상 출력"은 보드에서 직접 실행한 값이 아니라 코드 흐름으로 예측한 값입니다.
 */
#include <stdio.h>
#include "mpr121.h"

extern I2C_HandleTypeDef  hi2c1;
extern UART_HandleTypeDef huart1;

/* printf를 UART1로 보내기 */
int _write(int fd, char *ptr, int len)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)ptr, len, 100);
    return len;
}

static Mpr121 touch;

void Mpr121_Demo(void)
{
    /* --- 1) 초기화 --- */
    Mpr121Status st = Mpr121_Init(&touch, &hi2c1, MPR121_I2C_ADDR, 12, 6);
    printf("MPR121 init: %d\r\n", st);
    /* 예상 출력(정상): MPR121 init: 0
     * 예상 출력(칩 응답 없음): MPR121 init: 1  (I2C 오류)
     * 예상 출력(응답은 있는데 칩이 아님): MPR121 init: 2  (ID 오류) */
    if (st != MPR121_OK) return;

    uint32_t last_print = 0;

    while (1) {
        uint32_t now = HAL_GetTick();

        /* --- 2) 4구역 모두 미접촉 지속 시간 --- */
        uint32_t no_touch_ms = Mpr121_UpdateNoTouch(&touch, now);

        /* --- 3) 시나리오 B 판정: 3초 이상 미접촉 --- */
        if (no_touch_ms >= 3000) {
            printf("[B] 손 이탈 %lu ms -> 1단계 진입 조건\r\n", (unsigned long)no_touch_ms);
            /* 예상 출력: [B] 손 이탈 3002 ms -> 1단계 진입 조건 (약 3000 이상 값) */
        }

        /* --- 4) 200ms마다 상태 출력 --- */
        if (now - last_print >= 200) {
            last_print = now;

            printf("mask=0x%X  Z0:%d Z1:%d Z2:%d Z3:%d\r\n",
                   touch.touch_mask,
                   (touch.touch_mask >> 0) & 1, (touch.touch_mask >> 1) & 1,
                   (touch.touch_mask >> 2) & 1, (touch.touch_mask >> 3) & 1);
            /* 예상 출력(아무도 안 만짐):  mask=0x0  Z0:0 Z1:0 Z2:0 Z3:0
             * 예상 출력(구역 0만 만짐):   mask=0x1  Z0:1 Z1:0 Z2:0 Z3:0
             * 예상 출력(구역 1,2 만짐):   mask=0x6  Z0:0 Z1:1 Z2:1 Z3:0 */

            /* 임계값 튜닝용 원시값 (구역 0) */
            uint16_t filt, base;
            if (Mpr121_ReadRaw(&touch, 0, &filt, &base) == MPR121_OK) {
                printf("Z0 filtered=%u baseline=%u diff=%d\r\n",
                       filt, base, (int)base - (int)filt);
                /* 예상 출력(미접촉): Z0 filtered=~180~200대 baseline=~같은 값 diff=0 근처
                 * 예상 출력(접촉):   filtered가 baseline보다 작아지고 diff가 커짐
                 * (실제 숫자는 구리 테이프·전선 길이에 따라 달라서 직접 측정 필요) */
            }
        }
        HAL_Delay(20);
    }
}
