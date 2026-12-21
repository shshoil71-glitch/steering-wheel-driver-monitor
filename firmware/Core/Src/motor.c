/**
 * motor.c - RRC Lite 바퀴 4개 전체 동작 / 전체 정지
 *
 * 모터 드라이버 입력 핀 4쌍 (제조사 펌웨어 hex 분석으로 찾은 핀, 시제품에서 동작 확인)
 *   PE9  / PE11  (제조사: TIM1 CH1/CH2)
 *   PE13 / PE14  (제조사: TIM1 CH3/CH4)
 *   PE5  / PE6   (제조사: TIM9 CH1/CH2)
 *   PB8  / PB9   (제조사: TIM10 / TIM11)
 * 속도 조절 없이 핀을 켜고 끄기만 함 (A=1, B=0 -> 동작 / A=0, B=0 -> 정지)
 */
#include "motor.h"

#define MOTOR_NUM 4

typedef struct {
    GPIO_TypeDef *port_a; uint16_t pin_a;   /* 드라이버 입력 A */
    GPIO_TypeDef *port_b; uint16_t pin_b;   /* 드라이버 입력 B */
    int8_t flip;                            /* 이 바퀴만 반대로 돌면 -1로 바꿈 */
} MotorPins;

static const MotorPins k_motor[MOTOR_NUM] = {
    { GPIOE, GPIO_PIN_9,  GPIOE, GPIO_PIN_11, 1 },
    { GPIOE, GPIO_PIN_13, GPIOE, GPIO_PIN_14, 1 },
    { GPIOE, GPIO_PIN_5,  GPIOE, GPIO_PIN_6,  1 },
    { GPIOB, GPIO_PIN_8,  GPIOB, GPIO_PIN_9,  1 },
};

static uint8_t s_running = 0;

/* 핀 두 개에 값 쓰기 */
static void write_pair(uint8_t m, GPIO_PinState a, GPIO_PinState b)
{
    HAL_GPIO_WritePin(k_motor[m].port_a, k_motor[m].pin_a, a);
    HAL_GPIO_WritePin(k_motor[m].port_b, k_motor[m].pin_b, b);
}

void Motor_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOE_CLK_ENABLE();            /* PE 포트 전원 켜기 (기존 코드는 A, B만 켬) */
    __HAL_RCC_GPIOB_CLK_ENABLE();

    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    for (uint8_t m = 0; m < MOTOR_NUM; m++) {
        write_pair(m, GPIO_PIN_RESET, GPIO_PIN_RESET);   /* 출력으로 바꾸기 전에 0을 먼저 */
        g.Pin = k_motor[m].pin_a; HAL_GPIO_Init(k_motor[m].port_a, &g);
        g.Pin = k_motor[m].pin_b; HAL_GPIO_Init(k_motor[m].port_b, &g);
    }
    s_running = 0;
}

void Motor_Run(void)
{
    for (uint8_t m = 0; m < MOTOR_NUM; m++) {
        if (k_motor[m].flip > 0) write_pair(m, GPIO_PIN_SET,   GPIO_PIN_RESET);
        else                     write_pair(m, GPIO_PIN_RESET, GPIO_PIN_SET);
    }
    s_running = 1;
}

void Motor_Stop(void)
{
    for (uint8_t m = 0; m < MOTOR_NUM; m++) {
        write_pair(m, GPIO_PIN_RESET, GPIO_PIN_RESET);
    }
    s_running = 0;
}

uint8_t Motor_IsRunning(void)
{
    return s_running;
}
