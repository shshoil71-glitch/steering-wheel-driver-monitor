/**
 * motor.h - RRC Lite 바퀴 4개 전체 동작 / 전체 정지
 *
 * 모터 핀은 제조사 펌웨어(RosRobotControllerLite_ros_250814.hex)의
 * 타이머 핀 설정을 분석해서 찾은 값입니다. (시제품에서 g/s 동작 확인)
 */
#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"
#include <stdint.h>

void    Motor_Init(void);       /* 모터 핀 설정, 정지 상태로 시작 */
void    Motor_Run(void);        /* 바퀴 4개 모두 동작 */
void    Motor_Stop(void);       /* 바퀴 4개 모두 정지 */
uint8_t Motor_IsRunning(void);  /* 1 = 동작 중, 0 = 정지 */

#endif
