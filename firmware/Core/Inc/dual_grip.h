#ifndef DUAL_GRIP_H
#define DUAL_GRIP_H

#include <stdint.h>
#include <stdbool.h>

#define DG_NUM_ZONES 4

/* 구역별 MAX30102 판단 결과 (ppg_monitor의 결과를 이 3가지로 변환해서 넣기) */
typedef enum {
    DG_SENSOR_INVALID = 0,   /* 측정 불가 (움직임·신호 품질 나쁨·접촉 없음) */
    DG_SENSOR_NORMAL,        /* 맥박 정상 */
    DG_SENSOR_ABNORMAL       /* 맥박 이상 (이미 ppg_monitor의 지속 시간 조건까지 만족한 상태) */
} DgSensorState;

/* 교차 확인 후 최종 판정 */
typedef enum {
    DG_NO_CONTACT = 0,       /* 4구역 모두 미접촉 -> 시나리오 B 판단은 MPR121 타이머가 담당 */
    DG_NORMAL,               /* 정상 */
    DG_ABNORMAL,             /* 이상 확정 -> 시나리오 A 조건 */
    DG_UNMEASURABLE          /* 측정 불가 (이상으로 취급하지 않음) */
} DgResult;

/* 측정 불가가 얼마나 이어졌는지 추적 (상태 머신이 보완 대응을 정할 때 사용) */
typedef struct {
    bool     active;
    uint32_t since_ms;
} DgTracker;

/* touch_mask: MPR121 접촉 마스크(bit0~3), s[i]: 구역 i의 MAX30102 상태 */
DgResult Dg_Evaluate(uint8_t touch_mask, const DgSensorState s[DG_NUM_ZONES]);

/* 측정 불가 지속 시간(ms) 반환, 다른 판정이면 0 */
uint32_t Dg_UpdateTracker(DgTracker *t, DgResult r, uint32_t now_ms);

const char *Dg_ResultName(DgResult r);

#endif
