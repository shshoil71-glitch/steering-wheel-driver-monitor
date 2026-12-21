/* ppg_synth.h - PC 시험용 가상 PPG(IR) 신호 발생기
 *
 * MAX30102 IR 값을 흉내 냄: 바탕(dc) 약 130,000 + 심장 박동마다 혈액량이 늘며 IR이 줄어드는 출렁임.
 * 실제 센서 없이 ppg_monitor.c 판단 로직을 그대로 돌려 보기 위한 용도이며,
 * 임상 데이터가 아니다.
 */
#ifndef PPG_SYNTH_H
#define PPG_SYNTH_H

#include <stdint.h>

typedef struct {
    double   dc;        /* 바탕 신호 (IR 원시값 평균) */
    double   amp_ratio; /* 박동 진폭 / 바탕 (예: 0.01 = 1%) */
    double   bpm;       /* 현재 심박수, 0 = 박동 없음(소실) */
    double   phase;     /* 0~1, 1이 되면 박동 1회 */
    double   noise;     /* 잡음 크기 (IR 단위, 표준편차 근사) */
    uint32_t rng;
} PpgSynth;

void     Synth_Init(PpgSynth *g, double dc, double amp_ratio, double bpm, uint32_t seed);
uint32_t Synth_Next(PpgSynth *g);               /* 10 ms(100 Hz) 샘플 하나 */

#endif
