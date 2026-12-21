#include "ppg_synth.h"
#include <math.h>

void Synth_Init(PpgSynth *g, double dc, double amp_ratio, double bpm, uint32_t seed)
{
    g->dc = dc;
    g->amp_ratio = amp_ratio;
    g->bpm = bpm;
    g->phase = 0.0;
    g->noise = 20.0;
    g->rng = seed ? seed : 1u;
}

/* xorshift32 → 대략 -1~1 균등 잡음 */
static double rnd(PpgSynth *g)
{
    g->rng ^= g->rng << 13;
    g->rng ^= g->rng >> 17;
    g->rng ^= g->rng << 5;
    return (double)(g->rng & 0xFFFF) / 32768.0 - 1.0;
}

/* 맥파 모양: 박동 직후 빠르게 혈액량 증가(IR 감소), 이후 천천히 회복 */
static double pulse_shape(double ph)
{
    if (ph < 0.15) return sin(ph / 0.15 * M_PI / 2.0);          /* 빠른 상승 0→1 */
    return exp(-(ph - 0.15) * 4.0);                             /* 느린 감쇠 */
}

uint32_t Synth_Next(PpgSynth *g)
{
    double pulse = 0.0;
    if (g->bpm > 0.0) {
        g->phase += g->bpm / 60.0 * 0.01;                       /* 10 ms만큼 진행 */
        if (g->phase >= 1.0) g->phase -= 1.0;
        pulse = pulse_shape(g->phase);
    }
    double x = g->dc - g->amp_ratio * g->dc * pulse + g->noise * rnd(g);
    return (uint32_t)(x < 0 ? 0 : x);
}
