/* trace_main.c - 판단 과정을 CSV로 기록 (README 그래프용)
 * 시나리오: 손 없음 1초 → 손가락 올림(72 bpm) → 15초에 움직임 → 25초에 맥박 소실
 * 실행: make trace && ./ppg_trace > trace.csv && python3 plot_trace.py trace.csv
 */
#include <stdio.h>
#include "ppg_monitor.h"
#include "ppg_synth.h"

int main(void)
{
    PpgMonitor m; PpgSynth g;
    Ppg_Init(&m);
    m.base_bpm = 70.0f;
    Synth_Init(&g, 130000.0, 0.01, 72, 7);

    printf("t,ir,dc,s,thr,state,bpm,beats\n");
    for (int i = 0; i < 3200; i++) {
        double t = (i + 1) * 0.01;
        uint32_t x;
        if (t < 1.0) {                                   /* 손가락 없음 */
            x = 4000 + (uint32_t)(i % 7) * 10;
        } else {
            if (t >= 25.0) g.bpm = 0;                    /* 맥박 소실 */
            x = Synth_Next(&g);
            if (t >= 15.0 && t < 15.2) x += (i % 2) ? 12000 : 0;   /* 움직임 0.2초 */
        }
        Ppg_AddSample(&m, x);
        printf("%.2f,%u,%.1f,%.1f,%.1f,%d,%d,%u\n", t, x, m.dc, -m.lp, 0.3 * m.amp,
               (int)Ppg_State(&m), Ppg_Bpm(&m), (unsigned)m.beats);
    }
    return 0;
}
