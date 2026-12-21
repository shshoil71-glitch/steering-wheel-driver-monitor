/* test_main.c - 판단 로직(ppg_monitor.c, dual_grip.c)을 PC에서 그대로 컴파일해 시험
 *
 * 펌웨어와 같은 소스 파일을 쓰고, 센서 대신 가상 PPG 신호(ppg_synth.c)를 100 Hz로 넣는다.
 * 실행: make -C tests/host test
 */
#include <stdio.h>
#include <string.h>
#include "ppg_monitor.h"
#include "dual_grip.h"
#include "ppg_synth.h"

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) { g_pass++; printf("  [PASS] "); } \
                              else { g_fail++; printf("  [FAIL] "); } printf(__VA_ARGS__); printf("\n"); } while (0)

/* 샘플 n개를 넣고, 처음으로 state가 된 시각(초)을 돌려줌. 끝까지 안 되면 -1 */
static double run_until(PpgMonitor *m, PpgSynth *g, int n, PpgState want)
{
    double first = -1.0;
    for (int i = 0; i < n; i++) {
        Ppg_AddSample(m, Synth_Next(g));
        if (first < 0 && Ppg_State(m) == want) first = (i + 1) * 0.01;
    }
    return first;
}

/* 샘플 n개 동안 ABNORMAL이 된 샘플 수 */
static int count_state(PpgMonitor *m, PpgSynth *g, int n, PpgState s)
{
    int c = 0;
    for (int i = 0; i < n; i++) {
        Ppg_AddSample(m, Synth_Next(g));
        if (Ppg_State(m) == s) c++;
    }
    return c;
}

static void fresh(PpgMonitor *m, PpgSynth *g, double bpm, float base, uint32_t seed)
{
    Ppg_Init(m);
    m->base_bpm = base;                    /* 펌웨어의 고정 기준값과 같은 방식 (main.c apply_baseline) */
    Synth_Init(g, 130000.0, 0.01, bpm, seed);
}

static void test_normal(void)
{
    PpgMonitor m; PpgSynth g;
    printf("\n[1] 정상 72 bpm, 기준값 70 고정\n");
    fresh(&m, &g, 72, 70, 11);
    double t = run_until(&m, &g, 1500, PPG_NORMAL);           /* 15초 */
    CHECK(t > 0 && t < 10.0, "손 올린 뒤 NORMAL까지 %.2f초 (10초 이내)", t);
    CHECK(Ppg_Bpm(&m) >= 69 && Ppg_Bpm(&m) <= 75, "bpm = %d (72 ±3)", Ppg_Bpm(&m));
    int abn = count_state(&m, &g, 6000, PPG_ABNORMAL);        /* 이후 60초 */
    CHECK(abn == 0, "정상 맥박 60초 동안 ABNORMAL 샘플 %d개 (오경보 0)", abn);
}

static void test_drop(void)
{
    PpgMonitor m; PpgSynth g;
    printf("\n[2] 급감: 기준값 200 입력, 실제 72 bpm (시연과 같은 방식)\n");
    fresh(&m, &g, 72, 200, 22);
    double t = run_until(&m, &g, 2000, PPG_ABNORMAL);
    CHECK(t > 0, "ABNORMAL 판정 %.2f초", t);
    CHECK(Ppg_Reasons(&m) & PPG_R_DROP, "사유에 급감(DROP) 포함 (reasons=0x%X)", Ppg_Reasons(&m));
}

static void test_loss(void)
{
    PpgMonitor m; PpgSynth g;
    printf("\n[3] 소실: 정상 20초 뒤 박동만 사라짐 (손가락은 그대로)\n");
    fresh(&m, &g, 72, 70, 33);
    run_until(&m, &g, 2000, PPG_NORMAL);
    CHECK(Ppg_State(&m) == PPG_NORMAL, "소실 전 NORMAL");
    g.bpm = 0;
    double t = run_until(&m, &g, 1000, PPG_ABNORMAL);
    CHECK(t > 0 && t <= 4.0, "박동이 사라진 뒤 ABNORMAL까지 %.2f초 (기준 3초)", t);
    CHECK(Ppg_Reasons(&m) & PPG_R_LOSS, "사유에 소실(LOSS) 포함 (reasons=0x%X)", Ppg_Reasons(&m));
}

static void test_tachy(void)
{
    PpgMonitor m; PpgSynth g;
    printf("\n[4] 빈맥: 140 bpm\n");
    fresh(&m, &g, 140, 70, 44);
    double t = run_until(&m, &g, 2000, PPG_ABNORMAL);
    CHECK(t > 0, "ABNORMAL 판정 %.2f초", t);
    CHECK(Ppg_Reasons(&m) & PPG_R_TACHY, "사유에 빈맥(TACHY) 포함 (reasons=0x%X)", Ppg_Reasons(&m));
}

static void test_brady(void)
{
    PpgMonitor m; PpgSynth g;
    printf("\n[5] 서맥: 35 bpm (기준값은 자동 측정 전 상태로 두어 급감 규칙과 분리)\n");
    fresh(&m, &g, 35, 0, 55);
    double t = run_until(&m, &g, 4000, PPG_ABNORMAL);
    CHECK(t > 0, "ABNORMAL 판정 %.2f초", t);
    CHECK(Ppg_Reasons(&m) & PPG_R_BRADY, "사유에 서맥(BRADY) 포함 (reasons=0x%X)", Ppg_Reasons(&m));
}

static void test_motion(void)
{
    PpgMonitor m; PpgSynth g;
    printf("\n[6] 움직임: 정상 측정 중 0.2초 동안 바탕의 10%%가 흔들림\n");
    fresh(&m, &g, 72, 70, 66);
    run_until(&m, &g, 2000, PPG_NORMAL);
    int bad = 0, abn = 0;
    for (int i = 0; i < 20; i++) {
        uint32_t x = Synth_Next(&g) + (i % 2 ? 13000 : 0);
        Ppg_AddSample(&m, x);
        if (Ppg_State(&m) == PPG_BAD_SIGNAL) bad++;
        if (Ppg_State(&m) == PPG_ABNORMAL) abn++;
    }
    CHECK(bad > 0, "움직임을 측정 불가(BAD_SIG)로 분리");
    double t = run_until(&m, &g, 2000, PPG_NORMAL);
    CHECK(t > 0, "움직임이 끝난 뒤 %.2f초에 NORMAL 복귀", t);
    CHECK(abn == 0, "움직임을 이상(ABNORMAL)으로 오판하지 않음");
}

static void test_no_contact(void)
{
    PpgMonitor m; PpgSynth g;
    printf("\n[7] 접촉 없음: IR 5,000 (손가락 없음)\n");
    fresh(&m, &g, 0, 70, 77);
    g.dc = 5000; g.amp_ratio = 0;
    run_until(&m, &g, 300, PPG_NO_CONTACT);
    CHECK(Ppg_State(&m) == PPG_NO_CONTACT && !Ppg_Contact(&m), "NO_TOUCH 유지");
}

static void test_drop_with_motion(void)
{
    PpgMonitor m; PpgSynth g;
    printf("\n[8] 누적 판단: 급감 중 4.5초마다 움직임 (연속 3초 규칙이면 계속 초기화되는 조건)\n");
    fresh(&m, &g, 72, 200, 88);
    double first = -1.0;
    int motions = 0;
    for (int i = 0; i < 4000 && first < 0; i++) {
        uint32_t x = Synth_Next(&g);
        int k = (i - 300) % 450;
        if (i >= 300 && k < 10) {                                /* 3초부터 4.5초마다 0.1초 흔들림 */
            x += (k % 2) ? 13000 : 0;
            if (k == 0) motions++;
        }
        Ppg_AddSample(&m, x);
        if (Ppg_State(&m) == PPG_ABNORMAL) first = (i + 1) * 0.01;
    }
    CHECK(first > 0 && motions >= 2, "움직임 %d번이 섞여도 ABNORMAL 판정 %.2f초", motions, first);
    CHECK(m.n_bad >= 2, "움직임은 측정 불가로 걸러짐 (n_bad=%u)", m.n_bad);
}

/* ---------------- 양손 교차 판단 ---------------- */
static void test_dual_grip(void)
{
    printf("\n[9] 양손 교차 판단 (dual_grip.c)\n");
    const DgSensorState N = DG_SENSOR_NORMAL, A = DG_SENSOR_ABNORMAL, I = DG_SENSOR_INVALID;
    struct { uint8_t mask; DgSensorState s[4]; DgResult want; const char *what; } t[] = {
        { 0x0, {N, N, N, N}, DG_NO_CONTACT,   "아무 구역도 안 닿음 → NO_CONTACT" },
        { 0x1, {I, N, N, N}, DG_UNMEASURABLE, "닿은 구역에 쓸 값 없음 → UNMEASURABLE" },
        { 0x2, {N, A, N, N}, DG_ABNORMAL,     "한 손만 닿음 + 이상 → 그 결과 사용(ABNORMAL)" },
        { 0x2, {A, N, A, A}, DG_NORMAL,       "안 닿은 구역의 이상은 무시 → NORMAL" },
        { 0x9, {A, N, N, A}, DG_ABNORMAL,     "양손 모두 이상 → ABNORMAL" },
        { 0x9, {A, N, N, N}, DG_UNMEASURABLE, "한쪽 이상, 다른 쪽 정상 → UNMEASURABLE(오경보 방지)" },
        { 0x9, {A, N, N, I}, DG_UNMEASURABLE, "한쪽 이상, 다른 쪽 측정 불가 → UNMEASURABLE" },
        { 0x9, {N, N, N, I}, DG_NORMAL,       "한쪽 정상, 다른 쪽 측정 불가 → NORMAL" },
        { 0xF, {N, N, N, N}, DG_NORMAL,       "4구역 모두 정상 → NORMAL" },
    };
    for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++) {
        DgResult r = Dg_Evaluate(t[i].mask, t[i].s);
        CHECK(r == t[i].want, "mask=0x%X  %s  (결과 %s)", t[i].mask, t[i].what, Dg_ResultName(r));
    }

    DgTracker trk = {0};
    uint32_t ms = 0;
    for (uint32_t now = 0; now <= 15000; now += 1000) ms = Dg_UpdateTracker(&trk, DG_UNMEASURABLE, now);
    CHECK(ms == 15000, "측정 불가 지속 시간 추적: %u ms (C 조건 15초)", ms);
    ms = Dg_UpdateTracker(&trk, DG_NORMAL, 16000);
    CHECK(ms == 0, "다른 판정이 나오면 0으로 초기화");
}

int main(void)
{
    printf("== 판단 로직 PC 시험 (펌웨어와 같은 소스, 가상 PPG 100 Hz) ==\n");
    test_normal();
    test_drop();
    test_loss();
    test_tachy();
    test_brady();
    test_motion();
    test_no_contact();
    test_drop_with_motion();
    test_dual_grip();
    printf("\n결과: %d 통과, %d 실패\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
