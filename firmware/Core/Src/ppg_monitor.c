#include "ppg_monitor.h"
#include <string.h>

#define NONE 0xFFFFFFFFu
#define PPG_GLITCH_RATIO   0.5f    /* [수정 4] 접촉 중 바탕 신호의 50% 아래로 뚝 떨어진 샘플 = 튀는 값으로 의심 */
#define PPG_GLITCH_MAX     30      /* [수정 4] 최대 30샘플(0.3초)까지만 무시, 그 이상 이어지면 진짜 손 뗌으로 봄 */
#define PPG_AMP_CAP_RATIO  0.02f   /* [수정 2] amp가 배우는 출렁임 상한 = 바탕 신호의 2% (맥박은 보통 0.5~2%) */

/* 박동 측정 상태만 초기화 (기준값은 확정됐으면 유지) */
static void reset_measure(PpgMonitor *m)
{
    m->armed = 0;
    m->cyc_max = m->cyc_min = 0.0f;
    m->amp = 0.0f;
    m->have_beat = 0;
    m->last_beat = 0;
    m->iv_n = m->iv_i = 0;
    m->bpm = 0.0f;
    m->bad_until = 0;
    memset(&m->w_tachy, 0, sizeof(PpgWin));   /* [누적] 창 비우기 */
    memset(&m->w_brady, 0, sizeof(PpgWin));
    memset(&m->w_drop,  0, sizeof(PpgWin));
    m->invalid_since = NONE;
    m->reasons = 0;
    if (m->base_bpm == 0.0f) {          /* 기준값이 아직이면 30박동을 처음부터 다시 */
        m->warm = 0;
        m->base_n = 0;
        m->base_sum = 0;
    }
}

void Ppg_Init(PpgMonitor *m)
{
    memset(m, 0, sizeof(*m));
    reset_measure(m);
    m->state = PPG_NO_CONTACT;
}

/* 센서 재연결용: 측정 상태는 처음부터, 이미 확정한 개인 기준값(또는 모으던 중인 값)은 그대로 둠 */
void Ppg_Restart(PpgMonitor *m)
{
    float    b  = m->base_bpm;
    uint8_t  bn = m->base_n, w = m->warm;
    uint32_t bs = m->base_sum;
    memset(m, 0, sizeof(*m));
    m->base_bpm = b;
    m->base_n = bn;
    m->warm = w;
    m->base_sum = bs;
    reset_measure(m);
    m->state = PPG_NO_CONTACT;
}

void Ppg_ResetBaseline(PpgMonitor *m)
{
    m->base_bpm = 0.0f;
    m->warm = 0;
    m->base_n = 0;
    m->base_sum = 0;
}

static float median_iv(const PpgMonitor *m)
{
    uint16_t a[5];
    int n = m->iv_n;
    memcpy(a, m->iv, sizeof(a));
    for (int i = 1; i < n; i++) {                /* 5개뿐이라 단순 정렬 */
        uint16_t k = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
        a[j + 1] = k;
    }
    return (float)a[n / 2];
}

static void add_interval(PpgMonitor *m, uint32_t iv)
{
    m->iv[m->iv_i] = (uint16_t)iv;
    m->iv_i = (uint8_t)((m->iv_i + 1) % 5);
    if (m->iv_n < 5) m->iv_n++;
    if (m->iv_n >= 3) m->bpm = 60000.0f / median_iv(m);   /* 간격 3개 이상부터 bpm 표시 */

    if (m->base_bpm == 0.0f) {                   /* 개인 기준값: 5개 버리고 30개 평균 */
        if (m->warm < PPG_WARMUP_BEATS) {
            m->warm++;
        } else {
            m->base_sum += iv;
            m->base_n++;
            if (m->base_n >= PPG_BASELINE_BEATS) {
                m->base_bpm = 60000.0f * (float)m->base_n / (float)m->base_sum;
            }
        }
    }
}

/* s = 뒤집은 출렁임(위로 솟으면 심장이 뛴 순간). 히스테리시스 영점 교차로 박동 검출 */
static void beat_detect(PpgMonitor *m, float s, int settling)
{
    /* [수정 1] amp를 배워도 되는 때: 안정화(2초)가 끝났고, 움직임이 끝난 지 1초가 지남 */
    int learn = !settling && (m->t >= m->bad_until + 1000);

    if (!learn) {
        m->cyc_max = m->cyc_min = s;             /* [수정 1] 손 올림·움직임 출렁임은 박동 크기로 쌓지 않음 */
    } else {
        if (s > m->cyc_max) m->cyc_max = s;
        if (s < m->cyc_min) m->cyc_min = s;

        /* [수정 3] 1.2초 넘게 박동이 없으면 기준 진폭을 낮춤 (10ms마다 1% → 약 0.7초에 절반)
           예전: 첫 박동이 잡힌 뒤에만 1.5초부터 0.5%씩 낮춰서, 너무 큰 amp가 오래 남았음 */
        uint32_t ref = m->bad_until + 1000;      /* 배우기 시작한 때 */
        if (m->settle_end > ref) ref = m->settle_end;
        if (m->have_beat && m->last_beat > ref) ref = m->last_beat;
        if ((m->t - ref) > 1200) m->amp *= 0.99f;
    }

    float thr = 0.3f * m->amp;
    if (thr < 0.3f * PPG_AMP_MIN) thr = 0.3f * PPG_AMP_MIN;

    if (s < -thr) m->armed = 1;                  /* 아래로 충분히 내려가야 다음 박동 준비 */
    if (!(m->armed && s > thr)) return;          /* 위로 충분히 올라가면 박동 1회 */

    m->armed = 0;
    float p2p = m->cyc_max - m->cyc_min;
    m->cyc_max = m->cyc_min = s;
    if (learn) {
        float lim = PPG_AMP_CAP_RATIO * m->dc;   /* [수정 2] 배우는 크기 상한: 바탕 신호의 2% (dc=135000 → 2700) */
        float a = (p2p > lim) ? lim : p2p;
        m->amp = (m->amp <= 0.0f) ? a : (m->amp + (a - m->amp) * 0.25f);
    }
    if (p2p < PPG_AMP_MIN) return;               /* 너무 작은 출렁임은 박동이 아님 */

    if (m->have_beat) {
        uint32_t iv = m->t - m->last_beat;
        if (iv < PPG_MIN_INTERVAL_MS) return;    /* 너무 빠름 = 잡음 */
        m->last_beat = m->t;
        if (iv <= PPG_MAX_INTERVAL_MS && !settling) add_interval(m, iv);
    } else {
        m->have_beat = 1;
        m->last_beat = m->t;
    }
    m->beats++;
}

/* [누적] 측정한 샘플 하나를 창에 넣고, 최근 win_s초 중 이상 시간이 need_ms 이상이면 1
   - 1초(100샘플)마다 칸을 하나 채워서 밀어 넣음 → 오래된 칸은 자동으로 빠짐
   - 측정 못 한 샘플은 아예 넣지 않음(건너뜀) → 잠깐 잘못 읽혀도 누적이 사라지지 않음 */
static int win_add(PpgWin *w, int cond, uint8_t win_s, uint32_t need_ms)
{
    uint8_t slots = (uint8_t)(win_s - 1);        /* 지난 칸 수 (5초 창 → 4칸 + 지금 칸) */
    w->cur_n++;
    if (cond) w->cur_abn++;
    if (w->cur_n >= 1000 / PPG_SAMPLE_MS) {      /* 1초 칸이 다 참 → 밀어 넣기 */
        w->abn[w->head] = w->cur_abn;
        w->head = (uint8_t)((w->head + 1) % slots);
        w->cur_n = w->cur_abn = 0;
    }
    uint32_t sum = w->cur_abn;                   /* 지금 칸 + 지난 칸들의 이상 샘플 합 */
    for (uint8_t i = 0; i < slots; i++) sum += w->abn[i];
    return sum * PPG_SAMPLE_MS >= need_ms;       /* 샘플 수 × 10ms = 이상 시간 */
}

static void evaluate(PpgMonitor *m, int bad, int settling)
{
    uint32_t now = m->t;

    if (settling || bad) {
        if (m->invalid_since == NONE) m->invalid_since = now;
        uint32_t inv = now - m->invalid_since;   /* 측정 불가가 이어진 시간 */
        if (inv >= PPG_WIN_RESET_MS) {           /* [누적] 5초 넘게 못 재면 누적값 버림 */
            memset(&m->w_tachy, 0, sizeof(PpgWin));
            memset(&m->w_brady, 0, sizeof(PpgWin));
            memset(&m->w_drop,  0, sizeof(PpgWin));
        }
        if (!settling && m->reasons && inv < PPG_KEEP_ABN_MS) {
            m->state = PPG_ABNORMAL;             /* [누적] 이상 확정 뒤 잠깐 흔들려도 이상 유지 */
            return;
        }
        m->reasons = 0;
        m->state = settling ? PPG_SETTLING : PPG_BAD_SIGNAL;
        return;
    }
    m->invalid_since = NONE;

    /* 박동이 없던 시간: 마지막 박동, 안정화 끝, 신호 불량 끝 중 가장 늦은 때부터 */
    uint32_t ref = m->settle_end;
    if (m->bad_until > ref) ref = m->bad_until;
    if (m->have_beat && m->last_beat > ref) ref = m->last_beat;

    uint8_t r = 0;
    if (now - ref >= PPG_LOSS_MS) {
        r |= PPG_R_LOSS;                         /* 소실은 그대로 (박동 없음 3초) */
    } else if (m->bpm > 0.0f) {
        /* [누적] 연속 N초 → 최근 측정 창 안에서 누적 N초 */
        if (win_add(&m->w_tachy, m->bpm >= PPG_TACHY_BPM, PPG_TACHY_WIN_S, PPG_TACHY_HOLD_MS)) r |= PPG_R_TACHY;
        if (win_add(&m->w_brady, m->bpm <  PPG_BRADY_BPM, PPG_BRADY_WIN_S, PPG_BRADY_HOLD_MS)) r |= PPG_R_BRADY;
        if (win_add(&m->w_drop,  m->base_bpm > 0.0f &&
                                 m->bpm <= m->base_bpm * (1.0f - PPG_DROP_RATIO),
                    PPG_DROP_WIN_S, PPG_DROP_HOLD_MS)) r |= PPG_R_DROP;
    }

    m->reasons = r;
    if (r)                 m->state = PPG_ABNORMAL;
    else if (m->bpm > 0.0f) m->state = PPG_NORMAL;
    else                   m->state = PPG_SETTLING;   /* 아직 박동 간격 3개가 안 모임 */
}

void Ppg_AddSample(PpgMonitor *m, uint32_t ir)
{
    float x = (float)ir;
    m->t += PPG_SAMPLE_MS;

    /* [수정 4] 접촉 중인데 한두 번 값이 뚝 떨어지면(잘못 읽힌 값) 그 샘플은 버림
       → 접촉이 꺼졌다 켜지면서 2초 안정화가 처음부터 다시 시작되는 것을 막음 */
    int low = m->contact && x < PPG_GLITCH_RATIO * m->dc;
    if (low && m->glitch_run < PPG_GLITCH_MAX) {
        m->glitch_run++;
        m->n_glitch++;
        evaluate(m, m->t < m->bad_until, m->t < m->settle_end);
        return;
    }
    if (!low) m->glitch_run = 0;                 /* 0.3초 넘게 낮으면 run이 30에 머물러 그대로 처리 → 손 뗌 판단 */

    /* 1) 접촉: 빠른 평균이 50,000 이상이면 손가락이 있음 */
    m->lvl += (x - m->lvl) * 0.1f;
    if (!m->contact && m->lvl >= PPG_CONTACT_ON) {
        m->contact = 1;
        m->n_on++;                              /* 진단: 접촉 시작 횟수 */
        reset_measure(m);
        m->dc = x;
        m->lp = 0.0f;
        m->settle_end = m->t + PPG_SETTLE_MS;
    } else if (m->contact && m->lvl < PPG_CONTACT_OFF) {
        m->contact = 0;
        reset_measure(m);
    }
    if (!m->contact) { m->state = PPG_NO_CONTACT; return; }

    /* 2) 바탕 신호와 출렁임 분리 */
    m->dc += (x - m->dc) * (1.0f / 64.0f);     /* 느린 평균 (약 0.25 Hz 아래) */
    float ac = x - m->dc;
    m->lp += (ac - m->lp) * 0.35f;              /* 빠른 잡음 줄이기 */
    float s = -m->lp;                           /* 심장이 뛰면 IR이 줄어서, 뒤집어 위로 솟게 함 */

    /* 3) 신호 품질: 포화이거나 출렁임이 너무 크면 움직임으로 보고 측정 불가 */
    if (ir >= PPG_SAT_LEVEL || (ac > 0 ? ac : -ac) > PPG_MOTION_RATIO * m->dc) {
        if (m->t >= m->bad_until) m->n_bad++;   /* 진단: 새로 시작된 움직임만 셈 */
        m->bad_until = m->t + PPG_BAD_HOLD_MS;
        m->armed = 0;
        m->cyc_max = m->cyc_min = s;
        m->amp = 0.0f;                          /* 진폭은 다시 배움 */
    }
    int bad = m->t < m->bad_until;
    int settling = m->t < m->settle_end;


    /* 4) 박동 검출 → 5) 판단 */
    if (!bad) beat_detect(m, s, settling);
    evaluate(m, bad, settling);
}

PpgState Ppg_State(const PpgMonitor *m)         { return m->state; }
uint8_t  Ppg_Reasons(const PpgMonitor *m)       { return m->reasons; }
uint8_t  Ppg_Contact(const PpgMonitor *m)       { return m->contact; }
int      Ppg_Bpm(const PpgMonitor *m)           { return (int)(m->bpm + 0.5f); }
int      Ppg_BaselineBpm(const PpgMonitor *m)   { return (int)(m->base_bpm + 0.5f); }
int      Ppg_BaselineProgress(const PpgMonitor *m) { return m->base_bpm > 0.0f ? PPG_BASELINE_BEATS : m->base_n; }
int      Ppg_Amp(const PpgMonitor *m)           { return (int)m->amp; }
uint32_t Ppg_Dc(const PpgMonitor *m)            { return m->contact ? (uint32_t)m->dc : (uint32_t)m->lvl; }

const char *Ppg_StateName(PpgState s)
{
    switch (s) {
        case PPG_NO_CONTACT: return "NO_TOUCH";
        case PPG_SETTLING:   return "SETTLING";
        case PPG_BAD_SIGNAL: return "BAD_SIG";
        case PPG_NORMAL:     return "NORMAL";
        case PPG_ABNORMAL:   return "ABNORMAL";
    }
    return "?";
}

uint16_t Ppg_ContactCount(const PpgMonitor *m) { return m->n_on; }
uint16_t Ppg_BadCount(const PpgMonitor *m)     { return m->n_bad; }
uint16_t Ppg_GlitchCount(const PpgMonitor *m)  { return m->n_glitch; }
