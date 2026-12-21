#ifndef PPG_MONITOR_H
#define PPG_MONITOR_H

#include <stdint.h>

/* ---------------- 설정값 ----------------
 * [합의안] = 임상 지표(NEWS2·VASIS)를 근거로 팀이 합의한 값
 * [시작값] = 근거 없는 초기값, 실측 후 조정 필요 */
#define PPG_SAMPLE_MS        10        /* 샘플 간격 100 Hz (max30102 설정과 같아야 함) */
#define PPG_CONTACT_ON       50000     /* [합의안] IR 바탕 신호 50,000 미만 = 접촉 없음 */
#define PPG_CONTACT_OFF      45000     /* [시작값] 접촉 해제 기준 (경계에서 깜빡임 방지) */
#define PPG_SETTLE_MS        2000      /* [합의안] 손가락을 올린 뒤 2초 안정화 */
#define PPG_WARMUP_BEATS     5         /* [합의안] 기준값 계산 전 박동 간격 5개는 버림 */
#define PPG_BASELINE_BEATS   30        /* [합의안] 30박동 평균으로 개인 기준값 확정 */
#define PPG_TACHY_BPM        131       /* [합의안] 빈맥 131 이상 (NEWS2) */
#define PPG_TACHY_HOLD_MS    3000      /* 이상 지속 3초 */
#define PPG_BRADY_BPM        40        /* [합의안] 서맥 40 미만 (NEWS2, VASIS 2A) */
#define PPG_BRADY_HOLD_MS    10000     /* [합의안] 10초 지속 */
#define PPG_DROP_RATIO       0.5f      /* [합의안] 기준 대비 50% 이상 감소 (VASIS 2A) */
#define PPG_DROP_HOLD_MS     3000      /* 이상 지속 3초 */
#define PPG_TACHY_WIN_S      5         /* [누적] 빈맥: 최근 측정 5초 중 누적 3초 */
#define PPG_BRADY_WIN_S      15        /* [누적] 서맥: 최근 측정 15초 중 누적 10초 */
#define PPG_DROP_WIN_S       5         /* [누적] 급감: 최근 측정 5초 중 누적 3초 */
#define PPG_KEEP_ABN_MS      3000      /* [누적] 이상 확정 뒤 잠깐(3초 이내) 측정 불가면 이상 상태 유지 */
#define PPG_WIN_RESET_MS     5000      /* [누적] 측정 불가가 5초 넘게 이어지면 누적값 초기화 */
#define PPG_LOSS_MS          3000      /* [합의안] 맥박 소실 3초 (VASIS 2B) */
#define PPG_MIN_INTERVAL_MS  300       /* 200 bpm보다 빠른 박동은 잡음으로 봄 */
#define PPG_MAX_INTERVAL_MS  2500      /* 24 bpm보다 느린 간격은 bpm 계산에서 제외 */
#define PPG_AMP_MIN          50        /* [시작값] 박동으로 인정할 최소 출렁임 크기 */
#define PPG_MOTION_RATIO     0.05f     /* [시작값] 출렁임이 바탕 신호의 5%를 넘으면 움직임 */
#define PPG_BAD_HOLD_MS      2000      /* [시작값] 움직임 뒤 2초간 측정 불가 */
#define PPG_SAT_LEVEL        260000    /* 18비트 최대값 근처 = 포화 */

typedef enum {
    PPG_NO_CONTACT = 0,   /* 손가락 없음 */
    PPG_SETTLING,         /* 측정 준비 중 (안정화, 박동 수 부족) → 측정 불가로 취급 */
    PPG_BAD_SIGNAL,       /* 움직임·포화 등 신호 불량 → 측정 불가 */
    PPG_NORMAL,
    PPG_ABNORMAL
} PpgState;

/* 이상 사유 (여러 개 동시 가능) */
#define PPG_R_TACHY  0x01   /* 131 bpm 이상 3초 */
#define PPG_R_BRADY  0x02   /* 40 bpm 미만 10초 */
#define PPG_R_DROP   0x04   /* 기준 대비 50% 이상 감소 3초 */
#define PPG_R_LOSS   0x08   /* 손가락은 있는데 박동이 3초간 없음 */

/* [누적] 최근 N초 동안 '실제로 측정한' 시간 중 이상이었던 시간을 세는 창 */
#define PPG_WIN_SLOTS 14            /* 1초 칸 최대 14개 (+ 지금 채우는 칸 1개 = 15초) */
typedef struct {
    uint8_t abn[PPG_WIN_SLOTS];     /* 지난 1초 칸마다 이상이었던 샘플 수 (0~100) */
    uint8_t head;                   /* 다음에 쓸 칸 */
    uint8_t cur_n, cur_abn;         /* 지금 채우는 1초 칸: 측정 샘플 수, 그중 이상 샘플 수 */
} PpgWin;

typedef struct {
    uint32_t t;                 /* 내부 시계(ms): 샘플마다 10ms씩 증가 */
    float    lvl;               /* 접촉 판단용 빠른 평균 */
    float    dc;                /* 바탕 신호 (느린 평균) */
    float    lp;                /* 출렁임 (잡음 줄인 값) */
    uint8_t  contact;
    uint32_t settle_end;
    uint32_t bad_until;
    /* 박동 검출 */
    uint8_t  armed;
    float    cyc_max, cyc_min;
    float    amp;               /* 박동 진폭(최대-최소) 평균 */
    uint8_t  have_beat;
    uint32_t last_beat;
    uint16_t iv[5];             /* 최근 박동 간격(ms) */
    uint8_t  iv_n, iv_i;
    float    bpm;               /* 현재 bpm (최근 간격의 중앙값), 0 = 아직 없음 */
    uint32_t beats;             /* 누적 박동 수 */
    /* 개인 기준값 */
    uint8_t  warm;
    uint8_t  base_n;
    uint32_t base_sum;
    float    base_bpm;          /* 0 = 아직 확정 전 */
    /* 이상 지속 시간 */
    PpgWin   w_tachy, w_brady, w_drop;   /* [누적] 규칙별 누적 창 */
    uint32_t invalid_since;              /* [누적] 측정 불가가 시작된 시각, NONE = 측정 중 */
    uint8_t  reasons;
    PpgState state;
    /* 진단용 누적 카운터 (Ppg_Init에서만 0으로) */
    uint16_t n_on;              /* 접촉 시작(=2초 안정화 다시 시작) 횟수 */
    uint16_t n_bad;             /* 움직임·포화로 측정 불가가 시작된 횟수 */
    uint16_t n_glitch;          /* 갑자기 뚝 떨어진 샘플을 걸러 낸 개수 */
    uint8_t  glitch_run;        /* 연속으로 걸러 낸 샘플 수 */
} PpgMonitor;

void        Ppg_Init(PpgMonitor *m);
void        Ppg_Restart(PpgMonitor *m);                  /* 센서를 다시 연결했을 때: 측정만 초기화, 개인 기준값은 유지 */
void        Ppg_AddSample(PpgMonitor *m, uint32_t ir);   /* 100 Hz IR 샘플 하나 넣기 */
void        Ppg_ResetBaseline(PpgMonitor *m);            /* 운전자가 바뀌었을 때 기준값 다시 */

PpgState    Ppg_State(const PpgMonitor *m);
uint8_t     Ppg_Reasons(const PpgMonitor *m);
uint8_t     Ppg_Contact(const PpgMonitor *m);
int         Ppg_Bpm(const PpgMonitor *m);                /* 반올림 정수, 0 = 없음 */
int         Ppg_BaselineBpm(const PpgMonitor *m);        /* 0 = 확정 전 */
int         Ppg_BaselineProgress(const PpgMonitor *m);   /* 0~30 */
int         Ppg_Amp(const PpgMonitor *m);
uint32_t    Ppg_Dc(const PpgMonitor *m);
const char *Ppg_StateName(PpgState s);
uint16_t    Ppg_ContactCount(const PpgMonitor *m);       /* 진단: 접촉 시작 횟수 */
uint16_t    Ppg_BadCount(const PpgMonitor *m);           /* 진단: 움직임 감지 횟수 */
uint16_t    Ppg_GlitchCount(const PpgMonitor *m);        /* 진단: 걸러 낸 튀는 샘플 수 */

#endif
