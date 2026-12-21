#include "dual_grip.h"

DgResult Dg_Evaluate(uint8_t touch_mask, const DgSensorState s[DG_NUM_ZONES])
{
    int contact = 0;   /* 접촉 중인 구역 수 */
    int n_norm  = 0;   /* 그중 정상 */
    int n_abn   = 0;   /* 그중 이상 */

    /* 1) 접촉 중인 구역만 골라서 상태를 센다 */
    for (int i = 0; i < DG_NUM_ZONES; i++) {
        if (!(touch_mask & (1u << i))) continue;   /* 미접촉 구역은 무시 */
        contact++;
        if (s[i] == DG_SENSOR_NORMAL)   n_norm++;
        if (s[i] == DG_SENSOR_ABNORMAL) n_abn++;
    }

    /* 2) 아무 데도 안 닿음 */
    if (contact == 0) return DG_NO_CONTACT;

    /* 3) 닿았지만 쓸 수 있는 값이 하나도 없음 */
    if (n_norm + n_abn == 0) return DG_UNMEASURABLE;

    /* 4) 한 구역만 접촉(한 손): 그 센서 결과를 그대로 사용 */
    if (contact == 1) return (n_abn > 0) ? DG_ABNORMAL : DG_NORMAL;

    /* 5) 두 구역 이상 접촉(양손): 교차 확인 */
    if (n_abn > 0 && n_norm > 0) return DG_UNMEASURABLE;  /* 의견 불일치 */
    if (n_abn >= 2)              return DG_ABNORMAL;      /* 이상끼리만 일치 */
    if (n_abn == 1)              return DG_UNMEASURABLE;  /* 한쪽만 이상, 다른 쪽은 측정 불가 */
    return DG_NORMAL;                                     /* 이상 없음 */
}

uint32_t Dg_UpdateTracker(DgTracker *t, DgResult r, uint32_t now_ms)
{
    if (r != DG_UNMEASURABLE) {      /* 측정 불가가 아니면 초기화 */
        t->active = false;
        return 0;
    }
    if (!t->active) {                /* 측정 불가가 막 시작됨 */
        t->active = true;
        t->since_ms = now_ms;
    }
    return now_ms - t->since_ms;
}

const char *Dg_ResultName(DgResult r)
{
    switch (r) {
    case DG_NO_CONTACT:   return "NO_CONTACT";
    case DG_NORMAL:       return "NORMAL";
    case DG_ABNORMAL:     return "ABNORMAL";
    case DG_UNMEASURABLE: return "UNMEASURABLE";
    }
    return "?";
}
