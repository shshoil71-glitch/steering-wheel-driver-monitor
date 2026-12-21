#include "mpr121.h"

/* ---- 레지스터 주소 ---- */
#define REG_TOUCH_STATUS_L  0x00   /* 전극 0~7 접촉 비트 */
#define REG_TOUCH_STATUS_H  0x01   /* 전극 8~11 접촉 비트, bit7 = 과전류 플래그 */
#define REG_FILTERED_BASE   0x04   /* 전극n 필터값: 0x04 + 2n (2바이트, LSB 먼저) */
#define REG_BASELINE_BASE   0x1E   /* 전극n 기준값: 0x1E + n (1바이트, <<2 해서 비교) */
#define REG_MHDR            0x2B   /* 필터 설정 시작 (0x2B ~ 0x35) */
#define REG_TOUCH_TH_BASE   0x41   /* 전극n 접촉 임계값: 0x41 + 2n */
#define REG_RELEASE_TH_BASE 0x42   /* 전극n 해제 임계값: 0x42 + 2n */
#define REG_CONFIG1         0x5C
#define REG_CONFIG2         0x5D   /* 리셋 후 기본값 0x24 -> 칩 존재 확인용 */
#define REG_ECR             0x5E   /* 전극 설정: 0이면 정지 모드 */
#define REG_AUTOCONFIG0     0x7B
#define REG_USL             0x7D
#define REG_LSL             0x7E
#define REG_TL              0x7F
#define REG_SOFT_RESET      0x80   /* 0x63 쓰면 리셋 */

#define I2C_TIMEOUT_MS      20

/* ---- 내부 함수: 레지스터 읽기/쓰기 ---- */
static Mpr121Status wr(Mpr121 *d, uint8_t reg, uint8_t val)
{
    if (HAL_I2C_Mem_Write(d->hi2c, d->addr8, reg, I2C_MEMADD_SIZE_8BIT,
                          &val, 1, I2C_TIMEOUT_MS) != HAL_OK)
        return MPR121_ERR_I2C;
    return MPR121_OK;
}

static Mpr121Status rd(Mpr121 *d, uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (HAL_I2C_Mem_Read(d->hi2c, d->addr8, reg, I2C_MEMADD_SIZE_8BIT,
                         buf, len, I2C_TIMEOUT_MS) != HAL_OK)
        return MPR121_ERR_I2C;
    return MPR121_OK;
}

/* ---- 초기화 ---- */
Mpr121Status Mpr121_Init(Mpr121 *d, I2C_HandleTypeDef *hi2c, uint8_t addr7,
                         uint8_t touch_th, uint8_t release_th)
{
    d->hi2c = hi2c;
    d->addr8 = (uint8_t)(addr7 << 1);
    d->touch_mask = 0;
    d->no_touch_active = false;
    d->no_touch_since_ms = 0;

    /* 1) 소프트 리셋 후 대기 */
    if (wr(d, REG_SOFT_RESET, 0x63) != MPR121_OK) return MPR121_ERR_I2C;
    HAL_Delay(5);

    /* 2) 칩 확인: 리셋 직후 CONFIG2 기본값은 0x24 */
    uint8_t v = 0;
    if (rd(d, REG_CONFIG2, &v, 1) != MPR121_OK) return MPR121_ERR_I2C;
    if (v != 0x24) return MPR121_ERR_ID;

    /* 3) 설정은 정지 모드(ECR=0)에서만 변경 가능 */
    if (wr(d, REG_ECR, 0x00) != MPR121_OK) return MPR121_ERR_I2C;

    /* 4) 베이스라인 필터 (Adafruit 라이브러리 기본값) */
    wr(d, 0x2B, 0x01);  /* MHD 상승 */
    wr(d, 0x2C, 0x01);  /* NHD 상승 */
    wr(d, 0x2D, 0x0E);  /* NCL 상승 */
    wr(d, 0x2E, 0x00);  /* FDL 상승 */
    wr(d, 0x2F, 0x01);  /* MHD 하강 */
    wr(d, 0x30, 0x05);  /* NHD 하강 */
    wr(d, 0x31, 0x01);  /* NCL 하강 */
    wr(d, 0x32, 0x00);  /* FDL 하강 */
    wr(d, 0x33, 0x00);  /* NHD 접촉 */
    wr(d, 0x34, 0x00);  /* NCL 접촉 */
    wr(d, 0x35, 0x00);  /* FDL 접촉 */

    /* 5) 전극 0~3 임계값 */
    for (uint8_t i = 0; i < MPR121_NUM_ZONES; i++) {
        wr(d, REG_TOUCH_TH_BASE   + 2 * i, touch_th);
        wr(d, REG_RELEASE_TH_BASE + 2 * i, release_th);
    }

    /* 6) 아날로그 설정 + 자동 설정 (3.3V 기준 값) */
    wr(d, REG_CONFIG1, 0x10);
    wr(d, REG_CONFIG2, 0x20);
    wr(d, REG_AUTOCONFIG0, 0x0B);
    wr(d, REG_USL, 200);
    wr(d, REG_LSL, 130);
    wr(d, REG_TL,  180);

    /* 7) 전극 4개 활성화 (0x80 = 베이스라인 추적, 하위 4비트 = 전극 수) */
    if (wr(d, REG_ECR, 0x80 | MPR121_NUM_ZONES) != MPR121_OK) return MPR121_ERR_I2C;
    HAL_Delay(10);   /* 첫 측정이 안정될 때까지 대기 */

    return MPR121_OK;
}

/* ---- 접촉 상태 ---- */
Mpr121Status Mpr121_ReadTouch(Mpr121 *d, uint8_t *mask)
{
    uint8_t b[2];
    if (rd(d, REG_TOUCH_STATUS_L, b, 2) != MPR121_OK) return MPR121_ERR_I2C;
    d->touch_mask = b[0] & 0x0F;      /* 전극 0~3만 사용 */
    *mask = d->touch_mask;
    return MPR121_OK;
}

/* ---- 원시값 ---- */
Mpr121Status Mpr121_ReadRaw(Mpr121 *d, uint8_t zone,
                            uint16_t *filtered, uint16_t *baseline)
{
    if (zone >= MPR121_NUM_ZONES) return MPR121_ERR_I2C;

    uint8_t f[2], b;
    if (rd(d, REG_FILTERED_BASE + 2 * zone, f, 2) != MPR121_OK) return MPR121_ERR_I2C;
    if (rd(d, REG_BASELINE_BASE + zone, &b, 1) != MPR121_OK)    return MPR121_ERR_I2C;

    *filtered = (uint16_t)(f[0] | (f[1] << 8));   /* LSB 먼저 */
    *baseline = (uint16_t)b << 2;                 /* 기준값은 <<2 해야 필터값과 비교 가능 */
    return MPR121_OK;
}

/* ---- 시나리오 B: 4구역 모두 미접촉 지속 시간 ---- */
uint32_t Mpr121_UpdateNoTouch(Mpr121 *d, uint32_t now_ms)
{
    uint8_t mask;
    if (Mpr121_ReadTouch(d, &mask) != MPR121_OK) {
        return 0;   /* 통신 실패는 "미접촉"으로 보지 않음 (오경보 방지) */
    }

    if (mask != 0) {                 /* 하나라도 닿음 */
        d->no_touch_active = false;
        return 0;
    }

    if (!d->no_touch_active) {       /* 미접촉이 막 시작됨 */
        d->no_touch_active = true;
        d->no_touch_since_ms = now_ms;
    }
    return now_ms - d->no_touch_since_ms;
}
