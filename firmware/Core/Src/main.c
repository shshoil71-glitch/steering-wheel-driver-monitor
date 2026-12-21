/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : MAX30102 x4 (허브 CH0~CH3) 맥박 감시 + MPR121 (허브 CH4) 손 접촉 + 양손 교차 확인
  ******************************************************************************
  * 구역 Z0~Z3 = 허브 CH0~CH3 = MAX30102 #1~#4
  * 1초마다 구역별 상태와 양손 교차 확인 결과를 UART1(115200)로 출력
  * 주석의 "예상 출력"은 출력 형식을 보여 주는 예시이며, 숫자는 손가락·센서 상태에 따라 달라집니다.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "i2c_hub.h"
#include "max30102.h"
#include "ppg_monitor.h"
#include "dual_grip.h"
#include "mpr121.h"
#include "motor.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define HUB_ADDR7        0x77   /* 허브(Pa.HUB) 7비트 주소 */
#define NUM_ZONES        4      /* 구역 4개 = 허브 CH0~CH3 */
#define RAW_PRINT_ZONE   (-1)   /* 0~3 = 그 구역의 IR 원시값만 출력(그래프·조정용), -1 = 끔 */
#define USE_MAX_CONTACT  1      /* 1 = MPR121이 없거나 통신이 끊기면 MAX30102 접촉으로 대신 */
#define MPR_HUB_CH       4      /* MPR121을 꽂은 허브 채널 */
#define MPR_TOUCH_TH     12     /* 접촉 임계값 (구리 테이프 붙인 뒤 delta 보고 조정) */
#define MPR_RELEASE_TH   6      /* 해제 임계값 (접촉 임계값보다 작게) */
#define MPR_POLL_MS      20     /* MPR121 읽는 간격 */
#define HANDSOFF_MS      3000   /* [합의안] 4구역 모두 미접촉 3초 이상 = 시나리오 B */
#define UNMEAS_ALERT_MS  15000  /* 손은 닿아 있는데 맥박을 못 재는 상태(측정 불가)가 15초 이상 = C (확인 요청). 손을 올리는 동안의 움직임을 기다려 주도록 15초로 둠 */
#define FIXED_BASELINE_BPM 70   /* 기준 맥박(bpm)을 이 값으로 고정. 0 = 30박동 측정. 실행 중 터미널에 숫자+Enter로 변경 */
#define MOTOR_ENABLE     1      /* 0 = 모터 코드 끄기 (센서가 안 보이는 원인을 가리는 시험용), 1 = 모터 사용 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static char msg[224];

static Max30102   g_max[NUM_ZONES];
static PpgMonitor g_ppg[NUM_ZONES];
static uint32_t   g_ir[MAX30102_FIFO_DEPTH];
static uint32_t   g_retry_at[NUM_ZONES];
static uint8_t    g_warned[NUM_ZONES];
static int        g_fixed_base = FIXED_BASELINE_BPM;   /* 지금 쓰는 고정 기준값, 0 = 자동 측정 */

static Mpr121     g_mpr;
static uint8_t    g_mpr_ok;            /* MPR121 초기화 성공 여부 */
static uint8_t    g_mpr_err;           /* 연속 통신 오류 */
static uint8_t    g_mpr_warned;
static uint32_t   g_mpr_retry_at;
static uint32_t   g_mpr_last_poll;
static uint8_t    g_mpr_touch;         /* 최근 접촉 마스크: bit0~3 = Z0~Z3 */
static uint32_t   g_off_since;         /* 4구역 모두 미접촉이 시작된 시각, 0 = 손이 닿아 있음 */
static uint8_t    g_handsoff;          /* 1 = 미접촉 3초 이상 (시나리오 B 조건) */
static uint8_t    g_last_grip;         /* 최근 양손 교차 확인 결과 (DgResult) */
static DgTracker  g_unmeas_trk;        /* 측정 불가가 시작된 시각을 기억 */
static uint32_t   g_unmeas_ms;         /* 측정 불가가 이어진 시간(ms), 0 = 측정 불가 아님 */

/* 문자열을 UART1로 보냄 */
static void uart_print(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

/* I2C 선이 걸렸을 때 풀어 주기
 * 센서가 SDA를 붙잡고 있으면 SCL을 최대 9번 흔들어 놓게 하고, STOP 신호를 만든 뒤 I2C를 다시 시작
 * 반환: 0 = 원래 정상, 1~9 = 흔든 횟수(풀림), -1 = 9번 흔들어도 SDA가 안 풀림 */
static int i2c_bus_recover(void)
{
    GPIO_InitTypeDef g = {0};
    int pulses = 0;

    HAL_I2C_DeInit(&hi2c1);                          /* I2C 기능을 끄고 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);   /* 두 선을 놓은 상태(1)로 */
    g.Pin   = GPIO_PIN_6 | GPIO_PIN_7;               /* PB6 = SCL, PB7 = SDA */
    g.Mode  = GPIO_MODE_OUTPUT_OD;                   /* 오픈드레인: 0으로 끌어내리기만 하고 1은 놓기 */
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_Delay(1);

    while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET && pulses < 9) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); HAL_Delay(1);   /* SCL 0 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   HAL_Delay(1);   /* SCL 1 */
        pulses++;
    }
    int still_low = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET);

    /* STOP 신호: SCL이 1인 동안 SDA를 0 -> 1 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);   HAL_Delay(1);

    MX_I2C1_Init();                                  /* 핀을 다시 I2C 기능으로 (CubeMX 설정 그대로) */
    Hub_Init(&hi2c1, HUB_ADDR7);                     /* 허브 채널 상태를 다시 '모름'으로 */
    return still_low ? -1 : pulses;
}

/* 고정 기준값을 구역 z에 넣음 (자동 측정 모드면 아무것도 안 함) */
static void apply_baseline(uint8_t z)
{
    if (g_fixed_base > 0) {
        g_ppg[z].base_bpm = (float)g_fixed_base;   /* 0이 아니면 30박동 수집을 건너뜀 */
    }
}

/* 구역 z의 센서를 초기화. quiet=1이면 실패해도 이미 알린 경우 다시 출력하지 않음 */
static void zone_start(uint8_t z, int quiet)
{
    MaxStatus st = Max30102_Init(&g_max[z], &hi2c1, z);
    Ppg_Init(&g_ppg[z]);
    apply_baseline(z);                           /* 재연결해도 고정 기준값은 다시 넣음 */
    if (st == MAX_OK) {
        sprintf(msg, "Z%u (CH%u) MAX30102 OK\r\n", z, z);
        uart_print(msg);                         /* 예상 출력: Z0 (CH0) MAX30102 OK */
        g_warned[z] = 0;
    } else if (!quiet || !g_warned[z]) {
        sprintf(msg, "Z%u (CH%u) MAX30102 %s\r\n", z, z,
                st == MAX_ERR_ID ? "PART ID 불일치" : "응답 없음 (연결 확인, 3초마다 재시도)");
        uart_print(msg);
        g_warned[z] = 1;
    }
}

/* 모든 구역의 FIFO를 읽어서 판단 모듈에 넣음 (FIFO가 차기 전에 자주 불러야 함) */
static void zones_poll(void)
{
    uint32_t now = HAL_GetTick();
    for (uint8_t z = 0; z < NUM_ZONES; z++) {
        if (!g_max[z].ok) {                      /* 없는 센서는 3초마다 다시 연결 시도 */
            if ((int32_t)(now - g_retry_at[z]) >= 0) {
                g_retry_at[z] = now + 3000;
                zone_start(z, 1);
            }
            continue;
        }
        int n = Max30102_ReadIR(&g_max[z], g_ir, MAX30102_FIFO_DEPTH);
        if (n < 0) {
            if (g_max[z].err_streak >= 5) {      /* 연속 오류 = 빠졌다고 보고 재연결 */
                g_max[z].ok = 0;
                g_retry_at[z] = now + 1000;
                sprintf(msg, "Z%u 통신 끊김 -> 재연결 시도\r\n", z);
                uart_print(msg);
            }
            continue;
        }
        for (int i = 0; i < n; i++) {
            Ppg_AddSample(&g_ppg[z], g_ir[i]);
            if (RAW_PRINT_ZONE == z) {           /* 조정용: 샘플마다 "IR값" 한 줄 */
                sprintf(msg, "%lu\r\n", (unsigned long)g_ir[i]);
                uart_print(msg);
            }
        }
    }
}

/* 터미널 입력 처리
 *   숫자 + Enter : 기준값 변경 (30~220), 0 + Enter = 30박동 자동 측정으로
 *   g / s        : 바퀴 전체 동작 / 전체 정지 (MOTOR_ENABLE 1일 때만) */
static void uart_poll_input(void)
{
    static char line[8];
    static uint8_t len = 0;
    uint8_t c;

    while (HAL_UART_Receive(&huart1, &c, 1, 0) == HAL_OK) {   /* 기다리지 않고 들어온 글자만 읽음 */
        if (c == '\r' || c == '\n') {
            if (len == 0) continue;
            line[len] = 0;
            len = 0;
            int v = atoi(line);
            if (v == 0) {
                g_fixed_base = 0;
                for (uint8_t z = 0; z < NUM_ZONES; z++) Ppg_ResetBaseline(&g_ppg[z]);
                uart_print("기준값: 30박동 자동 측정으로 변경\r\n");
            } else if (v >= 30 && v <= 220) {
                g_fixed_base = v;
                for (uint8_t z = 0; z < NUM_ZONES; z++) apply_baseline(z);
                sprintf(msg, "기준값: %d bpm으로 고정\r\n", v);
                uart_print(msg);                 /* 예상 출력: 기준값: 65 bpm으로 고정 */
            } else {
                uart_print("기준값은 30~220 사이 숫자, 0 = 자동 측정\r\n");
            }
        } else if (c == 'g') {                        /* 소문자만: 모뎀 검사 명령(AT+GCAP 등 대문자)에 반응하지 않게 */
#if MOTOR_ENABLE
            Motor_Run();
            uart_print("MOTOR RUN\r\n");         /* 예상 출력: MOTOR RUN */
#else
            uart_print("MOTOR OFF (MOTOR_ENABLE=0)\r\n");
#endif
        } else if (c == 's') {
#if MOTOR_ENABLE
            Motor_Stop();
            uart_print("MOTOR STOP\r\n");        /* 예상 출력: MOTOR STOP */
#else
            uart_print("MOTOR OFF (MOTOR_ENABLE=0)\r\n");
#endif
        } else if (c >= '0' && c <= '9') {
            if (len < sizeof(line) - 1) line[len++] = (char)c;
        } else if ((c == 0x08 || c == 0x7F) && len > 0) {
            len--;                               /* 백스페이스 */
        }
    }
}

/* MPR121 시작 (허브 CH4). quiet=1이면 실패를 한 번만 알림 */
static void mpr_start(int quiet)
{
    g_mpr_ok = 0;
    g_mpr_err = 0;
    if (Hub_SelectCh(MPR_HUB_CH) == HAL_OK &&
        Mpr121_Init(&g_mpr, &hi2c1, MPR121_I2C_ADDR, MPR_TOUCH_TH, MPR_RELEASE_TH) == MPR121_OK) {
        g_mpr_ok = 1;
        g_mpr_warned = 0;
        sprintf(msg, "MPR121 (CH%d) OK  touch=%d release=%d\r\n", MPR_HUB_CH, MPR_TOUCH_TH, MPR_RELEASE_TH);
        uart_print(msg);                         /* 예상 출력: MPR121 (CH4) OK  touch=12 release=6 */
    } else if (!quiet || !g_mpr_warned) {
        sprintf(msg, "MPR121 (CH%d) 응답 없음 -> 손 접촉은 MAX30102 값으로 대신 (3초마다 재시도)\r\n", MPR_HUB_CH);
        uart_print(msg);
        g_mpr_warned = 1;
    }
    g_off_since = 0;
    g_handsoff = 0;
}

/* 20ms마다 접촉 상태를 읽고, 4구역 모두 미접촉 시간을 잼 */
static void mpr_poll(void)
{
    uint32_t now = HAL_GetTick();
    if (now - g_mpr_last_poll < MPR_POLL_MS) return;
    g_mpr_last_poll = now;

    if (!g_mpr_ok) {
        if ((int32_t)(now - g_mpr_retry_at) >= 0) {
            g_mpr_retry_at = now + 3000;
            mpr_start(1);
        }
        return;
    }

    uint8_t mask = 0;
    if (Hub_SelectCh(MPR_HUB_CH) != HAL_OK || Mpr121_ReadTouch(&g_mpr, &mask) != MPR121_OK) {
        g_off_since = 0;                         /* 통신 실패는 "손 이탈"로 세지 않음 (오경보 방지) */
        g_handsoff = 0;
        if (++g_mpr_err >= 5) {
            g_mpr_ok = 0;
            g_mpr_retry_at = now + 1000;
            uart_print("MPR121 통신 끊김 -> 재연결 시도\r\n");
        }
        return;
    }
    g_mpr_err = 0;
    g_mpr_touch = mask & 0x0F;

    if (g_mpr_touch) {                           /* 하나라도 닿으면 타이머 초기화 */
        g_off_since = 0;
        g_handsoff = 0;
    } else {
        if (g_off_since == 0) g_off_since = now;
        if (now - g_off_since >= HANDSOFF_MS) g_handsoff = 1;
    }
}

/* 상태 머신에 넘길 조건
 *   bit0 = A 맥박 이상, bit1 = B 손 이탈 3초,
 *   bit2 = C 측정 불가 15초 이상 (손은 닿았는데 맥박을 못 잼 -> 버튼 확인 요청용) */
static uint8_t app_alert_flags(void)
{
    uint8_t f = 0;
    if (g_last_grip == DG_ABNORMAL)     f |= 0x01;
    if (g_handsoff)                     f |= 0x02;
    if (g_unmeas_ms >= UNMEAS_ALERT_MS) f |= 0x04;
    return f;
}

static DgSensorState to_dg(PpgState s)
{
    if (s == PPG_NORMAL)   return DG_SENSOR_NORMAL;
    if (s == PPG_ABNORMAL) return DG_SENSOR_ABNORMAL;
    return DG_SENSOR_INVALID;                    /* 손 없음, 준비 중, 신호 불량 = 측정 불가 */
}

static void reasons_text(uint8_t r, char *out)
{
    out[0] = 0;
    if (r & PPG_R_TACHY) strcat(out, " 빈맥");
    if (r & PPG_R_BRADY) strcat(out, " 서맥");
    if (r & PPG_R_DROP)  strcat(out, " 급감");
    if (r & PPG_R_LOSS)  strcat(out, " 소실");
}

/* 1초마다 구역별 상태와 양손 교차 확인 결과 출력 */
static void print_status(void)
{
    DgSensorState s[NUM_ZONES];
    uint8_t touch = 0;
    char why[24];
    char base[12];

    uart_print("\r\n---- zone status ----\r\n");

    /* 진단: 허브(0x77)가 응답하는지, I2C 선(SCL=PB6, SDA=PB7)이 평소 상태(1)인지 */
    int hub_ok = Hub_IsReady();
    sprintf(msg, "HUB 0x77: %s  SCL(PB6)=%d SDA(PB7)=%d\r\n",
            hub_ok ? "응답" : "응답 없음",
            (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6),
            (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7));
    uart_print(msg);                             /* 예상 출력: HUB 0x77: 응답  SCL(PB6)=1 SDA(PB7)=1 */
    if (!hub_ok) {                               /* 허브가 응답 없으면 I2C를 풀고 다시 시작 */
        int rc = i2c_bus_recover();
        uart_print(rc < 0 ? "I2C 복구 시도 -> SDA 안 풀림 (선·센서 확인)\r\n"
                          : "I2C 복구 시도 -> 다시 시작함\r\n");
    }

    for (uint8_t z = 0; z < NUM_ZONES; z++) {
        if (!g_max[z].ok) {
            sprintf(msg, "Z%u  센서 없음\r\n", z);
            uart_print(msg);
            s[z] = DG_SENSOR_INVALID;
            continue;
        }
        const PpgMonitor *m = &g_ppg[z];
        if (Ppg_Contact(m)) touch |= (uint8_t)(1u << z);
        s[z] = to_dg(Ppg_State(m));
        reasons_text(Ppg_Reasons(m), why);
        if (g_fixed_base > 0) sprintf(base, "%3d(고정)", Ppg_BaselineBpm(m));
        else                  sprintf(base, "%3d(%2d/30)", Ppg_BaselineBpm(m), Ppg_BaselineProgress(m));
        /* 진단 3개를 ir보다 앞에 둠 (터미널 폭이 좁아 줄 끝이 잘려도 보이게)
           on = 접촉 시작 횟수, mv = 움직임 감지 횟수, gl = 걸러 낸 튀는 샘플, ov = FIFO 넘침 */
        sprintf(msg, "Z%u %-8s bpm=%3d base=%s amp=%5d on=%u mv=%u gl=%u ov=%lu ir=%6lu%s\r\n",
                z, Ppg_StateName(Ppg_State(m)), Ppg_Bpm(m), base, Ppg_Amp(m),
                Ppg_ContactCount(m), Ppg_BadCount(m), Ppg_GlitchCount(m),
                (unsigned long)g_max[z].overflows, (unsigned long)Ppg_Dc(m), why);
        uart_print(msg);
        /* 예상 출력(고정 70): Z0 NORMAL   bpm= 72 base= 70(고정) amp=  450 on=1 mv=1 gl=0 ov=0 ir=135000 */
    }
    /* 손 접촉: MPR121이 있으면 MPR121, 없으면 MAX30102 접촉으로 대신 */
    uint8_t used = touch;
    const char *src = "MAX";
    if (g_mpr_ok) {
        int d[4];
        Hub_SelectCh(MPR_HUB_CH);
        for (uint8_t e = 0; e < 4; e++) {
            uint16_t f = 0, b = 0;
            d[e] = (Mpr121_ReadRaw(&g_mpr, e, &f, &b) == MPR121_OK) ? (int)b - (int)f : -999;
        }
        sprintf(msg, "MPR121 touch=0x%X  delta E0=%4d E1=%4d E2=%4d E3=%4d\r\n",
                g_mpr_touch, d[0], d[1], d[2], d[3]);
        uart_print(msg);                         /* 예상 출력(구역1 접촉): MPR121 touch=0x2  delta E0=   1 E1=  35 E2=   0 E3=   2 */
        used = g_mpr_touch;
        src = "MPR";
    } else if (!USE_MAX_CONTACT) {
        used = 0;
    }

    DgResult r = Dg_Evaluate(used, s);
    g_last_grip = (uint8_t)r;
    sprintf(msg, "GRIP touch(%s)=0x%X -> %s\r\n", src, used, Dg_ResultName(r));
    uart_print(msg);                             /* 예상 출력: GRIP touch(MPR)=0xA -> NORMAL */

    /* 측정 불가가 얼마나 이어졌는지 잼 (다른 결과가 나오면 0으로 초기화) */
    g_unmeas_ms = Dg_UpdateTracker(&g_unmeas_trk, r, HAL_GetTick());
    if (r == DG_UNMEASURABLE) {
        sprintf(msg, "%s 측정 불가 지속 %lu.%lus%s\r\n", (g_unmeas_ms >= UNMEAS_ALERT_MS) ? "[C]" : "   ",
                (unsigned long)(g_unmeas_ms / 1000), (unsigned long)((g_unmeas_ms % 1000) / 100),
                (g_unmeas_ms >= UNMEAS_ALERT_MS) ? " -> 확인 요청 조건" : "");
        uart_print(msg);                         /* 예상 출력: [C] 측정 불가 지속 15.0s -> 확인 요청 조건 */
    }

    if (g_mpr_ok && g_off_since) {
        uint32_t off = HAL_GetTick() - g_off_since;
        sprintf(msg, "%s 4구역 미접촉 %lu.%lus%s\r\n", g_handsoff ? "[B]" : "   ",
                (unsigned long)(off / 1000), (unsigned long)((off % 1000) / 100),
                g_handsoff ? " -> 1단계 진입 조건" : "");
        uart_print(msg);                         /* 예상 출력: [B] 4구역 미접촉 3.2s -> 1단계 진입 조건 */
    }
    uint8_t f = app_alert_flags();
    sprintf(msg, "ALERT A(맥박)=%d B(손 이탈)=%d C(측정 불가)=%d\r\n",
            (f & 1) ? 1 : 0, (f & 2) ? 1 : 0, (f & 4) ? 1 : 0);
    /* 예상 출력: ALERT A(맥박)=0 B(손 이탈)=0 C(측정 불가)=1 */
    uart_print(msg);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
#if MOTOR_ENABLE
  Motor_Init();                                    /* 바퀴 정지 상태로 시작 */
#endif
  HAL_Delay(500);                                  /* 센서 전원이 안정될 때까지 대기 */
  uart_print("\r\n===== MAX30102 x4 PPG monitor =====\r\n");
#if MOTOR_ENABLE
  uart_print("모터 명령: g = 바퀴 전체 동작, s = 전체 정지\r\n");
#else
  uart_print("모터 코드 꺼짐 (MOTOR_ENABLE 0)\r\n");
#endif
  {
      int rc = i2c_bus_recover();                  /* 리셋 직후 센서가 선을 붙잡고 있으면 풀어 줌 */
      if (rc == 0) {
          uart_print("I2C 선: 정상\r\n");         /* 예상 출력: I2C 선: 정상 */
      } else if (rc > 0) {
          sprintf(msg, "I2C 선 걸림 -> SCL %d번 흔들어 풀림\r\n", rc);
          uart_print(msg);
      } else {
          uart_print("I2C 선 걸림 -> 안 풀림 (선·센서 확인)\r\n");
      }
  }
  Hub_Init(&hi2c1, HUB_ADDR7);
  if (!Hub_IsReady()) {
      uart_print("허브 0x77 응답 없음 -> 보드 헤더(5V GND SDA SCL)와 허브 PORT.A 연결 확인\r\n");
  }
  for (uint8_t z = 0; z < NUM_ZONES; z++) {
      zone_start(z, 0);
  }
  mpr_start(0);                                    /* 전극(구리 테이프)에 손을 대지 않은 상태에서 시작해야 함 */
  if (g_fixed_base > 0) {
      sprintf(msg, "기준값: %d bpm 고정 (터미널에 숫자+Enter로 변경, 0 = 30박동 자동 측정)\r\n", g_fixed_base);
  } else {
      sprintf(msg, "기준값: 30박동 자동 측정 (터미널에 숫자+Enter로 고정)\r\n");
  }
  uart_print(msg);
  uint32_t last_print = HAL_GetTick();
/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    zones_poll();                                  /* 4개 센서의 새 샘플 처리 */
    uart_poll_input();                             /* 터미널에서 기준값 입력 받기 */
    mpr_poll();                                    /* 손 접촉과 미접촉 시간 */
    if (RAW_PRINT_ZONE < 0 && (HAL_GetTick() - last_print) >= 1000) {
        last_print += 1000;
        print_status();                            /* 1초마다 상태 출력 */
    }
    HAL_Delay(5);                                  /* FIFO(32개=0.32초)가 차기 전에 다시 읽음 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
