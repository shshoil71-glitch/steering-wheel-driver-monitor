#include "max30102.h"
#include "i2c_hub.h"

/* ---- 레지스터 주소 ---- */
#define REG_INT_STATUS1  0x00
#define REG_FIFO_WR_PTR  0x04   /* 0x04 쓰기 포인터, 0x05 넘침 카운터, 0x06 읽기 포인터 */
#define REG_OVF_COUNTER  0x05
#define REG_FIFO_RD_PTR  0x06
#define REG_FIFO_DATA    0x07
#define REG_FIFO_CONFIG  0x08
#define REG_MODE_CONFIG  0x09
#define REG_SPO2_CONFIG  0x0A
#define REG_LED1_PA      0x0C   /* RED */
#define REG_LED2_PA      0x0D   /* IR */
#define REG_PART_ID      0xFF

#define MODE_RESET       0x40
#define MODE_SPO2        0x03   /* RED + IR (IR을 쓰려면 이 모드가 필요) */

static uint8_t s_buf[MAX30102_FIFO_DEPTH * 6];   /* 샘플당 6바이트(RED 3 + IR 3) */

static HAL_StatusTypeDef wr(Max30102 *d, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(d->hi2c, (uint16_t)(MAX30102_ADDR7 << 1), reg,
                             I2C_MEMADD_SIZE_8BIT, &val, 1, 20);
}

static HAL_StatusTypeDef rd(Max30102 *d, uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(d->hi2c, (uint16_t)(MAX30102_ADDR7 << 1), reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, 50);
}

MaxStatus Max30102_Init(Max30102 *d, I2C_HandleTypeDef *hi2c, uint8_t ch)
{
    uint8_t v = 0;

    d->hi2c = hi2c;
    d->ch = ch;
    d->ok = 0;
    d->err_streak = 0;
    d->overflows = 0;

    if (Hub_SelectCh(ch) != HAL_OK) return MAX_ERR_I2C;

    /* 1) PART ID 확인 */
    if (rd(d, REG_PART_ID, &v, 1) != HAL_OK) return MAX_ERR_I2C;
    if (v != MAX30102_PART_ID) return MAX_ERR_ID;

    /* 2) 소프트 리셋 후 리셋 비트가 꺼질 때까지 대기 (최대 100ms) */
    if (wr(d, REG_MODE_CONFIG, MODE_RESET) != HAL_OK) return MAX_ERR_I2C;
    for (int i = 0; i < 10; i++) {
        HAL_Delay(10);
        if (rd(d, REG_MODE_CONFIG, &v, 1) == HAL_OK && (v & MODE_RESET) == 0) break;
    }
    rd(d, REG_INT_STATUS1, &v, 1);               /* 전원 켜짐 플래그 지우기 */

    /* 3) 측정 설정 */
    if (wr(d, REG_FIFO_CONFIG, MAX_CFG_FIFO)   != HAL_OK) return MAX_ERR_I2C;
    if (wr(d, REG_SPO2_CONFIG, MAX_CFG_SPO2)   != HAL_OK) return MAX_ERR_I2C;
    if (wr(d, REG_LED1_PA,     MAX_CFG_RED_PA) != HAL_OK) return MAX_ERR_I2C;
    if (wr(d, REG_LED2_PA,     MAX_CFG_IR_PA)  != HAL_OK) return MAX_ERR_I2C;

    /* 4) FIFO 비우고 측정 시작 */
    wr(d, REG_FIFO_WR_PTR, 0x00);
    wr(d, REG_OVF_COUNTER, 0x00);
    wr(d, REG_FIFO_RD_PTR, 0x00);
    if (wr(d, REG_MODE_CONFIG, MODE_SPO2) != HAL_OK) return MAX_ERR_I2C;

    d->ok = 1;
    return MAX_OK;
}

int Max30102_ReadIR(Max30102 *d, uint32_t *ir, int max)
{
    uint8_t p[3];   /* 쓰기 포인터, 넘침 카운터, 읽기 포인터 */

    if (Hub_SelectCh(d->ch) != HAL_OK || rd(d, REG_FIFO_WR_PTR, p, 3) != HAL_OK) {
        if (d->err_streak < 255) d->err_streak++;
        return -1;
    }

    int n = (p[0] - p[2]) & 0x1F;                /* 쌓인 샘플 수 */
    if (p[1] != 0) {                             /* 넘침: 너무 늦게 읽어서 샘플을 잃음 */
        d->overflows++;
        if (n == 0) n = MAX30102_FIFO_DEPTH;     /* 가득 찬 경우 포인터가 같아짐 */
    }
    if (n > max) n = max;
    if (n == 0) { d->err_streak = 0; return 0; }

    if (rd(d, REG_FIFO_DATA, s_buf, (uint16_t)(n * 6)) != HAL_OK) {
        if (d->err_streak < 255) d->err_streak++;
        return -1;
    }

    for (int i = 0; i < n; i++) {                /* 샘플마다 RED 3바이트 다음 IR 3바이트 */
        const uint8_t *b = &s_buf[i * 6 + 3];
        ir[i] = (((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2]) & 0x3FFFF;
    }
    d->err_streak = 0;
    return n;
}
