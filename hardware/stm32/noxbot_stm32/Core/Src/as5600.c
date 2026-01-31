#include "as5600.h"
#include "main.h"
#include <math.h>

/* ================= AS5600 DEFINITIONS ================= */

#define AS5600_I2C_ADDR   (0x36 << 1)
#define AS5600_RAW_MSB    0x0C
#define AS5600_RAW_LSB    0x0D

#define AS5600_RESOLUTION 4096
#define HALF_RESOLUTION   (AS5600_RESOLUTION / 2)

/* ================= TIMING ================= */
/* Must match main loop rate */
#define DT_SEC            0.05f   // 50 ms

/* ================= CONVERSION ================= */
#define TICKS_TO_RAD      (2.0f * 3.141592653589793f / AS5600_RESOLUTION)

/* ================= ENCODER DIRECTION ================= */
/*
 * Convention:
 *  +ve velocity  => robot moves forward
 *  Change ONLY these if encoder sign is reversed
 */
#define ENC_LEFT_SIGN   (-1)
#define ENC_RIGHT_SIGN  (+1)

/* CubeMX-generated I2C handles */
extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;

/* ================= INTERNAL RAW READ ================= */

static HAL_StatusTypeDef as5600_read_raw(I2C_HandleTypeDef *hi2c,
                                        int16_t *raw)
{
    uint8_t msb, lsb;

    if (HAL_I2C_Mem_Read(hi2c, AS5600_I2C_ADDR,
                         AS5600_RAW_MSB,
                         I2C_MEMADD_SIZE_8BIT,
                         &msb, 1, 100) != HAL_OK)
        return HAL_ERROR;

    if (HAL_I2C_Mem_Read(hi2c, AS5600_I2C_ADDR,
                         AS5600_RAW_LSB,
                         I2C_MEMADD_SIZE_8BIT,
                         &lsb, 1, 100) != HAL_OK)
        return HAL_ERROR;

    *raw = ((msb << 8) | lsb) & 0x0FFF;
    return HAL_OK;
}

/* ================= PUBLIC API ================= */

HAL_StatusTypeDef AS5600_Init(void)
{
    /* Fixed-dt polling design: nothing required */
    return HAL_OK;
}

HAL_StatusTypeDef AS5600_ReadPosVel(float *pos1, float *vel1,
                                    float *pos2, float *vel2)
{
    static int16_t prev_raw1 = 0;
    static int16_t prev_raw2 = 0;
    static uint32_t prev_ms = 0;
    static uint8_t first_run = 1;

    /* accumulated (continuous) position */
    static float pos_accum_1 = 0.0f;
    static float pos_accum_2 = 0.0f;

    int16_t raw1, raw2;
    int32_t delta1, delta2;

    if (!pos1 || !vel1 || !pos2 || !vel2)
        return HAL_ERROR;

    if (as5600_read_raw(&hi2c1, &raw1) != HAL_OK)
        return HAL_ERROR;

    if (as5600_read_raw(&hi2c2, &raw2) != HAL_OK)
        return HAL_ERROR;

    uint32_t now_ms = HAL_GetTick();
    float dt = (now_ms - prev_ms) * 0.001f;
    prev_ms = now_ms;

    if (first_run)
    {
        prev_raw1 = raw1;
        prev_raw2 = raw2;

        pos_accum_1 = ENC_LEFT_SIGN  * (raw1 * TICKS_TO_RAD);
        pos_accum_2 = ENC_RIGHT_SIGN * (raw2 * TICKS_TO_RAD);

        *pos1 = pos_accum_1;
        *pos2 = pos_accum_2;
        *vel1 = 0.0f;
        *vel2 = 0.0f;

        first_run = 0;
        return HAL_OK;
    }

    /* protect against bad dt */
    if (dt <= 0.0f || dt > 0.2f)
    {
        *vel1 = 0.0f;
        *vel2 = 0.0f;
        return HAL_OK;
    }

    /* wrap-safe delta */
    delta1 = raw1 - prev_raw1;
    if (delta1 > HALF_RESOLUTION)      delta1 -= AS5600_RESOLUTION;
    else if (delta1 < -HALF_RESOLUTION) delta1 += AS5600_RESOLUTION;

    delta2 = raw2 - prev_raw2;
    if (delta2 > HALF_RESOLUTION)      delta2 -= AS5600_RESOLUTION;
    else if (delta2 < -HALF_RESOLUTION) delta2 += AS5600_RESOLUTION;

    /* convert delta to radians */
    float dpos1 = ENC_LEFT_SIGN  * (delta1 * TICKS_TO_RAD);
    float dpos2 = ENC_RIGHT_SIGN * (delta2 * TICKS_TO_RAD);

    /* integrate position */
    pos_accum_1 += dpos1;
    pos_accum_2 += dpos2;

    *pos1 = pos_accum_1;
    *pos2 = pos_accum_2;

    /* velocity */
    *vel1 = dpos1 / dt;
    *vel2 = dpos2 / dt;

    prev_raw1 = raw1;
    prev_raw2 = raw2;

    return HAL_OK;
}

