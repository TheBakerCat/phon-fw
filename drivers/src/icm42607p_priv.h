#ifndef S40_DRIVERS_ICM42607P_PRIV_H
#define S40_DRIVERS_ICM42607P_PRIV_H

#include "s40/drivers/icm42607p.h"

typedef enum {
    S40_ICM_RATE_OFF    = 0,
    S40_ICM_RATE_SLEEP  = 1,
    S40_ICM_RATE_12P5HZ = 2,
    S40_ICM_RATE_WOM    = 3,
    S40_ICM_RATE_100HZ  = 4,
    S40_ICM_RATE_400HZ  = 5
} s40_icm_rate_mode_t;

typedef struct {
    bool                online;
    uint8_t             whoami;
    int                 detected_int_pin;
    int                 detected_int_line;
    s40_icm_rate_mode_t rate_mode;
} s40_icm_state_t;

extern s40_icm_state_t g_s40_icm;

int s40_icm_reg_write_u8(uint8_t reg, uint8_t val);
int s40_icm_reg_read_u8(uint8_t reg, uint8_t *out_val);
int s40_icm_reg_read_burst(uint8_t reg, uint8_t *out_buf, size_t len);
int s40_icm_mclk_acquire(uint8_t *out_prev_pwr);
int s40_icm_mclk_release(uint8_t prev_pwr);

#endif /* S40_DRIVERS_ICM42607P_PRIV_H */
