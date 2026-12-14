#ifndef PHON_DRIVERS_ICM42607P_PRIV_H
#define PHON_DRIVERS_ICM42607P_PRIV_H

#include "phon/drivers/icm42607p.h"

typedef enum {
    PHON_ICM_RATE_OFF    = 0,
    PHON_ICM_RATE_SLEEP  = 1,
    PHON_ICM_RATE_12P5HZ = 2,
    PHON_ICM_RATE_WOM    = 3,
    PHON_ICM_RATE_100HZ  = 4,
    PHON_ICM_RATE_400HZ  = 5
} phon_icm_rate_mode_t;

typedef struct {
    bool                online;
    uint8_t             whoami;
    int                 detected_int_pin;
    int                 detected_int_line;
    phon_icm_rate_mode_t rate_mode;
} phon_icm_state_t;

extern phon_icm_state_t g_phon_icm;

int phon_icm_reg_write_u8(uint8_t reg, uint8_t val);
int phon_icm_reg_read_u8(uint8_t reg, uint8_t *out_val);
int phon_icm_reg_read_burst(uint8_t reg, uint8_t *out_buf, size_t len);
int phon_icm_mclk_acquire(uint8_t *out_prev_pwr);
int phon_icm_mclk_release(uint8_t prev_pwr);

#endif /* PHON_DRIVERS_ICM42607P_PRIV_H */
