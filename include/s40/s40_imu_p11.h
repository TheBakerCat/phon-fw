/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * Module: Zero-Blob ICM-42607-P / ICM-42670-P 6-Axis IMU Driver,
 *         <2 ms Boot INT1/INT2 GPIO Auto-Discovery, Deblobbed 3D Spatial
 *         Head Gestures, and P11 (q32s) Smart Lay-Flat Deep Sleep Subsystem
 *
 * Replaces closed-source SomatosensoryControl.a with deterministic C11 DSP
 * and hybrid P11_NVRAM Wake-on-Motion (WOM) standby watch.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef S40_IMU_P11_H
#define S40_IMU_P11_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 1. Public Gesture & Power Tier Enumerations (Exact ABI Contract)
 * ========================================================================== */

typedef enum {
    S40_GESTURE_NONE       = 0,
    S40_GESTURE_NOD        = 1,
    S40_GESTURE_SHAKE      = 2,
    S40_GESTURE_DOUBLE_TAP = 3,
    S40_GESTURE_PICKUP     = 4
} s40_gesture_t;

typedef enum {
    S40_PWR_ACTIVE          = 0,
    S40_PWR_LIGHT_IDLE      = 1,
    S40_PWR_LAYFLAT_STANDBY = 2,
    S40_PWR_P11_DEEP_SLEEP  = 3
} s40_power_tier_t;

typedef void (*s40_gesture_cb_t)(s40_gesture_t gesture);

/* Gesture enable bitmask flags for s40_sleep_set_config(..., gestures_mask) */
#define S40_GESTURE_MASK_NOD            (1u << 0) /* 0x01: Head Nod (Pitch) */
#define S40_GESTURE_MASK_SHAKE          (1u << 1) /* 0x02: Head Shake (Yaw) */
#define S40_GESTURE_MASK_DOUBLE_TAP     (1u << 2) /* 0x04: Shell Double-Tap */
#define S40_GESTURE_MASK_PICKUP         (1u << 3) /* 0x08: Desk Pickup Wake */
#define S40_GESTURE_MASK_ALL            0x0Fu

/* Default Smart Sleep & WOM configuration values */
#define S40_SLEEP_DEFAULT_IDLE_TO_STANDBY_SEC   60u
#define S40_SLEEP_DEFAULT_LAYFLAT_TO_DEEP_SEC   1800u
#define S40_SLEEP_DEFAULT_WOM_THRESHOLD_MG      62u   /* 16 LSB * 3.906 mg */

/* ==========================================================================
 * 2. Haylou S40 IMU & P11 Hardware Constants (v1.0.3.0 & br50 Verified)
 * ========================================================================== */

/* GPIO pin indices (JL7083F6 stride = 16 per port: PA=0, PB=16, PC=32, PD=48) */
#ifndef S40_PIN_IMU_VDD_EN
#define S40_PIN_IMU_VDD_EN              33u /* IO_PORTC_01 (JL_PORTC bit 1) */
#endif
#ifndef S40_PIN_I2C0_SCL
#define S40_PIN_I2C0_SCL                19u /* IO_PORTB_03 (JL_PORTB bit 3) */
#endif
#ifndef S40_PIN_I2C0_SDA
#define S40_PIN_I2C0_SDA                18u /* IO_PORTB_02 (JL_PORTB bit 2) */
#endif
#ifndef S40_IMU_I2C_ADDR_7BIT
#define S40_IMU_I2C_ADDR_7BIT           0x69u /* 0xD2 write / 0xD3 read */
#endif
#ifndef S40_IMU_WHOAMI_ICM42607P
#define S40_IMU_WHOAMI_ICM42607P        0x60u /* Stock S40 silicon */
#endif
#ifndef S40_IMU_WHOAMI_ICM42670P
#define S40_IMU_WHOAMI_ICM42670P        0x67u /* Forward-compatible variant */
#endif

#define S40_IMU_I2C_ADDR_WRITE          ((uint8_t)((S40_IMU_I2C_ADDR_7BIT << 1) | 0u)) /* 0xD2 */
#define S40_IMU_I2C_ADDR_READ           ((uint8_t)((S40_IMU_I2C_ADDR_7BIT << 1) | 1u)) /* 0xD3 */

/* Factory VM bias calibration IDs (v1.0.3.0 app.bin @ 0x04007E30) */
#define S40_VM_CFG_IMU_GYRO_OFFSET_ID   0x1Cu /* 3x float32 dps */
#define S40_VM_CFG_IMU_ACC_OFFSET_ID    0x1Du /* 3x float32 g */

/* ICM-42607-P / ICM-42670-P Bank 0 Direct Registers */
#define S40_ICM_REG_MCLK_RDY            0x00u /* bit 3: MCLK_RDY */
#define S40_ICM_REG_DEVICE_CONFIG       0x01u
#define S40_ICM_REG_SIGNAL_PATH_RESET   0x02u /* bit 4: SOFT_RESET, bit 2: FIFO_FLUSH */
#define S40_ICM_REG_INT_CONFIG          0x06u /* INT1 [2:0], INT2 [5:3] */
#define S40_ICM_REG_TEMP_DATA1          0x09u
#define S40_ICM_REG_ACCEL_DATA_X1       0x0Bu /* 6 bytes X1..Z0 */
#define S40_ICM_REG_GYRO_DATA_X1        0x11u /* 6 bytes X1..Z0 */
#define S40_ICM_REG_PWR_MGMT0           0x1Fu /* bit 4: IDLE, [3:2] GYRO, [1:0] ACCEL */
#define S40_ICM_REG_GYRO_CONFIG0        0x20u /* [6:5] FS_SEL, [3:0] ODR */
#define S40_ICM_REG_ACCEL_CONFIG0       0x21u /* [6:5] FS_SEL, [3:0] ODR */
#define S40_ICM_REG_GYRO_CONFIG1        0x23u
#define S40_ICM_REG_ACCEL_CONFIG1       0x24u /* [6:4] AVG, [2:0] FILT_BW */
#define S40_ICM_REG_WOM_CONFIG          0x27u /* [4:3] DUR, [2] INT_MODE, [1] MODE, [0] EN */
#define S40_ICM_REG_FIFO_CONFIG1        0x28u /* [1] MODE, [0] BYPASS */
#define S40_ICM_REG_INT_SOURCE0         0x2Bu
#define S40_ICM_REG_INT_SOURCE1         0x2Cu /* [2:0] WOM_Z/Y/X_INT1_EN */
#define S40_ICM_REG_INT_SOURCE3         0x2Eu
#define S40_ICM_REG_INT_SOURCE4         0x2Fu /* [2:0] WOM_Z/Y/X_INT2_EN */
#define S40_ICM_REG_INTF_CONFIG0        0x35u /* [6] FIFO_COUNT_REC, [5:4] ENDIAN */
#define S40_ICM_REG_INT_STATUS_DRDY     0x39u
#define S40_ICM_REG_INT_STATUS          0x3Au /* bit 2: FIFO_THS, bit 1: FIFO_FULL */
#define S40_ICM_REG_INT_STATUS2         0x3Bu /* [2:0] WOM_X/Y/Z_INT (read-to-clear) */
#define S40_ICM_REG_FIFO_COUNTH         0x3Du
#define S40_ICM_REG_FIFO_COUNTL         0x3Eu
#define S40_ICM_REG_FIFO_DATA           0x3Fu /* 16-byte FIFO packet stream */
#define S40_ICM_REG_WHO_AM_I            0x75u
#define S40_ICM_REG_BLK_SEL_W           0x79u /* 0x00 = MREG1 */
#define S40_ICM_REG_MADDR_W             0x7Au
#define S40_ICM_REG_M_W                 0x7Bu /* Requires 10 us post-write delay */
#define S40_ICM_REG_BLK_SEL_R           0x7Cu
#define S40_ICM_REG_MADDR_R             0x7Du /* Requires 10 us post-write delay */
#define S40_ICM_REG_M_R                 0x7Eu /* Requires 10 us post-read delay */

/* ICM-42607-P MREG1 Indirect Registers (BLK_SEL = 0x00) */
#define S40_ICM_MREG1_BLK_SEL           0x00u
#define S40_ICM_MREG1_TMST_CONFIG1      0x00u
#define S40_ICM_MREG1_FIFO_CONFIG5      0x01u /* [2] TMST, [1] GYRO_EN, [0] ACCEL_EN */
#define S40_ICM_MREG1_ACCEL_WOM_X_THR   0x4Bu /* 1 LSB = 1/256 g (~3.90625 mg) */
#define S40_ICM_MREG1_ACCEL_WOM_Y_THR   0x4Cu
#define S40_ICM_MREG1_ACCEL_WOM_Z_THR   0x4Du

/* JL7083F6 (br50) P11 (q32s) Memory & SFR Constants (p11_mmap.h / p11_sfr.h) */
#define S40_P11_RAM_MSYS_BASE           0x00F20000u
#define S40_P11_RAM_SIZE_BYTES          0x00004000u /* 16 KB */
#define S40_P11_WOM_NVRAM_OFFSET        0x0000165Cu /* Unused P11_NVRAM start */
#define S40_P11_WOM_NVRAM_END           0x00001EC0u /* End before P2M_MESSAGE */
#define S40_P11_WOM_NVRAM_MAX_BYTES     (S40_P11_WOM_NVRAM_END - S40_P11_WOM_NVRAM_OFFSET) /* 2,148 B */
#define S40_P11_WOM_MSYS_ADDR           (S40_P11_RAM_MSYS_BASE + S40_P11_WOM_NVRAM_OFFSET) /* 0x00F2165C */
#define S40_P11_WOM_CODE_OFFSET         0x00001680u /* Resident q32s entry */
#define S40_P11_WOM_SOFF_SP_TOP         0x00001EB0u /* Dedicated soff stack top */
#define S40_P11_P2M_MSG_OFFSET          0x00001EC0u
#define S40_P11_M2P_MSG_OFFSET          0x00001F00u
#define S40_P11_Q32S_MSYS_BASE          0x00F2A000u
#define S40_P11_SYSTEM_MSYS_BASE        0x00F2A600u
#define S40_P11_LPTMR1_MSYS_BASE        0x00F2AA00u
#define S40_P11_PORT_MSYS_BASE          0x00F2B200u
#define S40_P11_IRQ_LPTMR1_IDX          10u
#define S40_P11_PB_I2C_MASK             ((1u << 2) | (1u << 3)) /* PB02 SDA | PB03 SCL */
#define S40_P11_WOM_MAGIC               0x50313157u /* "P11W" */

/* ==========================================================================
 * 3. Required Public API Prototypes
 * ========================================================================== */

int s40_imu_p11_init(s40_gesture_cb_t cb);
void s40_imu_poll_fifo_tick(uint32_t now_ms);
void s40_sleep_notify_audio_or_bt_activity(uint32_t now_ms, bool audio_streaming, bool call_active);
int s40_sleep_set_config(uint16_t idle_to_standby_sec, uint16_t layflat_to_deep_sec,
                         uint8_t wom_threshold_mg, uint8_t gestures_mask);
s40_power_tier_t s40_sleep_get_tier(void);
int s40_imu_get_detected_int_pin(void);
int s40_imu_enter_hard_poweroff(void);

/* Weak SDK power hook override: returns 1 in Smart Deep Sleep, 0 in hard power-off */
uint32_t lpctmu_is_sf_keep(void);

/* ==========================================================================
 * 4. Sub-Module & Telemetry Helper APIs (Internal / Cross-Module)
 * ========================================================================== */

/* Calibrated sample in S40 earcup head frame (tranval_t @ 0x04007F6A):
 *   acc_up_g      = -ax_sensor / 2048  (+1.0g when worn upright on head)
 *   acc_fwd_g     = -ay_sensor / 2048  (+Forward along user nose)
 *   acc_right_g   = -az_sensor / 2048  (+Right / outward earcup shell normal)
 *   gyro_pitch_dps= -gz_sensor * (2000/32768) (Nod around Right axis)
 *   gyro_roll_dps = -gy_sensor * (2000/32768) (Tilt around Forward axis)
 *   gyro_yaw_dps  = -gx_sensor * (2000/32768) (Shake around Up axis)
 */
typedef struct {
    float    acc_up_g;
    float    acc_fwd_g;
    float    acc_right_g;
    float    gyro_pitch_dps;
    float    gyro_roll_dps;
    float    gyro_yaw_dps;
    uint32_t timestamp_ms;
    bool     has_gyro;
} s40_head_frame_t;

typedef enum {
    S40_IMU_MODE_OFF        = 0,
    S40_IMU_MODE_SLEEP_REG  = 1, /* PWR_MGMT0 = 0x00 (~5 uA) */
    S40_IMU_MODE_LP_ACCEL   = 2, /* 12.5 Hz LP Accel, Gyro OFF (~9.5 uA) */
    S40_IMU_MODE_WOM_WATCH  = 3, /* 12.5 Hz LP Accel + MREG1 WOM (~9.5 uA) */
    S40_IMU_MODE_LN_100HZ   = 4, /* 100 Hz 6-Axis LN FIFO */
    S40_IMU_MODE_LN_400HZ   = 5  /* 400 Hz 6-Axis LN FIFO (Double-Tap + Gestures) */
} s40_imu_hw_mode_t;

typedef enum {
    S40_DEEP_SUBMODE_NONE       = 0,
    S40_DEEP_SUBMODE_3A_P33_INT = 1, /* INT1/INT2 wired -> P33 edge wakeup */
    S40_DEEP_SUBMODE_3B_P11_I2C = 2  /* INT NC -> P11_NVRAM 2 Hz LPTMR1 I2C poll */
} s40_deep_sleep_submode_t;

/* Shared 32-byte control/telemetry mailbox at P11_NVRAM 0x00F2165C..0x00F2167B */
typedef struct {
    uint32_t magic;              /* S40_P11_WOM_MAGIC ("P11W") */
    uint8_t  submode;            /* s40_deep_sleep_submode_t */
    uint8_t  i2c_addr_7bit;      /* 0x69 */
    uint8_t  wom_status_reg;     /* 0x3B (INT_STATUS2) */
    uint8_t  armed;              /* 1 when P11 WOM watch is active */
    uint16_t poll_period_ms;     /* 500 ms (2 Hz) default */
    uint16_t code_size_bytes;    /* Resident q32s stub size at 0x1680 */
    uint32_t lrc_hz;             /* ~200,000 Hz LRC clock */
    uint32_t poll_count;         /* Incremented by P11 LPTMR1 ISR */
    uint8_t  last_int_status2;   /* Last read INT_STATUS2 value */
    uint8_t  wakeup_triggered;   /* 1 when WOM_X/Y/Z woke MSYS */
    uint8_t  consec_false_wakes; /* Anti-bag-drain counter */
    uint8_t  int_pin;            /* Discovered GPIO or 0xFF if NC */
    uint32_t entry_vector_addr;  /* P11 q32s ISR entry (0x00001680) */
    uint32_t soff_stack_top;     /* 0x00001EB0 */
} s40_p11_wom_mailbox_t;

/* Status & telemetry helpers (compatible with s40_device_state_snapshot_t.imu_status) */
bool s40_imu_is_online(void);
uint8_t s40_imu_get_whoami(void);
int s40_imu_get_detected_int_line(void); /* 0=none, 1=INT1, 2=INT2 */
uint8_t s40_imu_get_status_byte(void);
uint8_t s40_sleep_get_gestures_mask(void);
s40_deep_sleep_submode_t s40_sleep_get_deep_submode(void);
void s40_imu_apply_soff_port_protect(uint32_t gpio_config[7]);

/* ICM-42607-P driver primitives (s40_icm42607p.c) */
int s40_icm_hw_power_on_and_probe(bool preserve_latched_wom);
int s40_icm_hw_power_off_rail(void);
int s40_icm_read_reg(uint8_t reg, uint8_t *buf, uint16_t len);
int s40_icm_write_reg(uint8_t reg, const uint8_t *buf, uint16_t len);
int s40_icm_read_mreg1(uint8_t mreg_addr, uint8_t *out_val);
int s40_icm_write_mreg1(uint8_t mreg_addr, uint8_t val);
int s40_icm_configure_fifo_stream(bool high_rate_400hz);
int s40_icm_configure_lp_accel_12p5hz(void);
int s40_icm_configure_wom(uint8_t wom_threshold_mg);
int s40_icm_enter_register_sleep(void);
int s40_icm_drain_fifo_frames(s40_head_frame_t *out_frames, size_t max_frames,
                              uint32_t now_ms, size_t *out_count);
void s40_icm_transform_raw_to_head(const int16_t acc_raw[3], const int16_t gyro_raw[3],
                                   bool has_gyro, uint32_t timestamp_ms,
                                   s40_head_frame_t *out_frame);

/* 3D Head Gesture & Shell Double-Tap DSP Engine (s40_head_gestures.c) */
void s40_gestures_reset(void);
void s40_gestures_set_mask(uint8_t gestures_mask);
uint8_t s40_gestures_get_mask(void);
s40_gesture_t s40_gestures_feed_frame(const s40_head_frame_t *frame);

/* P11 (q32s) Resident WOM Overlay Controller (p11_wom_overlay.c) */
int s40_p11_wom_stage_nvram(s40_deep_sleep_submode_t submode, int detected_int_pin,
                            uint16_t poll_period_ms);
int s40_p11_wom_enter_bus_handoff(void);
int s40_p11_wom_reclaim_bus_to_msys(void);
bool s40_p11_wom_check_and_clear_wakeup(uint8_t *out_status2);
int s40_p11_wom_disarm(void);
const volatile s40_p11_wom_mailbox_t *s40_p11_wom_get_mailbox(void);

#ifdef S40_HOST_TEST
/* ==========================================================================
 * 5. Deterministic Host Simulation & Verification Hooks (S40_HOST_TEST)
 * ========================================================================== */
void s40_imu_sim_reset_all(uint8_t chip_whoami, int wired_int1_gpio, int wired_int2_gpio);
void s40_imu_sim_push_raw_sample(int16_t ax, int16_t ay, int16_t az,
                                 int16_t gx, int16_t gy, int16_t gz, bool include_gyro);
void s40_imu_sim_push_head_sample(float acc_up_g, float acc_fwd_g, float acc_right_g,
                                  float gyro_pitch_dps, float gyro_roll_dps,
                                  float gyro_yaw_dps, bool include_gyro);
void s40_imu_sim_trigger_physical_motion(float delta_x_mg, float delta_y_mg, float delta_z_mg);
uint8_t s40_imu_sim_peek_bank0_reg(uint8_t reg);
uint8_t s40_imu_sim_peek_mreg1_reg(uint8_t mreg_addr);
bool s40_imu_sim_is_pc01_high(void);
uint32_t s40_imu_sim_get_soff_protected_mask(uint8_t port_group_idx);
uint32_t s40_imu_sim_get_p11_pb_sel(void);
uint32_t s40_imu_sim_get_p11_lptmr1_prd(void);
uint32_t s40_imu_sim_get_p2m_int_set(void);
const volatile uint8_t *s40_imu_sim_get_p11_nvram_code(size_t *out_len);
bool s40_imu_sim_is_p33_edge_armed(int gpio_pin);
int s40_p11_wom_sim_step_lptmr1(uint32_t now_ms);
int s40_imu_sim_fire_p33_int_edge(uint32_t now_ms);
#endif /* S40_HOST_TEST */

#ifdef __cplusplus
}
#endif

#endif /* S40_IMU_P11_H */
