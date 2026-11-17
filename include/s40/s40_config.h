#ifndef S40_CONFIG_H
#define S40_CONFIG_H

/*
 * Clean-Slate Haylou S40 Firmware Feature & JieLi br50 SDK Overrides
 *
 * Enforces zero-RCSP, zero-SPP, zero-TWS, zero-SpatialAudio, zero-update.a,
 * VM ID 8 collision prevention, background USB-C CDC console, composite EP map,
 * and non-maskable P11 hardware watchdog reset.
 */

#include "s40/s40_board.h"

/* ==========================================================================
 * 1. Firmware Versioning & Identity
 * ========================================================================== */
#define S40_FW_VERSION_MAJOR                    1u
#define S40_FW_VERSION_MINOR                    0u
#define S40_FW_VERSION_PATCH                    0u
#define S40_FW_VERSION_U32                      ((S40_FW_VERSION_MAJOR << 16) | \
                                                 (S40_FW_VERSION_MINOR << 8)  | \
                                                 (S40_FW_VERSION_PATCH))
#define S40_FW_DEVICE_NAME                      "Haylou S40 Custom"

/* ==========================================================================
 * 2. Clean-Slate Deblobbing & Protocol Overrides
 * ========================================================================== */
#define TCFG_THIRD_PARTY_PROTOCOLS_ENABLE       0
#define THIRD_PARTY_PROTOCOLS_SEL               0
#define RCSP_MODE                               0
#define TCFG_RCSP_ENABLE                        0
#define BT_FOR_APP_EN                           0

#define TCFG_BT_SUPPORT_SPP                     0
#define TCFG_USER_TWS_ENABLE                    0
#define CONFIG_TWS_ENABLE                       0
#define TCFG_USER_BLE_ENABLE                    1
#define TCFG_USER_EDR_ENABLE                    1

/* Audio & Sensor Deblobbing Overrides */
#define TCFG_AUDIO_SPATIAL_EFFECT_ENABLE        0
#define TCFG_AUDIO_SOMATOSENSORY_ENABLE         0
#define TCFG_VIRTUAL_SURROUND_PRO_MODULE_NODE_ENABLE 0
#define TCFG_LPADC_ENABLE                       0
#define TCFG_LP_TOUCH_KEY_ENABLE                0

/*
 * CRITICAL VM ID 8 GUARD:
 * Stock SDK anc_ext/dut_mic_cmp reads VM ID 8 as a 20-byte struct, colliding
 * with EQ persistence slots. Keep ANC_DUT_MIC_CMP_GAIN_ENABLE strictly 0.
 */
#define ANC_DUT_MIC_CMP_GAIN_ENABLE             0
#define TCFG_AUDIO_ANC_ENABLE                   1

/* ==========================================================================
 * 3. PMU, Clock, Charger & Watchdog Safety Overrides
 * ========================================================================== */
#define TCFG_CLOCK_OSC_HZ                       24000000
#define TCFG_DCDC_TYPE                          7   /* PWR_DCDC18_DCDC12_DCDC09 */
#define TCFG_LOWPOWER_VDDIOM_LEVEL              7   /* 2.8 V */
#define TCFG_LOWPOWER_VDDIOW_LEVEL              6   /* 2.7 V */
#define TCFG_LOWPOWER_OSC_TYPE                  0   /* OSC_TYPE_LRC */
#define TCFG_LOWPOWER_LOWPOWER_SEL              1   /* SLEEP_EN */
#define TCFG_POWER_OFF_VOLTAGE                  3300

/* Internal charger strictly capped <= 20 mA / 4.20 V alongside PCB charger */
#define TCFG_CHARGE_ENABLE                      1
#define TCFG_CHARGE_POWERON_ENABLE              0
#define TCFG_CHARGE_FULL_V                      8   /* 4.20 V */
#define TCFG_CHARGE_FULL_MA                     0   /* CC/5 */
#define TCFG_CHARGE_MA                          20  /* <= 20 mA safety cap */
#define TCFG_CHARGE_TRICKLE_MA                  10
#define TCFG_LDOIN_PULLDOWN_EN                  1
#define TCFG_LDOIN_PULLDOWN_LEV                 3   /* 200 kOhm */
#define TCFG_LDOIN_ON_FILTER_TIME               100
#define TCFG_LDOIN_OFF_FILTER_TIME              200
#define TCFG_LDOIN_KEEP_FILTER_TIME             440
#define TCFG_LDOIN_PULLDOWN_KEEP                0

/*
 * Non-maskable P11_WDT hardware reset:
 * Setting config_asser = 0 clears bit 6 (0x40) of P11_WDT->CON (0x00F2A800),
 * routing watchdog timeouts directly to a full P11 SoC hardware reset even if
 * both q32DSP cores deadlock with interrupts disabled.
 */
#define TCFG_EXCEPTION_LOG_ENABLE               0
#define TCFG_EXCEPTION_RESET_ENABLE             1
#define S40_CONFIG_ASSER_VALUE                  0

/* ==========================================================================
 * 4. Composite USB-C Developer Gadget & Zero-Conflict Endpoint Map
 * ========================================================================== */
#define TCFG_USB_SLAVE_ENABLE                   1
#define TCFG_USB_CDC_BACKGROUND_RUN             1
#define TCFG_USB_SLAVE_CDC_ENABLE               1
#define TCFG_USB_CUSTOM_HID_ENABLE              1
#define TCFG_USB_SLAVE_HID_ENABLE               1
#define TCFG_USB_SLAVE_AUDIO_SPK_ENABLE         1
#define TCFG_USB_SLAVE_AUDIO_MIC_ENABLE         1
#define TCFG_USB_SLAVE_MSD_ENABLE               0
#define TCFG_PC_UPDATE                          0

/*
 * Zero-conflict USB hardware endpoint assignment (EP0..EP4 on br50):
 * - EP1 IN/OUT: CDC ACM background serial log & interactive CLI
 * - EP2 IN:     Standard HID Consumer media keys
 * - EP3 IN/OUT: UAC 1.0 lossless USB-C Speaker + Voice Mic
 * - EP4 IN/OUT: Custom Vendor HID (0xFF02) DFU escape & crash readout
 */
#define CDC_INTR_EP_ENABLE                      0
#define CDC_DATA_EP_IN                          1
#define CDC_DATA_EP_OUT                         1
#define HID_EP_IN                               2
#define SPK_ISO_EP_OUT                          3
#define MIC_ISO_EP_IN                           3
#define CUSTOM_HID_EP_IN                        4
#define CUSTOM_HID_EP_OUT                       4

/* ==========================================================================
 * 5. Deblobbed Dual-Bank OTA & Tentative Boot Guard Timings
 * ========================================================================== */
#define TCFG_DUAL_BANK_ENABLE                   1
#define S40_OTA_TENTATIVE_TIMEOUT_MS            15000u  /* 15 s confirm window */
#define S40_IMU_POLL_INTERVAL_MS                20u     /* 50 Hz FIFO tick */
#define S40_BATTERY_POLL_INTERVAL_MS            1000u   /* 1 Hz ADC sample */

#endif /* S40_CONFIG_H */
