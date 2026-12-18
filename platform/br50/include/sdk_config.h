#ifndef SDK_CONFIG_H
#define SDK_CONFIG_H

/*
 * Clean-Slate JieLi br50 SDK Configuration Header for Phon S40 (JL7083F6)
 * Pure preprocessor constants (zero <stdbool.h> include) so SDK C/ASM sources
 * compile cleanly with zero TWS, zero RCSP, zero SPP, and differential DAC.
 */

#define TCFG_CLOCK_OSC_HZ                       24000000
#define TCFG_LOWPOWER_OSC_TYPE                  0   /* OSC_TYPE_LRC */
#define TCFG_LOWPOWER_POWER_SEL                 PWR_DCDC15
#define TCFG_DCDC_TYPE                          6   /* PWR_DCDC18_DCDC12 (S40 has no DCDC09 inductor; DVDD shorted to DVDD2) */
#define TCFG_LOWPOWER_VDDIOM_LEVEL              7   /* 2.8 V */
#define TCFG_LOWPOWER_VDDIOW_LEVEL              6   /* 2.7 V */
#define TCFG_LOWPOWER_VDDIO_KEEP                1
#define TCFG_LOWPOWER_LOWPOWER_SEL              1   /* SLEEP_EN / pdown; USB protected by phon_usb_lp_target */
#define TCFG_AUTO_POWERON_ENABLE                1

#define TCFG_CHARGESTORE_ENABLE                 0
#define TCFG_TEST_BOX_ENABLE                    0
#define TCFG_ANC_BOX_ENABLE                     0

/* Phon S40 uses an external battery charger IC (PC04 status); internal VPWR/LDOIN is NC */
#define TCFG_CHARGE_ENABLE                      0
#define TCFG_CHARGE_POWERON_ENABLE              0
#define TCFG_CHARGE_OFF_POWERON_EN              0
#define TCFG_CHARGE_NVDC_EN                     0
#define TCFG_CHARGE_CALIBRATION_ENABLE          0
#define TCFG_CHARGE_FULL_V                      8   /* 4.20 V */
#define TCFG_CHARGE_FULL_MA                     0   /* CC/5 */
#define TCFG_CHARGE_MA                          20  /* <= 20 mA hard ceiling */
#define TCFG_CHARGE_TRICKLE_MA                  10
#define TCFG_LDOIN_PULLDOWN_EN                  1
#define TCFG_LDOIN_PULLDOWN_LEV                 3   /* 200 kOhm */
#define TCFG_LDOIN_PULLDOWN_KEEP                0
#define TCFG_LDOIN_ON_FILTER_TIME               100
#define TCFG_LDOIN_OFF_FILTER_TIME              200
#define TCFG_LDOIN_KEEP_FILTER_TIME             440

#define TCFG_SYS_LVD_EN                         1
#define TCFG_POWER_OFF_VOLTAGE                  3300
#define TCFG_POWER_WARN_VOLTAGE                 3400
#define TCFG_BATTERY_CURVE_ENABLE               1

#ifndef PHON_ENABLE_BT
#define PHON_ENABLE_BT                          1
#endif
#ifndef PHON_ENABLE_AUDIO_CODECS
#define PHON_ENABLE_AUDIO_CODECS                1
#endif
#ifndef PHON_ENABLE_ANC
#define PHON_ENABLE_ANC                         1
#endif

#define TCFG_THIRD_PARTY_PROTOCOLS_ENABLE       0
#define THIRD_PARTY_PROTOCOLS_SEL               0
#define RCSP_MODE                               0
#define TCFG_RCSP_ENABLE                        0
#define BT_FOR_APP_EN                           0
#define TCFG_BT_SUPPORT_SPP                     0
#define TCFG_USER_TWS_ENABLE                    0
#define CONFIG_TWS_ENABLE                       0
#define TCFG_USER_BLE_ENABLE                    PHON_ENABLE_BT
#define TCFG_USER_EDR_ENABLE                    PHON_ENABLE_BT

#define TCFG_AUDIO_DAC_MODE                     1   /* DAC_MODE_DIFF (differential) */
#define TCFG_AUDIO_SPATIAL_EFFECT_ENABLE        0
#define TCFG_AUDIO_SOMATOSENSORY_ENABLE         0
#define ANC_DUT_MIC_CMP_GAIN_ENABLE             0
#define TCFG_AUDIO_ANC_ENABLE                   PHON_ENABLE_ANC
#define TCFG_LPADC_ENABLE                       0
#define TCFG_LP_TOUCH_KEY_ENABLE                0

#define TCFG_EXCEPTION_LOG_ENABLE               0
#define TCFG_EXCEPTION_RESET_ENABLE             1
#define TCFG_DEBUG_UART_ENABLE                  0
#define TCFG_DEBUG_DLOG_ENABLE                  0
#define TCFG_CONFIG_DEBUG_RECORD_ENABLE         0
#define TCFG_CFG_TOOL_ENABLE                    0
#define CONFIG_FLASH_SIZE                       0x200000
#define TCFG_VM_SIZE                            32

/* Real Composite USB-C Device Stack: UAC 1.0 Speaker (EP3) + CDC ACM (EP1/2) + Custom HID (EP4) */
#define FUSB_MODE                               1
#define TCFG_PC_ENABLE                          1
#define TCFG_USB_SLAVE_ENABLE                   1
#define TCFG_USB_CDC_BACKGROUND_RUN             1
#define TCFG_USB_SLAVE_CDC_ENABLE               1
#define TCFG_USB_CUSTOM_HID_ENABLE              PHON_ENABLE_AUDIO_CODECS
#define TCFG_USB_SLAVE_HID_ENABLE               0
#define TCFG_USB_SLAVE_AUDIO_SPK_ENABLE         PHON_ENABLE_AUDIO_CODECS
#define TCFG_USB_SLAVE_AUDIO_MIC_ENABLE         0
#define TCFG_USB_SLAVE_MSD_ENABLE               0
#define TCFG_USB_HOST_ENABLE                    0
#define TCFG_UDISK_ENABLE                       0
#define TCFG_PC_UPDATE                          0
#define USB_MALLOC_ENABLE                       1
#define USB_EP_PROTECT                          1   /* 1024 B ISO DMA buffer for 24-bit 48/96 kHz */
#define USB_AUDIO_VERSION                       0x10
#define UAC_24BIT_IN_4BYTE                      0   /* 3-byte packed 24-bit (Windows + macOS + Linux) */
#define SPK_AUDIO_RATE_NUM                      3   /* 44.1 / 48 / 96 kHz */
#define SPK_AUDIO_RES                           16
#define SPK_AUDIO_RES_2                         24
#define SPK_CHANNEL                             2

#define CDC_INTR_EP_ENABLE                      1
#define CDC_INTR_EP_IN                          2
#define CDC_DATA_EP_IN                          1
#define CDC_DATA_EP_OUT                         1
#define HID_EP_IN                               3
#define SPK_ISO_EP_OUT                          3
#define MIC_ISO_EP_IN                           3
#define CUSTOM_HID_EP_IN                        4
#define CUSTOM_HID_EP_OUT                       4

#define TCFG_ADKEY_ENABLE                       0   /* Handled by bsp/src/adkey.c; PB01 wake stays on port0 */
#define TCFG_IOKEY_ENABLE                       0
#define TCFG_IRKEY_ENABLE                       0
#define TCFG_TOUCH_KEY_ENABLE                   0
#define TCFG_CTMU_TOUCH_KEY_ENABLE              0
#define TCFG_PWMLED_ENABLE                      0
#define TCFG_SD0_ENABLE                         0
#define TCFG_GSENSOR_ENABLE                     0
#define TCFG_HRSENSOR_ENABLE                    0
#define TCFG_IMUSENSOR_ENABLE                   0
#define TCFG_DUAL_BANK_ENABLE                   1

#endif /* SDK_CONFIG_H */
