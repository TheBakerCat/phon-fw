#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "sdk_config.h"
#include "board_config.h"

#define CONFIG_DEBUG_ENABLE                 0
#define CONFIG_DEBUG_LITE_ENABLE            0
#define LIB_DEBUG                           0
#define CONFIG_DEBUG_LIB(x)                 0

#define TCFG_USER_BT_CLASSIC_ENABLE         1
#define TCFG_APP_BT_EN                      1
#define TCFG_BT_BACKGROUND_ENABLE           0
#define TCFG_BT_DUAL_CONN_ENABLE            1
#define TCFG_BT_SUPPORT_CONN_NUM            2
#define TCFG_BT_SUPPORT_A2DP                1
#define TCFG_BT_SUPPORT_HFP                 1
#define TCFG_BT_SUPPORT_AAC                 1
#define TCFG_BT_SUPPORT_LDAC                1
#define TCFG_PLC_NODE_ENABLE                1
#define LE_AUDIO_STREAM_ENABLE              1

#ifndef FUSB_MODE
#define FUSB_MODE                           1
#endif

#ifndef __LD__
#include "usb_std_class_def.h"
extern const int CONFIG_AES_CCM_FOR_EDR_ENABLE;
#endif

#endif /* APP_CONFIG_H */
