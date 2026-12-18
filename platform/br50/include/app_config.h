#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "sdk_config.h"
#include "board_config.h"

#define CONFIG_DEBUG_ENABLE                 0
#define CONFIG_DEBUG_LITE_ENABLE            0
#define LIB_DEBUG                           0
#define CONFIG_DEBUG_LIB(x)                 0

#define TCFG_USER_BT_CLASSIC_ENABLE         PHON_ENABLE_BT
#define TCFG_APP_BT_EN                      PHON_ENABLE_BT
#define TCFG_BT_BACKGROUND_ENABLE           0
#define TCFG_BT_DUAL_CONN_ENABLE            PHON_ENABLE_BT
#define TCFG_BT_SUPPORT_CONN_NUM            2
#define TCFG_BT_SUPPORT_A2DP                PHON_ENABLE_BT
#define TCFG_BT_SUPPORT_HFP                 PHON_ENABLE_BT
#define TCFG_BT_SUPPORT_AAC                 PHON_ENABLE_AUDIO_CODECS
#define TCFG_BT_SUPPORT_LDAC                PHON_ENABLE_AUDIO_CODECS
#define TCFG_PLC_NODE_ENABLE                PHON_ENABLE_AUDIO_CODECS
#define LE_AUDIO_STREAM_ENABLE              PHON_ENABLE_BT

#ifndef FUSB_MODE
#define FUSB_MODE                           1
#endif

#ifndef __LD__
#include "usb_std_class_def.h"
extern const int CONFIG_AES_CCM_FOR_EDR_ENABLE;
#endif

#endif /* APP_CONFIG_H */
