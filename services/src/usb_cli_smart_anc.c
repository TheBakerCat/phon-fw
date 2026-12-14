/*
 * Phon S40 Firmware — Smart ANC USB-C CLI Commands
 *
 * Handles `anc smart ...`, `anc hum ...`, and `anc fit ...` commands.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/services/smart_anc.h"
#include "phon/services/anc_mgr.h"
#include "phon/hal/types.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool arg_is(const char *s, const char *lit)
{
    return (s != NULL) && (strcmp(s, lit) == 0);
}

static bool parse_u32_token(const char **p, unsigned *out)
{
    if (p == NULL || *p == NULL || out == NULL) { return false; }
    const char *s = *p;
    while (*s == ' ') { s++; }
    if (*s < '0' || *s > '9') { return false; }
    unsigned val = 0u;
    while (*s >= '0' && *s <= '9') {
        const unsigned digit = (unsigned)(*s - '0');
        if (val > 100000u) { return false; }
        val = val * 10u + digit;
        s++;
    }
    if (*s != '\0' && *s != ' ') { return false; }
    *out = val;
    *p = s;
    return true;
}

static bool match_prefix(const char *s, const char *pfx, const char **rest)
{
    const size_t n = strlen(pfx);
    if (s == NULL || strncmp(s, pfx, n) != 0) { return false; }
    *rest = s + n;
    return true;
}

static int handle_fit(const char *arg, char *resp, size_t max)
{
    phon_fit_calib_status_t st;
    int rc = PHON_OK;
    phon_fit_calib_get_status(&st);

    if (arg == NULL || *arg == '\0') {
        rc = phon_fit_calib_cmd(PHON_FIT_CMD_GET_STATUS, st.comp_enabled, st.max_boost_db_x10, &st);
    } else if (arg_is(arg, "ref")) {
        rc = phon_fit_calib_cmd(PHON_FIT_CMD_CAPTURE_REF, st.comp_enabled, st.max_boost_db_x10, &st);
    } else if (arg_is(arg, "check")) {
        rc = phon_fit_calib_cmd(PHON_FIT_CMD_RUN_CHECK, st.comp_enabled, st.max_boost_db_x10, &st);
    } else if (arg_is(arg, "reset")) {
        rc = phon_fit_calib_cmd(PHON_FIT_CMD_RESET_REF, st.comp_enabled, st.max_boost_db_x10, &st);
    } else if (arg_is(arg, "comp on") || arg_is(arg, "comp off")) {
        rc = phon_fit_calib_cmd(PHON_FIT_CMD_SET_COMP_CFG, arg_is(arg, "comp on"), st.max_boost_db_x10, &st);
    } else {
        (void)snprintf(resp, max, "ERR: anc fit [ref|check|reset|comp on|comp off]\n");
        return PHON_ERR_ARG;
    }

    (void)snprintf(resp, max,
                   "FIT state=%u ref=%u comp=%u max=%u.%udB seal=%u%%/%u%% leak=%d/%d(x10) eq=%u/%u rc=%d\n",
                   (unsigned)st.fit_state, (unsigned)st.ref_valid, (unsigned)st.comp_enabled,
                   (unsigned)(st.max_boost_db_x10 / 10u), (unsigned)(st.max_boost_db_x10 % 10u),
                   (unsigned)st.seal_l_pct, (unsigned)st.seal_r_pct,
                   (int)st.leak_l_db_x10, (int)st.leak_r_db_x10,
                   (unsigned)st.comp_l_db_x10, (unsigned)st.comp_r_db_x10, rc);
    return rc;
}

static int handle_hum(const char *arg, char *resp, size_t max)
{
    phon_smart_anc_cfg_t cfg;
    phon_smart_anc_get_cfg(&cfg);
    int rc = PHON_OK;

    if (arg != NULL && *arg != '\0') {
        if (arg_is(arg, "on"))       { cfg.hum_en = 1u; rc = phon_smart_anc_set_cfg(&cfg); }
        else if (arg_is(arg, "off")) { cfg.hum_en = 0u; rc = phon_smart_anc_set_cfg(&cfg); }
        else {
            (void)snprintf(resp, max, "ERR: anc hum [on|off]\n");
            return PHON_ERR_ARG;
        }
    }
    phon_smart_anc_telem_t t;
    phon_smart_anc_get_telem(&t);
    (void)snprintf(resp, max,
                   "HUM en=%u active=%u freq=%uHz prom=%u.%udB iv=%ums max=%u.%udB q=%u.%u rc=%d\n",
                   (unsigned)cfg.hum_en, (unsigned)((t.state_flags & PHON_SMART_FLAG_HUM_ACTIVE) != 0u),
                   (unsigned)t.hum_freq_hz,
                   (unsigned)(t.hum_prominence_db_x10 / 10u), (unsigned)(t.hum_prominence_db_x10 % 10u),
                   (unsigned)cfg.hum_interval_ms,
                   (unsigned)(cfg.hum_max_boost_db_x10 / 10u), (unsigned)(cfg.hum_max_boost_db_x10 % 10u),
                   (unsigned)(cfg.hum_q_x10 / 10u), (unsigned)(cfg.hum_q_x10 % 10u), rc);
    return rc;
}

static int handle_smart(const char *arg, char *resp, size_t max)
{
    phon_smart_anc_cfg_t cfg;
    phon_smart_anc_get_cfg(&cfg);
    int rc = PHON_OK;

    if (arg != NULL && *arg != '\0') {
        const char *rest = NULL;
        unsigned a = 0u, b = 0u;
        if (arg_is(arg, "qr auto"))          { cfg.quiet_room_mode = PHON_QR_AUTO; }
        else if (arg_is(arg, "qr deep"))     { cfg.quiet_room_mode = PHON_QR_DEEP; }
        else if (arg_is(arg, "qr balanced")) { cfg.quiet_room_mode = PHON_QR_BALANCED; }
        else if (arg_is(arg, "qr quiet"))    { cfg.quiet_room_mode = PHON_QR_QUIET_ROOM; }
        else if (match_prefix(arg, "qr geek ", &rest) &&
                 parse_u32_token(&rest, &a) && parse_u32_token(&rest, &b) &&
                 a <= 100u && b <= 100u) {
            cfg.quiet_room_mode = PHON_QR_MANUAL_GEEK;
            cfg.manual_ff_q14 = (uint16_t)((a * 16384u) / 100u);
            cfg.manual_fb_q14 = (uint16_t)((b * 16384u) / 100u);
        }
        else if (arg_is(arg, "wind off"))    { cfg.wind_mode = PHON_WIND_OFF; }
        else if (arg_is(arg, "wind auto"))   { cfg.wind_mode = PHON_WIND_AUTO; }
        else if (arg_is(arg, "wind cut"))    { cfg.wind_mode = PHON_WIND_MANUAL_CUT; }
        else if (arg_is(arg, "hood off"))    { cfg.hood_mode = PHON_HOOD_OFF; }
        else if (arg_is(arg, "hood auto"))   { cfg.hood_mode = PHON_HOOD_AUTO; }
        else if (arg_is(arg, "hood on"))     { cfg.hood_mode = PHON_HOOD_ON; }
        else if (arg_is(arg, "shock on"))    { cfg.anti_shock_en = 1u; }
        else if (arg_is(arg, "shock off"))   { cfg.anti_shock_en = 0u; }
        else if (arg_is(arg, "speak on"))    { cfg.speak_to_chat_en = 1u; }
        else if (arg_is(arg, "speak off"))   { cfg.speak_to_chat_en = 0u; }
        else if (arg_is(arg, "trans natural")) { cfg.trans_profile = PHON_TRANS_NATURAL; }
        else if (arg_is(arg, "trans voice"))   { cfg.trans_profile = PHON_TRANS_VOICE_BOOST; }
        else if (match_prefix(arg, "trans custom ", &rest) &&
                 parse_u32_token(&rest, &a) && a <= 150u) {
            cfg.trans_profile = PHON_TRANS_CUSTOM_GAIN;
            cfg.trans_gain_q14 = (uint16_t)((a * 16384u) / 100u);
        } else {
            (void)snprintf(resp, max,
                           "ERR: anc smart [qr <auto|deep|balanced|quiet|geek ff fb>|wind <off|auto|cut>|"
                           "hood <off|auto|on>|shock <on|off>|speak <on|off>|trans <natural|voice|custom pct>]\n");
            return PHON_ERR_ARG;
        }
        rc = phon_smart_anc_set_cfg(&cfg);
    }

    phon_smart_anc_telem_t t;
    phon_smart_anc_get_telem(&t);
    (void)snprintf(resp, max,
                   "SMART mode=%u qr=%u wind=%u(%u%%) hood=%u(%u%%) shock=%u hum=%u(%uHz) "
                   "trans=%u speak=%u ff=%u fb=%u lf=%ddB hf=%ddB flags=0x%02x dma=%u rc=%d\n",
                   (unsigned)phon_anc_get_mode(), (unsigned)cfg.quiet_room_mode,
                   (unsigned)cfg.wind_mode, (unsigned)t.wind_level_pct,
                   (unsigned)cfg.hood_mode, (unsigned)t.hood_level_pct,
                   (unsigned)cfg.anti_shock_en, (unsigned)cfg.hum_en, (unsigned)t.hum_freq_hz,
                   (unsigned)cfg.trans_profile, (unsigned)cfg.speak_to_chat_en,
                   (unsigned)t.eff_ff_q14, (unsigned)t.eff_fb_q14,
                   (int)t.ambient_lf_db, (int)t.ambient_hf_db,
                   (unsigned)t.state_flags, (unsigned)t.dma_frames, rc);
    return rc;
}

bool phon_usb_smart_anc_cmd(const char *cmd, char *resp_buf, size_t resp_max, int *out_rc)
{
    if (cmd == NULL || resp_buf == NULL || out_rc == NULL) { return false; }
    if (strncmp(cmd, "anc smart", 9u) == 0 && (cmd[9] == '\0' || cmd[9] == ' ')) {
        const char *arg = (cmd[9] == ' ') ? &cmd[10] : "";
        while (*arg == ' ') { arg++; }
        *out_rc = handle_smart(arg, resp_buf, resp_max);
        return true;
    }
    if (strncmp(cmd, "anc hum", 7u) == 0 && (cmd[7] == '\0' || cmd[7] == ' ')) {
        const char *arg = (cmd[7] == ' ') ? &cmd[8] : "";
        while (*arg == ' ') { arg++; }
        *out_rc = handle_hum(arg, resp_buf, resp_max);
        return true;
    }
    if (strncmp(cmd, "anc fit", 7u) == 0 && (cmd[7] == '\0' || cmd[7] == ' ')) {
        const char *arg = (cmd[7] == ' ') ? &cmd[8] : "";
        while (*arg == ' ') { arg++; }
        *out_rc = handle_fit(arg, resp_buf, resp_max);
        return true;
    }
    return false;
}
