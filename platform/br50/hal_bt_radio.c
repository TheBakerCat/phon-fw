/*
 * JL7083F6 (br50) Real On-Air Bluetooth 5.4 Radio HAL
 *
 * Brings up btctrler + btstack (Classic Dual-Conn A2DP LDAC/AAC/SBC + HFP +
 * Inquiry/Page Scan + SSP auto-confirm) and coordinates LE Unicast / Auracast.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "phon/proto/gatt_wire.h"
#include "phon/board/active_board.h"
#include "phon/board/descriptor.h"
#include "phon/hal/types.h"
#include "phon/hal/bt_radio.h"
#include "phon/hal/pm.h"
#include "phon/hal/usb.h"

#include "app_config.h"
#include "a2dp_player.h"
#include "ble_advertising.h"
#include "lea_audio.h"
#include "system/includes.h"
#include "syscfg_id.h"
#include "btctrler/btctrler_task.h"
#include "btctrler/classic/hci_lmp.h"
#include "btstack/a2dp_media_codec.h"
#include "btstack/avctp_user.h"
#include "btstack/bluetooth.h"
#include "btstack/btstack_task.h"
#include "btstack/le/ble_api.h"

#define PHON_SYS_BT_EVT_CON_STATUS  (('C' << 24) | ('O' << 16) | ('N' << 8) | 0)
#define PHON_SYS_BT_EVT_HCI_STATUS  (('H' << 24) | ('C' << 16) | ('I' << 8) | 0)
#define PHON_HCI_AUTH_FAILURE       0x05u
#define PHON_HCI_PIN_OR_KEY_MISSING 0x06u

extern void phon_br50_bt_cfg_anchor(void);
extern void phon_log(const char *fmt, ...);
extern void phon_br50_ble_bind_callbacks(phon_hal_gatt_cmd_cb_t cmd_cb,
                                        phon_hal_gatt_ota_cb_t ota_cb,
                                        phon_hal_bat_pct_cb_t bat_cb);
extern int phon_br50_ble_start_stack(uint8_t address[6]);
extern void phon_br50_ble_mark_adv_dirty(void);
extern void phon_boot_diag_stage(uint8_t stage, const char *label);
extern int phon_br50_p11_schedule_findmy_wake(bool enabled, uint16_t wake_interval_s, uint8_t burst_s);
extern bool phon_br50_p11_was_findmy_wake(void);

extern void bt_pll_para(u32 osc, u32 sys, u8 low_power, u8 xosc);
extern int bt_fre_offset_storage_init(void) __attribute__((weak));
extern void bt_set_support_msbc_flag(bool en) __attribute__((weak));
extern void bt_set_support_aac_flag(bool en) __attribute__((weak));
extern void bt_set_aac_bitrate(u32 bitrate) __attribute__((weak));
extern void bt_set_support_ldac_flag(bool en) __attribute__((weak));
extern void bt_set_a2dp_ldac_sampling_freq(u8 mask) __attribute__((weak));
extern void bt_set_user_ctrl_conn_num(u8 num) __attribute__((weak));
extern void set_lmp_support_dual_con(u8 en) __attribute__((weak));
extern void bt_set_auto_conn_device_num(u8 num) __attribute__((weak));
extern void bt_set_simple_pair_param(u8 io_cap, u8 oob_data, u8 mitm) __attribute__((weak));
extern void bt_set_sbc_cap_bitpool(u8 pool) __attribute__((weak));
extern void set_bt_enhanced_power_control(u8 en) __attribute__((weak));
extern void get_random_number(u8 *ptr, u8 len);
extern void bt_make_ble_address(u8 *ble_address, u8 *edr_address);

static u8 g_phon_edr_mac[6] = {0x02u, PHON_ACTIVE_MAC_PREFIX_0, PHON_ACTIVE_MAC_PREFIX_1, PHON_ACTIVE_MAC_PREFIX_2, 0x00u, 0x01u};
static u8 g_phon_ble_mac[6] = {0xC2u, PHON_ACTIVE_MAC_PREFIX_0, PHON_ACTIVE_MAC_PREFIX_1, PHON_ACTIVE_MAC_PREFIX_2, 0x00u, 0x01u};
static u8 g_phon_lea_mac[6] = {0xC6u, PHON_ACTIVE_MAC_PREFIX_0, PHON_ACTIVE_MAC_PREFIX_1, PHON_ACTIVE_MAC_PREFIX_2, 0x00u, 0x01u};
static char g_phon_dev_name[PHON_DEVICE_NAME_MAX_BYTES + 1u] = PHON_ACTIVE_BT_NAME_CLASSIC;
static const struct lp_ws_t k_phon_lp_winsize = {400u, 400u, 400u, 400u, 1u};

const u8 *bt_get_mac_addr(void)     { return g_phon_edr_mac; }
void bt_update_mac_addr(u8 *addr)   { if (addr != NULL) { memcpy(g_phon_edr_mac, addr, 6u); } }
const u8 *phon_br50_bt_get_lea_mac(void) { return g_phon_lea_mac; }
const char *bt_get_local_name(void) { return g_phon_dev_name; }
const char *bt_get_pin_code(void)   { return "0000"; }

const char *phon_hal_bt_get_device_name(void)
{
    return g_phon_dev_name;
}

static phon_hal_bt_event_cb_t g_bt_evt_cb = NULL;
static phon_hal_bat_pct_cb_t  g_bt_bat_cb = NULL;
static volatile uint32_t g_pairing_status;

/* D1: Dual-Mode Multipoint (1T2) Host Registry + Auto-Reconnect State */
static DEFINE_SPINLOCK(g_mp_lock);
static bool                       g_mp_enabled     = true;
static phon_bt_multipoint_policy_t g_mp_policy      = PHON_BT_MP_POLICY_CALL_PRIO;
static uint8_t                    g_mp_active_slot = 0xFFu;
static phon_bt_host_info_t         g_mp_hosts[PHON_BT_MAX_HOSTS];
static bool                       g_mp_slot_valid[PHON_BT_MAX_HOSTS];
static uint8_t                    g_mp_preempted_mac[6];
static bool                       g_mp_preempted_valid;
static bool                       g_bt_classic_ready;
bool phon_br50_bt_is_ready(void)         { return g_bt_classic_ready; }
static bool                       g_fp_keep_classic_discoverable;
static bool                       g_findmy_fast_burst;
static volatile bool              g_classic_suppressed_for_lea;

extern bool phon_br50_lea_is_disconnecting(void) __attribute__((weak));

#define PHON_RECONN_ATTEMPT_MS      1200u
#define PHON_RECONN_GAP_MS           250u
#define PHON_RECONN_SECOND_DELAY_MS  200u
#define PHON_RECONN_BUDGET_MS       8000u

static uint8_t                    g_last_classic_macs[PHON_BT_MAX_HOSTS][6];
static uint8_t                    g_last_classic_count;
static uint8_t                    g_reconn_queue[PHON_BT_MAX_HOSTS][6];
static volatile uint8_t           g_reconn_count;
static volatile bool              g_reconn_paging;
static volatile bool              g_reconn_start_req;
static uint32_t                   g_reconn_due_ms;
static uint32_t                   g_reconn_deadline_ms;

static bool phon_mp_mac_valid(const uint8_t mac[6])
{
    if (mac == NULL) { return false; }
    uint8_t or_acc = 0u, and_acc = 0xFFu;
    for (unsigned i = 0u; i < 6u; ++i) {
        or_acc |= mac[i];
        and_acc &= mac[i];
    }
    return (or_acc != 0u) && (and_acc != 0xFFu);
}

/* le_audio_profile.a(ascs_server_packet_handler @ 0x406b9e6) inserts a virtual
 * user_conn slot with b[dev+0x0f] |= 0x20 for LE Audio ACLs. Exclude it from
 * Classic Multipoint so one phone never multiplies into 2 multipoint devices. */
static bool phon_bt_dev_is_lea_virtual(const void *dev)
{
    if (dev == NULL) { return true; }
    return ((((const uint8_t *)dev)[0x0fu] & 0x20u) != 0u);
}

static uint8_t phon_bt_count_classic_devs(void)
{
    void *devs[PHON_BT_MAX_HOSTS + 1u] = {NULL, NULL, NULL};
    int n = btstack_get_conn_devices(devs, (int)(PHON_BT_MAX_HOSTS + 1u));
    if (n <= 0) { return 0u; }
    uint8_t cnt = 0u;
    for (int i = 0; i < n; ++i) {
        if (!phon_bt_dev_is_lea_virtual(devs[i])) {
            const u8 *mac = btstack_get_device_mac_addr(devs[i]);
            if (phon_mp_mac_valid(mac)) { ++cnt; }
        }
    }
    return (cnt > PHON_BT_MAX_HOSTS) ? PHON_BT_MAX_HOSTS : cnt;
}

static int phon_mp_find_slot(const uint8_t mac[6])
{
    if (!phon_mp_mac_valid(mac)) { return -1; }
    for (int i = 0; i < (int)PHON_BT_MAX_HOSTS; ++i) {
        if (g_mp_slot_valid[i] && memcmp(g_mp_hosts[i].mac, mac, 6u) == 0) {
            return i;
        }
    }
    return -1;
}

static int phon_mp_upsert_slot(const uint8_t mac[6])
{
    if (!phon_mp_mac_valid(mac)) { return -1; }
    int slot = phon_mp_find_slot(mac);
    if (slot >= 0) { return slot; }
    for (int i = 0; i < (int)PHON_BT_MAX_HOSTS; ++i) {
        if (!g_mp_slot_valid[i]) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        for (int i = 0; i < (int)PHON_BT_MAX_HOSTS; ++i) {
            if ((g_mp_hosts[i].flags & PHON_BT_HOST_FLAG_CONNECTED) == 0u) {
                slot = i;
                break;
            }
        }
    }
    if (slot < 0) { slot = 0; }
    memset(&g_mp_hosts[slot], 0, sizeof(g_mp_hosts[slot]));
    memcpy(g_mp_hosts[slot].mac, mac, 6u);
    g_mp_slot_valid[slot] = true;
    return slot;
}

static void phon_mp_set_active_slot_internal(uint8_t slot)
{
    for (uint8_t i = 0u; i < PHON_BT_MAX_HOSTS; ++i) {
        g_mp_hosts[i].flags &= (uint8_t)~PHON_BT_HOST_FLAG_ACTIVE_SRC;
    }
    if (slot < PHON_BT_MAX_HOSTS && g_mp_slot_valid[slot] &&
        (g_mp_hosts[slot].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u) {
        g_mp_hosts[slot].flags |= PHON_BT_HOST_FLAG_ACTIVE_SRC;
        g_mp_active_slot = slot;
    } else {
        g_mp_active_slot = 0xFFu;
    }
}

static void phon_mp_on_remote_name(const uint8_t mac[6], const char *name)
{
    if (!phon_mp_mac_valid(mac) || name == NULL || name[0] == '\0') { return; }
    spin_lock(&g_mp_lock);
    const int slot = phon_mp_find_slot(mac);
    if (slot >= 0) {
        memset(g_mp_hosts[slot].name, 0, sizeof(g_mp_hosts[slot].name));
        size_t n = 0u;
        while (n + 1u < sizeof(g_mp_hosts[slot].name) && name[n] != '\0') {
            g_mp_hosts[slot].name[n] = name[n];
            ++n;
        }
    }
    spin_unlock(&g_mp_lock);
}

static void phon_mp_clear_slot_and_compact_locked(uint8_t slot, uint8_t out_unmute_mac[6], bool *out_do_unmute)
{
    if (out_do_unmute != NULL) { *out_do_unmute = false; }
    if (slot >= PHON_BT_MAX_HOSTS) {
        return;
    }
    const bool was_active = (g_mp_active_slot == slot);
    g_mp_slot_valid[slot] = false;
    memset(&g_mp_hosts[slot], 0, sizeof(g_mp_hosts[slot]));

    /* Compact valid entries into 0..count-1 so logical slot indices stay 1:1 with get_hosts(). */
    uint8_t write_idx = 0u;
    uint8_t new_active = 0xFFu;
    for (uint8_t i = 0u; i < PHON_BT_MAX_HOSTS; ++i) {
        if (!g_mp_slot_valid[i]) {
            continue;
        }
        if (write_idx != i) {
            g_mp_hosts[write_idx] = g_mp_hosts[i];
            g_mp_slot_valid[write_idx] = true;
            g_mp_slot_valid[i] = false;
            memset(&g_mp_hosts[i], 0, sizeof(g_mp_hosts[i]));
        }
        if (!was_active && g_mp_active_slot == i &&
            (g_mp_hosts[write_idx].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u) {
            new_active = write_idx;
        }
        ++write_idx;
    }
    if (new_active == 0xFFu) {
        for (uint8_t i = 0u; i < write_idx; ++i) {
            if ((g_mp_hosts[i].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u) {
                new_active = i;
                break;
            }
        }
    }
    phon_mp_set_active_slot_internal(new_active);
    if (was_active && new_active < PHON_BT_MAX_HOSTS && out_unmute_mac != NULL && out_do_unmute != NULL) {
        memcpy(out_unmute_mac, g_mp_hosts[new_active].mac, 6u);
        *out_do_unmute = true;
    }
}

static void phon_mp_clear_slot_and_compact(uint8_t slot)
{
    uint8_t unmute_mac[6];
    bool do_unmute = false;
    spin_lock(&g_mp_lock);
    phon_mp_clear_slot_and_compact_locked(slot, unmute_mac, &do_unmute);
    spin_unlock(&g_mp_lock);
    if (do_unmute) {
        (void)a2dp_media_unmute(unmute_mac);
    }
}

static bool phon_mp_other_slot_has_flag(int slot, uint8_t flag_mask)
{
    for (int i = 0; i < (int)PHON_BT_MAX_HOSTS; ++i) {
        if (i != slot && g_mp_slot_valid[i] &&
            (g_mp_hosts[i].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u &&
            (g_mp_hosts[i].flags & flag_mask) != 0u) {
            return true;
        }
    }
    return false;
}

void phon_br50_bt_emit_event(phon_bt_event_id_t event, uint32_t value)
{
    if (g_bt_evt_cb != NULL) { g_bt_evt_cb(event, value); }
}

void phon_br50_bt_note_hci_status(bool le, uint8_t event, uint16_t status)
{
    const uint32_t sample = ((uint32_t)le << 24u) | ((uint32_t)event << 16u) | status;
    asm volatile("" ::: "memory");
    g_pairing_status = sample;
    asm volatile("" ::: "memory");
}

void phon_br50_bt_drain_muted_a2dp_peers(const uint8_t *active_peer)
{
    uint8_t bg_macs[PHON_BT_MAX_HOSTS][6];
    uint8_t bg_cnt = 0u;

    spin_lock(&g_mp_lock);
    for (int i = 0; i < (int)PHON_BT_MAX_HOSTS; ++i) {
        if (!g_mp_slot_valid[i] ||
            (g_mp_hosts[i].flags & PHON_BT_HOST_FLAG_CONNECTED) == 0u) {
            continue;
        }
        if (active_peer != NULL && memcmp(g_mp_hosts[i].mac, active_peer, 6u) == 0) {
            continue;
        }
        memcpy(bg_macs[bg_cnt++], g_mp_hosts[i].mac, 6u);
    }
    spin_unlock(&g_mp_lock);

    for (uint8_t i = 0u; i < bg_cnt; ++i) {
        void *dev = btstack_get_conn_device(bg_macs[i]);
        if (dev == NULL) {
            continue;
        }
        /* BR50 a2dp_media_mute() clears LMP A2DP RX packets once without dropping
         * subsequent packets in lmp_a2dp RX; re-invoking it periodically for any muted
         * background peer (or non-active peer still in BT_MUSIC_STATUS_STARTING) frees
         * queued vmalloc packets before an unpaused LDAC stream can exhaust RAM0. */
        if (a2dp_media_is_mute(bg_macs[i]) ||
            (active_peer != NULL &&
             btstack_get_device_a2dp_state(dev) == BT_MUSIC_STATUS_STARTING)) {
            a2dp_media_mute(bg_macs[i]);
        }
    }
}

void phon_br50_bt_try_multipoint_auto_return(const uint8_t *stopped_peer)
{
    if (g_classic_suppressed_for_lea || phon_br50_lea_is_enabled()) {
        return;
    }

    uint8_t resume_cands[PHON_BT_MAX_HOSTS][6];
    uint8_t resume_cnt = 0u;

    spin_lock(&g_mp_lock);
    if (g_mp_enabled && g_mp_policy != PHON_BT_MP_POLICY_MANUAL_LOCK) {
        if (g_mp_preempted_valid &&
            (stopped_peer == NULL || !phon_mp_mac_valid(stopped_peer) ||
             memcmp(g_mp_preempted_mac, stopped_peer, 6u) != 0)) {
            const int pslot = phon_mp_find_slot(g_mp_preempted_mac);
            if (pslot >= 0 &&
                (g_mp_hosts[pslot].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u) {
                memcpy(resume_cands[resume_cnt++], g_mp_preempted_mac, 6u);
            }
        }
        for (int i = 0; i < (int)PHON_BT_MAX_HOSTS && resume_cnt < PHON_BT_MAX_HOSTS; ++i) {
            if (!g_mp_slot_valid[i] ||
                (g_mp_hosts[i].flags & PHON_BT_HOST_FLAG_CONNECTED) == 0u) {
                continue;
            }
            if (stopped_peer != NULL && phon_mp_mac_valid(stopped_peer) &&
                memcmp(g_mp_hosts[i].mac, stopped_peer, 6u) == 0) {
                continue;
            }
            bool dup = false;
            for (uint8_t j = 0u; j < resume_cnt; ++j) {
                if (memcmp(resume_cands[j], g_mp_hosts[i].mac, 6u) == 0) {
                    dup = true;
                    break;
                }
            }
            if (!dup) {
                memcpy(resume_cands[resume_cnt++], g_mp_hosts[i].mac, 6u);
            }
        }
    }
    spin_unlock(&g_mp_lock);

    for (uint8_t i = 0u; i < resume_cnt; ++i) {
        void *dev = btstack_get_conn_device(resume_cands[i]);
        if (dev != NULL &&
            btstack_get_device_a2dp_state(dev) == BT_MUSIC_STATUS_STARTING) {
            spin_lock(&g_mp_lock);
            const int rslot = phon_mp_find_slot(resume_cands[i]);
            if (rslot >= 0 &&
                (g_mp_hosts[rslot].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u) {
                g_mp_hosts[rslot].flags |= PHON_BT_HOST_FLAG_A2DP;
                phon_mp_set_active_slot_internal((uint8_t)rslot);
                g_mp_preempted_valid = false;
            }
            spin_unlock(&g_mp_lock);
            (void)a2dp_media_unmute(resume_cands[i]);
            a2dp_media_close(resume_cands[i]);
            phon_log("[PHON:MP auto-return active_slot=%d]\n", rslot);
            return;
        }
    }
}

void phon_br50_bt_poll_hci_status(void (*log_line)(const char *, ...))
{
    static uint32_t last_sent;
    asm volatile("" ::: "memory");
    const uint32_t sample = g_pairing_status;
    asm volatile("" ::: "memory");
    if (sample == last_sent || !phon_hal_usb_cdc_is_open()) { return; }
    log_line("[PHON:HCI %s event=0x%02x status=0x%04x]\n",
             (sample >> 24u) != 0u ? "LE" : "BR", (unsigned)((sample >> 16u) & 0xffu),
             (unsigned)(sample & 0xffffu));
    last_sent = sample;
}

static int phon_hfp_get_battery_val(void)
{
    const uint8_t pct = (g_bt_bat_cb != NULL) ? g_bt_bat_cb() : 100u;
    if (pct == 0u) { return 0; }
    return (int)((pct >= 100u) ? 9u : ((pct - 1u) / 10u));
}

static int phon_hfp_get_battery_pct(void)
{
    const uint8_t pct = (g_bt_bat_cb != NULL) ? g_bt_bat_cb() : 100u;
    return (int)((pct > 100u) ? 100u : pct);
}

void phon_br50_bt_notify_hfp_battery(void)
{
    if (g_bt_classic_ready && phon_bt_count_classic_devs() > 0u) {
        (void)bt_cmd_prepare(USER_CTRL_HFP_CMD_UPDATE_BATTARY, 0u, NULL);
    }
}

static bool phon_reconn_mac_connected(const uint8_t mac[6])
{
    void *devs[PHON_BT_MAX_HOSTS + 1u] = {NULL, NULL, NULL};
    int n = btstack_get_conn_devices(devs, (int)(PHON_BT_MAX_HOSTS + 1u));
    for (int i = 0; i < n; ++i) {
        if (phon_bt_dev_is_lea_virtual(devs[i])) { continue; }
        const u8 *cmac = btstack_get_device_mac_addr(devs[i]);
        if (phon_mp_mac_valid(cmac) && memcmp(cmac, mac, 6u) == 0) {
            return true;
        }
    }
    return false;
}

static void phon_reconn_remove_mac(const uint8_t mac[6])
{
    if (!phon_mp_mac_valid(mac)) { return; }
    spin_lock(&g_mp_lock);
    uint8_t wr = 0u;
    for (uint8_t i = 0u; i < g_reconn_count; ++i) {
        if (memcmp(g_reconn_queue[i], mac, 6u) != 0) {
            if (wr != i) {
                memcpy(g_reconn_queue[wr], g_reconn_queue[i], 6u);
            }
            ++wr;
        }
    }
    g_reconn_count = wr;
    spin_unlock(&g_mp_lock);
}

static void phon_reconn_queue_append_unique_locked(const uint8_t mac[6], uint8_t max_targets)
{
    if (!phon_mp_mac_valid(mac) || g_reconn_count >= max_targets) {
        return;
    }
    for (uint8_t i = 0u; i < g_reconn_count; ++i) {
        if (memcmp(g_reconn_queue[i], mac, 6u) == 0) {
            return;
        }
    }
    memcpy(g_reconn_queue[g_reconn_count], mac, 6u);
    g_reconn_count++;
}

static void phon_reconn_build_queue_and_arm(uint32_t now_ms)
{
    if (!g_bt_classic_ready || g_classic_suppressed_for_lea || phon_br50_lea_is_enabled()) {
        return;
    }
    const uint8_t max_targets = g_mp_enabled ? PHON_BT_MAX_HOSTS : 1u;
    const uint8_t already = phon_bt_count_classic_devs();
    if (already >= max_targets) {
        return;
    }
    uint8_t saved_macs[PHON_BT_MAX_HOSTS][6];
    uint8_t saved_cnt = 0u;
    spin_lock(&g_mp_lock);
    g_reconn_count = 0u;
    g_reconn_paging = false;
    saved_cnt = g_last_classic_count;
    if (saved_cnt > PHON_BT_MAX_HOSTS) { saved_cnt = PHON_BT_MAX_HOSTS; }
    for (uint8_t i = 0u; i < saved_cnt; ++i) {
        memcpy(saved_macs[i], g_last_classic_macs[i], 6u);
    }
    spin_unlock(&g_mp_lock);

    for (uint8_t i = 0u; i < saved_cnt && g_reconn_count < max_targets; ++i) {
        if (!phon_reconn_mac_connected(saved_macs[i])) {
            spin_lock(&g_mp_lock);
            phon_reconn_queue_append_unique_locked(saved_macs[i], max_targets);
            spin_unlock(&g_mp_lock);
        }
    }

    const int num_rec = btstack_get_num_of_remote_device_recorded();
    /* Only fall back to flash bond history on cold boot (when g_last_classic_count == 0).
     * On LE -> Classic mode switch, page ONLY the recently disconnected live host(s) so
     * offline stale flash MACs never stall Page Scan for 5-16 s! */
    if (saved_cnt == 0u) {
        for (int i = num_rec - 1; i >= 0 && g_reconn_count < max_targets; --i) {
            u8 mac[6];
            memset(mac, 0, sizeof(mac));
            if (btstack_get_remote_addr(mac, (u8)i) && !phon_reconn_mac_connected(mac)) {
                spin_lock(&g_mp_lock);
                phon_reconn_queue_append_unique_locked(mac, max_targets);
                spin_unlock(&g_mp_lock);
            }
        }
    }
    if (g_reconn_count > 0u) {
        g_reconn_due_ms = now_ms + 20u;
        g_reconn_deadline_ms = now_ms + PHON_RECONN_BUDGET_MS;
        phon_log("[PHON:BT auto-reconnect armed targets=%u rec=%d]\n",
                (unsigned)g_reconn_count, num_rec);
    }
}

void phon_br50_bt_cancel_reconnect(void)
{
    const bool was_paging = g_reconn_paging;
    spin_lock(&g_mp_lock);
    g_reconn_count = 0u;
    g_reconn_paging = false;
    g_reconn_start_req = false;
    spin_unlock(&g_mp_lock);
    if (was_paging && g_bt_classic_ready) {
        (void)bt_cmd_prepare(USER_CTRL_PAGE_CANCEL, 0u, NULL);
    }
}

bool phon_br50_bt_is_reconnecting(void)
{
    return g_reconn_start_req || g_reconn_count > 0u || g_reconn_paging;
}

#define PHON_MP_INQUIRY_TIMEOUT_MS  120000u

static uint32_t g_mp_inq_armed_ms;
static bool     g_mp_inq_window_active = true;

static void phon_enable_classic_discoverable(void)
{
    g_mp_inq_window_active = true;
    g_mp_inq_armed_ms = phon_hal_uptime_ms();
    (void)bt_cmd_prepare(USER_CTRL_WRITE_SCAN_ENABLE, 0, NULL);
    (void)bt_cmd_prepare(USER_CTRL_WRITE_CONN_ENABLE, 0, NULL);
}

static void phon_sync_classic_scan_state(void)
{
    if (!g_bt_classic_ready) {
        return;
    }
    if (g_classic_suppressed_for_lea || phon_br50_lea_is_enabled()) {
        g_mp_inq_window_active = false;
        (void)bt_cmd_prepare(USER_CTRL_WRITE_SCAN_DISABLE, 0, NULL);
        (void)bt_cmd_prepare(USER_CTRL_WRITE_CONN_DISABLE, 0, NULL);
        return;
    }
    const bool allow_dual = g_mp_enabled || g_fp_keep_classic_discoverable;
    const u8 max_con = allow_dual ? 2u : 1u;
    if (bt_set_user_ctrl_conn_num != NULL) { bt_set_user_ctrl_conn_num(max_con); }
    if (set_lmp_support_dual_con != NULL)  { set_lmp_support_dual_con(allow_dual ? 2u : 0u); }

    const u8 connected = phon_bt_count_classic_devs();
    if (connected == 0u) {
        phon_enable_classic_discoverable();
    } else if (connected < PHON_BT_MAX_HOSTS) {
        if (g_fp_keep_classic_discoverable) {
            /* Keep both Inquiry Scan + Page Scan ON when GFP Discoverable is active (<2 hosts) */
            phon_enable_classic_discoverable();
        } else if (g_mp_enabled) {
            /* Keep Page Scan ON for known 2nd-host reconnect; gate Inquiry Scan on 120 s timeout. */
            if (g_mp_inq_window_active &&
                (phon_hal_uptime_ms() - g_mp_inq_armed_ms) < PHON_MP_INQUIRY_TIMEOUT_MS) {
                (void)bt_cmd_prepare(USER_CTRL_WRITE_SCAN_ENABLE, 0, NULL);
            } else {
                g_mp_inq_window_active = false;
                (void)bt_cmd_prepare(USER_CTRL_WRITE_SCAN_DISABLE, 0, NULL);
            }
            (void)bt_cmd_prepare(USER_CTRL_WRITE_CONN_ENABLE, 0, NULL);
        } else {
            g_mp_inq_window_active = false;
            (void)bt_cmd_prepare(USER_CTRL_WRITE_SCAN_DISABLE, 0, NULL);
            (void)bt_cmd_prepare(USER_CTRL_WRITE_CONN_DISABLE, 0, NULL);
        }
    } else {
        g_mp_inq_window_active = false;
        (void)bt_cmd_prepare(USER_CTRL_WRITE_SCAN_DISABLE, 0, NULL);
        (void)bt_cmd_prepare(USER_CTRL_WRITE_CONN_DISABLE, 0, NULL);
    }
}

/* Direct event entrypoint invoked by btstack.a for Classic + HCI link transitions */
void bt_event_update_to_user(u8 *addr, u32 type, u8 event, u32 value)
{
    if (type == PHON_SYS_BT_EVT_CON_STATUS) {
        switch (event) {
        case BT_STATUS_INIT_OK:
            g_bt_classic_ready = true;
            lmp_hci_write_local_name(g_phon_dev_name);
            if (phon_br50_ble_start_stack(g_phon_ble_mac) == PHON_OK) {
                phon_br50_a2dp_post(PHON_A2DP_LINK, NULL, PHON_BT_EVT_READY);
            } else {
                phon_log("[PHON:BLE gatt_init_failed]\n");
            }
            if (phon_br50_lea_is_enabled()) {
                /* Booting directly into persisted LE_UNICAST_CIS mode: suppress Classic scan/page
                 * and start Targeted Announcement so bonded LE Audio host auto-reconnects. */
                g_classic_suppressed_for_lea = true;
                phon_sync_classic_scan_state();
                (void)phon_hal_bt_set_lea_cis_enabled(true);
                if (!phon_br50_lea_is_connected()) {
                    phon_br50_a2dp_post(PHON_A2DP_LINK, NULL, PHON_BT_EVT_PAIRING_STARTED);
                }
            } else {
                g_classic_suppressed_for_lea = false;
                phon_sync_classic_scan_state();
                g_reconn_start_req = true;
                phon_br50_a2dp_post(PHON_A2DP_LINK, NULL, PHON_BT_EVT_PAIRING_STARTED);
            }
            break;
        case BT_STATUS_FIRST_CONNECTED:
        case BT_STATUS_SECOND_CONNECTED: {
            u8 *peer = (addr != NULL) ? addr : bt_get_current_remote_addr();
            if (g_classic_suppressed_for_lea || phon_br50_lea_is_enabled()) {
                /* Late Classic connect arrived after toggling into LE Audio — drop it cleanly. */
                if (phon_mp_mac_valid(peer)) {
                    (void)bt_cmd_prepare_for_addr(peer, USER_CTRL_DISCONNECTION_HCI, 0u, NULL);
                }
                phon_sync_classic_scan_state();
                break;
            }
            if (phon_mp_mac_valid(peer)) {
                spin_lock(&g_mp_lock);
                const int slot = phon_mp_upsert_slot(peer);
                if (slot >= 0) {
                    g_mp_hosts[slot].flags |= (uint8_t)(PHON_BT_HOST_FLAG_CONNECTED | PHON_BT_HOST_FLAG_PAIRED);
                    if (g_mp_active_slot == 0xFFu) {
                        phon_mp_set_active_slot_internal((uint8_t)slot);
                    }
                }
                spin_unlock(&g_mp_lock);
                phon_reconn_remove_mac(peer);
                g_reconn_paging = false;
                if (g_reconn_count > 0u) {
                    g_reconn_due_ms = phon_hal_uptime_ms() + PHON_RECONN_SECOND_DELAY_MS;
                }
                lmp_hci_remote_name_request(peer, 1u, 0u);
            }
            const u8 n_classic = phon_bt_count_classic_devs();
            if (n_classic == 1u && g_mp_inq_window_active) {
                /* Start 120 s 1-host connected inquiry window once first host links. */
                g_mp_inq_armed_ms = phon_hal_uptime_ms();
            }
            phon_sync_classic_scan_state();
            phon_br50_ble_set_classic_connected(n_classic > 0u);
            phon_br50_a2dp_post(PHON_A2DP_LINK, NULL, PHON_BT_EVT_CONNECTED);
            break;
        }
        case BT_STATUS_FIRST_DISCONNECT:
        case BT_STATUS_SECOND_DISCONNECT: {
            uint8_t unmute_mac[6];
            bool do_unmute = false;
            spin_lock(&g_mp_lock);
            if (g_mp_preempted_valid && phon_mp_mac_valid(addr) &&
                memcmp(g_mp_preempted_mac, addr, 6u) == 0) {
                g_mp_preempted_valid = false;
            }
            const int slot = phon_mp_find_slot(addr);
            if (slot >= 0) {
                phon_mp_clear_slot_and_compact_locked((uint8_t)slot, unmute_mac, &do_unmute);
            }
            spin_unlock(&g_mp_lock);
            if (do_unmute) {
                void *other_dev = btstack_get_conn_device(unmute_mac);
                if (other_dev == NULL ||
                    btstack_get_device_a2dp_state(other_dev) != BT_MUSIC_STATUS_STARTING) {
                    (void)a2dp_media_unmute(unmute_mac);
                }
            }
            if (phon_mp_mac_valid(addr)) {
                /* Do not re-page a host that just disconnected (user-initiated or remote drop). */
                phon_reconn_remove_mac(addr);
            }
            const u8 n_classic = phon_bt_count_classic_devs();
            if (!g_classic_suppressed_for_lea && n_classic < PHON_BT_MAX_HOSTS) {
                /* Re-arm 120 s multipoint inquiry window on host disconnect. */
                g_mp_inq_window_active = true;
                g_mp_inq_armed_ms = phon_hal_uptime_ms();
            }
            phon_br50_ble_set_classic_connected(n_classic > 0u);
            /* Auto-return to any still-streaming peer runs on app_core AFTER a2dp_close("disconnect")
             * frees the dropped peer's jlstream/decoder RAM0. */
            phon_br50_a2dp_post(PHON_A2DP_DISCONNECT, addr, value);
            phon_sync_classic_scan_state();
            break;
        }
        case BT_STATUS_A2DP_MEDIA_START: {
            if (addr == NULL && phon_bt_count_classic_devs() == 1u) { addr = bt_get_current_remote_addr(); }
            bool mute_incoming = false;
            uint8_t pause_macs[PHON_BT_MAX_HOSTS][6];
            uint8_t pause_cnt = 0u;
            if (phon_mp_mac_valid(addr)) {
                spin_lock(&g_mp_lock);
                const int slot = phon_mp_upsert_slot(addr);
                if (slot >= 0) {
                    g_mp_hosts[slot].flags |= (uint8_t)(PHON_BT_HOST_FLAG_CONNECTED | PHON_BT_HOST_FLAG_PAIRED);
                    if (g_mp_policy == PHON_BT_MP_POLICY_CALL_PRIO &&
                        phon_mp_other_slot_has_flag(slot, PHON_BT_HOST_FLAG_HFP)) {
                        mute_incoming = true;
                    } else if (g_mp_policy == PHON_BT_MP_POLICY_MANUAL_LOCK &&
                               g_mp_active_slot < PHON_BT_MAX_HOSTS &&
                               g_mp_active_slot != (uint8_t)slot &&
                               (g_mp_hosts[g_mp_active_slot].flags &
                                (PHON_BT_HOST_FLAG_A2DP | PHON_BT_HOST_FLAG_HFP)) != 0u) {
                        mute_incoming = true;
                    } else {
                        for (int i = 0; i < (int)PHON_BT_MAX_HOSTS; ++i) {
                            if (i != slot && g_mp_slot_valid[i] &&
                                (g_mp_hosts[i].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u &&
                                (g_mp_hosts[i].flags & PHON_BT_HOST_FLAG_A2DP) != 0u) {
                                memcpy(pause_macs[pause_cnt++], g_mp_hosts[i].mac, 6u);
                                g_mp_hosts[i].flags &= (uint8_t)~PHON_BT_HOST_FLAG_A2DP;
                            }
                        }
                        if (pause_cnt > 0u) {
                            memcpy(g_mp_preempted_mac, pause_macs[0], 6u);
                            g_mp_preempted_valid = true;
                        } else if (g_mp_preempted_valid &&
                                   memcmp(g_mp_preempted_mac, addr, 6u) == 0) {
                            g_mp_preempted_valid = false;
                        }
                        g_mp_hosts[slot].flags |= PHON_BT_HOST_FLAG_A2DP;
                        phon_mp_set_active_slot_internal((uint8_t)slot);
                    }
                }
                spin_unlock(&g_mp_lock);
                if (mute_incoming) {
                    a2dp_media_mute(addr);
                    break;
                }
                for (uint8_t i = 0u; i < pause_cnt; ++i) {
                    /* Mute background A2DP without sending AVRCP PAUSE so transient
                     * notifications from the interrupting host do not pause music on
                     * the original host and allow seamless auto-return on MEDIA_STOP. */
                    a2dp_media_mute(pause_macs[i]);
                }
                (void)a2dp_media_unmute(addr);
            }
            phon_br50_a2dp_post(PHON_A2DP_START, addr, 0u);
            break;
        }
        case BT_STATUS_A2DP_MEDIA_STOP: {
            bool was_active_peer = false;
            spin_lock(&g_mp_lock);
            const int slot = phon_mp_find_slot(addr);
            if (slot >= 0) {
                g_mp_hosts[slot].flags &= (uint8_t)~PHON_BT_HOST_FLAG_A2DP;
                was_active_peer = (g_mp_active_slot == (uint8_t)slot);
            }
            spin_unlock(&g_mp_lock);
            /* Serialize auto-return onto app_core AFTER a2dp_close("media_stop") has freed
             * the interrupting peer's jlstream & decoder buffers so dual A2DP streams never
             * overlap in RAM0 vmalloc. */
            phon_br50_a2dp_post(PHON_A2DP_STOP, addr, was_active_peer ? 1u : 0u);
            break;
        }
        case BT_STATUS_AVRCP_VOL_CHANGE:
            if (addr != NULL) { phon_br50_a2dp_post(PHON_A2DP_VOLUME, addr, value); }
            break;
        case BT_STATUS_SCO_STATUS_CHANGE: {
            if (addr == NULL && value != 0xffu) { addr = lmp_get_esco_link_addr(); }
            if (phon_mp_mac_valid(addr)) {
                spin_lock(&g_mp_lock);
                if (value != 0xffu && value != 0u) {
                    const int slot = phon_mp_upsert_slot(addr);
                    if (slot >= 0) {
                        g_mp_hosts[slot].flags |= (uint8_t)(PHON_BT_HOST_FLAG_CONNECTED | PHON_BT_HOST_FLAG_HFP);
                        if (g_mp_policy == PHON_BT_MP_POLICY_CALL_PRIO) {
                            phon_mp_set_active_slot_internal((uint8_t)slot);
                        }
                    }
                } else {
                    /* Never upsert a ghost slot on SCO disconnect (addr may be stale). */
                    const int slot = phon_mp_find_slot(addr);
                    if (slot >= 0) {
                        g_mp_hosts[slot].flags &= (uint8_t)~PHON_BT_HOST_FLAG_HFP;
                    }
                }
                spin_unlock(&g_mp_lock);
            }
            phon_br50_a2dp_post(PHON_HFP_SCO, addr, value);
            break;
        }
        case BT_STATUS_CALL_VOL_CHANGE:
            phon_br50_a2dp_post(PHON_HFP_VOLUME, addr, value);
            break;
        default:
            break;
        }
    } else if (type == PHON_SYS_BT_EVT_HCI_STATUS) {
        if (event == HCI_EVENT_USER_CONFIRMATION_REQUEST) {
            if (addr != NULL) { lmp_hci_user_confirmation_request_reply(addr); }
            phon_br50_bt_note_hci_status(false, event, addr != NULL ? 0u : 0xffffu);
        } else if (event == HCI_EVENT_CONNECTION_COMPLETE || event == HCI_EVENT_DISCONNECTION_COMPLETE ||
                   event == HCI_EVENT_AUTHENTICATION_COMPLETE || event == HCI_EVENT_SIMPLE_PAIRING_COMPLETE) {
            phon_br50_bt_note_hci_status(false, event, (uint16_t)value);
            if (event == HCI_EVENT_CONNECTION_COMPLETE) {
                if (value == 0u) {
                    phon_reconn_remove_mac(addr);
                    g_reconn_paging = false;
                    if (g_reconn_count > 0u) {
                        g_reconn_due_ms = phon_hal_uptime_ms() + PHON_RECONN_SECOND_DELAY_MS;
                    }
                } else if (g_reconn_paging) {
                    /* Page timeout / rejected: rotate queue and pause with scan open before next try. */
                    g_reconn_paging = false;
                    spin_lock(&g_mp_lock);
                    if (g_reconn_count > 1u) {
                        uint8_t first[6];
                        memcpy(first, g_reconn_queue[0], 6u);
                        memcpy(g_reconn_queue[0], g_reconn_queue[1], 6u);
                        memcpy(g_reconn_queue[1], first, 6u);
                    }
                    spin_unlock(&g_mp_lock);
                    g_reconn_due_ms = phon_hal_uptime_ms() + PHON_RECONN_GAP_MS;
                    phon_sync_classic_scan_state();
                }
            }
            if ((value == PHON_HCI_AUTH_FAILURE || value == PHON_HCI_PIN_OR_KEY_MISSING) &&
                !g_classic_suppressed_for_lea && phon_bt_count_classic_devs() < 2u) {
                phon_enable_classic_discoverable();
            }
        }
    }
}

static void phon_load_factory_mac_readonly(void)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    if (bd != NULL) {
        g_phon_edr_mac[1] = bd->bt_fallback_mac_prefix[0];
        g_phon_edr_mac[2] = bd->bt_fallback_mac_prefix[1];
        g_phon_edr_mac[3] = bd->bt_fallback_mac_prefix[2];
    }
    u8 tmp[6] = {0};
    const u8 ff6[6] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
    const u8 zz6[6] = {0u, 0u, 0u, 0u, 0u, 0u};
    if (syscfg_read(CFG_BT_MAC_ADDR, tmp, 6) == 6 &&
        memcmp(tmp, ff6, 6u) != 0 && memcmp(tmp, zz6, 6u) != 0) {
        memcpy(g_phon_edr_mac, tmp, 6u);
    } else {
        get_random_number(g_phon_edr_mac, 6u);
        g_phon_edr_mac[0] = (u8)((g_phon_edr_mac[0] & 0xFEu) | 0x02u);
    }
}

int phon_hal_bt_init(phon_hal_bt_event_cb_t evt_cb, phon_hal_gatt_cmd_cb_t cmd_cb,
                    phon_hal_gatt_ota_cb_t ota_cb, phon_hal_bat_pct_cb_t bat_cb)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    const uint32_t codecs = (bd != NULL) ? bd->bt_supported_codecs : PHON_S40_SUPPORTED_CODECS;
    phon_boot_diag_stage(12u, "bt_init_enter");
    phon_br50_bt_cfg_anchor();
    g_bt_evt_cb = evt_cb;
    g_bt_bat_cb = bat_cb;
    phon_br50_ble_bind_callbacks(cmd_cb, ota_cb, bat_cb);
    phon_br50_ble_set_remote_name_cb(phon_mp_on_remote_name);

    phon_load_factory_mac_readonly();
    if (bt_fre_offset_storage_init != NULL) { (void)bt_fre_offset_storage_init(); }
    lp_winsize_init(&k_phon_lp_winsize);
    bt_max_pwr_set(10u, 0u, 0u, 9u);
    bt_pll_para(24000000u, (u32)clk_get("sys"), 0u, 0u);
    /* CRITICAL: No external discrete PA/LNA on S40; NEVER pass PC07 (39) to bt_set_rxtx_status_io! */
    bt_set_rxtx_status_io(0xFFFFu, 0xFFFFu);
    if (bt_set_user_ctrl_conn_num != NULL)      { bt_set_user_ctrl_conn_num(2u); }
    if (set_lmp_support_dual_con != NULL)       { set_lmp_support_dual_con(2u); }
    if (bt_set_auto_conn_device_num != NULL)    { bt_set_auto_conn_device_num(2u); }
    if (bt_set_support_msbc_flag != NULL)       { bt_set_support_msbc_flag((codecs & PHON_CODEC_MASK_HFP_MSBC) != 0u); }
    if (bt_set_support_aac_flag != NULL)        { bt_set_support_aac_flag((codecs & PHON_CODEC_MASK_AAC) != 0u); }
    if (bt_set_aac_bitrate != NULL)             { bt_set_aac_bitrate(0x20000u); }
    if (bt_set_support_ldac_flag != NULL)       { bt_set_support_ldac_flag((codecs & PHON_CODEC_MASK_LDAC) != 0u); }
    if (bt_set_a2dp_ldac_sampling_freq != NULL) { bt_set_a2dp_ldac_sampling_freq(0x3Cu); }
    if (bt_set_simple_pair_param != NULL)       { bt_set_simple_pair_param(3u, 0u, 2u); }
    if (bt_set_sbc_cap_bitpool != NULL)         { bt_set_sbc_cap_bitpool(53u); }
    if (set_bt_enhanced_power_control != NULL)  { set_bt_enhanced_power_control(1u); }

    bt_set_update_battery_time(60u);
    bt_get_battery_value_handle_register(phon_hfp_get_battery_val);
    bt_get_battery_percent_handle_register(phon_hfp_get_battery_pct);

    bt_make_ble_address(g_phon_ble_mac, g_phon_edr_mac);
    if (memcmp(g_phon_ble_mac, g_phon_edr_mac, 6u) == 0) { g_phon_ble_mac[5] ^= 0x01u; }
    /* Derive a distinct random-static BLE address for LE Audio so Android LeAudioService
     * never races Classic A2dpService or hijacks AVRCP Absolute Volume on g_phon_edr_mac. */
    memcpy(g_phon_lea_mac, g_phon_ble_mac, 6u);
    g_phon_lea_mac[0] ^= 0x04u;
    g_phon_lea_mac[5] |= 0xC0u;
    if (memcmp(g_phon_lea_mac, g_phon_ble_mac, 6u) == 0) { g_phon_lea_mac[1] ^= 0x01u; }
    (void)le_controller_set_mac(g_phon_ble_mac);
    (void)btstack_init();
    phon_boot_diag_stage(13u, "bt_init_ok");
    return PHON_OK;
}

int phon_hal_bt_set_ldac_enabled(bool en)
{
    if (bt_set_support_ldac_flag != NULL) { bt_set_support_ldac_flag(en); }
    return PHON_OK;
}

void phon_hal_bt_pause_a2dp(void) { (void)bt_cmd_prepare(USER_CTRL_AVCTP_OPID_PAUSE, 0, NULL); }

void phon_hal_bt_disconnect_classic_all(void)
{
    g_classic_suppressed_for_lea = true;
    phon_br50_bt_cancel_reconnect();
    if (!g_bt_classic_ready) {
        return;
    }
    (void)bt_cmd_prepare(USER_CTRL_WRITE_SCAN_DISABLE, 0, NULL);
    (void)bt_cmd_prepare(USER_CTRL_WRITE_CONN_DISABLE, 0, NULL);

    void *devs[PHON_BT_MAX_HOSTS + 1u] = {NULL, NULL, NULL};
    int n_conn = btstack_get_conn_devices(devs, (int)(PHON_BT_MAX_HOSTS + 1u));
    uint8_t disc_macs[PHON_BT_MAX_HOSTS][6];
    uint8_t disc_cnt = 0u;
    for (int i = 0; i < n_conn && disc_cnt < PHON_BT_MAX_HOSTS; ++i) {
        if (phon_bt_dev_is_lea_virtual(devs[i])) { continue; }
        const u8 *mac = btstack_get_device_mac_addr(devs[i]);
        if (!phon_mp_mac_valid(mac)) { continue; }
        bool dup = false;
        for (uint8_t j = 0u; j < disc_cnt; ++j) {
            if (memcmp(disc_macs[j], mac, 6u) == 0) { dup = true; break; }
        }
        if (!dup) {
            memcpy(disc_macs[disc_cnt++], mac, 6u);
        }
    }

    if (disc_cnt > 0u) {
        spin_lock(&g_mp_lock);
        /* Prioritize the active multipoint host at index 0 so BLE -> Classic reconnect
         * always pages the primary phone first instead of stalling on a secondary host. */
        if (disc_cnt > 1u && g_mp_active_slot < PHON_BT_MAX_HOSTS && g_mp_slot_valid[g_mp_active_slot]) {
            const uint8_t *act = g_mp_hosts[g_mp_active_slot].mac;
            for (uint8_t i = 1u; i < disc_cnt; ++i) {
                if (memcmp(disc_macs[i], act, 6u) == 0) {
                    uint8_t tmp[6];
                    memcpy(tmp, disc_macs[0], 6u);
                    memcpy(disc_macs[0], disc_macs[i], 6u);
                    memcpy(disc_macs[i], tmp, 6u);
                    break;
                }
            }
        }
        g_last_classic_count = disc_cnt;
        for (uint8_t i = 0u; i < disc_cnt; ++i) {
            memcpy(g_last_classic_macs[i], disc_macs[i], 6u);
        }
        spin_unlock(&g_mp_lock);
        for (uint8_t i = 0u; i < disc_cnt; ++i) {
            (void)bt_cmd_prepare_for_addr(disc_macs[i], USER_CTRL_AVCTP_OPID_PAUSE, 0u, NULL);
            (void)bt_cmd_prepare_for_addr(disc_macs[i], USER_CTRL_DISCONNECTION_HCI, 0u, NULL);
        }
    }
    spin_lock(&g_mp_lock);
    for (uint8_t i = 0u; i < PHON_BT_MAX_HOSTS; ++i) {
        g_mp_slot_valid[i] = false;
        memset(&g_mp_hosts[i], 0, sizeof(g_mp_hosts[i]));
    }
    g_mp_active_slot = 0xFFu;
    spin_unlock(&g_mp_lock);
    phon_br50_ble_set_classic_connected(false);
}

void phon_hal_bt_reconnect_last_classic(void)
{
    g_classic_suppressed_for_lea = false;
    if (!g_bt_classic_ready) {
        g_reconn_start_req = true;
        return;
    }
    if (bt_set_auto_conn_device_num != NULL) { bt_set_auto_conn_device_num(g_mp_enabled ? 2u : 1u); }
    phon_sync_classic_scan_state();
    g_reconn_start_req = true;
}

/* E1: Enter BR/EDR Sniff Mode on A2DP pause / idle ACL (auto-exits on stream/call) */
#define PHON_SNIFF_IDLE_DELAY_MS    5000u
#define PHON_SNIFF_POLL_PERIOD_MS   1000u
#define PHON_SNIFF_MAX_SLOTS        800u  /* 500 ms */
#define PHON_SNIFF_MIN_SLOTS        100u  /* 62.5 ms */
#define PHON_SNIFF_ATTEMPT_SLOTS    4u
#define PHON_SNIFF_TIMEOUT_SLOTS    1u

static uint32_t g_sniff_last_busy_ms;
static uint32_t g_sniff_last_poll_ms;
static bool     g_sniff_was_busy;
static bool     g_sniff_requested;

bool phon_br50_bt_sniff_requested(void)
{
    return g_sniff_requested;
}

static void phon_reconn_poll(uint32_t now_ms)
{
    if (!g_bt_classic_ready) {
        return;
    }
    if (g_classic_suppressed_for_lea || phon_br50_lea_is_enabled()) {
        if (g_reconn_start_req || g_reconn_count > 0u || g_reconn_paging) {
            phon_br50_bt_cancel_reconnect();
        }
        return;
    }
    if (g_reconn_start_req) {
        /* Wait briefly until in-flight LE Audio ACL disconnect completes (0x05 or <=350 ms)
         * so Classic paging does not collide with LE Audio teardown on the phone. */
        if (phon_br50_lea_is_disconnecting != NULL && phon_br50_lea_is_disconnecting()) {
            return;
        }
        g_reconn_start_req = false;
        phon_reconn_build_queue_and_arm(now_ms);
    }
    if (g_reconn_count == 0u) {
        return;
    }
    const uint8_t max_targets = g_mp_enabled ? PHON_BT_MAX_HOSTS : 1u;
    if (phon_bt_count_classic_devs() >= max_targets ||
        (int32_t)(now_ms - g_reconn_deadline_ms) >= 0) {
        phon_br50_bt_cancel_reconnect();
        phon_sync_classic_scan_state();
        return;
    }
    if ((int32_t)(now_ms - g_reconn_due_ms) < 0) {
        return;
    }
    if (g_reconn_paging) {
        g_reconn_paging = false;
        (void)bt_cmd_prepare(USER_CTRL_PAGE_CANCEL, 0u, NULL);
        spin_lock(&g_mp_lock);
        if (g_reconn_count > 1u) {
            uint8_t first[6];
            memcpy(first, g_reconn_queue[0], 6u);
            memcpy(g_reconn_queue[0], g_reconn_queue[1], 6u);
            memcpy(g_reconn_queue[1], first, 6u);
        }
        spin_unlock(&g_mp_lock);
        g_reconn_due_ms = now_ms + PHON_RECONN_GAP_MS;
        phon_sync_classic_scan_state();
        return;
    }

    /* Skip any MAC that connected asynchronously while waiting. */
    uint8_t target[6];
    bool have_target = false;
    while (g_reconn_count > 0u) {
        spin_lock(&g_mp_lock);
        if (g_reconn_count == 0u) {
            spin_unlock(&g_mp_lock);
            break;
        }
        memcpy(target, g_reconn_queue[0], 6u);
        spin_unlock(&g_mp_lock);
        if (phon_reconn_mac_connected(target)) {
            phon_reconn_remove_mac(target);
            continue;
        }
        have_target = true;
        break;
    }
    if (!have_target) {
        phon_sync_classic_scan_state();
        return;
    }
    g_reconn_paging = true;
    g_reconn_due_ms = now_ms + PHON_RECONN_ATTEMPT_MS;
    (void)bt_cmd_prepare(USER_CTRL_START_CONNEC_VIA_ADDR, 6u, target);
}

void phon_br50_bt_poll_sniff(uint32_t now_ms, bool busy)
{
    phon_reconn_poll(now_ms);
    if (g_bt_classic_ready && !g_classic_suppressed_for_lea &&
        g_mp_inq_window_active && g_mp_enabled &&
        !g_fp_keep_classic_discoverable && phon_bt_count_classic_devs() == 1u &&
        (now_ms - g_mp_inq_armed_ms) >= PHON_MP_INQUIRY_TIMEOUT_MS) {
        g_mp_inq_window_active = false;
        (void)bt_cmd_prepare(USER_CTRL_WRITE_SCAN_DISABLE, 0, NULL);
        (void)bt_cmd_prepare(USER_CTRL_WRITE_CONN_ENABLE, 0, NULL);
    }
    if (busy) {
        g_sniff_last_busy_ms = now_ms;
        if (!g_sniff_was_busy) {
            g_sniff_was_busy = true;
            if (g_sniff_requested) {
                g_sniff_requested = false;
                (void)bt_cmd_prepare(USER_CTRL_ALL_SNIFF_EXIT, 0, NULL);
            }
        }
        return;
    }
    g_sniff_was_busy = false;
    if ((now_ms - g_sniff_last_busy_ms) < PHON_SNIFF_IDLE_DELAY_MS ||
        (now_ms - g_sniff_last_poll_ms) < PHON_SNIFF_POLL_PERIOD_MS) {
        return;
    }
    g_sniff_last_poll_ms = now_ms;

    const u8 devs = phon_bt_count_classic_devs();
    if (devs == 0u) {
        g_sniff_requested = false;
        return;
    }

    u8 addrs[12];
    memset(addrs, 0, sizeof(addrs));
    u8 cnt = bt_api_enter_sniff_status_check(5u, addrs);
    if (cnt > 2u) { cnt = 2u; }
    for (u8 i = 0u; i < cnt; i++) {
        struct sniff_ctrl_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.sniff_max_interval = PHON_SNIFF_MAX_SLOTS;
        cfg.sniff_mix_interval = PHON_SNIFF_MIN_SLOTS;
        cfg.sniff_attemp       = PHON_SNIFF_ATTEMPT_SLOTS;
        cfg.sniff_timeout      = PHON_SNIFF_TIMEOUT_SLOTS;
        memcpy(cfg.sniff_addr, &addrs[i * 6u], 6u);
        (void)bt_cmd_prepare(USER_CTRL_SNIFF_IN, sizeof(cfg), (u8 *)&cfg);
        g_sniff_requested = true;
    }
}

/* ==================== Wave 3 D1: Dual-Mode Multipoint (1T2) ==================== */

int phon_hal_bt_multipoint_set_enabled(bool enabled)
{
    g_mp_enabled = enabled;
    /* Never touch Classic BR/EDR scan/auto-conn state while LE Audio Unicast owns
     * the radio; Classic scan policy is re-synced cleanly upon returning to Classic. */
    if (g_classic_suppressed_for_lea || phon_br50_lea_is_enabled()) {
        return PHON_OK;
    }
    if (enabled) {
        g_mp_inq_window_active = true;
        g_mp_inq_armed_ms = phon_hal_uptime_ms();
    }
    const u8 max_con = enabled ? 2u : 1u;
    if (bt_set_auto_conn_device_num != NULL) { bt_set_auto_conn_device_num(max_con); }
    phon_sync_classic_scan_state();
    return PHON_OK;
}

int phon_hal_bt_multipoint_set_policy(phon_bt_multipoint_policy_t policy)
{
    if ((uint8_t)policy > (uint8_t)PHON_BT_MP_POLICY_MANUAL_LOCK) {
        return PHON_ERR_ARG;
    }
    g_mp_policy = policy;
    return PHON_OK;
}

uint8_t phon_hal_bt_multipoint_get_hosts(phon_bt_host_info_t *out, uint8_t max_hosts,
                                        uint8_t *out_active_slot)
{
    void *devs[PHON_BT_MAX_HOSTS + 1u] = {NULL, NULL, NULL};
    int n_conn = btstack_get_conn_devices(devs, (int)(PHON_BT_MAX_HOSTS + 1u));
    if (n_conn < 0) { n_conn = 0; }
    if (n_conn > (int)(PHON_BT_MAX_HOSTS + 1u)) { n_conn = (int)(PHON_BT_MAX_HOSTS + 1u); }

    s8 phone_rssi = 0;
    s8 tws_rssi = 0;
    (void)get_rssi_api(&phone_rssi, &tws_rssi);

    uint8_t live_macs[PHON_BT_MAX_HOSTS][6];
    uint8_t live_flags[PHON_BT_MAX_HOSTS];
    uint8_t live_cnt = 0u;
    for (int i = 0; i < n_conn && live_cnt < PHON_BT_MAX_HOSTS; ++i) {
        if (phon_bt_dev_is_lea_virtual(devs[i])) { continue; }
        u8 *mac = btstack_get_device_mac_addr(devs[i]);
        if (!phon_mp_mac_valid(mac)) { continue; }
        bool dup = false;
        for (uint8_t j = 0u; j < live_cnt; ++j) {
            if (memcmp(live_macs[j], mac, 6u) == 0) { dup = true; break; }
        }
        if (dup) { continue; }
        uint8_t flags = (uint8_t)(PHON_BT_HOST_FLAG_CONNECTED | PHON_BT_HOST_FLAG_PAIRED);
        if (btstack_get_device_a2dp_state(devs[i]) == BT_MUSIC_STATUS_STARTING) {
            flags |= PHON_BT_HOST_FLAG_A2DP;
        }
        if (btstack_get_call_esco_status(devs[i]) != 0) {
            flags |= PHON_BT_HOST_FLAG_HFP;
        }
        memcpy(live_macs[live_cnt], mac, 6u);
        live_flags[live_cnt] = flags;
        ++live_cnt;
    }
    /* Include active LE Audio Unicast peer so connection tracking works in BLE mode too. */
    uint8_t lea_mac[6];
    bool lea_stream = false, lea_mic = false;
    if (live_cnt < PHON_BT_MAX_HOSTS && phon_br50_lea_get_peer_host(lea_mac, &lea_stream, &lea_mic)) {
        bool dup = false;
        for (uint8_t j = 0u; j < live_cnt; ++j) {
            if (memcmp(live_macs[j], lea_mac, 6u) == 0) {
                if (lea_stream) { live_flags[j] |= PHON_BT_HOST_FLAG_A2DP; }
                if (lea_mic)    { live_flags[j] |= PHON_BT_HOST_FLAG_HFP; }
                dup = true;
                break;
            }
        }
        if (!dup) {
            uint8_t flags = (uint8_t)(PHON_BT_HOST_FLAG_CONNECTED | PHON_BT_HOST_FLAG_PAIRED);
            if (lea_stream) { flags |= PHON_BT_HOST_FLAG_A2DP; }
            if (lea_mic)    { flags |= PHON_BT_HOST_FLAG_HFP; }
            memcpy(live_macs[live_cnt], lea_mac, 6u);
            live_flags[live_cnt] = flags;
            ++live_cnt;
        }
    }

    spin_lock(&g_mp_lock);
    bool seen[PHON_BT_MAX_HOSTS] = {false, false};
    for (uint8_t i = 0u; i < live_cnt; ++i) {
        const int slot = phon_mp_upsert_slot(live_macs[i]);
        if (slot < 0) { continue; }
        seen[slot] = true;
        uint8_t keep_active = (uint8_t)(g_mp_hosts[slot].flags & PHON_BT_HOST_FLAG_ACTIVE_SRC);
        g_mp_hosts[slot].flags = (uint8_t)(keep_active | live_flags[i]);
        g_mp_hosts[slot].rssi = (int8_t)phone_rssi;
    }
    /* Prune any stale/ghost slot that is no longer present in live Classic connections. */
    for (int i = (int)PHON_BT_MAX_HOSTS - 1; i >= 0; --i) {
        if (g_mp_slot_valid[i] && !seen[i]) {
            phon_mp_clear_slot_and_compact_locked((uint8_t)i, NULL, NULL);
        }
    }
    if (g_mp_active_slot == 0xFFu && live_cnt > 0u) {
        for (uint8_t i = 0u; i < PHON_BT_MAX_HOSTS; ++i) {
            if (g_mp_slot_valid[i] && (g_mp_hosts[i].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u) {
                phon_mp_set_active_slot_internal(i);
                break;
            }
        }
    }

    uint8_t count = 0u;
    uint8_t mapped_active = 0xFFu;
    for (uint8_t i = 0u; i < PHON_BT_MAX_HOSTS; ++i) {
        if (!g_mp_slot_valid[i]) { continue; }
        if (g_mp_active_slot == i && (g_mp_hosts[i].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u) {
            mapped_active = count;
        }
        if (out != NULL && count < max_hosts) {
            out[count] = g_mp_hosts[i];
        }
        ++count;
    }
    spin_unlock(&g_mp_lock);

    if (out_active_slot != NULL) {
        *out_active_slot = mapped_active;
    }
    return count;
}

int phon_hal_bt_multipoint_switch_active(uint8_t slot)
{
    uint8_t prev_mac[6];
    uint8_t target_mac[6];
    bool has_prev = false;
    spin_lock(&g_mp_lock);
    if (slot >= PHON_BT_MAX_HOSTS || !g_mp_slot_valid[slot] ||
        (g_mp_hosts[slot].flags & PHON_BT_HOST_FLAG_CONNECTED) == 0u) {
        spin_unlock(&g_mp_lock);
        return PHON_ERR_ARG;
    }
    if (g_mp_active_slot < PHON_BT_MAX_HOSTS && g_mp_active_slot != slot &&
        g_mp_slot_valid[g_mp_active_slot] &&
        (g_mp_hosts[g_mp_active_slot].flags & PHON_BT_HOST_FLAG_CONNECTED) != 0u) {
        memcpy(prev_mac, g_mp_hosts[g_mp_active_slot].mac, 6u);
        g_mp_hosts[g_mp_active_slot].flags &= (uint8_t)~PHON_BT_HOST_FLAG_A2DP;
        has_prev = true;
    }
    phon_mp_set_active_slot_internal(slot);
    g_mp_preempted_valid = false;
    memcpy(target_mac, g_mp_hosts[slot].mac, 6u);
    spin_unlock(&g_mp_lock);

    if (g_classic_suppressed_for_lea || phon_br50_lea_is_enabled()) {
        return PHON_OK;
    }

    if (has_prev) {
        (void)bt_cmd_prepare_for_addr(prev_mac, USER_CTRL_AVCTP_OPID_PAUSE, 0u, NULL);
        a2dp_media_mute(prev_mac);
        phon_br50_a2dp_post(PHON_A2DP_STOP, prev_mac, 0u);
    }

    void *dev = btstack_get_conn_device(target_mac);
    (void)a2dp_media_unmute(target_mac);
    if (dev != NULL && btstack_get_device_a2dp_state(dev) == BT_MUSIC_STATUS_STARTING) {
        /* Exact JL708N dual_a2dp_play CMD_A2DP_SWITCH sequence: unmute + flush stale
         * RX frames without dropping AVDTP so btstack re-emits BT_STATUS_A2DP_MEDIA_START. */
        a2dp_media_close(target_mac);
    } else {
        (void)bt_cmd_prepare_for_addr(target_mac, USER_CTRL_AVCTP_OPID_PLAY, 0u, NULL);
    }
    return PHON_OK;
}

int phon_hal_bt_multipoint_disconnect_host(uint8_t slot)
{
    uint8_t target_mac[6];
    spin_lock(&g_mp_lock);
    if (slot >= PHON_BT_MAX_HOSTS || !g_mp_slot_valid[slot] ||
        (g_mp_hosts[slot].flags & PHON_BT_HOST_FLAG_CONNECTED) == 0u) {
        spin_unlock(&g_mp_lock);
        return PHON_ERR_ARG;
    }
    memcpy(target_mac, g_mp_hosts[slot].mac, sizeof(target_mac));
    spin_unlock(&g_mp_lock);
    uint8_t lea_mac[6];
    if (phon_br50_lea_get_peer_host(lea_mac, NULL, NULL) && memcmp(lea_mac, target_mac, 6u) == 0) {
        phon_br50_lea_disconnect_peer();
    } else {
        (void)bt_cmd_prepare_for_addr(target_mac, USER_CTRL_DISCONNECTION_HCI, 0u, NULL);
    }
    phon_mp_clear_slot_and_compact(slot);
    return PHON_OK;
}

/* ==================== Wave 3 D2/D3: Pairing & Find-My HAL ==================== */

int phon_hal_bt_set_pairing_adv(const phon_hal_pairing_adv_cfg_t *cfg)
{
    if (cfg == NULL) { return PHON_ERR_ARG; }
    const bool model_nonzero = (cfg->fp_model_id[0] |
                                cfg->fp_model_id[1] |
                                cfg->fp_model_id[2]) != 0u;
    g_fp_keep_classic_discoverable = cfg->fp_enabled && model_nonzero && !cfg->fp_discoverable_only;
    phon_sync_classic_scan_state();
    return phon_br50_ble_apply_pairing_adv(cfg, g_phon_edr_mac, phon_bt_count_classic_devs() > 0u);
}

int phon_hal_bt_set_findmy_adv(const phon_hal_findmy_adv_cfg_t *cfg)
{
    return phon_br50_ble_apply_findmy_adv(cfg, g_findmy_fast_burst);
}

int phon_hal_bt_schedule_findmy_wake(bool enabled, uint16_t wake_interval_s, uint8_t burst_s)
{
    return phon_br50_p11_schedule_findmy_wake(enabled, wake_interval_s, burst_s);
}

bool phon_hal_bt_was_findmy_wake(void)
{
    const bool woke = phon_br50_p11_was_findmy_wake();
    if (woke) {
        g_findmy_fast_burst = true;
    }
    return woke;
}

int phon_hal_bt_set_device_name(const char *utf8_name)
{
    if (utf8_name == NULL) { return PHON_ERR_ARG; }
    const size_t n = strlen(utf8_name);
    if (n == 0u || n > PHON_DEVICE_NAME_MAX_BYTES) { return PHON_ERR_ARG; }
    for (size_t i = 0u; i < n; ++i) {
        const uint8_t c = (uint8_t)utf8_name[i];
        if (c < 0x20u || c == 0x7Fu) { return PHON_ERR_ARG; }
    }
    memcpy(g_phon_dev_name, utf8_name, n);
    g_phon_dev_name[n] = '\0';
    if (g_bt_classic_ready) {
        lmp_hci_write_local_name(g_phon_dev_name);
    }
    phon_br50_ble_mark_adv_dirty();
    phon_br50_lea_refresh_device_name();
    return PHON_OK;
}

extern uint8_t g_phon_sdp_pnp_record[57];
extern void phon_open_lea_set_pnp_id(bool enabled, uint8_t vendor_id_source,
                                     uint16_t vendor_id, uint16_t product_id,
                                     uint16_t version) __attribute__((weak));

static phon_bt_pnp_cfg_t g_phon_pnp_cfg = {
    .enabled          = false,
    .vendor_id_source = PHON_BT_PNP_DEFAULT_SRC,
    .vendor_id        = PHON_BT_PNP_DEFAULT_VID,
    .product_id       = PHON_BT_PNP_DEFAULT_PID,
    .version          = PHON_BT_PNP_DEFAULT_VER,
};

void phon_hal_bt_get_pnp_id(phon_bt_pnp_cfg_t *out)
{
    if (out != NULL) {
        *out = g_phon_pnp_cfg;
    }
}

int phon_hal_bt_set_pnp_id(const phon_bt_pnp_cfg_t *cfg)
{
    if (cfg == NULL) { return PHON_ERR_ARG; }
    phon_bt_pnp_cfg_t next;
    if (cfg->enabled) {
        if ((cfg->vendor_id_source != 0x01u && cfg->vendor_id_source != 0x02u) ||
            cfg->vendor_id == 0u || cfg->vendor_id == 0xFFFFu) {
            return PHON_ERR_ARG;
        }
        next = *cfg;
    } else {
        next.enabled          = false;
        next.vendor_id_source = PHON_BT_PNP_DEFAULT_SRC;
        next.vendor_id        = PHON_BT_PNP_DEFAULT_VID;
        next.product_id       = PHON_BT_PNP_DEFAULT_PID;
        next.version          = PHON_BT_PNP_DEFAULT_VER;
    }
    g_phon_pnp_cfg = next;

    /* Patch Classic SDP Device ID (0x1200) record bytes (big-endian uint16 DEs). */
    g_phon_sdp_pnp_record[30] = (uint8_t)(next.vendor_id >> 8);
    g_phon_sdp_pnp_record[31] = (uint8_t)(next.vendor_id & 0xFFu);
    g_phon_sdp_pnp_record[36] = (uint8_t)(next.product_id >> 8);
    g_phon_sdp_pnp_record[37] = (uint8_t)(next.product_id & 0xFFu);
    g_phon_sdp_pnp_record[42] = (uint8_t)(next.version >> 8);
    g_phon_sdp_pnp_record[43] = (uint8_t)(next.version & 0xFFu);
    g_phon_sdp_pnp_record[53] = 0x00u;
    g_phon_sdp_pnp_record[54] = next.vendor_id_source;

    if (phon_open_lea_set_pnp_id != NULL) {
        phon_open_lea_set_pnp_id(next.enabled, next.vendor_id_source,
                                 next.vendor_id, next.product_id, next.version);
    }
    return PHON_OK;
}
