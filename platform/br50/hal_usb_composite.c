/*
 * JL7083F6 (br50) Real Full-Speed USB SIE Composite Device (CDC ACM + Custom HID)
 *
 * Drives the real JieLi USB device stack (usb_config.c / usb_device.c / cdc.c /
 * custom_hid.c) with IAD composite descriptor (0xEF/0x02/0x01) so macOS enumerates
 * /dev/cu.usbmodem* + Custom HID ("Phon S40") with zero PII in serials.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "phon/board/active_board.h"
#include "phon/board/descriptor.h"
#include "phon/hal/types.h"
#include "phon/hal/pm.h"
#include "phon/hal/usb.h"

#include "app_config.h"
#include "system/includes.h"
#include "asm/power_interface.h"
#include "power/power_manage.h"
#include "usb/device/usb_stack.h"
#include "usb/device/descriptor.h"
#include "usb/device/cdc.h"
#include "usb/device/cdc_defs.h"
#if PHON_ENABLE_AUDIO_CODECS
#include "usb/device/custom_hid.h"
#include "uac_player.h"
#endif

static phon_hal_usb_hid_rx_cb_t g_usb_hid_rx_cb = NULL;
static bool     g_usb_sie_started  = false;
static volatile bool g_cdc_configured;
static volatile bool g_cdc_dtr;
static u8 g_cdc_control_itf = 0xffu;
static uint16_t g_last_sof_frame   = 0u;
static uint32_t g_usb_last_bus_ms  = 0u;
static uint32_t g_usb_attach_ms    = 0u;
static uint32_t g_usb_last_vbus_ms = 0u;
#define PHON_USB_IDLE_DETACH_MS       4000u
static u32      g_usb_host_type[USB_MAX_HW_NUM];
static u8       g_cdc_ep2_dma[16] __attribute__((aligned(8)));
#define PHON_CDC_RX_RING_MASK 127u
static uint8_t           g_cdc_rx_ring[PHON_CDC_RX_RING_MASK + 1u];
static volatile uint32_t g_cdc_rx_head = 0u;
static volatile uint32_t g_cdc_rx_tail = 0u;

static const u8 k_phon_usb_dev_desc[USB_DT_DEVICE_SIZE] = {
    USB_DT_DEVICE_SIZE, USB_DT_DEVICE, 0x00, 0x02, 0xEF, 0x02, 0x01, EP0_SETUP_LEN,
    (u8)(PHON_ACTIVE_USB_VID & 0xFFu), (u8)(PHON_ACTIVE_USB_VID >> 8u),
    (u8)(PHON_ACTIVE_USB_PID & 0xFFu), (u8)(PHON_ACTIVE_USB_PID >> 8u),
    0x00, 0x02, 0x01, 0x02, 0x03, 0x01
};
static const u8 k_phon_usb_cfg_desc[USB_DT_CONFIG_SIZE] = {
    USB_DT_CONFIG_SIZE, USB_DT_CONFIG, 0, 0, 0, 0x01, 0x00, 0x80, 50 /* 100 mA */
};
static const u8 k_phon_lang_str[] = { 0x04, 0x03, 0x09, 0x04 };

static void phon_usb_encode_str_desc(u8 *ptr, const char *ascii, size_t max_chars)
{
    if (ptr == NULL) {
        return;
    }
    size_t n = 0u;
    if (ascii != NULL) {
        while (ascii[n] != '\0' && n < max_chars) {
            ptr[2u + n * 2u]       = (u8)ascii[n];
            ptr[2u + n * 2u + 1u]  = 0u;
            ++n;
        }
    }
    ptr[0] = (u8)(2u + n * 2u);
    ptr[1] = 0x03u;
}

void get_device_descriptor(u8 *ptr)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    memcpy(ptr, k_phon_usb_dev_desc, sizeof(k_phon_usb_dev_desc));
    if (bd != NULL) {
        ptr[8]  = (u8)(bd->usb_vid & 0xFFu);
        ptr[9]  = (u8)(bd->usb_vid >> 8u);
        ptr[10] = (u8)(bd->usb_pid & 0xFFu);
        ptr[11] = (u8)(bd->usb_pid >> 8u);
    }
}
void get_language_str(u8 *ptr)       { memcpy(ptr, k_phon_lang_str, sizeof(k_phon_lang_str)); }
void get_manufacture_str(u8 *ptr)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    phon_usb_encode_str_desc(ptr, (bd != NULL) ? bd->usb_manufacturer : "Phon Audio", 30u);
}
void get_product_str(u8 *ptr)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    phon_usb_encode_str_desc(ptr, (bd != NULL) ? bd->usb_product : PHON_ACTIVE_USB_PRODUCT, 30u);
}
void get_iserialnumber_str(u8 *ptr)
{
    const phon_board_descriptor_t *bd = phon_board_descriptor();
    phon_usb_encode_str_desc(ptr, (bd != NULL) ? bd->usb_serial : PHON_ACTIVE_USB_SERIAL, 30u);
}
const u8 *usb_get_config_desc(void)  { return k_phon_usb_cfg_desc; }
const u8 *usb_get_string_desc(u32 id) { (void)id; return NULL; }
u32 usb_root2_testing(void)          { return 0u; }
void get_device_info_to_ota(void *p) { if (p != NULL) { memset(p, 0, 32u); } }
void usb_reset_host_type(const usb_dev id)     { if (id < USB_MAX_HW_NUM) { g_usb_host_type[id] = HOST_TYPE_UNKNOW; } }
u32  usb_get_host_type(const usb_dev id)       { return (id < USB_MAX_HW_NUM) ? g_usb_host_type[id] : HOST_TYPE_UNKNOW; }
void usb_set_host_type(const usb_dev id, u32 t){ if (id < USB_MAX_HW_NUM) { g_usb_host_type[id] = t; } }
u32  check_ep_vaild(u32 ep)                    { return (ep <= 4u) ? 1u : 0u; }

static u32 phon_usb_setup_filter(struct usb_device_t *usb_device, struct usb_ctrlrequest *req)
{
    const u32 recip = req->bRequestType & USB_RECIP_MASK;
    u8 *tx_payload  = usb_get_setup_buffer(usb_device);
    g_usb_last_bus_ms = (phon_hal_uptime_ms() | 1u);

    if (recip == USB_RECIP_ENDPOINT) {
        const u32 ep = (u32)(LOBYTE(req->wIndex) & 0x0Fu);
        if (check_ep_vaild(ep) == 0u) {
            usb_set_setup_phase(usb_device, USB_EP0_SET_STALL);
            return 1u;
        }
        return 0u;
    }

    if (recip == USB_RECIP_DEVICE && (req->bRequestType & USB_TYPE_MASK) == USB_TYPE_STANDARD) {
        if (req->bRequest == USB_REQ_SET_ADDRESS) {
            g_cdc_configured = false;
            g_cdc_dtr = false;
        } else if (req->bRequest == USB_REQ_SET_CONFIGURATION) {
            g_cdc_configured = req->wValue == 1u;
            g_cdc_dtr = false;
            (void)usb_g_ep_config(0u, USB_DIR_IN | 2u, USB_ENDPOINT_XFER_INT, 0u, g_cdc_ep2_dma, 8u);
            return 0u;
        }
    }
    if (recip == USB_RECIP_INTERFACE && (req->bRequestType & USB_TYPE_MASK) == USB_TYPE_CLASS &&
        req->bRequest == USB_CDC_REQ_SET_CONTROL_LINE_STATE && req->wIndex == g_cdc_control_itf) {
        g_cdc_dtr = (req->wValue & BIT(0)) != 0u;
    }

    if (recip == USB_RECIP_DEVICE && req->bRequest == USB_REQ_GET_DESCRIPTOR &&
        HIBYTE(req->wValue) == USB_DT_DEVICE) {
        get_device_descriptor(tx_payload);
        tx_payload[4] = 0xEFu;
        tx_payload[5] = 0x02u;
        tx_payload[6] = 0x01u;
        usb_set_data_payload(usb_device, req, tx_payload, tx_payload[0]);
        return 1u;
    }

    if (recip == USB_RECIP_OTHER && req->bRequest == USB_REQ_GET_STATUS &&
        req->wValue == 0xFCu && req->wIndex == 0xFEu) {
        if (req->wLength == 8u) {
            u8 ack[8];
            memset(ack, 0xFF, sizeof(ack));
            usb_set_data_payload(usb_device, req, ack, sizeof(ack));
        } else if (req->wLength == 0u) {
            usb_set_setup_phase(usb_device, USB_EP0_STAGE_SETUP);
            phon_hal_pm_reboot_maskrom_dfu();
        }
        return 1u;
    }
    return 0u;
}

void user_setup_filter_install(struct usb_device_t *usb_device)
{
    usb_set_setup_hook(usb_device, phon_usb_setup_filter);
}

#if PHON_ENABLE_AUDIO_CODECS
static void phon_custom_hid_rx_trampoline(void *priv, u8 *buf, u32 len)
{
    (void)priv;
    if (g_usb_hid_rx_cb != NULL && buf != NULL && len > 0u) {
        g_usb_hid_rx_cb(buf, (size_t)len);
    }
}
#endif

/* Drain EP1 OUT directly in USB RX IRQ into a lock-free SPSC ring buffer so
 * keyboard input has <1 ms latency even under full-bandwidth Core 1 USB TX. */
static void phon_cdc_rx_wakeup(struct usb_device_t *dev, u32 num)
{
    (void)dev;
    (void)num;
    uint8_t pkt[MAXP_SIZE_CDC_BULKOUT];
    const u32 n = usb_g_bulk_read(0u, CDC_DATA_EP_OUT, pkt, sizeof(pkt), 0u);
    uint32_t h = g_cdc_rx_head;
    const uint32_t t = g_cdc_rx_tail;
    for (u32 i = 0u; i < n; ++i) {
        if ((h - t) > PHON_CDC_RX_RING_MASK) {
            break;
        }
        g_cdc_rx_ring[h & PHON_CDC_RX_RING_MASK] = pkt[i];
        h++;
    }
    g_cdc_rx_head = h;
}

/*
 * Wrap SDK cdc_desc_config (62 bytes) to insert the mandatory 4-byte USB PSTN120
 * Abstract Control Management Functional Descriptor (04 24 02 02) right after
 * cdc_head_desc (offset 22) and set 16 ms Interrupt IN interval so macOS
 * AppleUSBACMControl always enumerates /dev/cu.usbmodem* cleanly.
 */
static u32 phon_cdc_acm_desc_config(const usb_dev usb_id, u8 *ptr, u32 *cur_itf)
{
    g_cdc_control_itf = (u8)*cur_itf;
    const u32 n = cdc_desc_config(usb_id, ptr, cur_itf);
    if (n == 62u) {
        memmove(ptr + 26u, ptr + 22u, 40u);
        ptr[22] = 0x04u; /* bFunctionLength = 4 */
        ptr[23] = 0x24u; /* CS_INTERFACE */
        ptr[24] = 0x02u; /* ACM Functional Descriptor subtype */
        ptr[25] = 0x02u; /* bmCapabilities: Set_Line_Coding / Set_Control_Line_State */
        ptr[42] = 0x10u; /* EP2 IN Interrupt bInterval = 16 ms */
        return 66u;
    }
    return n;
}

bool phon_br50_usb_is_host_online(void)
{
    if (!g_usb_sie_started) {
        return false;
    }
    const uint32_t now_ms = (phon_hal_uptime_ms() | 1u);
    const uint16_t sof    = (uint16_t)usb_read_sofframe(0);
    if (sof != g_last_sof_frame) {
        g_last_sof_frame  = sof;
        g_usb_last_bus_ms = now_ms;
    }
    return (g_usb_last_bus_ms != 0u) && ((now_ms - g_usb_last_bus_ms) < 1500u);
}

extern bool phon_boot_diag_owns_usb_pins(void);

bool phon_br50_usb_is_active(void)
{
    return g_usb_sie_started;
}

void phon_br50_usb_early_attach(void)
{
    if (phon_boot_diag_owns_usb_pins()) {
        return;
    }
    g_cdc_rx_head = 0u;
    g_cdc_rx_tail = 0u;
    if (!g_usb_sie_started &&
#if PHON_ENABLE_AUDIO_CODECS
        usb_device_mode(0, SPEAKER_CLASS | CUSTOM_HID_CLASS | CDC_CLASS) == 0) {
        /* usb_device.c assigns class indices in order: SPEAKER(0), CUSTOM_HID(1), CDC(2). */
        usb_add_desc_config(0u, 2u, phon_cdc_acm_desc_config);
        (void)usb_g_ep_config(0u, USB_DIR_IN | 2u, USB_ENDPOINT_XFER_INT, 0u, g_cdc_ep2_dma, 8u);
        cdc_set_wakeup_handler(0u, phon_cdc_rx_wakeup);
        custom_hid_set_rx_hook(NULL, phon_custom_hid_rx_trampoline);
#else
        usb_device_mode(0, CDC_CLASS) == 0) {
        /* CDC-only device: class index 0 owns the full 12 Mbps Full-Speed USB SIE. */
        usb_add_desc_config(0u, 0u, phon_cdc_acm_desc_config);
        (void)usb_g_ep_config(0u, USB_DIR_IN | 2u, USB_ENDPOINT_XFER_INT, 0u, g_cdc_ep2_dma, 8u);
        cdc_set_wakeup_handler(0u, phon_cdc_rx_wakeup);
        (void)g_usb_hid_rx_cb;
#endif
        g_last_sof_frame  = (uint16_t)usb_read_sofframe(0);
        g_usb_attach_ms   = phon_hal_uptime_ms();
        g_usb_sie_started = true;
        phon_hal_wdt_kick();
        phon_hal_delay_ms(150u);
        if (phon_br50_usb_is_host_online()) {
            g_usb_last_vbus_ms = phon_hal_uptime_ms();
        }
    }
}

void phon_br50_usb_shutdown(void)
{
    if (g_usb_sie_started) {
#if PHON_ENABLE_AUDIO_CODECS
        phon_br50_uac_on_usb_detach();
#endif
        g_cdc_configured = false;
        g_cdc_dtr = false;
        (void)usb_device_mode(0, 0);
        /* Power down USB PHY and release DP/DM to High-Z so no pull-up/PHY current leaks on battery */
        const phon_board_descriptor_t *bd = phon_board_descriptor();
        const u32 usb_mask = (bd != NULL)
                                 ? (BIT(bd->pin_usb_dp % 16u) | BIT(bd->pin_usb_dm % 16u))
                                 : (BIT(0) | BIT(1));
        JL_USB->CON0 = 0u;
        usb_iomode(1u);
        JL_PORTUSB->DIR |= usb_mask;
        JL_PORTUSB->DIE &= ~usb_mask;
        JL_PORTUSB->PU0 &= ~usb_mask;
        JL_PORTUSB->PD0 &= ~usb_mask;
        g_usb_sie_started = false;
        g_usb_last_bus_ms = 0u;
    }
}

static u8 phon_usb_lp_idle_query(void)
{
    return (g_usb_sie_started || phon_hal_pm_is_vbus_present()) ? 0u : 1u;
}

REGISTER_LP_TARGET(phon_usb_lp_target) = {
    .name    = "phon_usb",
    .is_idle = phon_usb_lp_idle_query,
};

int phon_hal_usb_init(phon_hal_usb_hid_rx_cb_t hid_cb)
{
    g_usb_hid_rx_cb = hid_cb;
    phon_br50_usb_early_attach();
    phon_hal_wdt_kick();
    phon_hal_delay_ms(150u);
    return PHON_OK;
}

void phon_hal_usb_poll_vbus(bool vbus_present)
{
    const uint32_t now_ms = phon_hal_uptime_ms();
    const bool host_online = phon_br50_usb_is_host_online();
    if (vbus_present || host_online) {
        g_usb_last_vbus_ms = now_ms;
        if (!g_usb_sie_started) {
            phon_br50_usb_early_attach();
        }
        return;
    }
    /* E1 power saving: detach USB SIE & PHY after boot/unplug grace window when no VBUS/host */
    if (g_usb_sie_started &&
        (now_ms - g_usb_attach_ms) >= PHON_USB_IDLE_DETACH_MS &&
        (now_ms - g_usb_last_vbus_ms) >= PHON_USB_IDLE_DETACH_MS) {
        phon_br50_usb_shutdown();
    }
}

bool phon_hal_usb_cdc_is_open(void)
{
    return g_cdc_configured && g_cdc_dtr && phon_br50_usb_is_host_online();
}

size_t phon_hal_usb_cdc_read(uint8_t *out, size_t max_len)
{
    if (out == NULL || max_len == 0u) {
        return 0u;
    }
    size_t count = 0u;
    uint32_t t = g_cdc_rx_tail;
    const uint32_t h = g_cdc_rx_head;
    while (count < max_len && t != h) {
        out[count++] = g_cdc_rx_ring[t & PHON_CDC_RX_RING_MASK];
        t++;
    }
    g_cdc_rx_tail = t;
    return count;
}

size_t phon_hal_usb_cdc_write(const uint8_t *data, size_t len)
{
    if (!g_cdc_configured || !phon_br50_usb_is_host_online() || data == NULL || len == 0u) {
        return 0u;
    }
    size_t sent = 0u;
    unsigned retries = 0u;
    while (sent < len) {
        if (!g_cdc_configured || !phon_br50_usb_is_host_online()) { break; }
        size_t count = len - sent;
        if (count > MAXP_SIZE_CDC_BULKIN) { count = MAXP_SIZE_CDC_BULKIN; }
        const u32 written = usb_g_bulk_write(0u, CDC_DATA_EP_IN, data + sent, (u32)count);
        if (written == 0u) {
            if (++retries > 300u) { break; }
            if ((retries & 7u) == 0u) {
                (void)os_time_dly(0);
            } else {
                udelay(150u);
            }
            continue;
        }
        retries = 0u;
        sent += written;
    }
    if (sent != 0u && sent % MAXP_SIZE_CDC_BULKIN == 0u) {
        (void)usb_g_bulk_write(0u, CDC_DATA_EP_IN, NULL, 0u);
    }
    return sent;
}

int phon_hal_usb_hid_send(const uint8_t *data, size_t len)
{
#if PHON_ENABLE_AUDIO_CODECS
    if (!g_usb_sie_started || data == NULL || len == 0u || len > 64u) {
        return PHON_ERR_STATE;
    }
    const u32 sent = custom_hid_tx_data(0, data, (u32)len);
    return (sent > 0u) ? PHON_OK : PHON_ERR_IO;
#else
    (void)data;
    (void)len;
    return PHON_ERR_STATE;
#endif
}
