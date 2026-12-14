/*
 * JL7083F6 (br50) Real Full-Speed USB SIE Composite Device (CDC ACM + Custom HID)
 *
 * Drives the real JieLi USB device stack (usb_config.c / usb_device.c / cdc.c /
 * custom_hid.c) with IAD composite descriptor (0xEF/0x02/0x01) so macOS enumerates
 * /dev/cu.usbmodem* + Custom HID ("Haylou S40 OpenFW") with zero PII in serials.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "s40/hal/types.h"
#include "s40/hal/pm.h"
#include "s40/hal/usb.h"

#include "app_config.h"
#include "system/includes.h"
#include "asm/power_interface.h"
#include "power/power_manage.h"
#include "usb/device/usb_stack.h"
#include "usb/device/descriptor.h"
#include "usb/device/cdc.h"
#include "usb/device/cdc_defs.h"
#include "usb/device/custom_hid.h"
#include "uac_player.h"

static s40_hal_usb_hid_rx_cb_t g_usb_hid_rx_cb = NULL;
static bool     g_usb_sie_started  = false;
static volatile bool g_cdc_configured;
static volatile bool g_cdc_dtr;
static u8 g_cdc_control_itf = 0xffu;
static uint16_t g_last_sof_frame   = 0u;
static uint32_t g_usb_last_bus_ms  = 0u;
static uint32_t g_usb_attach_ms    = 0u;
static uint32_t g_usb_last_vbus_ms = 0u;
#define S40_USB_IDLE_DETACH_MS       4000u
static u32      g_usb_host_type[USB_MAX_HW_NUM];
static u8       g_cdc_ep2_dma[16] __attribute__((aligned(8)));

static const u8 k_s40_usb_dev_desc[USB_DT_DEVICE_SIZE] = {
    USB_DT_DEVICE_SIZE, USB_DT_DEVICE, 0x00, 0x02, 0xEF, 0x02, 0x01, EP0_SETUP_LEN,
    0x54, 0x36, /* VID 0x3654 */ 0x40, 0x53, /* PID 0x5340 ("S40") */
    0x00, 0x02, 0x01, 0x02, 0x03, 0x01
};
static const u8 k_s40_usb_cfg_desc[USB_DT_CONFIG_SIZE] = {
    USB_DT_CONFIG_SIZE, USB_DT_CONFIG, 0, 0, 0, 0x01, 0x00, 0x80, 50 /* 100 mA */
};
static const u8 k_s40_lang_str[] = { 0x04, 0x03, 0x09, 0x04 };
static const u8 k_s40_mfg_str[] = {
    32, 0x03, 'H',0,'u',0,'y',0,'l',0,'o',0,' ',0,'O',0,'p',0,'e',0,'n',0,'A',0,'u',0,'d',0,'i',0,'o',0
};
static const u8 k_s40_prod_str[] = {
    36, 0x03, 'H',0,'a',0,'y',0,'l',0,'o',0,'u',0,' ',0,'S',0,'4',0,'0',0,' ',0,'O',0,'p',0,'e',0,'n',0,'F',0,'W',0
};
static const u8 k_s40_serial_str[] = {
    26, 0x03, 'S',0,'4',0,'0',0,'-',0,'0',0,'0',0,'0',0,'0',0,'0',0,'0',0,'0',0,'1',0
};

void get_device_descriptor(u8 *ptr)  { memcpy(ptr, k_s40_usb_dev_desc, sizeof(k_s40_usb_dev_desc)); }
void get_language_str(u8 *ptr)       { memcpy(ptr, k_s40_lang_str, sizeof(k_s40_lang_str)); }
void get_manufacture_str(u8 *ptr)    { memcpy(ptr, k_s40_mfg_str, sizeof(k_s40_mfg_str)); }
void get_product_str(u8 *ptr)        { memcpy(ptr, k_s40_prod_str, sizeof(k_s40_prod_str)); }
void get_iserialnumber_str(u8 *ptr)  { memcpy(ptr, k_s40_serial_str, sizeof(k_s40_serial_str)); }
const u8 *usb_get_config_desc(void)  { return k_s40_usb_cfg_desc; }
const u8 *usb_get_string_desc(u32 id) { (void)id; return NULL; }
u32 usb_root2_testing(void)          { return 0u; }
void get_device_info_to_ota(void *p) { if (p != NULL) { memset(p, 0, 32u); } }
void usb_reset_host_type(const usb_dev id)     { if (id < USB_MAX_HW_NUM) { g_usb_host_type[id] = HOST_TYPE_UNKNOW; } }
u32  usb_get_host_type(const usb_dev id)       { return (id < USB_MAX_HW_NUM) ? g_usb_host_type[id] : HOST_TYPE_UNKNOW; }
void usb_set_host_type(const usb_dev id, u32 t){ if (id < USB_MAX_HW_NUM) { g_usb_host_type[id] = t; } }
u32  check_ep_vaild(u32 ep)                    { return (ep <= 4u) ? 1u : 0u; }

static u32 s40_usb_setup_filter(struct usb_device_t *usb_device, struct usb_ctrlrequest *req)
{
    const u32 recip = req->bRequestType & USB_RECIP_MASK;
    u8 *tx_payload  = usb_get_setup_buffer(usb_device);
    g_usb_last_bus_ms = (s40_hal_uptime_ms() | 1u);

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
            s40_hal_pm_reboot_maskrom_dfu();
        }
        return 1u;
    }
    return 0u;
}

void user_setup_filter_install(struct usb_device_t *usb_device)
{
    usb_set_setup_hook(usb_device, s40_usb_setup_filter);
}

static void s40_custom_hid_rx_trampoline(void *priv, u8 *buf, u32 len)
{
    (void)priv;
    if (g_usb_hid_rx_cb != NULL && buf != NULL && len > 0u) {
        g_usb_hid_rx_cb(buf, (size_t)len);
    }
}

/* Leave EP1 OUT data available for the app task. */
static void s40_cdc_rx_wakeup(struct usb_device_t *dev, u32 num)
{
    (void)dev;
    (void)num;
}

/*
 * Wrap SDK cdc_desc_config (62 bytes) to insert the mandatory 4-byte USB PSTN120
 * Abstract Control Management Functional Descriptor (04 24 02 02) right after
 * cdc_head_desc (offset 22) and set 16 ms Interrupt IN interval so macOS
 * AppleUSBACMControl always enumerates /dev/cu.usbmodem* cleanly.
 */
static u32 s40_cdc_acm_desc_config(const usb_dev usb_id, u8 *ptr, u32 *cur_itf)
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

bool s40_br50_usb_is_host_online(void)
{
    if (!g_usb_sie_started) {
        return false;
    }
    const uint32_t now_ms = (s40_hal_uptime_ms() | 1u);
    const uint16_t sof    = (uint16_t)usb_read_sofframe(0);
    if (sof != g_last_sof_frame) {
        g_last_sof_frame  = sof;
        g_usb_last_bus_ms = now_ms;
    }
    return (g_usb_last_bus_ms != 0u) && ((now_ms - g_usb_last_bus_ms) < 1500u);
}

extern bool s40_boot_diag_owns_usb_pins(void);

bool s40_br50_usb_is_active(void)
{
    return g_usb_sie_started;
}

void s40_br50_usb_early_attach(void)
{
    if (s40_boot_diag_owns_usb_pins()) {
        return;
    }
    if (!g_usb_sie_started &&
        usb_device_mode(0, SPEAKER_CLASS | CUSTOM_HID_CLASS | CDC_CLASS) == 0) {
        /* usb_device.c assigns class indices in order: SPEAKER(0), CUSTOM_HID(1), CDC(2). */
        usb_add_desc_config(0u, 2u, s40_cdc_acm_desc_config);
        (void)usb_g_ep_config(0u, USB_DIR_IN | 2u, USB_ENDPOINT_XFER_INT, 0u, g_cdc_ep2_dma, 8u);
        cdc_set_wakeup_handler(0u, s40_cdc_rx_wakeup);
        custom_hid_set_rx_hook(NULL, s40_custom_hid_rx_trampoline);
        g_last_sof_frame  = (uint16_t)usb_read_sofframe(0);
        g_usb_attach_ms   = s40_hal_uptime_ms();
        g_usb_sie_started = true;
        s40_hal_wdt_kick();
        s40_hal_delay_ms(150u);
        if (s40_br50_usb_is_host_online()) {
            g_usb_last_vbus_ms = s40_hal_uptime_ms();
        }
    }
}

void s40_br50_usb_shutdown(void)
{
    if (g_usb_sie_started) {
        s40_br50_uac_on_usb_detach();
        g_cdc_configured = false;
        g_cdc_dtr = false;
        (void)usb_device_mode(0, 0);
        /* Power down USB PHY and release DP/DM to High-Z so no pull-up/PHY current leaks on battery */
        JL_USB->CON0 = 0u;
        usb_iomode(1u);
        JL_PORTUSB->DIR |= (BIT(0) | BIT(1));
        JL_PORTUSB->DIE &= ~(BIT(0) | BIT(1));
        JL_PORTUSB->PU0 &= ~(BIT(0) | BIT(1));
        JL_PORTUSB->PD0 &= ~(BIT(0) | BIT(1));
        g_usb_sie_started = false;
        g_usb_last_bus_ms = 0u;
    }
}

static u8 s40_usb_lp_idle_query(void)
{
    return (g_usb_sie_started || s40_hal_pm_is_vbus_present()) ? 0u : 1u;
}

REGISTER_LP_TARGET(s40_usb_lp_target) = {
    .name    = "s40_usb",
    .is_idle = s40_usb_lp_idle_query,
};

int s40_hal_usb_init(s40_hal_usb_hid_rx_cb_t hid_cb)
{
    g_usb_hid_rx_cb = hid_cb;
    s40_br50_usb_early_attach();
    s40_hal_wdt_kick();
    s40_hal_delay_ms(150u);
    return S40_OK;
}

void s40_hal_usb_poll_vbus(bool vbus_present)
{
    const uint32_t now_ms = s40_hal_uptime_ms();
    const bool host_online = s40_br50_usb_is_host_online();
    if (vbus_present || host_online) {
        g_usb_last_vbus_ms = now_ms;
        if (!g_usb_sie_started) {
            s40_br50_usb_early_attach();
        }
        return;
    }
    /* E1 power saving: detach USB SIE & PHY after boot/unplug grace window when no VBUS/host */
    if (g_usb_sie_started &&
        (now_ms - g_usb_attach_ms) >= S40_USB_IDLE_DETACH_MS &&
        (now_ms - g_usb_last_vbus_ms) >= S40_USB_IDLE_DETACH_MS) {
        s40_br50_usb_shutdown();
    }
}

bool s40_hal_usb_cdc_is_open(void)
{
    return g_cdc_configured && g_cdc_dtr && s40_br50_usb_is_host_online();
}

size_t s40_hal_usb_cdc_read(uint8_t *out, size_t max_len)
{
    if (!g_cdc_configured || !s40_br50_usb_is_host_online() || out == NULL || max_len == 0u) {
        return 0u;
    }
    /* The SDK cdc_read_data gate requires a GET_LINE_CODING request. */
    uint8_t packet[MAXP_SIZE_CDC_BULKOUT];
    size_t count = usb_g_bulk_read(0u, CDC_DATA_EP_OUT, packet, sizeof(packet), 0u);
    if (count > max_len) { count = max_len; }
    memcpy(out, packet, count);
    return count;
}

size_t s40_hal_usb_cdc_write(const uint8_t *data, size_t len)
{
    if (!g_cdc_configured || !s40_br50_usb_is_host_online() || data == NULL || len == 0u) {
        return 0u;
    }
    size_t sent = 0u;
    while (sent < len) {
        size_t count = len - sent;
        if (count > MAXP_SIZE_CDC_BULKIN) { count = MAXP_SIZE_CDC_BULKIN; }
        const u32 written = usb_g_bulk_write(0u, CDC_DATA_EP_IN, data + sent, (u32)count);
        if (written == 0u) { break; }
        sent += written;
    }
    if (sent != 0u && sent % MAXP_SIZE_CDC_BULKIN == 0u) {
        (void)usb_g_bulk_write(0u, CDC_DATA_EP_IN, NULL, 0u);
    }
    return sent;
}

int s40_hal_usb_hid_send(const uint8_t *data, size_t len)
{
    if (!g_usb_sie_started || data == NULL || len == 0u || len > 64u) {
        return S40_ERR_STATE;
    }
    const u32 sent = custom_hid_tx_data(0, data, (u32)len);
    return (sent > 0u) ? S40_OK : S40_ERR_IO;
}
