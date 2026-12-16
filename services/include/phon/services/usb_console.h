/*
 * Phon S40 Firmware — USB-C CDC CLI & Custom HID Rescue
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef PHON_SERVICES_USB_CONSOLE_H
#define PHON_SERVICES_USB_CONSOLE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHON_USB_HID_DFU_ESCAPE_B0       0x53u /* 'S' */
#define PHON_USB_HID_DFU_ESCAPE_B1       0x34u /* '4' */
#define PHON_USB_HID_DFU_ESCAPE_B2       0x30u /* '0' */
#define PHON_USB_HID_DFU_ESCAPE_B3       0xDFu

int phon_usb_console_init(void);
void phon_usb_console_poll(bool vbus_present);

void phon_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
size_t phon_usb_console_read_log_ring(char *out_buf, size_t max_len);
size_t phon_log_peek_tail(char *out_buf, size_t max_len);
uint32_t phon_log_read_snapshot(uint32_t offset, char *out_buf, uint32_t max_len, uint32_t *out_total_bytes);

int phon_usb_console_handle_command(const char *cmd_line, char *resp_buf, size_t resp_max);
void phon_usb_console_status_poll(void);
void phon_usb_console_status_cancel(void);
void phon_usb_console_set_pnp_save_cb(void (*cb)(void));
void phon_usb_console_rx_bytes(const uint8_t *data, size_t len);
int phon_usb_custom_hid_rx(const uint8_t *report, size_t len, uint8_t *tx_resp, size_t tx_max);

#ifdef __cplusplus
}
#endif

#endif /* PHON_SERVICES_USB_CONSOLE_H */
