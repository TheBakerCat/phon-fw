#ifndef S40_HAL_USB_H
#define S40_HAL_USB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*s40_hal_usb_hid_rx_cb_t)(const uint8_t *data, size_t len);

int s40_hal_usb_init(s40_hal_usb_hid_rx_cb_t hid_cb);
void s40_hal_usb_poll_vbus(bool vbus_present);
bool s40_hal_usb_cdc_is_open(void);
size_t s40_hal_usb_cdc_read(uint8_t *out, size_t max_len);
size_t s40_hal_usb_cdc_write(const uint8_t *data, size_t len);
int s40_hal_usb_hid_send(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* S40_HAL_USB_H */
