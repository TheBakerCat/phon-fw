#ifndef PHON_HAL_USB_H
#define PHON_HAL_USB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*phon_hal_usb_hid_rx_cb_t)(const uint8_t *data, size_t len);

int phon_hal_usb_init(phon_hal_usb_hid_rx_cb_t hid_cb);
void phon_hal_usb_poll_vbus(bool vbus_present);
bool phon_hal_usb_cdc_is_open(void);
size_t phon_hal_usb_cdc_read(uint8_t *out, size_t max_len);
size_t phon_hal_usb_cdc_write(const uint8_t *data, size_t len);
int phon_hal_usb_hid_send(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* PHON_HAL_USB_H */
