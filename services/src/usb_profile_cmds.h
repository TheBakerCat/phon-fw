#ifndef PHON_USB_PROFILE_CMDS_H
#define PHON_USB_PROFILE_CMDS_H

#include <stdbool.h>
#include <stddef.h>

bool phon_usb_profile_command(const char *cmd, char *response, size_t size, int *result);

#endif
