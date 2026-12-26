/*
 * A serial port of the host, for real cabinet boards
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, see <http://www.gnu.org/licenses/>.
 */
#ifndef HW_XBOX_CHIHIRO_HOSTSERIAL_H
#define HW_XBOX_CHIHIRO_HOSTSERIAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct HostSerial HostSerial;

/* Opens "COM11" (Windows; "\\\\.\\COM11" also taken) or "/dev/ttyUSB0" at
 * `baud`, 8N1, no flow control, RTS and DTR low. NULL on failure, with the
 * reason in err. */
HostSerial *hostserial_open(const char *port, int baud, char *err, size_t errlen);
void        hostserial_close(HostSerial *hs);

/* Never blocks: whatever has arrived, up to max bytes. -1 on a lost port. */
int         hostserial_read(HostSerial *hs, uint8_t *buf, int max);
/* Queues the bytes with the driver; -1 on a lost port. */
int         hostserial_write(HostSerial *hs, const uint8_t *buf, int len);

/* The serial ports this host has now ("COM3", "/dev/ttyUSB0"...), for the
 * settings page. Returns how many names were written. */
int         hostserial_list(char names[][64], int max);

/* The modem control lines: asserted = positive RS-232 voltage. */
void        hostserial_set_rts(HostSerial *hs, bool on);
void        hostserial_set_dtr(HostSerial *hs, bool on);

#ifdef __cplusplus
}
#endif

#endif
