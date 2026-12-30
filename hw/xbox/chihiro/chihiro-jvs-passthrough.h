/*
 * Chihiro JVS passthrough to a real I/O board on a host serial port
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
#ifndef HW_XBOX_CHIHIRO_JVS_PASSTHROUGH_H
#define HW_XBOX_CHIHIRO_JVS_PASSTHROUGH_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The QC firmware's JVS frames go out a USB-RS485 adapter to the cabinet's
 * own I/O board (a Namco FCA, a Sega 837-xxxx...), and its answers come back
 * to the firmware in place of the emulated board's. The emulated board still
 * sees every frame, for the sense line and the outputs the rest of the
 * emulator follows, but its answers are dropped.
 *
 * While an answer is on its way the QC's 8051 is held (an2131_run steps
 * nothing), so the firmware sees the board answer as promptly as on the
 * real bus, and the emulator never blocks waiting.
 */

/* Called every service tick with the user's settings: opens, reopens and
 * closes the port. Returns a message for the user when the port has just
 * failed to open (or was lost), NULL otherwise. */
const char *jvs_pt_config(bool enable, const char *port);

bool jvs_pt_active(void);

/* A whole unescaped frame from the firmware (SYNC, node, count, data, sum).
 * Sends it, escaped, and starts waiting when the frame wants an answer.
 * For a switch poll answered before, returns the board's last answer to it
 * (escaped, as on the wire) for the firmware to have at once; the new answer
 * then only refreshes that copy. Returns 0 when the firmware must wait. */
int jvs_pt_send(const uint8_t *frame, int len, uint8_t *answer, int answer_max);

/* Whether an answer is still awaited. Polls the port: when the board's
 * whole answer is in, it is copied out (escaped, as on the wire) and the
 * wait ends; it also ends after a timeout, with nothing copied (the
 * firmware then sees a board that didn't answer). */
bool jvs_pt_waiting(uint8_t *answer, int answer_max, int *answer_len);

/* Whether the cabinet's View Change and Mode Change buttons have both been
 * held for `hold_ms` (read from the board's answers to the game's switch
 * polls). Lets the player quit the emulator from the cabinet. */
bool jvs_pt_exit_combo_held(int hold_ms);

#ifdef __cplusplus
}
#endif

#endif
