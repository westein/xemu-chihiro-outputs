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
#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "chihiro-jvs-passthrough.h"
#include "chihiro-hostserial.h"
#include "chihiro-log.h"

#include <string.h>

#define JVS_BAUD         115200
#define JVS_TIMEOUT_MS   40      /* an answer is ~3 ms; a board that's gone */
#define JVS_RETRY_MS     2000

static struct {
    HostSerial *port;
    char        name[64];
    bool        failed;
    int64_t     retry_at;

    bool        waiting;
    int64_t     deadline;

    /* The answer being gathered, as on the wire (escaped). */
    uint8_t     wire[300];
    int         wire_len;
    int         need;          /* unescaped bytes still due after count */
    int         got_header;    /* unescaped header bytes after SYNC: 0-2 */
    bool        esc;
    uint8_t     node;
} jp;

static int64_t now_ms(void)
{
    return qemu_clock_get_ms(QEMU_CLOCK_REALTIME);
}

bool jvs_pt_active(void)
{
    return jp.port != NULL;
}

static void jp_close(void)
{
    if (!jp.port)
        return;
    hostserial_close(jp.port);
    jp.port = NULL;
    jp.waiting = false;
    CHIHIRO_ERRF("JVS passthrough: %s closed\n", jp.name);
}

static void jp_lost(const char *what)
{
    CHIHIRO_ERRF("JVS passthrough: %s %s; closed\n", jp.name, what);
    jp_close();
    jp.failed = true;
    jp.retry_at = now_ms() + JVS_RETRY_MS;
}

const char *jvs_pt_config(bool enable, const char *port)
{
    static char msg[160];
    char err[120];

    if (!port)
        port = "";
    if (!enable || !*port) {
        jp_close();
        jp.failed = false;
        return NULL;
    }
    if (jp.port && strcmp(jp.name, port) != 0)
        jp_close();
    if (jp.port)
        return NULL;
    if (jp.failed && strcmp(jp.name, port) == 0 && now_ms() < jp.retry_at)
        return NULL;

    bool first = !jp.failed || strcmp(jp.name, port) != 0;
    snprintf(jp.name, sizeof(jp.name), "%s", port);
    jp.port = hostserial_open(port, JVS_BAUD, err, sizeof(err));
    if (!jp.port) {
        jp.failed = true;
        jp.retry_at = now_ms() + JVS_RETRY_MS;
        if (!first)
            return NULL;
        CHIHIRO_ERRF("JVS passthrough: %s\n", err);
        snprintf(msg, sizeof(msg), "JVS passthrough: %s", err);
        return msg;
    }
    jp.failed = false;
    jp.waiting = false;
    CHIHIRO_ERRF("JVS passthrough: real I/O board on %s\n", port);
    return NULL;
}

void jvs_pt_send(const uint8_t *frame, int len)
{
    uint8_t wire[600];
    int w = 0;

    if (!jp.port || len < 4 || frame[0] != 0xE0)
        return;

    /* Escape everything after SYNC: E0 and D0 become D0 and the byte - 1. */
    wire[w++] = 0xE0;
    for (int i = 1; i < len && w < (int)sizeof(wire) - 2; i++) {
        if (frame[i] == 0xE0 || frame[i] == 0xD0) {
            wire[w++] = 0xD0;
            wire[w++] = frame[i] - 1;
        } else {
            wire[w++] = frame[i];
        }
    }
    CHIHIRO_LOG_HEX(JVS, wire, w, "JVS passthrough: to board:");

    /* A broadcast gets no answer, except Set Address (the board taking it
     * answers). Anything else addressed to a board does. */
    bool answered = frame[1] != 0xFF || frame[3] == 0xF1;

    /* Drop anything stale (a late answer, our own echo) before sending. */
    {
        uint8_t junk[64];
        while (hostserial_read(jp.port, junk, sizeof(junk)) > 0) {
        }
    }
    if (hostserial_write(jp.port, wire, w) < 0) {
        jp_lost("stopped taking data");
        return;
    }
    if (answered) {
        jp.waiting = true;
        jp.deadline = now_ms() + JVS_TIMEOUT_MS;
        jp.wire_len = 0;
        jp.got_header = 0;
        jp.need = 0;
        jp.esc = false;
    }
}

/* Feed one byte off the wire; true when an answer to the host is complete. */
static bool jp_feed(uint8_t b)
{
    if (b == 0xE0) {                 /* SYNC always starts a frame */
        jp.wire_len = 0;
        jp.wire[jp.wire_len++] = b;
        jp.got_header = 0;
        jp.need = 0;
        jp.esc = false;
        return false;
    }
    if (jp.wire_len == 0)
        return false;                /* not inside a frame */
    if (jp.wire_len >= (int)sizeof(jp.wire)) {
        jp.wire_len = 0;             /* runaway: wait for the next SYNC */
        return false;
    }
    jp.wire[jp.wire_len++] = b;

    if (b == 0xD0 && !jp.esc) {      /* escape: the next byte counts */
        jp.esc = true;
        return false;
    }
    uint8_t v = jp.esc ? (uint8_t)(b + 1) : b;
    jp.esc = false;

    if (jp.got_header == 0) {        /* node */
        jp.node = v;
        jp.got_header = 1;
        return false;
    }
    if (jp.got_header == 1) {        /* count: data + sum */
        jp.need = v;
        jp.got_header = 2;
        return jp.need == 0 && jp.node == 0x00;
    }
    if (--jp.need > 0)
        return false;
    if (jp.node != 0x00) {           /* our own frame echoed back: skip */
        jp.wire_len = 0;
        return false;
    }
    return true;
}

bool jvs_pt_waiting(uint8_t *answer, int answer_max, int *answer_len)
{
    uint8_t buf[128];
    int n;

    *answer_len = 0;
    if (!jp.waiting)
        return false;
    if (!jp.port) {
        jp.waiting = false;
        return false;
    }

    while ((n = hostserial_read(jp.port, buf, sizeof(buf))) > 0) {
        for (int i = 0; i < n; i++) {
            if (jp_feed(buf[i])) {
                int len = jp.wire_len < answer_max ? jp.wire_len : answer_max;
                memcpy(answer, jp.wire, len);
                *answer_len = len;
                jp.waiting = false;
                jp.wire_len = 0;
                CHIHIRO_LOG_HEX(JVS, answer, len, "JVS passthrough: board ->");
                return false;
            }
        }
    }
    if (n < 0) {
        jp_lost("stopped answering");
        return false;
    }
    if (now_ms() >= jp.deadline) {
        CHIHIRO_LOGF(JVS, "JVS passthrough: no answer from the board\n");
        jp.waiting = false;
        jp.wire_len = 0;
        return false;
    }
    return true;
}
