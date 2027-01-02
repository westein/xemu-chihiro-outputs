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

    /* The request now being answered (unescaped), to find the switches in
     * its answer. */
    uint8_t     req[256];
    int         req_len;
    int64_t     combo_since;   /* when View + Mode were first seen held; 0 = not */

    /* Switch polls are answered at once from the board's latest readings,
     * while the real answer comes in behind it and refreshes them. Holding
     * the QC for every poll made each one ~6 ms late, and Maximum Tune then
     * reported Error 11 under load.
     *
     * The readings are kept per set of input commands, ignoring output
     * commands (lamps and the like), so polls that differ only in their
     * outputs share one copy: Maximum Tune sends "20 21 22 23 + 32" most
     * of the time and the same without 32 now and then, and separate copies
     * made the rare one ~300 ms stale, so coins, buttons and gears seemed
     * to go back and forth (extra credits, double presses, slow shifts). */
    bool        background;    /* the answer in flight only refreshes the cache */
    int64_t     last_poll_us;
    unsigned    bg_calls;
    struct {
        uint8_t key[64];       /* the input commands with their arguments */
        int     key_len;
        uint8_t data[256];     /* status, then each input command's report + data */
        int     data_len;
    } cache[4];
    int         cache_next;
} jp;

static int64_t now_ms(void)
{
    return qemu_clock_get_ms(QEMU_CLOCK_REALTIME);
}

static int64_t now_us(void)
{
    return qemu_clock_get_us(QEMU_CLOCK_REALTIME);
}

static int jp_cmd_sizes(const uint8_t *req, int left, int *args);

#define JP_NCACHE ((int)(sizeof(jp.cache) / sizeof(jp.cache[0])))

/* The input commands of an addressed request that starts with a switch read,
 * with their arguments, as the cache key. False if it has a command whose
 * size isn't known, or no input command at all. Commands whose answer is
 * only the report byte (outputs, coin changes) are left out. */
static bool jp_key(const uint8_t *frame, int len, uint8_t *key, int *key_len)
{
    int q = 3, end = len - 1, k = 0;

    if (len < 5 || len > 64 || frame[1] == 0xFF || frame[3] != 0x20)
        return false;
    while (q < end) {
        int args, size = jp_cmd_sizes(frame + q, end - q, &args);
        if (size < 0 || q + 1 + args > end)
            return false;
        if (size > 0) {
            memcpy(key + k, frame + q, 1 + args);
            k += 1 + args;
        }
        q += 1 + args;
    }
    *key_len = k;
    return k > 0;
}

static int jp_cache_find(const uint8_t *key, int key_len)
{
    for (int i = 0; i < JP_NCACHE; i++) {
        if (jp.cache[i].key_len == key_len && jp.cache[i].data_len > 0 &&
            memcmp(jp.cache[i].key, key, key_len) == 0)
            return i;
    }
    return -1;
}

/* True if the frame (SYNC, node, count, commands, sum) has this command. */
static bool jp_frame_has(const uint8_t *frame, int len, uint8_t cmd)
{
    int q = 3, end = len - 1;
    while (q < end) {
        int args;
        if (frame[q] == cmd)
            return true;
        if (jp_cmd_sizes(frame + q, end - q, &args) < 0)
            return true;                 /* can't tell: assume it might */
        q += 1 + args;
    }
    return false;
}

static int jp_unescape(const uint8_t *wire, int wire_len, uint8_t *out, int max)
{
    int n = 0;
    bool esc = false;
    for (int i = 1; i < wire_len && n < max; i++) {
        if (wire[i] == 0xD0 && !esc) {
            esc = true;
            continue;
        }
        out[n++] = esc ? (uint8_t)(wire[i] + 1) : wire[i];
        esc = false;
    }
    return n;
}

/* Keeps the readings from the board's answer to the request just sent. */
static void jp_cache_store(void)
{
    uint8_t key[64], ans[300], data[256];
    int key_len, n, d = 0;

    if (!jp_key(jp.req, jp.req_len, key, &key_len))
        return;
    int i = jp_cache_find(key, key_len);
    n = jp_unescape(jp.wire, jp.wire_len, ans, sizeof(ans));
    /* ans: node, count, status, reports and data, sum */
    if (n < 5 || ans[2] != 0x01)
        goto drop;
    data[d++] = ans[2];
    int r = 3, q = 3, end = jp.req_len - 1;
    while (q < end) {
        int args, size = jp_cmd_sizes(jp.req + q, end - q, &args);
        if (size < 0 || r + size >= n - 1 || ans[r] != 0x01)
            goto drop;
        if (size > 0) {
            if (d + 1 + size > (int)sizeof(data))
                goto drop;
            memcpy(data + d, ans + r, 1 + size);
            d += 1 + size;
        }
        r += 1 + size;
        q += 1 + args;
    }
    if (i < 0) {
        i = jp.cache_next;
        jp.cache_next = (jp.cache_next + 1) % JP_NCACHE;
        memcpy(jp.cache[i].key, key, key_len);
        jp.cache[i].key_len = key_len;
    }
    memcpy(jp.cache[i].data, data, d);
    jp.cache[i].data_len = d;
    return;
drop:
    if (i >= 0)
        jp.cache[i].data_len = 0;      /* odd answer: the next poll waits */
}

/* Builds the answer to this request from the cached readings, escaped as on
 * the wire; 0 if there are none. */
static int jp_cache_answer(const uint8_t *frame, int len, uint8_t *wire, int max)
{
    uint8_t key[64], ans[300];
    int key_len, n = 0;

    if (!jp_key(frame, len, key, &key_len))
        return 0;
    int i = jp_cache_find(key, key_len);
    if (i < 0)
        return 0;

    const uint8_t *data = jp.cache[i].data;
    int d = 1;
    ans[n++] = 0x00;                   /* to the host */
    ans[n++] = 0;                      /* count, below */
    ans[n++] = data[0];                /* status */
    int q = 3, end = len - 1;
    while (q < end) {
        int args, size = jp_cmd_sizes(frame + q, end - q, &args);
        if (size > 0) {
            memcpy(ans + n, data + d, 1 + size);
            n += 1 + size;
            d += 1 + size;
        } else {
            ans[n++] = 0x01;           /* report: done */
        }
        q += 1 + args;
        if (n > (int)sizeof(ans) - 64)
            return 0;
    }
    ans[1] = (uint8_t)(n - 2 + 1);     /* status .. last data, plus the sum */
    uint8_t sum = 0;
    for (int k = 0; k < n; k++)
        sum += ans[k];
    ans[n++] = sum;

    int w = 0;
    wire[w++] = 0xE0;
    for (int k = 0; k < n; k++) {
        if (w + 2 > max)
            return 0;
        if (ans[k] == 0xE0 || ans[k] == 0xD0) {
            wire[w++] = 0xD0;
            wire[w++] = ans[k] - 1;
        } else {
            wire[w++] = ans[k];
        }
    }
    return w;
}

static void jp_cache_clear(void)
{
    memset(jp.cache, 0, sizeof(jp.cache));
    jp.cache_next = 0;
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
    jp.background = false;
    jp.combo_since = 0;
    jp_cache_clear();
    CHIHIRO_ERRF("JVS passthrough: real I/O board on %s\n", port);
    return NULL;
}

static bool jp_pump(uint8_t *answer, int answer_max, int *answer_len);

int jvs_pt_send(const uint8_t *frame, int len, uint8_t *answer, int answer_max)
{
    uint8_t wire[600];
    int w = 0;

    if (!jp.port || len < 4 || frame[0] != 0xE0)
        return 0;

    /* The bus carries one exchange at a time: let an answer still coming in
     * behind a cached one finish first (it normally has, ~6 ms after). */
    while (jp.waiting && jp.port) {
        int dummy;
        if (!jp_pump(NULL, 0, &dummy))
            break;
        g_usleep(200);
    }
    if (!jp.port)
        return 0;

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
    if (frame[1] == 0xFF && frame[3] == 0xF0)
        jp_cache_clear();               /* a bus reset: start afresh */
    else if (frame[1] != 0xFF &&
             (jp_frame_has(frame, len, 0x30) || jp_frame_has(frame, len, 0x31)))
        jp_cache_clear();               /* coins changed: no stale counts */

    /* Drop anything stale (a late answer, our own echo) before sending. */
    {
        uint8_t junk[64];
        while (hostserial_read(jp.port, junk, sizeof(junk)) > 0) {
        }
    }
    if (hostserial_write(jp.port, wire, w) < 0) {
        jp_lost("stopped taking data");
        return 0;
    }
    if (!answered)
        return 0;

    jp.req_len = len < (int)sizeof(jp.req) ? len : (int)sizeof(jp.req);
    memcpy(jp.req, frame, jp.req_len);
    jp.waiting = true;
    jp.deadline = now_ms() + JVS_TIMEOUT_MS;
    jp.wire_len = 0;
    jp.got_header = 0;
    jp.need = 0;
    jp.esc = false;
    jp.last_poll_us = 0;

    int c = jp_cache_answer(frame, len, answer, answer_max);
    if (c > 0) {
        jp.background = true;
        CHIHIRO_LOG_HEX(JVS, answer, c, "JVS passthrough: to game (cache):");
        return c;
    }
    jp.background = false;
    return 0;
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

/* The bytes each command's answer carries after its report byte, and the
 * argument bytes it takes, for the commands games mix with the switch poll.
 * -1: unknown (stop looking). */
static int jp_cmd_sizes(const uint8_t *req, int left, int *args)
{
    switch (req[0]) {
    case 0x11: case 0x12: case 0x13: *args = 0; return 1;
    case 0x20: *args = 2; return left > 2 ? 1 + req[1] * req[2] : -1;
    case 0x21: *args = 1; return left > 1 ? 2 * req[1] : -1;
    case 0x22: case 0x23: *args = 1; return left > 1 ? 2 * req[1] : -1;
    case 0x25: *args = 1; return 4;
    case 0x30: case 0x31: *args = 3; return 0;
    case 0x32: *args = left > 1 ? 1 + req[1] : 1; return 0;
    case 0x33: *args = left > 1 ? 1 + 2 * req[1] : 1; return 0;
    case 0x37: case 0x38: *args = 2; return 0;
    default: return -1;
    }
}

/* Watch the switch answer for the exit combo: the cabinet's View Change and
 * Mode Change buttons (player 1's second switch byte, bits 1 and 0, where
 * the Namco FCA of a Maximum Tune cabinet reports them). */
static void jp_watch_switches(const uint8_t *wire, int wire_len)
{
    uint8_t ans[256];
    int n = 0;
    bool esc = false;

    for (int i = 1; i < wire_len && n < (int)sizeof(ans); i++) {
        if (wire[i] == 0xD0 && !esc) {
            esc = true;
            continue;
        }
        ans[n++] = esc ? (uint8_t)(wire[i] + 1) : wire[i];
        esc = false;
    }
    /* ans: node, count, status, then each command's report and data. */
    if (n < 4 || ans[2] != 0x01 || jp.req_len < 5)
        return;

    int r = 3;                          /* in the answer */
    int q = 3;                          /* in the request: after SYNC, node, count */
    int req_end = jp.req_len - 1;       /* the checksum isn't a command */
    while (q < req_end && r < n - 1) {
        int args, size = jp_cmd_sizes(jp.req + q, req_end - q, &args);
        if (size < 0 || ans[r] != 0x01)
            return;
        if (jp.req[q] == 0x20 && size >= 3) {
            bool held = (ans[r + 3] & 0x03) == 0x03;
            if (!held)
                jp.combo_since = 0;
            else if (!jp.combo_since)
                jp.combo_since = now_ms();
            return;
        }
        r += 1 + size;
        q += 1 + args;
    }
}

bool jvs_pt_exit_combo_held(int hold_ms)
{
    return jp.port && jp.combo_since && now_ms() - jp.combo_since >= hold_ms;
}

/* Reads what the board has sent. True while the answer is still coming.
 * A finished answer refreshes the cache, and is copied out unless it was
 * already answered from the cache. */
static bool jp_pump(uint8_t *answer, int answer_max, int *answer_len)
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
                CHIHIRO_LOG_HEX(JVS, jp.wire, jp.wire_len,
                                "JVS passthrough: board ->%s",
                                jp.background ? " (cache)" : "");
                jp_watch_switches(jp.wire, jp.wire_len);
                jp_cache_store();
                if (!jp.background && answer) {
                    int len = jp.wire_len < answer_max ? jp.wire_len : answer_max;
                    memcpy(answer, jp.wire, len);
                    *answer_len = len;
                }
                jp.waiting = false;
                jp.background = false;
                jp.wire_len = 0;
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
        jp.background = false;
        jp.wire_len = 0;
        return false;
    }
    return true;
}

bool jvs_pt_waiting(uint8_t *answer, int answer_max, int *answer_len)
{
    *answer_len = 0;
    if (!jp.waiting)
        return false;
    if (jp.background) {
        /* The QC runs on; look at the port every half millisecond, not on
         * every 8051 instruction (this is called before each one, so even
         * the clock is read only every 256th call). */
        if (++jp.bg_calls & 0xFF)
            return false;
        int64_t t = now_us();
        if (t - jp.last_poll_us < 500)
            return false;
        jp.last_poll_us = t;
        jp_pump(NULL, 0, answer_len);
        return false;
    }
    return jp_pump(answer, answer_max, answer_len);
}
