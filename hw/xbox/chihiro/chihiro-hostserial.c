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
#ifndef HOSTSERIAL_STANDALONE
#include "qemu/osdep.h"
#endif
#include "chihiro-hostserial.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <windows.h>

struct HostSerial {
    HANDLE h;
};

HostSerial *hostserial_open(const char *port, int baud, char *err, size_t errlen)
{
    char path[64];
    HANDLE h;
    DCB dcb;
    COMMTIMEOUTS to;

    if (!port || !*port) {
        snprintf(err, errlen, "no port set");
        return NULL;
    }
    /* COM10 and up only open through the device namespace. */
    if (strncmp(port, "\\\\.\\", 4) == 0)
        snprintf(path, sizeof(path), "%s", port);
    else
        snprintf(path, sizeof(path), "\\\\.\\%s", port);

    h = CreateFileA(path, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING,
                    0, NULL);
    if (h == INVALID_HANDLE_VALUE) {
        snprintf(err, errlen, "can't open %s (error %lu)", port,
                 (unsigned long)GetLastError());
        return NULL;
    }

    memset(&dcb, 0, sizeof(dcb));
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(h, &dcb)) {
        snprintf(err, errlen, "%s is not a serial port", port);
        CloseHandle(h);
        return NULL;
    }
    dcb.BaudRate = (DWORD)baud;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fNull = FALSE;
    dcb.fAbortOnError = FALSE;
    dcb.fDtrControl = DTR_CONTROL_DISABLE;
    dcb.fRtsControl = RTS_CONTROL_DISABLE;
    if (!SetCommState(h, &dcb)) {
        snprintf(err, errlen, "%s refused %d baud 8N1", port, baud);
        CloseHandle(h);
        return NULL;
    }

    /* Reads return at once with whatever is there; writes never hang. */
    memset(&to, 0, sizeof(to));
    to.ReadIntervalTimeout = MAXDWORD;
    to.ReadTotalTimeoutMultiplier = 0;
    to.ReadTotalTimeoutConstant = 0;
    to.WriteTotalTimeoutMultiplier = 0;
    to.WriteTotalTimeoutConstant = 50;
    SetCommTimeouts(h, &to);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
    EscapeCommFunction(h, CLRRTS);
    EscapeCommFunction(h, CLRDTR);

    HostSerial *hs = calloc(1, sizeof(*hs));
    hs->h = h;
    return hs;
}

void hostserial_close(HostSerial *hs)
{
    if (!hs)
        return;
    EscapeCommFunction(hs->h, CLRRTS);
    EscapeCommFunction(hs->h, CLRDTR);
    CloseHandle(hs->h);
    free(hs);
}

int hostserial_read(HostSerial *hs, uint8_t *buf, int max)
{
    DWORD got = 0;
    if (!ReadFile(hs->h, buf, (DWORD)max, &got, NULL))
        return -1;
    return (int)got;
}

int hostserial_write(HostSerial *hs, const uint8_t *buf, int len)
{
    DWORD put = 0;
    if (!WriteFile(hs->h, buf, (DWORD)len, &put, NULL))
        return -1;
    return (int)put;
}

int hostserial_list(char names[][64], int max)
{
    char target[256];
    int n = 0;

    for (int i = 1; i <= 64 && n < max; i++) {
        char name[16];
        snprintf(name, sizeof(name), "COM%d", i);
        if (QueryDosDeviceA(name, target, sizeof(target)))
            snprintf(names[n++], 64, "%s", name);
    }
    return n;
}

void hostserial_set_rts(HostSerial *hs, bool on)
{
    EscapeCommFunction(hs->h, on ? SETRTS : CLRRTS);
}

void hostserial_set_dtr(HostSerial *hs, bool on)
{
    EscapeCommFunction(hs->h, on ? SETDTR : CLRDTR);
}

#else /* POSIX */
#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <termios.h>
#include <unistd.h>
#include <sys/ioctl.h>

struct HostSerial {
    int fd;
};

static speed_t baud_constant(int baud)
{
    switch (baud) {
    case 1200:   return B1200;
    case 2400:   return B2400;
    case 4800:   return B4800;
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    default:     return 0;
    }
}

HostSerial *hostserial_open(const char *port, int baud, char *err, size_t errlen)
{
    struct termios t;
    speed_t sp = baud_constant(baud);
    int fd, bits;

    if (!port || !*port) {
        snprintf(err, errlen, "no port set");
        return NULL;
    }
    if (!sp) {
        snprintf(err, errlen, "unsupported baud rate %d", baud);
        return NULL;
    }
    fd = open(port, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        snprintf(err, errlen, "can't open %s: %s", port, strerror(errno));
        return NULL;
    }
    if (tcgetattr(fd, &t) < 0) {
        snprintf(err, errlen, "%s is not a serial port", port);
        close(fd);
        return NULL;
    }
    cfmakeraw(&t);
    t.c_cflag &= ~(CSTOPB | PARENB | CSIZE | CRTSCTS);
    t.c_cflag |= CS8 | CLOCAL | CREAD;
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    cfsetispeed(&t, sp);
    cfsetospeed(&t, sp);
    if (tcsetattr(fd, TCSANOW, &t) < 0) {
        snprintf(err, errlen, "%s refused %d baud 8N1", port, baud);
        close(fd);
        return NULL;
    }
    tcflush(fd, TCIOFLUSH);
    bits = TIOCM_RTS | TIOCM_DTR;
    ioctl(fd, TIOCMBIC, &bits);

    HostSerial *hs = calloc(1, sizeof(*hs));
    hs->fd = fd;
    return hs;
}

void hostserial_close(HostSerial *hs)
{
    int bits = TIOCM_RTS | TIOCM_DTR;
    if (!hs)
        return;
    ioctl(hs->fd, TIOCMBIC, &bits);
    close(hs->fd);
    free(hs);
}

int hostserial_read(HostSerial *hs, uint8_t *buf, int max)
{
    ssize_t n = read(hs->fd, buf, (size_t)max);
    if (n < 0)
        return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
    return (int)n;
}

int hostserial_write(HostSerial *hs, const uint8_t *buf, int len)
{
    ssize_t n = write(hs->fd, buf, (size_t)len);
    if (n < 0)
        return (errno == EAGAIN || errno == EINTR) ? 0 : -1;
    return (int)n;
}

int hostserial_list(char names[][64], int max)
{
    static const char *const patterns[] = {
        "/dev/ttyUSB*", "/dev/ttyACM*", "/dev/cu.usbserial*", "/dev/ttyS*",
    };
    int n = 0;

    for (size_t p = 0; p < sizeof(patterns) / sizeof(patterns[0]); p++) {
        glob_t g;
        if (glob(patterns[p], 0, NULL, &g) != 0)
            continue;
        for (size_t i = 0; i < g.gl_pathc && n < max; i++)
            snprintf(names[n++], 64, "%s", g.gl_pathv[i]);
        globfree(&g);
    }
    return n;
}

static void set_line(HostSerial *hs, int bit, bool on)
{
    ioctl(hs->fd, on ? TIOCMBIS : TIOCMBIC, &bit);
}

void hostserial_set_rts(HostSerial *hs, bool on) { set_line(hs, TIOCM_RTS, on); }
void hostserial_set_dtr(HostSerial *hs, bool on) { set_line(hs, TIOCM_DTR, on); }
#endif
