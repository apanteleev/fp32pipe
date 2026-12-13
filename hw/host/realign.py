#!/usr/bin/env python3
"""Re-align the FPGA link's 11-byte frame phase.

After a baud mismatch (e.g. bytes sent at 921600 to a 115200-hardwired FPGA),
the link's RX byte counter can sit offset by k (0..10) bytes, so every
well-formed 11-byte request is read as a rotated frame -> BAD_CHK.

Protocol fact (PROTOCOL.md): the device answers EXACTLY one 7-byte response
per 11 bytes it receives, in order. So sending 12 bytes (1 stray + an 11-byte
PING) always completes exactly one frame (the stray byte finishes the
partial one) and shifts the counter by +1 mod 11. If the counter was exactly
10 before the stray byte, the PING then lands in its own frame and the
SECOND response is a clean PING (status OK, res = a^b).

Trying the 12-byte pattern up to 11 times therefore covers all 11 possible
offsets: attempt i succeeds iff the offset at that moment is 10, and every
failed attempt shifts the offset by exactly +1.
"""
import os
import select
import struct
import sys
import termios
import time
import tty

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB1"
A, B = 0x12345678, 0x9ABCDEF0


def bchk(*bs):
    return sum(bs) & 0xFF


def pack(cmd, a, b):
    ab = struct.pack("<II", a, b)
    body = bytes([cmd]) + ab + bytes([0])
    return body + bytes([bchk(cmd, *ab, 0)])


PING = pack(0, A, B)
assert len(PING) == 11

fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY)
tty.setraw(fd)
at = termios.tcgetattr(fd)
at[2] = (at[2] & ~termios.CBAUD) | termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, at)


def drain(t=0.15):
    end = time.time() + t
    while time.time() < end:
        r, _, _ = select.select([fd], [], [], 0.02)
        if r:
            os.read(fd, 512)


def readn(n, timeout):
    buf = b""
    end = time.time() + timeout
    while len(buf) < n and time.time() < end:
        r, _, _ = select.select([fd], [], [], max(0.001, end - time.time()))
        if r:
            c = os.read(fd, n - len(buf))
            if c:
                buf += c
    return buf


def is_ping_ok(rsp):
    return (len(rsp) == 7 and rsp[0] == 0x00
            and rsp[1:5] == struct.pack("<I", A ^ B)
            and rsp[5] == 0x00 and rsp[6] == bchk(*rsp[:6]))


drain(0.2)
for attempt in range(1, 12):
    os.write(fd, b"\x55" + PING)            # 12 bytes: stray + PING
    f1 = readn(7, 1.0)                      # frame 1: always a rotated mix
    f2 = readn(7, 0.25)                     # present ONLY if the PING aligned
    if is_ping_ok(f2):
        print("REALIGNED after %d attempt(s): PING OK (%s)"
              % (attempt, " ".join("%02x" % c for c in f2)))
        # one clean PING to confirm the phase holds
        os.write(fd, PING)
        f3 = readn(7, 1.0)
        print("confirm:", "OK" if is_ping_ok(f3) else "STILL BAD (%s)"
              % " ".join("%02x" % c for c in f3))
        os.close(fd)
        sys.exit(0 if is_ping_ok(f3) else 1)
    drain(0.05)

print("FAILED: not aligned after 11 attempts - the RX state machine may be "
      "stuck, not just phase-shifted (press BTNC or JTAG-reset the board)")
os.close(fd)
sys.exit(1)
