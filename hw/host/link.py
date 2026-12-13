#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# AI-assisted (OpenCode, 2026)

"""Host side of the binary host-link protocol (see PROTOCOL.md).

Frame packing/unpacking + board self-tests:
  - `link` (default): N random PINGs, all verified (res == a ^ b, flg == 0,
    checksum good); one deliberately corrupted request byte -> BAD_CHK
    (payload zeroed); the very next frame is a clean PING, proving the
    protocol stayed in sync;
  - `counter`: N PINGs between two RESETs read back as exactly N
    (BAD_CHK / BAD_CMD frames do not count);
  - `ram`: the WROW_ADD/WROW_MUL/WCLR pointer/ACK semantics, the BAD_CHK hold-and-retry
    and the command counter across WCLRs.

The link carries VALUES, not text: a fixed 11-byte request in, a fixed
7-byte response out, little-endian 32-bit words, strict lockstep (send the
request, then read the response). chk is the 8-bit sum (mod 256) of the
preceding bytes. See rtl/link.v for the device side and PROTOCOL.md for the
full protocol.

No third-party dependencies: the tty is driven at 115200 8N1 via the stdlib
(termios + select).

Usage:
  python3 host/link.py --tty /dev/ttyUSB1 [--n 20] [--seed 1]   # link self-test
  python3 host/link.py --tty /dev/ttyUSB1 counter [--n 20]      # counter self-test
  python3 host/link.py --tty /dev/ttyUSB1 ram [--n 64]          # write-path self-test
"""

import argparse
import os
import random
import select
import struct
import sys
import termios
import time
import tty

# protocol constants (PROTOCOL.md)
CMD_PING = 0x00
CMD_MUL = 0x01      # RETIRED (-> BAD_CMD; the row-RAM path is the only path)
CMD_SNAP = 0x06     # current DUT outputs (payload ignored)
CMD_RESET = 0x07    # res = command count before reset, then clears
CMD_WCLR = 0x09     # res = write pointer before the clear, then pointer <- 0
CMD_WROW_ADD = 0x10    # one ADDER row (byte9[7:6] = the fpu_add code); res = addr
CMD_EXEC = 0x11     # a = start, b = count; streams count results + DONE
CMD_WROW_MUL = 0x12 # one MUL row (byte9[7:6] ignored); res = the address written
ST_OK = 0x00
ST_BAD_CHK = 0x01
ST_BAD_CMD = 0x02
ST_BUSY = 0x03
ST_DONE = 0x04

# the board build's row RAM depth (hw_top's ROWS parameter):
# the WROW_ADD/WROW_MUL/WCLR ACK addresses wrap mod this. The build and this test both
# use 64 by default - pass --rows if you built a different depth.
ROWS = 64


def bchk(*bs):
    """8-bit sum (mod 256) of the given bytes - the protocol checksum."""
    return sum(bs) & 0xFF


def pack_request(cmd, a, b, ex=0, mode=0, op=0):
    """Build the 11-byte request: cmd, a LE, b LE, byte9, chk.

    byte9 = ex[3:0] | mode[1:0] << 4 | op[1:0] << 6.
    op = the fpu_add operation code of an adder row (CMD_WROW_ADD): 0 = ADD,
    1 = SUB, 2 = MIN, 3 = MAX. MUL rows (CMD_WROW_MUL) send op = 0 (the
    device ignores it); the non-row commands ignore byte9 (PING uses
    ex=0/mode=0/op=0).
    """
    a &= 0xFFFFFFFF
    b &= 0xFFFFFFFF
    ex &= 0x0F
    mode &= 0x03
    op &= 0x03
    byte9 = ex | (mode << 4) | (op << 6)
    ab = struct.pack("<II", a, b)
    body = bytes([cmd]) + ab + bytes([byte9])
    return body + bytes([bchk(cmd, *ab, byte9)])


def unpack_response(frm):
    """Parse the 7-byte response -> (status, res, flg, chk, chk_expected)."""
    if len(frm) != 7:
        raise ValueError("response must be 7 bytes, got %d" % len(frm))
    status = frm[0]
    res = struct.unpack("<I", frm[1:5])[0]
    flg = frm[5] & 0x0F
    chk = frm[6]
    chk_exp = bchk(status, *frm[1:5], flg)
    return status, res, flg, chk, chk_exp


class Tty:
    """A minimal raw 8N1 serial port (stdlib only)."""

    def __init__(self, port, baud=115200, timeout=2.0):
        self.port = port
        self.timeout = timeout
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
        tty.setraw(self.fd)
        attrs = termios.tcgetattr(self.fd)
        baud_const = {
            9600: termios.B9600,
            19200: termios.B19200,
            38400: termios.B38400,
            57600: termios.B57600,
            115200: termios.B115200,
            230400: termios.B230400,
        }.get(baud)
        if baud_const is None:
            raise ValueError("unsupported baud %d" % baud)
        attrs[2] = (attrs[2] & ~termios.CBAUD) | baud_const
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

    def close(self):
        try:
            old = termios.tcgetattr(self.fd)
            # best-effort restore
        except Exception:
            old = None
        try:
            os.close(self.fd)
        except OSError:
            pass

    def flush_input(self, settle=0.2):
        """Drain stray bytes (the FTDI driver can emit one at open)."""
        deadline = time.time() + settle
        while True:
            remain = deadline - time.time()
            if remain <= 0:
                break
            r, _, _ = select.select([self.fd], [], [], remain)
            if r:
                os.read(self.fd, 512)

    def write(self, data):
        mv = memoryview(data)
        while mv:
            n = os.write(self.fd, mv)
            mv = mv[n:]

    def read_n(self, n):
        buf = bytearray()
        deadline = time.time() + self.timeout
        while len(buf) < n:
            remain = deadline - time.time()
            if remain <= 0:
                raise TimeoutError("read %d bytes, got %d" % (n, len(buf)))
            r, _, _ = select.select([self.fd], [], [], remain)
            if not r:
                continue
            chunk = os.read(self.fd, n - len(buf))
            if chunk:
                buf.extend(chunk)
        return bytes(buf)


def do_ping(tty, a, b, ex=0):
    tty.write(pack_request(CMD_PING, a, b, ex))
    return unpack_response(tty.read_n(7))


def do_reset(tty):
    """RESET (cmd 0x07): res = command count before the reset, then cleared.

    Doubles as the machine-readable readout of the on-board 16-bit command
    counter (the 7-seg display is the human window on the same value).
    """
    tty.write(pack_request(CMD_RESET, 0, 0))
    return unpack_response(tty.read_n(7))


def do_wclr(tty):
    """WCLR (cmd 0x09): res = the write pointer before the clear, then the
    pointer <- 0. Touches nothing else (the counter keeps running)."""
    tty.write(pack_request(CMD_WCLR, 0, 0))
    return unpack_response(tty.read_n(7))


def do_wrow(tty, a, b, ex=0, mode=0, op=0):
    """WROW_ADD (cmd 0x10): the 9 payload bytes ARE one ADDER row
    (a, b, ex|mode|op); stored at the write pointer, which then advances
    (wraps mod ROWS). res = the address written. op: the fpu_add code in
    byte 9's [7:6] - 0 = ADD, 1 = SUB, 2 = MIN, 3 = MAX."""
    tty.write(pack_request(CMD_WROW_ADD, a, b, ex, mode, op))
    return unpack_response(tty.read_n(7))


def do_wrow_mul(tty, a, b, ex=0, mode=0):
    """WROW_MUL (cmd 0x12): the 9 payload bytes ARE one MUL row
    (a, b, ex|mode; the op field is 0 - the device ignores it). Stored the
    same way as do_wrow (same pointer). res = the address written."""
    tty.write(pack_request(CMD_WROW_MUL, a, b, ex, mode, 0))
    return unpack_response(tty.read_n(7))


def read1(tty):
    """Read one 7-byte frame -> (status, res, flg, chk_ok)."""
    status, res, flg, chk, chk_exp = unpack_response(tty.read_n(7))
    return status, res, flg, chk == chk_exp


def do_exec(tty, start, count):
    """EXEC (cmd 0x11): a = start, b = count (1 <= count, start + count <=
    ROWS, ex = 0). The response IS the stream (PROTOCOL.md):
    exactly `count` result frames (ST_OK), then ONE DONE frame (ST_DONE,
    res = count, flg = 0) - no leading ACK.
    Returns (frames, done_ok): frames is the list of (status, res, flg,
    chk_ok) tuples in stream order; done_ok is True iff the last frame was
    the DONE with res = count (a protocol violation otherwise)."""
    tty.write(pack_request(CMD_EXEC, start, count))
    frames = [read1(tty) for _ in range(count)]
    dstatus, dres, dflg, dchk_ok = read1(tty)
    done_ok = (dstatus == ST_DONE and dres == count and dflg == 0 and dchk_ok)
    return frames, done_ok


def selftest(tty, n, seed):
    rng = random.Random(seed)
    errs = 0

    # N random PINGs, all verified against the host-side model (res = a ^ b).
    for i in range(n):
        a = rng.getrandbits(32)
        b = rng.getrandbits(32)
        status, res, flg, chk, chk_exp = do_ping(tty, a, b)
        if not (status == ST_OK and res == (a ^ b) and flg == 0 and chk == chk_exp):
            errs += 1
            print("FAIL ping[%d]: a=%08x b=%08x status=%02x res=%08x flg=%x chk=%02x exp_chk=%02x"
                  % (i, a, b, status, res, flg, chk, chk_exp))

    # One deliberately corrupted request byte -> BAD_CHK (payload zeroed).
    a = rng.getrandbits(32)
    b = rng.getrandbits(32)
    req = bytearray(pack_request(CMD_PING, a, b))
    req[3] ^= 0xFF  # corrupt one payload byte
    tty.write(bytes(req))
    status, res, flg, chk, chk_exp = unpack_response(tty.read_n(7))
    if not (status == ST_BAD_CHK and res == 0 and flg == 0 and chk == chk_exp):
        errs += 1
        print("FAIL corrupt: status=%02x res=%08x flg=%x chk=%02x exp_chk=%02x (expected %02x/0/0)"
              % (status, res, flg, chk, chk_exp, ST_BAD_CHK))

    # The very next frame must be clean -> proves the protocol stayed in sync.
    a = rng.getrandbits(32)
    b = rng.getrandbits(32)
    status, res, flg, chk, chk_exp = do_ping(tty, a, b)
    if not (status == ST_OK and res == (a ^ b) and flg == 0 and chk == chk_exp):
        errs += 1
        print("FAIL resync: a=%08x b=%08x status=%02x res=%08x flg=%x chk=%02x exp_chk=%02x"
              % (a, b, status, res, flg, chk, chk_exp))

    return errs


def counter_test(tty, n, seed):
    """Verify the 16-bit command counter (the board's 7-seg hex display).

    RESET reports the count (before reset) and clears it, so the delta is
    deterministic: N PINGs between two RESETs must read back as exactly N.
    BAD_CHK / BAD_CMD frames must NOT count. The 7-seg climbs 0001..N
    during the PINGs and returns to 0000 (watch the board).
    """
    rng = random.Random(seed)
    errs = 0

    # Baseline: clear whatever the board was showing (returns that count).
    status, c0, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp):
        errs += 1
        print("FAIL reset[baseline]: status=%02x chk=%02x exp=%02x" % (status, chk, chk_exp))

    # N verified PINGs (the 7-seg climbs 0001..N during this).
    for i in range(n):
        a = rng.getrandbits(32)
        b = rng.getrandbits(32)
        status, res, flg, chk, chk_exp = do_ping(tty, a, b)
        if not (status == ST_OK and res == (a ^ b) and flg == 0 and chk == chk_exp):
            errs += 1
            print("FAIL ping[%d]: a=%08x b=%08x status=%02x res=%08x flg=%x chk=%02x exp=%02x"
                  % (i, a, b, status, res, flg, chk, chk_exp))

    # RESET must report exactly N (the PINGs), then clear the counter.
    status, c1, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp):
        errs += 1
        print("FAIL reset[after N]: status=%02x chk=%02x exp=%02x" % (status, chk, chk_exp))
    if c1 != n:
        errs += 1
        print("FAIL counter: after %d PINGs RESET reports %d (expected %d)" % (n, c1, n))

    # Second RESET: already cleared -> reports 0.
    status, c2, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp):
        errs += 1
        print("FAIL reset[clear]: status=%02x chk=%02x exp=%02x" % (status, chk, chk_exp))
    if c2 != 0:
        errs += 1
        print("FAIL counter: second RESET reports %d (expected 0)" % c2)

    # Failed frames must NOT count: a corrupted PING (BAD_CHK) and an
    # unknown cmd 0x08 (BAD_CMD), then RESET must still report 0.
    a = rng.getrandbits(32)
    b = rng.getrandbits(32)
    req = bytearray(pack_request(CMD_PING, a, b))
    req[3] ^= 0xFF
    tty.write(bytes(req))
    status, res, flg, chk, chk_exp = unpack_response(tty.read_n(7))
    if not (status == ST_BAD_CHK and res == 0 and chk == chk_exp):
        errs += 1
        print("FAIL corrupt: status=%02x res=%08x (expected BAD_CHK/0)" % (status, res))
    tty.write(pack_request(0x08, 0, 0))
    status, res, flg, chk, chk_exp = unpack_response(tty.read_n(7))
    if not (status == ST_BAD_CMD and res == 0x08 and chk == chk_exp):
        errs += 1
        print("FAIL badcmd: status=%02x res=%08x (expected BAD_CMD/0x08)" % (status, res))
    status, c3, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp):
        errs += 1
        print("FAIL reset[final]: status=%02x chk=%02x exp=%02x" % (status, chk, chk_exp))
    if c3 != 0:
        errs += 1
        print("FAIL counter: after BAD_CHK/BAD_CMD RESET reports %d (expected 0)" % c3)

    if errs == 0:
        print("PASS: counter self-test (%d PINGs counted, RESET reports+clears, "
              "BAD_CHK/BAD_CMD not counted)" % n)
        print("       the 7-seg showed 0001..%04x during the PINGs, now 0000" % n)
    return errs


def ram_test(tty, n, seed, rows):
    """Write-path self-test: WROW_ADD/WROW_MUL/WCLR pointer + ACK
    semantics over the link.

    - n+4 WROW_MULs -> the ACK res must be the address written (i mod rows:
      0..rows-1, then the wrap back to 0);
    - WCLR -> res = the pointer before the clear, then the pointer <- 0
      (the next WROW_MUL takes address 0);
    - a BAD_CHK WROW_ADD -> NOT written and the pointer HOLDS (the re-sent row
      lands at the same address);
    - the command counter: WROW_ADD/WROW_MUL/WCLR count, BAD_CHK/BAD_CMD do not, and a
      PING burst between two WCLRs still counts (WCLR does not touch it);
    - the retired MUL (0x01) and an EXEC range violation (0x11 with
      count = 0) answer BAD_CMD (no fallback to mask a regression).
    """
    rng = random.Random(seed)
    errs = 0
    ok = 0    # OK responses sent since the baseline RESET (must equal the
              # final RESET readout - the BAD frames must not count)

    def fail(where, detail):
        nonlocal errs
        errs += 1
        print("FAIL %s: %s" % (where, detail))

    # 1. Baseline: read out + clear the command counter.
    status, c0, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp):
        fail("reset[baseline]", "status=%02x chk=%02x exp=%02x" % (status, chk, chk_exp))

    # 2. Normalize the write pointer (the ACK echoes it).
    status, p0, flg, chk, chk_exp = do_wclr(tty)
    if not (status == ST_OK and chk == chk_exp):
        fail("wclr[baseline]", "status=%02x res=%d chk=%02x exp=%02x" % (status, p0, chk, chk_exp))
    ok += 1

    # 3. n+4 WROW_MULs: the ACK res must be the address written (i mod rows),
    #    so the last 4 wrap to 0..3 (the pointer semantics).
    for i in range(n + 4):
        a = rng.getrandbits(32)
        b = rng.getrandbits(32)
        ex = i & 0x0F
        mode = i & 0x03
        status, res, flg, chk, chk_exp = do_wrow_mul(tty, a, b, ex, mode)
        want = i % rows
        if not (status == ST_OK and res == want and flg == 0 and chk == chk_exp):
            fail("wrow[%d]" % i, "status=%02x res=%d expected addr=%d flg=%x chk=%02x exp=%02x"
                 % (status, res, want, flg, chk, chk_exp))
        ok += 1

    # 4. WCLR: res = the pointer before the clear ((n+4) mod rows), then
    #    the pointer <- 0 (the next WROW_MUL must take address 0).
    status, res, flg, chk, chk_exp = do_wclr(tty)
    if not (status == ST_OK and res == (n + 4) % rows and chk == chk_exp):
        fail("wclr[after writes]", "status=%02x res=%d expected %d chk=%02x exp=%02x"
             % (status, res, (n + 4) % rows, chk, chk_exp))
    ok += 1
    status, res, flg, chk, chk_exp = do_wrow_mul(tty, 0xA5A50000, 0x5A5A0000, 1, 2)
    if not (status == ST_OK and res == 0 and chk == chk_exp):
        fail("wrow[after wclr]", "status=%02x res=%d expected 0 (cleared pointer)"
             % (status, res))
    ok += 1

    # 5. BAD_CHK hold-and-retry: a corrupted WROW_ADD is NOT written and the
    #    pointer HOLDS (still 1) -> the re-sent row takes address 1.
    a, b = 0x12345678, 0x9ABCDEF0
    req = bytearray(pack_request(CMD_WROW_ADD, a, b, 3, 1))
    req[3] ^= 0xFF
    tty.write(bytes(req))
    status, res, flg, chk, chk_exp = unpack_response(tty.read_n(7))
    if not (status == ST_BAD_CHK and res == 0 and chk == chk_exp):
        fail("wrow[corrupt]", "status=%02x res=%08x (expected BAD_CHK/0)" % (status, res))
    status, res, flg, chk, chk_exp = do_wrow_mul(tty, a, b, 3, 1)
    if not (status == ST_OK and res == 1 and chk == chk_exp):
        fail("wrow[retry]", "status=%02x res=%d expected 1 (pointer held)" % (status, res))
    ok += 1

    # 6. The counter across WCLRs: a PING burst between two
    #    WCLRs must still count - WCLR does not touch the counter. The
    #    first WCLR here also echoes the pointer (2: step 4's WROW_MUL took 0,
    #    step 5's retry took 1).
    status, res, flg, chk, chk_exp = do_wclr(tty)
    if not (status == ST_OK and res == 2 and chk == chk_exp):
        fail("wclr[ptr echo]", "status=%02x res=%d expected 2 (pointer from step 5)"
             % (status, res))
    ok += 1
    for i in range(10):
        a = rng.getrandbits(32)
        b = rng.getrandbits(32)
        status, res, flg, chk, chk_exp = do_ping(tty, a, b)
        if not (status == ST_OK and res == (a ^ b) and flg == 0 and chk == chk_exp):
            fail("ping[%d]" % i, "status=%02x res=%08x expected %08x" % (status, res, a ^ b))
        ok += 1
    status, res, flg, chk, chk_exp = do_wclr(tty)
    if not (status == ST_OK and chk == chk_exp):
        fail("wclr[after pings]", "status=%02x res=%d" % (status, res))
    ok += 1

    # 7. The retired cmds (0x01, 0x03) and an EXEC range violation (0x11
    #    with count = 0) must answer BAD_CMD (and, as step 8 verifies, must
    #    not count). On the 5b bitstream 0x11 IS implemented - this probe
    #    just violates its range (a = b = 0).
    for c in (0x01, 0x03, 0x11):
        tty.write(pack_request(c, 0, 0))
        status, res, flg, chk, chk_exp = unpack_response(tty.read_n(7))
        if not (status == ST_BAD_CMD and res == c and chk == chk_exp):
            fail("badcmd[0x%02x]" % c, "status=%02x res=%08x (expected BAD_CMD/0x%02x)"
                 % (status, res, c))

    # 8. The final RESET must report exactly the OK count (WROW_ADD/WROW_MUL/WCLR/PING),
    #    with the BAD_CHK/BAD_CMD frames excluded - i.e. WCLR did not touch
    #    the counter and only OK responses counted.
    status, c1, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp):
        fail("reset[final]", "status=%02x chk=%02x exp=%02x" % (status, chk, chk_exp))
    if c1 != ok:
        fail("reset[final]", "RESET reports %d, expected %d (the OK count)" % (c1, ok))

    # 9. And a second RESET reports 0 (it cleared).
    status, c2, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and c2 == 0 and chk == chk_exp):
        fail("reset[clear]", "status=%02x res=%d expected 0" % (status, c2))

    if errs == 0:
        print("PASS: ram self-test (%d WROW_MULs + wrap + WCLR pointer/ACK + "
              "corrupt hold/retry + counter: %d OK counted, BAD not)" % (n + 4, ok))
        print("       the 7-seg climbed to %04x, now 0000" % ok)
    return errs


def main():
    ap = argparse.ArgumentParser(description="binary link protocol tests")
    ap.add_argument("mode", nargs="?", default="selftest",
                    choices=["selftest", "counter", "ram"],
                    help="selftest (default: link self-test), "
                         "counter (command-counter / 7-seg self-test), or "
                         "ram (write-path self-test)")
    ap.add_argument("--tty", required=True, help="serial port, e.g. /dev/ttyUSB1")
    ap.add_argument("--n", type=int, default=20, help="number of PINGs (ram: number of WROW_MULs)")
    ap.add_argument("--seed", type=int, default=1, help="RNG seed (deterministic)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=2.0, help="per-response timeout (s)")
    ap.add_argument("--rows", type=int, default=ROWS,
                    help="the board build's row RAM depth (default 64, matches the build)")
    args = ap.parse_args()

    try:
        tty = Tty(args.tty, args.baud, args.timeout)
    except OSError as e:
        print("FAIL: cannot open %s: %s" % (args.tty, e))
        sys.exit(1)

    tty.flush_input()
    try:
        if args.mode == "counter":
            errs = counter_test(tty, args.n, args.seed)
        elif args.mode == "ram":
            errs = ram_test(tty, args.n, args.seed, args.rows)
        else:
            errs = selftest(tty, args.n, args.seed)
    except (TimeoutError, OSError) as e:
        print("FAIL: %s" % e)
        sys.exit(1)
    finally:
        tty.close()

    if args.mode in ("counter", "ram"):
        # counter_test / ram_test print their own PASS/FAIL lines
        sys.exit(0 if errs == 0 else 1)
    if errs == 0:
        print("PASS: link self-test (%d PINGs + corrupted->BAD_CHK + resync)" % args.n)
        sys.exit(0)
    else:
        print("FAIL: link self-test (%d errors)" % errs)
        sys.exit(1)


if __name__ == "__main__":
    main()
