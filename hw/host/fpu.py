#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# AI-assisted (OpenCode, 2026)

"""FPU board driver (the suites) - host side.

The device only transfers values; ALL comparison happens here (see
PROTOCOL.md and README.md). Every failure line carries the full data
(index/operands/mode, expected, actual), so the failing vector can be
re-sent as a single-shot for inspection (the debug loop).

Every single-shot is  WROW_ADD / WROW_MUL -> EXEC {r,1} -> R, SNAP -> R, SNAP -> R  (the
row is written to the row RAM, executed as a one-row batch, and the DUT
idle-holds the result for the SNAPs). The response of EXEC {r,1} IS the
stream (one result frame + one DONE) - there is no leading ACK.

Commands:
  mulcorner           hand-picked fpu_mul corner cases (exact, signed zero,
                      0*Inf, qNaN/sNaN, inexact, input exceptions, denormal
                      underflow, RUP/RDN/RTZ); each is followed by the
                      idle-hold sequence SNAP, SNAP, which must return the
                      same (res, flg). Goldens are computed live from
                      test/ref_model.py (fmul).
  mulvec  [--n N | --all] [--start S] [--ref]
      Vectors from test/out/mul_in.hex (the sim suite's own data), one
      single-shot each (the slow-mode contract is "one vector at
      a time + idle-hold"); every (res, flg) is compared bit-exact
      against test/out/mul_exp.hex. --n N runs the first N (default 25);
      --all runs the whole file (2516 - the mul-slow suite). --ref
      additionally cross-checks each vector against a live ref_model.fmul
      recompute. Report: "MUL SLOW PASS n/n", or the first
      failing index + input + expected + actual (that vector re-sends as
      a single-shot: mul A B).
  mulfast             the fast-mode contract at ROWS = 64 -
                      (A) the 64-row slice of mul_in.hex (16 rows per
                      rounding mode group, the same slice the sim TB
                      loads) as ONE 64-row batch, bit-exact vs
                      mul_exp.hex + live ref_model; (B) a 64-row
                      per-row mode/ex flip (0.1 x 0.1, row k: mode =
                      k mod 4, ex = k mod 2); (C) the fault path - a
                      corrupted WROW_ADD mid-load (BAD_CHK, pointer holds),
                      PING, re-send, EXEC the batch; (D) buffer
                      persistence - re-EXEC without re-writing; (E) the
                      command counter across the whole run (RESET must
                      report exactly 200 OKs).
  mul A B [--ex E] [--mode M]
      one raw single-shot with explicit operands (hex), the response
      printed in full for hand inspection.
  addcorner
      fpu_add hand-picked corner cases (ADD exact/signed-zero/+Inf+-Inf/
      sNaN/input-exceptions/denormal; MIN/MAX NaN rules, +0/-0, sNaN) -
      each with the idle-hold sequence (WROW_ADD -> EXEC {r,1} -> SNAP, SNAP).
      Goldens live from test/ref_model.py (compute, the op dispatch).
  addvec [--n N | --all] [--start S] [--ref]
      Vectors from test/out/add_in.hex (op + mode + a + b + ex per row),
      one single-shot each over the new path, compared bit-exact against
      test/out/add_exp.hex. --n N runs the first N (default 25); --all
      runs the whole file (3013 - the add-slow suite). --ref
      cross-checks each vector against a live ref_model.compute recompute.
      Report: "ADD SLOW PASS n/n" or the first failing index with a ready
      re-send (add A B --op O).
  add A B [--op O] [--ex E] [--mode M]
      one raw fpu_add single-shot (op: 1 ADD, 2 MIN, 3 MAX), the response
      printed in full for hand inspection.
  addfast
      the dual-unit fast-mode contract at ROWS = 64: a 64-row ADD slice
      (all four rounding modes + ex corners + MIN + MAX) as ONE batch, a
      64-row 1.1+2.2 TIE mode/ex flip (adjacent modes land one ulp apart),
      a 64-row MIXED mul/add batch (capture mux switches every row), the
      fault path, buffer persistence, and the command counter.
  fuzz  [--n N] [--seed S]
      the board fuzz - the seeded fuzz vectors (test/gen_fuzz.py, the same
      generator 'make fuzz' uses; --seed 1 = those vectors) on real silicon:
      64-row batches, per-row mode (row i: i mod 4 - the sim fuzz is
      RNE-only) and per-row op alternation (even rows MUL, odd rows
      SUB/ADD/MIN/MAX - the capture mux switches units every row). SUB is
      the native adder op (byte-9 op = 01 on a WROW_ADD row; MUL rows
      use WROW_MUL 0x12). Goldens live
      from ref_model (all four modes); the RNE rows are cross-checked against
      the generator's goldens before any wire time is spent. --n N total rows
      (default 20000 = 10000 mul + 10000 add). Report: "PASS: fuzz (...)" or
      the first failing row with a ready single-shot re-send.

Reuses the Tty / frame helpers from link.py (same directory).
No third-party dependencies.

Usage:
  python3 host/fpu.py --tty /dev/ttyUSB1 mulcorner
  python3 host/fpu.py --tty /dev/ttyUSB1 mulvec --n 25
  python3 host/fpu.py --tty /dev/ttyUSB1 mulfast
  python3 host/fpu.py --tty /dev/ttyUSB1 addcorner
  python3 host/fpu.py --tty /dev/ttyUSB1 addvec --all --ref
  python3 host/fpu.py --tty /dev/ttyUSB1 mul 0x3fc00000 0x40000000
  python3 host/fpu.py --tty /dev/ttyUSB1 fuzz --n 20000
"""

import argparse
import os
import random
import sys

from link import (
    Tty,
    pack_request,
    unpack_response,
    read1,
    do_ping,
    do_exec,
    do_reset,
    CMD_EXEC,
    CMD_WCLR,
    CMD_WROW_ADD,
    CMD_WROW_MUL,
    CMD_SNAP,
    ST_OK,
    ST_BAD_CHK,
    ST_DONE,
    ROWS,
)

# Host op domain (row-level):
#   OP_MUL = 4  - a fpu_mul row: wire cmd WROW_MUL (0x12), op field ignored
#   the fpu_add codes (rtl/defines.v) - adder rows: wire cmd WROW_ADD (0x10),
#   byte 9's [7:6] carries the code verbatim:
OP_ADD, OP_SUB, OP_MIN, OP_MAX = 0, 1, 2, 3
OP_MUL = 4


def board_golden(op, a, b, mode, ex=0):
    """(res, flg) from ref_model for a host op: OP_MUL (fmul) or a fpu_add
    code (compute: OP_SUB/OP_ADD/OP_MIN/OP_MAX)."""
    if op == OP_MUL:
        return fmul(a, b, mode, in_flags=ex)
    return compute(op, a, b, mode, in_flags=ex)

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))   # fpu/ repo root

# test/ref_model.py is the golden reference (same as test/gen_vectors.py)
sys.path.insert(0, os.path.join(REPO, "test"))
from ref_model import fmul, compute, RNE, RUP, RDN, RTZ  # noqa: E402
# test/gen_fuzz.py: the seeded fuzz generator ('make fuzz' uses it too - the
# board fuzz replays its vectors on silicon).
from gen_fuzz import gen as gen_fuzz_rows  # noqa: E402


def shot(tty, cmd, a, b, ex=0, mode=0, op=0):
    """One lockstep request/response -> (status, res, flg, chk_ok).
    op: the fpu_add code of an adder row (byte 9's [7:6]) - 0 ADD, 1 SUB,
    2 MIN, 3 MAX; 0 (ignored) for MUL rows / non-row commands."""
    tty.write(pack_request(cmd, a, b, ex, mode, op))
    status, res, flg, chk, chk_exp = unpack_response(tty.read_n(7))
    return status, res, flg, chk == chk_exp


def wrow(tty, a, b, ex=0, mode=0, op=0):
    """WROW_ADD (cmd 0x10): the 9 payload bytes ARE one ADDER row; stored at
    the write pointer, which then advances (wraps mod ROWS). res = the
    address written. op: the fpu_add code in byte 9's [7:6] -
    0 = ADD, 1 = SUB, 2 = MIN, 3 = MAX."""
    return shot(tty, CMD_WROW_ADD, a, b, ex, mode, op)


def wrow_mul(tty, a, b, ex=0, mode=0):
    """WROW_MUL (cmd 0x12): the 9 payload bytes ARE one MUL row (the op
    field is 0 - the device ignores it); same pointer semantics as wrow.
    res = the address written."""
    return shot(tty, CMD_WROW_MUL, a, b, ex, mode, 0)


def wclr(tty):
    """WCLR (cmd 0x09): res = the write pointer before the clear, then the
    pointer <- 0."""
    return shot(tty, CMD_WCLR, 0, 0)


def corrupt_wrow(tty, a, b, ex=0, mode=0, op=0):
    """Send a WROW_ADD with one payload byte corrupted -> BAD_CHK (the row is
    NOT written and the pointer HOLDS)."""
    req = bytearray(pack_request(CMD_WROW_ADD, a, b, ex, mode, op))
    req[3] ^= 0xFF
    tty.write(bytes(req))
    return unpack_response(tty.read_n(7))


def exec1(tty, start):
    """EXEC {start, 1} (single-shot) -> the single result frame
    (status, res, flg, chk_ok). The trailing DONE frame (res = 1) must be
    in order too - a DONE mismatch folds into chk_ok so any protocol break
    fails the checker."""
    frames, done_ok = do_exec(tty, start, 1)
    status, res, flg, chk_ok = frames[0]
    return status, res, flg, chk_ok and done_ok


def snap(tty):
    return shot(tty, CMD_SNAP, 0, 0)


def report_fail(what, status, res, flg, chk_ok, exp_res, exp_flg, extra=""):
    print("FAIL %s: status=%02x res=%08x flg=%x chk_ok=%s expected res=%08x flg=%x %s"
          % (what, status, res, flg, chk_ok, exp_res, exp_flg, extra))


#--- corner cases (hand-picked verification list) --------------------------------
# (label, a, b, ex, mode); the golden (res, flg) is computed from ref_model.
MUL_CORNER_CASES = [
    ("1.5 x 2.0 (exact)",          0x3FC00000, 0x40000000, 0x0, RNE),
    ("+0 x -0 (-0)",               0x00000000, 0x80000000, 0x0, RNE),
    ("+0 x +Inf (-NaN, INVALID)",  0x00000000, 0x7F800000, 0x0, RNE),
    ("qNaN x 1.0 (propagate)",     0x7FC00000, 0x3F800000, 0x0, RNE),
    ("sNaN x 2.0 (quiet+INVALID)", 0x7FA00000, 0x40000000, 0x0, RNE),
    ("inexact product (INEXACT)",  0x3F800002, 0x3F840000, 0x0, RNE),
    ("input exceptions (ex=5)",    0x3F800002, 0x3F840000, 0x5, RNE),
    ("2^-126 x 2^-126 (UF|INEX)",  0x00800000, 0x00800000, 0x0, RNE),
    ("0.1 x 0.1 (RUP)",            0x3FB99999, 0x3FB99999, 0x0, RUP),
    ("0.1 x 0.1 (RDN)",            0x3FB99999, 0x3FB99999, 0x0, RDN),
    ("0.1 x 0.1 (RTZ)",            0x3FB99999, 0x3FB99999, 0x0, RTZ),
]


def cmd_mulcorner(tty):
    errs = 0
    # Normalize the write pointer (the ACK must echo 0 - it was just
    # cleared by a previous WCLR or a power-on reset).
    status, res, flg, chk_ok = wclr(tty)
    if not (status == ST_OK and chk_ok):
        errs += 1
        report_fail("mulcorner/wclr", status, res, flg, chk_ok, 0, 0, "(normalize)")
    for k, (label, a, b, ex, mode) in enumerate(MUL_CORNER_CASES):
        exp_res, exp_flg = fmul(a, b, mode, in_flags=ex)
        # WROW_MUL -> EXEC {addr,1} -> R, SNAP -> R, SNAP -> R (the idle-hold
        # contract over the new path). The row lands at address
        # k (the pointer was 0 after the WCLR above and only WROW_MULs ran).
        wstatus, wres, wflg, wchk = wrow_mul(tty, a, b, ex, mode)
        if not (wstatus == ST_OK and wres == k and wchk):
            errs += 1
            report_fail("%s/WROW_MUL" % label, wstatus, wres, wflg, wchk, k, 0,
                        "(a=%08x b=%08x ex=%x mode=%d)" % (a, b, ex, mode))
        results = [exec1(tty, k), snap(tty), snap(tty)]
        for i, (status, res, flg, chk_ok) in enumerate(results):
            op = "EXEC" if i == 0 else "SNAP%d" % i
            if not (status == ST_OK and chk_ok and res == exp_res and flg == exp_flg):
                errs += 1
                report_fail("%s/%s" % (label, op), status, res, flg, chk_ok,
                            exp_res, exp_flg,
                            "(a=%08x b=%08x ex=%x mode=%d)" % (a, b, ex, mode))
    if errs == 0:
        print("PASS: %d mul corner cases (WROW_MUL -> EXEC -> SNAP -> SNAP idle-hold, "
              "ref_model goldens)" % len(MUL_CORNER_CASES))
    return errs


#--- file vectors (test/out/mul_in.hex + mul_exp.hex) --------------------------

def load_mul_vectors(path_in, path_exp):
    """Return (vecs, n): vecs[i] = (mode, a, b, ex, exp_res, exp_flg)."""
    with open(path_in) as f:
        ins = [int(l, 16) for l in f if l.strip()]
    with open(path_exp) as f:
        exps = [int(l, 16) for l in f if l.strip()]
    if len(ins) != len(exps):
        raise ValueError("vector count mismatch: %d in vs %d exp" % (len(ins), len(exps)))
    vecs = []
    for w, e in zip(ins, exps):
        mode = (w >> 68) & 0x3
        a = (w >> 36) & 0xFFFFFFFF
        b = (w >> 4) & 0xFFFFFFFF
        ex = w & 0x0F
        exp_res = (e >> 4) & 0xFFFFFFFF
        exp_flg = e & 0x0F
        vecs.append((mode, a, b, ex, exp_res, exp_flg))
    return vecs, len(vecs)


def cmd_mulvec(tty, n, start, ref, all_):
    path_in = os.path.join(REPO, "test", "out", "mul_in.hex")
    path_exp = os.path.join(REPO, "test", "out", "mul_exp.hex")
    try:
        vecs, n_vec = load_mul_vectors(path_in, path_exp)
    except (OSError, ValueError) as e:
        print("FAIL: cannot load vectors (%s) - run 'make test-gen' first" % e)
        return 1

    if all_:
        n = n_vec - start
    else:
        n = min(n, n_vec - start)
    n = max(0, n)
    if n == 0:
        print("FAIL: no vectors to run (start=%d, count=%d)" % (start, n_vec))
        return 1

    # Normalize the write pointer once; it then runs on (wrapping mod ROWS)
    # and the host tracks it (addr = the address the NEXT WROW_MUL will take).
    status, res, flg, chk_ok = wclr(tty)
    if not (status == ST_OK and chk_ok):
        print("MUL SLOW FAIL 0/%d: WROW_MUL pointer normalize failed (status=%02x)"
              % (n, status))
        return 1
    addr = 0

    # Report: either "MUL SLOW PASS n/n", or the FIRST
    # failing index + input + expected + actual (that vector re-sends as a
    # single-shot). We stop at the first failure so the report points at one
    # vector to chase.
    for i in range(n):
        idx = start + i
        mode, a, b, ex, exp_res, exp_flg = vecs[idx]
        # WROW_MUL -> EXEC {addr,1} (the 5b single-shot; the rows simply recycle
        # the ROWS-deep buffer as the pointer wraps).
        wstatus, wres, wflg, wchk = wrow_mul(tty, a, b, ex, mode)
        if not (wstatus == ST_OK and wres == addr and wchk):
            print("MUL SLOW FAIL %d/%d" % (i + 1, n))
            print("vec[%d]: WROW_MUL failed: status=%02x addr=%d (expected %d) "
                  "(mode=%d a=%08x b=%08x ex=%x)" % (idx, wstatus, wres, addr, mode, a, b, ex))
            return 1
        wrote = addr
        addr = (addr + 1) % ROWS
        status, res, flg, chk_ok = exec1(tty, wrote)
        if not (status == ST_OK and chk_ok and res == exp_res and flg == exp_flg):
            print("MUL SLOW FAIL %d/%d" % (i + 1, n))
            report_fail("vec[%d]" % idx, status, res, flg, chk_ok,
                        exp_res, exp_flg,
                        "(mode=%d a=%08x b=%08x ex=%x)" % (mode, a, b, ex))
            print("re-send as a single-shot:  mul %08x %08x --ex %x --mode %d"
                  % (a, b, ex, mode))
            return 1
        if ref:
            ref_res, ref_flg = fmul(a, b, mode, in_flags=ex)
            if (ref_res, ref_flg) != (exp_res, exp_flg):
                print("MUL SLOW FAIL %d/%d" % (i + 1, n))
                print("vec[%d]: golden file != ref_model (file=%08x/%x ref=%08x/%x)"
                      % (idx, exp_res, exp_flg, ref_res, ref_flg))
                print("re-send as a single-shot:  mul %08x %08x --ex %x --mode %d"
                      % (a, b, ex, mode))
                return 1
    print("MUL SLOW PASS %d/%d (vs mul_exp.hex%s)"
          % (n, n, " + ref_model cross-check" if ref else ""))
    return 0


#--- the fast-mode contract (ROWS-deep batches) -----------------------------------

# The slice: 16 vectors from each of the 4 mode groups of
# mul_in.hex (the file is cyclic: vec 0-63 RNE, 64-127 RUP, 128-191 RDN,
# 192-255 RTZ, then repeats) - the SAME 64 rows the sim TB loads
# (test/tb_link.v sl_row[]; 16 rows per group, all ex = 0).
MUL_FAST_SLICE_IDX = [i for blk in (0, 64, 128, 192) for i in range(blk, blk + 16)]

G_10X10 = 0x3FB99999   # 0.1 - INEXACT in all four modes; RUP rounds 1 ulp up


def load_batch(tty, part, rows):
    """WCLR + one WROW_ADD / WROW_MUL per row (addresses 0..n-1), every ACK
    verified. rows = a list of (a, b, ex, mode, op) - op = OP_MUL (MUL row,
    CMD_WROW_MUL) or a fpu_add code (adder row, CMD_WROW_ADD with that code in
    byte 9's [7:6]). 0 on success, 1 on failure."""
    status, res, flg, chk_ok = wclr(tty)
    if not (status == ST_OK and chk_ok):
        print("FAIL %s/WCLR: status=%02x" % (part, status))
        return 1
    for k, (a, b, ex, mode, op) in enumerate(rows):
        if op == OP_MUL:
            wstatus, wres, wflg, wchk = wrow_mul(tty, a, b, ex, mode)
        else:
            wstatus, wres, wflg, wchk = wrow(tty, a, b, ex, mode, op)
        if not (wstatus == ST_OK and wres == k and wchk):
            print("FAIL %s/row[%d]: status=%02x addr=%d (expected %d) "
                  "a=%08x b=%08x ex=%x mode=%d op=%d"
                  % (part, k, wstatus, wres, k, a, b, ex, mode, op))
            return 1
    return 0


def verify_stream(tty, part, expect, resend=None):
    """EXEC {0, len(expect)} and verify the stream: every result frame
    bit-exact vs expect[k] = (exp_res, exp_flg), then ONE DONE (res = n).
    Fails fast if the first frame is not an OK result (a rejected EXEC).
    resend(k) may supply a single-shot re-send line for row k.
    0 on success, 1 on failure (all bad rows reported)."""
    n = len(expect)
    tty.write(pack_request(CMD_EXEC, 0, n))
    st, res, flg, chk_ok = read1(tty)
    if st != ST_OK:
        print("FAIL %s: first frame status=%02x res=%08x flg=%x "
              "(expected OK - was the EXEC rejected?)" % (part, st, res, flg))
        return 1
    frames = [(st, res, flg, chk_ok)]
    frames += [read1(tty) for _ in range(n - 1)]
    dstatus, dres, dflg, dchk_ok = read1(tty)
    if not (dstatus == ST_DONE and dres == n and dflg == 0 and dchk_ok):
        print("FAIL %s: DONE frame wrong (status=%02x res=%d flg=%x chk_ok=%s; "
              "expected ST_DONE res=%d flg=0)" % (part, dstatus, dres, dflg, dchk_ok, n))
        return 1
    bad = 0
    for k, (frame, (exp_res, exp_flg)) in enumerate(zip(frames, expect)):
        st, res, flg, chk_ok = frame
        if not (st == ST_OK and chk_ok and res == exp_res and flg == exp_flg):
            bad += 1
            print("FAIL %s[%d]: status=%02x res=%08x flg=%x chk_ok=%s "
                  "expected res=%08x flg=%x" % (part, k, st, res, flg, chk_ok, exp_res, exp_flg))
            if resend:
                print(resend(k))
    return 1 if bad else 0


def cmd_mulfast(tty):
    """The fast-mode contract at ROWS = 64.
    (A) the 64-row slice as ONE 64-row batch, bit-exact vs mul_exp.hex
        + live ref_model; (B) a 64-row per-row mode/ex flip; (C) the
        fault path (corrupt WROW_ADD mid-load -> BAD_CHK -> PING -> re-send
        -> EXEC the batch); (D) buffer persistence (re-EXEC); (E) the
        command counter across the whole run. 0 on full PASS."""
    if ROWS != 64:
        print("FAIL: the 5c suite assumes the board build's ROWS = 64 (link.py ROWS = %d)" % ROWS)
        return 1
    path_in = os.path.join(REPO, "test", "out", "mul_in.hex")
    path_exp = os.path.join(REPO, "test", "out", "mul_exp.hex")
    try:
        vecs, n_vec = load_mul_vectors(path_in, path_exp)
    except (OSError, ValueError) as e:
        print("FAIL: cannot load vectors (%s) - run 'make test-gen' first" % e)
        return 1
    if n_vec < max(MUL_FAST_SLICE_IDX) + 1:
        print("FAIL: mul_in.hex too short for the 5c slice (%d < %d)"
              % (n_vec, max(MUL_FAST_SLICE_IDX) + 1))
        return 1
    slice_rows = [vecs[i] for i in MUL_FAST_SLICE_IDX]     # (mode,a,b,ex,eres,eflg)
    exp = [(eres, eflg) for (_, _, _, _, eres, eflg) in slice_rows]

    def resend_slice(k):
        mode, a, b, ex, _, _ = slice_rows[k]
        return ("re-send as a single-shot:  mul %08x %08x --ex %x --mode %d"
                % (a, b, ex, mode))

    # Baseline: clear the command counter (its response returns the old count).
    status, res, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp):
        print("FAIL mulfast/baseline-RESET: status=%02x" % status)
        return 1
    expected_cnt = 0

    #--- (A) the 64-row slice as ONE 64-row batch ------------------------------
    if load_batch(tty, "mulfast/A",
                  [(a, b, ex, mode, OP_MUL) for (mode, a, b, ex, _, _) in slice_rows]):
        return 1
    expected_cnt += 1 + 64 + 1
    if verify_stream(tty, "mulfast/A", exp, resend_slice):
        return 1
    # live ref_model cross-check of the golden file itself
    for k, (mode, a, b, ex, eres, eflg) in enumerate(slice_rows):
        rres, rflg = fmul(a, b, mode, in_flags=ex)
        if (rres, rflg) != (eres, eflg):
            print("FAIL mulfast/A/ref[%d]: golden file != ref_model (file=%08x/%x ref=%08x/%x)"
                  % (k, eres, eflg, rres, rflg))
            return 1

    #--- (B) the 64-row per-row mode/ex flip -----------------------------------
    # row k: a = b = 0.1 (INEXACT), mode = k mod 4, ex = k mod 2 - every row
    # changes both; the expected (res, flg) is computed live from ref_model.
    if load_batch(tty, "mulfast/B",
                  [(G_10X10, G_10X10, k & 1, k & 3, OP_MUL) for k in range(64)]):
        return 1
    expected_cnt += 1 + 64 + 1
    exp_flip = [fmul(G_10X10, G_10X10, k & 3, in_flags=k & 1) for k in range(64)]
    if verify_stream(tty, "mulfast/B", exp_flip):
        return 1

    #--- (C) the fault path ------------------------------------------------------
    status, res, flg, chk_ok = wclr(tty)
    if not (status == ST_OK and chk_ok):
        print("FAIL mulfast/C/WCLR: status=%02x" % status)
        return 1
    expected_cnt += 1
    mode, a, b, ex, _, _ = slice_rows[0]
    wstatus, wres, wflg, wchk = wrow_mul(tty, a, b, ex, mode)
    if not (wstatus == ST_OK and wres == 0 and wchk):
        print("FAIL mulfast/C/WROW_MUL[0]: status=%02x addr=%d (expected 0)" % (wstatus, wres))
        return 1
    expected_cnt += 1
    # corrupt the NEXT row: BAD_CHK (not written, pointer holds at 1).
    mode, a, b, ex, _, _ = slice_rows[1]
    status, res, flg, chk, chk_exp = corrupt_wrow(tty, a, b, ex, mode)
    if not (status == ST_BAD_CHK and res == 0 and chk == chk_exp):
        print("FAIL mulfast/C/corrupt: status=%02x res=%08x (expected %02x/0 BAD_CHK)"
              % (status, res, ST_BAD_CHK))
        return 1
    # (the corrupted row is NOT counted)
    status, res, flg, chk, chk_exp = do_ping(tty, 0xA5, 0x5A)
    if not (status == ST_OK and res == 0xA5 ^ 0x5A and chk == chk_exp):
        print("FAIL mulfast/C/PING: status=%02x res=%08x" % (status, res))
        return 1
    expected_cnt += 1
    # the re-sent row lands at the SAME address (the pointer held)
    wstatus, wres, wflg, wchk = wrow_mul(tty, a, b, ex, mode)
    if not (wstatus == ST_OK and wres == 1 and wchk):
        print("FAIL mulfast/C/WROW_MUL[1]: status=%02x addr=%d (expected 1, the held pointer)"
              % (wstatus, wres))
        return 1
    expected_cnt += 1
    for k in range(2, 64):
        mode, a, b, ex, _, _ = slice_rows[k]
        wstatus, wres, wflg, wchk = wrow_mul(tty, a, b, ex, mode)
        if not (wstatus == ST_OK and wres == k and wchk):
            print("FAIL mulfast/C/WROW_MUL[%d]: status=%02x addr=%d (expected %d)" % (k, wstatus, wres, k))
            return 1
        expected_cnt += 1
    if verify_stream(tty, "mulfast/C", exp, resend_slice):
        return 1
    expected_cnt += 1

    #--- (D) buffer persistence: re-EXEC the same batch without re-writing -----
    if verify_stream(tty, "mulfast/D", exp, resend_slice):
        return 1
    expected_cnt += 1

    #--- (E) the command counter across the whole run ---------------------------
    status, cnt, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp and cnt == expected_cnt):
        print("FAIL mulfast/counter: RESET reports %d (expected %d OKs; "
              "BAD_CHK not counted, each EXEC once)" % (cnt, expected_cnt))
        return 1

    print("PASS: mulfast (64-row slice as one batch + ref cross-check, 64-row "
          "mode/ex flip, fault-retry mid-batch, buffer-persist re-EXEC, "
          "counter=%d)" % expected_cnt)
    return 0


#--- raw single-shot (hand inspection) -----------------------------------------

def cmd_mul(tty, a, b, ex, mode):
    # Normalize, then WROW_MUL + EXEC {addr,1} (the 5b single-shot path).
    wclr(tty)
    status, addr, wflg, wchk = wrow_mul(tty, a, b, ex, mode)
    status, res, flg, chk_ok = exec1(tty, addr)
    ref_res, ref_flg = fmul(a, b, mode, in_flags=ex)
    print("req: a=%08x b=%08x ex=%x mode=%d (row %d)" % (a, b, ex, mode, addr))
    print("res: status=%02x res=%08x flg=%x chk_ok=%s" % (status, res, flg, chk_ok))
    print("ref: res=%08x flg=%x   (ref_model.fmul)" % (ref_res, ref_flg))
    if status == ST_OK and chk_ok and res == ref_res and flg == ref_flg:
        print("MATCH")
        return 0
    return 1


#--- fpu_add corners + vector suites ------------------------------------------------

# (label, op, a, b, ex, mode); op: the fpu_add codes (defines.v):
# OP_ADD = 0, OP_SUB = 1, OP_MIN = 2, OP_MAX = 3 (SUB is the native op -
# the RTL inverts op2's sign bit at its input).
# Goldens are computed live from ref_model (board_golden) - the same
# dispatch the vector generator uses.
ADD_CORNER_CASES = [
    ("SUB  1.5 - +2.0 (-0.5, exact)",       OP_SUB, 0x3FC00000, 0x40000000, 0x0, RNE),
    ("SUB  +Inf - +Inf (-NaN, INVALID)",    OP_SUB, 0x7F800000, 0x7F800000, 0x0, RNE),
    ("SUB  sNaN - 1.0 (quiet+INVALID)",     OP_SUB, 0x7FA00000, 0x3F800000, 0x0, RNE),
    ("SUB  1.0 - +1.0 (exact zero, sign)",  OP_SUB, 0x3F800000, 0x3F800000, 0x0, RNE),
    ("ADD  1.5 + 2.0 (exact)",              OP_ADD, 0x3FC00000, 0x40000000, 0x0, RNE),
    ("ADD  1.0 + -1.0 (-0, tie->op2)",      OP_ADD, 0x3F800000, 0xBF800000, 0x0, RNE),
    ("ADD  +Inf + -Inf (-NaN, INVALID)",    OP_ADD, 0x7F800000, 0xFF800000, 0x0, RNE),
    ("ADD  sNaN + 1.0 (quiet+INVALID)",     OP_ADD, 0x7FA00000, 0x3F800000, 0x0, RNE),
    ("ADD  1.1 + 2.2 (TIE, INEXACT)",       OP_ADD, 0x3F8CCCCD, 0x400CCCCD, 0x0, RNE),
    ("ADD  1.1 + 2.2 + input ex=3 (OR)",    OP_ADD, 0x3F8CCCCD, 0x400CCCCD, 0x3, RNE),
    ("ADD  2^-126 + 2^-126 (denorm, exact)",OP_ADD, 0x00800000, 0x00800000, 0x0, RNE),
    ("MIN  1.5, -2.0 (negative wins)",      2, 0x3FC00000, 0xC0000000, 0x0, RNE),
    ("MIN  +0, -0 (-0)",                    2, 0x00000000, 0x80000000, 0x0, RNE),
    ("MIN  qNaN, 5.0 (the other operand)",  2, 0x7FC00000, 0x40A00000, 0x0, RNE),
    ("MIN  5.0, qNaN (the other operand)",  2, 0x40A00000, 0x7FC00000, 0x0, RNE),
    ("MIN  +qNaN, -qNaN (op2's sign)",      2, 0x7FC00000, 0xFFC00000, 0x0, RNE),
    ("MIN  sNaN, 5.0 (INVALID)",            2, 0x7FA00000, 0x40A00000, 0x0, RNE),
    ("MAX  +0, -0 (+0)",                    3, 0x00000000, 0x80000000, 0x0, RNE),
    ("MAX  -1.5, 2.0 (positive wins)",      3, 0xBFC00000, 0x40000000, 0x0, RNE),
    ("MAX  qNaN, 5.0 (the other operand)",  3, 0x7FC00000, 0x40A00000, 0x0, RNE),
    ("MAX  sNaN, 5.0 (INVALID)",            3, 0x7FA00000, 0x40A00000, 0x0, RNE),
]


def cmd_addcorner(tty):
    """The corner suite: hand-picked fpu_add cases, each with
    the idle-hold sequence (WROW_ADD -> EXEC {r,1} -> R, SNAP -> R, SNAP -> R),
    goldens from live ref_model.compute. The rows carry op in byte 9's
    [7:6] - the dual-unit build routes each row to fpu_add; SNAP must
    return the ADDER's results (the last-used unit). 0 on PASS."""
    errs = 0
    # Normalize the write pointer (the ACK must echo 0 - it was just
    # cleared by a previous WCLR or a power-on reset).
    status, res, flg, chk_ok = wclr(tty)
    if not (status == ST_OK and chk_ok):
        errs += 1
        report_fail("addcorner/wclr", status, res, flg, chk_ok, 0, 0, "(normalize)")
    for k, (label, op, a, b, ex, mode) in enumerate(ADD_CORNER_CASES):
        exp_res, exp_flg = board_golden(op, a, b, mode, ex)
        # WROW_ADD -> EXEC {addr,1} -> R, SNAP -> R, SNAP -> R (the idle-hold
        # contract over the new path, now on the adder).
        wstatus, wres, wflg, wchk = wrow(tty, a, b, ex, mode, op)
        if not (wstatus == ST_OK and wres == k and wchk):
            errs += 1
            report_fail("%s/WROW_ADD" % label, wstatus, wres, wflg, wchk, k, 0,
                        "(op=%d a=%08x b=%08x ex=%x mode=%d)" % (op, a, b, ex, mode))
        results = [exec1(tty, k), snap(tty), snap(tty)]
        for i, (status, res, flg, chk_ok) in enumerate(results):
            opname = "EXEC" if i == 0 else "SNAP%d" % i
            if not (status == ST_OK and chk_ok and res == exp_res and flg == exp_flg):
                errs += 1
                report_fail("%s/%s" % (label, opname), status, res, flg, chk_ok,
                            exp_res, exp_flg,
                            "(op=%d a=%08x b=%08x ex=%x mode=%d)" % (op, a, b, ex, mode))
    if errs == 0:
        print("PASS: %d add corner cases (WROW_ADD -> EXEC -> SNAP -> SNAP idle-hold, "
              "ref_model.compute goldens, op in the row)" % len(ADD_CORNER_CASES))
    return errs


#--- add file vectors (test/out/add_in.hex + add_exp.hex) ----------------------

def load_add_vectors(path_in, path_exp):
    """Return (vecs, n): vecs[i] = (op, mode, a, b, ex, exp_res, exp_flg).
    The add_in.hex word is {op[1:0], mode[1:0], a[31:0], b[31:0], ex[3:0]}
    (74 bits; the row word is a.b.byte9 with byte9 = {op, mode, ex})."""
    with open(path_in) as f:
        ins = [int(l, 16) for l in f if l.strip()]
    with open(path_exp) as f:
        exps = [int(l, 16) for l in f if l.strip()]
    if len(ins) != len(exps):
        raise ValueError("vector count mismatch: %d in vs %d exp" % (len(ins), len(exps)))
    vecs = []
    for w, e in zip(ins, exps):
        op = (w >> 70) & 0x3
        mode = (w >> 68) & 0x3
        a = (w >> 36) & 0xFFFFFFFF
        b = (w >> 4) & 0xFFFFFFFF
        ex = w & 0x0F
        exp_res = (e >> 4) & 0xFFFFFFFF
        exp_flg = e & 0x0F
        vecs.append((op, mode, a, b, ex, exp_res, exp_flg))
    return vecs, len(vecs)


def cmd_addvec(tty, n, start, ref, all_):
    """The add slow suite: vectors from
    test/out/add_in.hex (op + mode from the row), one single-shot each
    (WROW_ADD -> EXEC {addr,1}), every (res, flg) compared bit-exact against
    test/out/add_exp.hex. Report: "ADD SLOW PASS n/n" or the FIRST failing
    index + input + expected + actual (re-sends as: add A B --op O)."""
    path_in = os.path.join(REPO, "test", "out", "add_in.hex")
    path_exp = os.path.join(REPO, "test", "out", "add_exp.hex")
    try:
        vecs, n_vec = load_add_vectors(path_in, path_exp)
    except (OSError, ValueError) as e:
        print("FAIL: cannot load vectors (%s) - run 'make test-gen' first" % e)
        return 1

    if all_:
        n = n_vec - start
    else:
        n = min(n, n_vec - start)
    n = max(0, n)
    if n == 0:
        print("FAIL: no vectors to run (start=%d, count=%d)" % (start, n_vec))
        return 1

    # Normalize the write pointer once; it then runs on (wrapping mod ROWS)
    # and the host tracks it (addr = the address the NEXT WROW_ADD will take).
    status, res, flg, chk_ok = wclr(tty)
    if not (status == ST_OK and chk_ok):
        print("ADD SLOW FAIL 0/%d: WROW_ADD pointer normalize failed (status=%02x)"
              % (n, status))
        return 1
    addr = 0

    for i in range(n):
        idx = start + i
        op, mode, a, b, ex, exp_res, exp_flg = vecs[idx]
        wstatus, wres, wflg, wchk = wrow(tty, a, b, ex, mode, op)
        if not (wstatus == ST_OK and wres == addr and wchk):
            print("ADD SLOW FAIL %d/%d" % (i + 1, n))
            print("vec[%d]: WROW_ADD failed: status=%02x addr=%d (expected %d) "
                  "(op=%d mode=%d a=%08x b=%08x ex=%x)"
                  % (idx, wstatus, wres, addr, op, mode, a, b, ex))
            return 1
        wrote = addr
        addr = (addr + 1) % ROWS
        status, res, flg, chk_ok = exec1(tty, wrote)
        if not (status == ST_OK and chk_ok and res == exp_res and flg == exp_flg):
            print("ADD SLOW FAIL %d/%d" % (i + 1, n))
            report_fail("vec[%d]" % idx, status, res, flg, chk_ok,
                        exp_res, exp_flg,
                        "(op=%d mode=%d a=%08x b=%08x ex=%x)" % (op, mode, a, b, ex))
            print("re-send as a single-shot:  add %08x %08x --op %d --ex %x --mode %d"
                  % (a, b, op, ex, mode))
            return 1
        if ref:
            ref_res, ref_flg = compute(op, a, b, mode, in_flags=ex)
            if (ref_res, ref_flg) != (exp_res, exp_flg):
                print("ADD SLOW FAIL %d/%d" % (i + 1, n))
                print("vec[%d]: golden file != ref_model (file=%08x/%x ref=%08x/%x)"
                      % (idx, exp_res, exp_flg, ref_res, ref_flg))
                print("re-send as a single-shot:  add %08x %08x --op %d --ex %x --mode %d"
                      % (a, b, op, ex, mode))
                return 1
    print("ADD SLOW PASS %d/%d (vs add_exp.hex%s)"
          % (n, n, " + ref_model cross-check" if ref else ""))
    return 0


#--- the fast-mode contract for the dual-unit build --------------------------------
#
# The 1.1+2.2 discriminator (6a): a PERFECT TIE - the exact sum sits midway
# between 0x40533333 and 0x40533334, so RNE/RUP round UP and RDN/RTZ round
# DOWN: one ulp separates adjacent rounding modes on the SAME operands.
G_11 = 0x3F8CCCCD   # 1.1
G_22 = 0x400CCCCD   # 2.2  (with G_11: a PERFECT TIE - see the 6a record)
# (the mul rows' inexact pair is G_10X10 = 0.1, defined above)

# The 64-row ADD slice (one 64-row batch): 16 rows per rounding mode
# (add_in.hex: the SUB families occupy 0-290, so the ADD block runs
# 291-482 RNE, 483-674 RUP, 675-866 RDN, 867-1058 RTZ), 6 ADD
# input-flag corners (ex = 1..6, RNE), and one MIN + one MAX row (both
# RNE/ex=0 in the file). All ex = 0 except the corners.
ADD_FAST_SLICE_IDX = (
    list(range(291, 307)) +     # 16 ADD RNE
    list(range(483, 499)) +     # 16 ADD RUP
    list(range(675, 691)) +     # 16 ADD RDN
    list(range(867, 875)) +     # 8 ADD RTZ
    list(range(2998, 3004)) +   # 6 ADD ex-corners (ex = 1..6, RNE)
    [2835, 2867]                # 1 MIN + 1 MAX (RNE, ex = 0)
)


def cmd_addfast(tty):
    """The fast-mode contract at ROWS = 64 on the
    dual-unit build.
    (A) a 64-row ADD slice of add_in.hex (all four rounding modes + the
        ex = 1..6 corners + one MIN + one MAX row) as ONE 64-row batch,
        bit-exact vs add_exp.hex + live ref_model;
    (B) a 64-row per-row mode/ex flip on the 1.1+2.2 TIE pair (adjacent
        rows differ in mode; RNE/RUP -> 0x40533334, RDN/RTZ -> 0x40533333);
    (C) a 64-row MIXED mul/add batch (row k: op = k&1, alternating units,
        so the capture mux switches EVERY row);
    (D) the fault path (corrupt WROW_ADD mid-load -> BAD_CHK -> PING ->
        re-send -> EXEC the batch);
    (E) buffer persistence (re-EXEC without re-writing);
    (F) the command counter across the whole run. 0 on full PASS."""
    if ROWS != 64:
        print("FAIL: the 6c suite assumes the board build's ROWS = 64 (link.py ROWS = %d)" % ROWS)
        return 1
    path_in = os.path.join(REPO, "test", "out", "add_in.hex")
    path_exp = os.path.join(REPO, "test", "out", "add_exp.hex")
    try:
        vecs, n_vec = load_add_vectors(path_in, path_exp)
    except (OSError, ValueError) as e:
        print("FAIL: cannot load vectors (%s) - run 'make test-gen' first" % e)
        return 1
    if n_vec < max(ADD_FAST_SLICE_IDX) + 1:
        print("FAIL: add_in.hex too short for the 6c slice (%d < %d)"
              % (n_vec, max(ADD_FAST_SLICE_IDX) + 1))
        return 1
    slice_rows = [vecs[i] for i in ADD_FAST_SLICE_IDX]   # (op,mode,a,b,ex,eres,eflg)
    exp = [(eres, eflg) for (_, _, _, _, _, eres, eflg) in slice_rows]

    def resend_slice(k):
        op, mode, a, b, ex, _, _ = slice_rows[k]
        return ("re-send as a single-shot:  add %08x %08x --op %d --ex %x --mode %d"
                % (a, b, op, ex, mode))

    # Baseline: clear the command counter (its response returns the old count).
    status, res, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp):
        print("FAIL addfast/baseline-RESET: status=%02x" % status)
        return 1
    expected_cnt = 0

    #--- (A) the 64-row ADD slice as ONE 64-row batch ---------------------------
    if load_batch(tty, "addfast/A",
                  [(a, b, ex, mode, op) for (op, mode, a, b, ex, _, _) in slice_rows]):
        return 1
    expected_cnt += 1 + 64 + 1
    if verify_stream(tty, "addfast/A", exp, resend_slice):
        return 1
    # live ref_model cross-check of the golden file itself
    for k, (op, mode, a, b, ex, eres, eflg) in enumerate(slice_rows):
        rres, rflg = compute(op, a, b, mode, in_flags=ex)
        if (rres, rflg) != (eres, eflg):
            print("FAIL addfast/A/ref[%d]: golden file != ref_model (file=%08x/%x ref=%08x/%x)"
                  % (k, eres, eflg, rres, rflg))
            return 1

    #--- (B) the 64-row per-row mode/ex flip on the 1.1+2.2 TIE pair -----------
    # row k: op = ADD, mode = k mod 4, ex = k mod 2 - every row changes both,
    # and the tie makes adjacent modes land ONE ulp apart (the strongest
    # discriminator the adder has). Expected (res, flg) from ref_model.
    if load_batch(tty, "addfast/B",
                  [(G_11, G_22, k & 1, k & 3, OP_ADD) for k in range(64)]):
        return 1
    expected_cnt += 1 + 64 + 1
    exp_tie = [compute(OP_ADD, G_11, G_22, k & 3, in_flags=k & 1) for k in range(64)]
    if verify_stream(tty, "addfast/B", exp_tie):
        return 1

    #--- (C) the 64-row MIXED mul/add batch -------------------------------------
    # row k: op = k & 1 (even = MUL G_10X10 x G_10X10, odd = ADD G_11+G_22),
    # mode = k & 3, ex = k & 1. The capture mux must switch units on EVERY
    # row (both flights are PIPE_STAGES, in-order) - the core dual-unit test.
    def mixed_row(k):
        if (k & 1) == 0:
            return (G_10X10, G_10X10, k & 1, k & 3, OP_MUL)
        return (G_11, G_22, k & 1, k & 3, OP_ADD)
    if load_batch(tty, "addfast/C", [mixed_row(k) for k in range(64)]):
        return 1
    expected_cnt += 1 + 64 + 1

    def mixed_exp(k):
        if (k & 1) == 0:
            return fmul(G_10X10, G_10X10, k & 3, in_flags=k & 1)
        return compute(OP_ADD, G_11, G_22, k & 3, in_flags=k & 1)

    def resend_mixed(k):
        if (k & 1) == 0:
            return ("re-send as a single-shot:  mul %08x %08x --ex %x --mode %d"
                    % (G_10X10, G_10X10, k & 1, k & 3))
        return ("re-send as a single-shot:  add %08x %08x --op 1 --ex %x --mode %d"
                % (G_11, G_22, k & 1, k & 3))

    if verify_stream(tty, "addfast/C", [mixed_exp(k) for k in range(64)], resend_mixed):
        return 1

    #--- (D) the fault path ------------------------------------------------------
    status, res, flg, chk_ok = wclr(tty)
    if not (status == ST_OK and chk_ok):
        print("FAIL addfast/D/WCLR: status=%02x" % status)
        return 1
    expected_cnt += 1
    op, mode, a, b, ex, _, _ = slice_rows[0]
    wstatus, wres, wflg, wchk = wrow(tty, a, b, ex, mode, op)
    if not (wstatus == ST_OK and wres == 0 and wchk):
        print("FAIL addfast/D/WROW_ADD[0]: status=%02x addr=%d (expected 0)" % (wstatus, wres))
        return 1
    expected_cnt += 1
    # corrupt the NEXT row: BAD_CHK (not written, pointer holds at 1).
    op, mode, a, b, ex, _, _ = slice_rows[1]
    status, res, flg, chk, chk_exp = corrupt_wrow(tty, a, b, ex, mode, op)
    if not (status == ST_BAD_CHK and res == 0 and chk == chk_exp):
        print("FAIL addfast/D/corrupt: status=%02x res=%08x (expected %02x/0 BAD_CHK)"
              % (status, res, ST_BAD_CHK))
        return 1
    # (the corrupted row is NOT counted)
    status, res, flg, chk, chk_exp = do_ping(tty, 0xA5, 0x5A)
    if not (status == ST_OK and res == 0xA5 ^ 0x5A and chk == chk_exp):
        print("FAIL addfast/D/PING: status=%02x res=%08x" % (status, res))
        return 1
    expected_cnt += 1
    # the re-sent row lands at the SAME address (the pointer held)
    wstatus, wres, wflg, wchk = wrow(tty, a, b, ex, mode, op)
    if not (wstatus == ST_OK and wres == 1 and wchk):
        print("FAIL addfast/D/WROW_ADD[1]: status=%02x addr=%d (expected 1, the held pointer)"
              % (wstatus, wres))
        return 1
    expected_cnt += 1
    for k in range(2, 64):
        op, mode, a, b, ex, _, _ = slice_rows[k]
        wstatus, wres, wflg, wchk = wrow(tty, a, b, ex, mode, op)
        if not (wstatus == ST_OK and wres == k and wchk):
            print("FAIL addfast/D/WROW_ADD[%d]: status=%02x addr=%d (expected %d)"
                  % (k, wstatus, wres, k))
            return 1
        expected_cnt += 1
    if verify_stream(tty, "addfast/D", exp, resend_slice):
        return 1
    expected_cnt += 1

    #--- (E) buffer persistence: re-EXEC the same batch without re-writing ------
    if verify_stream(tty, "addfast/E", exp, resend_slice):
        return 1
    expected_cnt += 1

    #--- (F) the command counter across the whole run ---------------------------
    status, cnt, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp and cnt == expected_cnt):
        print("FAIL addfast/counter: RESET reports %d (expected %d OKs; "
              "BAD_CHK not counted, each EXEC once)" % (cnt, expected_cnt))
        return 1

    print("PASS: addfast (64-row ADD slice as one batch + ref cross-check, "
          "64-row 1.1+2.2 tie mode/ex flip, 64-row mixed mul/add batch, "
          "fault-retry mid-batch, buffer-persist re-EXEC, counter=%d)"
          % expected_cnt)
    return 0


#--- raw fpu_add single-shot (hand inspection) ----------------------------------

def cmd_add(tty, a, b, ex, mode, op):
    # Normalize, then WROW_ADD (with the op) + EXEC {addr,1} (the 5b path).
    wclr(tty)
    status, addr, wflg, wchk = wrow(tty, a, b, ex, mode, op)
    status, res, flg, chk_ok = exec1(tty, addr)
    ref_res, ref_flg = compute(op, a, b, mode, in_flags=ex)
    print("req: op=%d a=%08x b=%08x ex=%x mode=%d (row %d)" % (op, a, b, ex, mode, addr))
    print("res: status=%02x res=%08x flg=%x chk_ok=%s" % (status, res, flg, chk_ok))
    print("ref: res=%08x flg=%x   (ref_model.compute)" % (ref_res, ref_flg))
    if status == ST_OK and chk_ok and res == ref_res and flg == ref_flg:
        print("MATCH")
        return 0
    return 1


#--- board fuzz - the random-operand cell the sim fuzz ------------------------------
# can't reach (random data on REAL SILICON).
#
# The sim fuzz (make fuzz; test/README.md "Fuzz cross-check") already proves
# the RTL logic on the seeded random pairs (20k/unit, both multiplier
# backends, RTL vs golden + RTL vs VPI). This command replays the SAME
# seeded generator (test/gen_fuzz.py) over the board, with what sim can't
# give:
#   - per-row MODE (row i: mode = i mod 4) - the sim fuzz is RNE-only, so the
#     pipelined mode chain under random data is a new cell (MIN/MAX included:
#     their path is mode-independent in the RTL, verified in sim);
#   - per-row OP alternation (even rows MUL, odd rows ADD/SUB/MIN/MAX) - the
#     capture mux switches units on EVERY row, at scale, with random data;
#   - 64-row batches - the fast path with random content.
# SUB is the native fpu_add op (code 1): the RTL inverts op2's sign bit at
# its input, and the golden is computed the same way (ref_model.fsub) - no
# host-side sign flip. Goldens are live from ref_model (all four modes);
# every RNE row is cross-checked against the generator's golden BEFORE any
# wire time is spent (a host-side op-mapping bug must fail offline).

# fuzz op (gen_fuzz.py: 1 ADD, 2 SUB, 3 MIN, 4 MAX) -> host op
# (OP_MUL for the mul rows; the fpu_add codes for the adder rows).
FUZZ_OP_TO_HOST = {1: OP_ADD, 2: OP_SUB, 3: OP_MIN, 4: OP_MAX}


def gen_board_fuzz(seed, pairs):
    """(mul_rows, add_rows): lists of `pairs` rows, row = (fuzz_op, a, b, ex,
    exp_res, exp_flg) with the RNE golden - from the same seeded generator as
    test/gen_fuzz.py, so (seed, pairs) = (1, 10000) is exactly the first
    10000 rows of fuzz_{mul,add}_in.hex / _exp.hex ('make fuzz')."""
    def unpack(rows_in, rows_exp, has_op):
        out = []
        for w, e in zip(rows_in, rows_exp):
            out.append(((w >> 68) & 0x7 if has_op else 0,
                        (w >> 36) & 0xFFFFFFFF,
                        (w >> 4) & 0xFFFFFFFF,
                        w & 0x0F,
                        (e >> 4) & 0xFFFFFFFF,
                        e & 0x0F))
        return out

    rng = random.Random(seed)
    mi, me, _, _ = gen_fuzz_rows(rng, "mul", pairs)
    rng = random.Random(seed)
    ai, ae, _, _ = gen_fuzz_rows(rng, "add", pairs)
    return unpack(mi, me, False), unpack(ai, ae, True)


def cmd_fuzz(tty, n, seed):
    """The board fuzz - the seeded fuzz vectors on real
    silicon: 64-row batches, per-row mode (i mod 4), per-row op alternation
    (the capture mux switches units every row), goldens live from ref_model,
    RNE rows cross-checked against the generator's goldens, the command
    counter verified. 0 on PASS."""
    if ROWS != 64:
        print("FAIL: the fuzz suite assumes the board build's ROWS = 64 (link.py ROWS = %d)" % ROWS)
        return 1
    pairs = n // 2
    if pairs < 1:
        print("FAIL: --n must be >= 2 (one mul row + one add row); got %d" % n)
        return 1
    mul_rows, add_rows = gen_board_fuzz(seed, pairs)

    # Build every row (host op, b as sent) + its golden before touching the
    # board; cross-check the RNE rows against the generator's golden.
    rows = []   # (op, a, b, ex, mode, exp_res, exp_flg) - host op domain
    for k in range(pairs):
        i, mode = 2 * k, (2 * k) & 3
        # even row: the MUL stream
        _, a, b, ex, sres, sflg = mul_rows[k]
        eres, eflg = fmul(a, b, mode, in_flags=ex)
        if mode == RNE and (eres, eflg) != (sres, sflg):
            print("FAIL fuzz/golden[%d]: ref_model != generator golden (live=%08x/%x saved=%08x/%x)"
                  % (i, eres, eflg, sres, sflg))
            return 1
        rows.append((OP_MUL, a, b, ex, mode, eres, eflg))
        # odd row: the SUB/ADD/MIN/MAX stream (SUB is the native op - b is
        # sent as generated, the RTL inverts the sign itself)
        op_f, a, b, ex, sres, sflg = add_rows[k]
        op = FUZZ_OP_TO_HOST[op_f]
        eres, eflg = board_golden(op, a, b, mode, ex)
        if mode == RNE and (eres, eflg) != (sres, sflg):
            print("FAIL fuzz/golden[%d]: ref_model != generator golden (live=%08x/%x saved=%08x/%x)"
                  % (i, eres, eflg, sres, sflg))
            return 1
        rows.append((op, a, b, ex, mode, eres, eflg))

    def resend(i):
        op, a, b, ex, mode, _, _ = rows[i]
        if op == OP_MUL:
            return ("re-send as a single-shot:  mul %08x %08x --ex %x --mode %d"
                    % (a, b, ex, mode))
        return ("re-send as a single-shot:  add %08x %08x --op %d --ex %x --mode %d"
                % (a, b, op, ex, mode))

    # Baseline: clear the command counter (its response returns the old count).
    status, res, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp):
        print("FAIL fuzz/baseline-RESET: status=%02x" % status)
        return 1
    expected_cnt = 0

    for s in range(0, len(rows), ROWS):
        part = "fuzz/B%d" % (s // ROWS)
        batch = rows[s:s + ROWS]
        if load_batch(tty, part,
                      [(a, b, ex, mode, op) for (op, a, b, ex, mode, _, _) in batch]):
            return 1
        expected_cnt += 1 + len(batch) + 1
        if verify_stream(tty, part,
                         [(eres, eflg) for (_, _, _, _, _, eres, eflg) in batch],
                         lambda i, s=s: resend(s + i)):
            return 1

    status, cnt, flg, chk, chk_exp = do_reset(tty)
    if not (status == ST_OK and chk == chk_exp and cnt == expected_cnt):
        print("FAIL fuzz/counter: RESET reports %d (expected %d OKs; "
              "each WROW_ADD/WROW_MUL row + its EXEC once)" % (cnt, expected_cnt))
        return 1

    n_sub = sum(1 for r in add_rows if r[0] == 2)
    n_min = sum(1 for r in add_rows if r[0] == 3)
    n_max = sum(1 for r in add_rows if r[0] == 4)
    print("PASS: fuzz (%d rows = %d mul + %d add [ADD %d, SUB %d, MIN %d, MAX %d], "
          "64-row batches, per-row mode (i mod 4) + per-row op alternation, "
          "ref_model goldens, RNE rows vs generator goldens, counter=%d)"
          % (len(rows), pairs, pairs, pairs - n_sub - n_min - n_max,
             n_sub, n_min, n_max, expected_cnt))
    return 0


def main():
    ap = argparse.ArgumentParser(description="FPU board driver: corner/slow/fast suites + fuzz (see PROTOCOL.md)")
    ap.add_argument("--tty", required=True, help="serial port, e.g. /dev/ttyUSB1")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=2.0, help="per-response timeout (s)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("mulcorner",
                   help="fpu_mul corner cases + idle-hold (WROW_MUL->EXEC->SNAP->SNAP)")

    p_mulvec = sub.add_parser("mulvec", help="vectors from test/out vs mul_exp.hex")
    p_mulvec.add_argument("--n", type=int, default=25, help="number of vectors (default 25)")
    p_mulvec.add_argument("--all", action="store_true",
                          help="run the WHOLE file (the slow-mode suite)")
    p_mulvec.add_argument("--start", type=int, default=0, help="first vector index")
    p_mulvec.add_argument("--ref", action="store_true",
                          help="also cross-check each vector against ref_model.fmul")

    sub.add_parser("mulfast",
                   help="64-row batches, mode/ex flip, fault-retry, counter")

    p_mul = sub.add_parser("mul", help="one raw single-shot (hex operands)")
    p_mul.add_argument("a", type=lambda s: int(s, 16))
    p_mul.add_argument("b", type=lambda s: int(s, 16))
    p_mul.add_argument("--ex", type=lambda s: int(s, 16), default=0)
    p_mul.add_argument("--mode", type=lambda s: int(s, 16), default=0,
                       choices=[0, 1, 2, 3])

    #--- fpu_add ---------------------------------------------------------------
    sub.add_parser("addcorner",
                   help="fpu_add corner cases + idle-hold (WROW_ADD->EXEC->SNAP->SNAP)")

    p_addvec = sub.add_parser("addvec", help="add_in.hex vectors vs add_exp.hex")
    p_addvec.add_argument("--n", type=int, default=25, help="number of vectors (default 25)")
    p_addvec.add_argument("--all", action="store_true",
                          help="run the WHOLE file (the add-slow suite, 3013)")
    p_addvec.add_argument("--start", type=int, default=0, help="first vector index")
    p_addvec.add_argument("--ref", action="store_true",
                          help="also cross-check each vector against ref_model.compute")

    sub.add_parser(
        "addfast", help="the dual-unit fast-mode contract (64-row "
                        "batches, mixed mul/add, tie flip, fault-retry, counter)")

    p_add = sub.add_parser("add", help="one raw fpu_add single-shot (hex operands)")
    p_add.add_argument("a", type=lambda s: int(s, 16))
    p_add.add_argument("b", type=lambda s: int(s, 16))
    p_add.add_argument("--op", type=lambda s: int(s, 16), default=1,
                       choices=[0, 1, 2, 3], help="0 ADD, 1 SUB, 2 MIN, 3 MAX (fpu_add codes)")
    p_add.add_argument("--ex", type=lambda s: int(s, 16), default=0)
    p_add.add_argument("--mode", type=lambda s: int(s, 16), default=0,
                       choices=[0, 1, 2, 3])

    #--- board fuzz ------------------------------------------------------------
    p_fuzz = sub.add_parser(
        "fuzz", help="the seeded fuzz vectors on silicon (64-row batches, "
                     "per-row mode + op alternation, ref_model goldens, counter)")
    p_fuzz.add_argument("--n", type=int, default=20000,
                        help="total rows (default 20000 = 10000 mul + 10000 add)")
    p_fuzz.add_argument("--seed", type=int, default=1,
                        help="generator seed (default 1 = the 'make fuzz' vectors)")

    args = ap.parse_args()

    try:
        tty = Tty(args.tty, args.baud, args.timeout)
    except OSError as e:
        print("FAIL: cannot open %s: %s" % (args.tty, e))
        sys.exit(1)

    tty.flush_input()
    try:
        if args.cmd == "mulcorner":
            errs = cmd_mulcorner(tty)
        elif args.cmd == "mulvec":
            errs = cmd_mulvec(tty, args.n, args.start, args.ref, args.all)
        elif args.cmd == "mulfast":
            errs = cmd_mulfast(tty)
        elif args.cmd == "addcorner":
            errs = cmd_addcorner(tty)
        elif args.cmd == "addvec":
            errs = cmd_addvec(tty, args.n, args.start, args.ref, args.all)
        elif args.cmd == "addfast":
            errs = cmd_addfast(tty)
        elif args.cmd == "add":
            errs = cmd_add(tty, args.a, args.b, args.ex, args.mode, args.op)
        elif args.cmd == "fuzz":
            errs = cmd_fuzz(tty, args.n, args.seed)
        else:
            errs = cmd_mul(tty, args.a, args.b, args.ex, args.mode)
    except (TimeoutError, OSError) as e:
        print("FAIL: link error: %s" % e)
        errs = 1
    finally:
        tty.close()

    sys.exit(0 if errs == 0 else 1)


if __name__ == "__main__":
    main()
