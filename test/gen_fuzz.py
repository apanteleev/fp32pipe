# SPDX-License-Identifier: MIT
# AI-assisted (OpenCode, 2026)

#!/usr/bin/env python3
"""
Generate fuzz cross-check vectors: random FP32 operand pairs replayed
against BOTH the RTL (fpu_add / fpu_mul) and the VPI behavioral functions
($fadd/$fsub/$fmul/$fmin/$fmax), plus a golden expected value from the
Python reference model (ref_model.py, RNE).

The testbenches (test/tb/fuzz_add_tb.v, fuzz_mul_tb.v) compare:
  RTL vs golden   strict: result word AND exception flags
  RTL vs VPI      relaxed: +0 == -0, NaN == NaN (result word only)

Output (per unit, in --outdir):
  fuzz_add_in.hex    {op[2:0], a[31:0], b[31:0], ex[3:0]}
                     op: 1 ADD, 2 SUB, 3 MIN, 4 MAX
  fuzz_add_exp.hex   {res[31:0], flags[3:0]}   (golden, RNE)
  fuzz_add_count.hex / fuzz_add_index.txt
  fuzz_mul_in.hex    {a[31:0], b[31:0], ex[3:0]}
  fuzz_mul_exp.hex   ...

Notes:
  * RNE only: the host C library computes round-to-nearest-even; the other
    rounding modes are covered by the deterministic vector-replay tests.
  * ex (input exception flags) is random for ADD/SUB/MUL but forced to 0
    for MIN/MAX: the reference model does not model input-flag propagation
    on the MIN/MAX pass-through path (the RTL ORs the input flags in, see
    fpu_rounder), so a strict RTL-vs-golden flag comparison would be
    unfair there.
  * SUB is the native RTL command (0b00): the RTL flips op2's sign bit at
    the input, and the golden is computed the same way (ref_model.fsub).
"""

import argparse
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ref_model import RNE, compute, fmul  # noqa: E402
from gen_vectors import write_vectors  # noqa: E402

# Fuzz op codes (stored in the in-word); the VPI function used for each:
#   1 ADD -> $fadd    2 SUB -> $fsub    3 MIN -> $fmin    4 MAX -> $fmax
OP_ADD, OP_SUB, OP_MIN, OP_MAX = 1, 2, 3, 4
OP_NAMES = {OP_ADD: "add", OP_SUB: "sub", OP_MIN: "min", OP_MAX: "max"}

# RTL fpu_add command codes (defines.v)
RTL_ADD, RTL_SUB, RTL_MIN, RTL_MAX = 0b00, 0b01, 0b10, 0b11

SIGN = 1 << 31

# Boundary exponent fields: 0 denormal, 1 min normal, 2/3 near min normal,
# 125-128 around 1.0, 200 an arbitrary large normal, 254 max normal,
# 255 Inf/NaN.
BIASED_EXPS = [0, 1, 2, 3, 125, 126, 127, 128, 200, 254, 255]

SPECIALS = [
    0x00000000, 0x80000000,        # +0, -0
    0x3f800000, 0xbf800000,        # +1.0, -1.0
    0x40000000, 0xc0000000,        # +2.0, -2.0
    0x00800000, 0x80800000,        # min normal (+/-)
    0x007fffff, 0x807fffff,        # max denormal (+/-)
    0x00000001, 0x80000001,        # min denormal (+/-)
    0x7f7fffff, 0xff7fffff,        # max normal (+/-)
    0x7f800000, 0xff800000,        # +Inf, -Inf
    0x7fc00000, 0xffc00000,        # quiet NaN (+/-)
    0x7f800001, 0xff800001,        # signalling NaN (+/-)
]


def rand_bits(rng):
    """Fully random 32-bit pattern: every class, uniform over the space."""
    return rng.getrandbits(32)


def semirand(rng):
    """Random sign + random exponent field + random mantissa: hits every
    exponent class (denormal / normal / Inf / NaN) uniformly."""
    return (rng.getrandbits(1) << 31) | (rng.getrandbits(8) << 23) \
        | rng.getrandbits(23)


def biased(rng):
    """Random sign, exponent from the boundary set, random mantissa."""
    return (rng.getrandbits(1) << 31) | (rng.choice(BIASED_EXPS) << 23) \
        | rng.getrandbits(23)


def tiny(rng):
    """Denormal or near-min-normal values (the underflow region)."""
    s = rng.getrandbits(1) << 31
    if rng.random() < 0.5:
        return s | (rng.getrandbits(23) or 1)           # random denormal
    return s | (rng.randint(1, 3) << 23) | rng.getrandbits(23)


def tie_pair(rng):
    """A guaranteed rounding tie.

    a = m * 2^(E-23) with a normal a (m in 1..2^23-1), and
    b = +/- 2^(E-24) (half an ulp of a), so the exact sum is
    (2m+/-1) * 2^(E-24): 24 significant bits with the low bit a 1 -
    guard = 1, round/sticky = 0, i.e. a tie in all four rounding modes.
    Small E puts the tie in the underflow region.
    """
    f = rng.randint(2, 254)               # exponent field; E = f - 127
    m = rng.getrandbits(23) or 1
    a = (rng.getrandbits(1) << 31) | (f << 23) | m
    e_b = f - 127 - 24                     # true exponent of the half-ulp
    if e_b >= -126:
        b = (e_b + 127) << 23
    else:                                  # denormal: 2^e = 2^-149 * 2^(149+e)
        b = 1 << (149 + e_b)
    b ^= rng.getrandbits(1) << 31          # +/-
    if rng.random() < 0.5:
        b ^= SIGN                          # a + b or a - b
    return (a, b)


def cancel_pair(rng):
    """Exact cancellation: b = -a (exact zero result for ADD/SUB, and the
    RTL's zero-sign rule vs the C library's +0 - the relaxed class)."""
    a = semirand(rng)
    return (a, a ^ SIGN)


def gen_pair(rng):
    t = rng.random()
    if t < 0.15:
        return (rand_bits(rng), rand_bits(rng))
    if t < 0.35:
        return (semirand(rng), semirand(rng))
    if t < 0.50:
        return (biased(rng), biased(rng))
    if t < 0.65:
        return (rng.choice(SPECIALS), rng.choice(SPECIALS))
    if t < 0.80:
        return tie_pair(rng)
    if t < 0.90:
        return (tiny(rng), tiny(rng))
    return cancel_pair(rng)


def gen_op(rng):
    r = rng.random()
    if r < 0.35:
        return OP_ADD
    if r < 0.60:
        return OP_SUB
    if r < 0.80:
        return OP_MIN
    return OP_MAX


def golden(op, a, b, ex):
    """Golden (res, flags) for the fuzz op, per ref_model (RNE)."""
    if op == OP_ADD:
        return compute(RTL_ADD, a, b, RNE, in_flags=ex)
    if op == OP_SUB:
        return compute(RTL_SUB, a, b, RNE, in_flags=ex)
    if op == OP_MIN:
        return compute(RTL_MIN, a, b, RNE)
    if op == OP_MAX:
        return compute(RTL_MAX, a, b, RNE)
    raise ValueError("invalid fuzz op %r" % op)


def gen(rng, unit, n):
    rows_in, rows_exp, index = [], [], []
    per_op = {op: 0 for op in (OP_ADD, OP_SUB, OP_MIN, OP_MAX)}
    for idx in range(n):
        if unit == "add":
            op = gen_op(rng)
            a, b = gen_pair(rng)
            # see the module docstring: MIN/MAX get ex = 0
            ex = 0 if op in (OP_MIN, OP_MAX) else rng.getrandbits(4)
            res, flags = golden(op, a, b, ex)
            in_word = (op << 68) | (a << 36) | (b << 4) | ex
            per_op[op] += 1
        else:
            a, b = gen_pair(rng)
            ex = rng.getrandbits(4)
            res, flags = fmul(a, b, RNE, in_flags=ex)
            in_word = (a << 36) | (b << 4) | ex
            op = None
        rows_in.append(in_word)
        rows_exp.append((res << 4) | flags)
        index.append("%d\t%s\t%s\t%08X\t%08X\tex=%X\tres=%08X\tflg=%X"
                     % (idx, OP_NAMES.get(op, "mul"), "rne", a, b, ex, res, flags))
    return rows_in, rows_exp, index, per_op


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--unit", choices=["add", "mul"], required=True)
    ap.add_argument("--n", type=int, default=20000, help="number of vectors")
    ap.add_argument("--seed", type=int, default=1, help="RNG seed (reproducible)")
    ap.add_argument("--outdir", default="test/out", help="output directory")
    args = ap.parse_args()

    rng = random.Random(args.seed)
    rows_in, rows_exp, index, per_op = gen(rng, args.unit, args.n)
    write_vectors(args.outdir, "fuzz_" + args.unit, rows_in, rows_exp, index)

    print("=== fuzz_%s ===" % args.unit)
    if args.unit == "add":
        for op in (OP_ADD, OP_SUB, OP_MIN, OP_MAX):
            print("  %-28s %6d vectors" % (OP_NAMES[op], per_op[op]))
    print("  %-28s %6d total (seed %d)" % ("TOTAL", len(rows_in), args.seed))
    print("%d fuzz vectors written to %s" % (len(rows_in), args.outdir))


if __name__ == "__main__":
    main()
