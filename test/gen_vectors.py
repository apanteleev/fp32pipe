# SPDX-License-Identifier: MIT
# AI-assisted (OpenCode, 2026)

#!/usr/bin/env python3
"""
Generate $readmemh vector files for the FPU testbenches.

For every (family, vector, rounding-mode) combination the golden reference
model (ref_model.py) computes the expected result and exception flags, so
the emitted files are completely self-contained: the testbench only replays
vectors and compares.

Output (per unit, in --outdir):
  add_in.hex    fpu_add inputs:  {op[1:0], mode[1:0], a[31:0], b[31:0], ex[3:0]}
  add_exp.hex   fpu_add expects: {res[31:0], flags[3:0]}
  add_index.txt index -> family/mode/operands/expected (for debug)
  mul_in.hex    fpu_mul inputs:  {mode[1:0], a[31:0], b[31:0], ex[3:0]}
  mul_exp.hex   fpu_mul expects: {res[31:0], flags[3:0]}
  mul_index.txt
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ref_model import MODE_NAMES, compute, fmul  # noqa: E402
from vectors import ADD_FAMILIES, MUL_FAMILIES  # noqa: E402


def write_vectors(outdir, unit, rows_in, rows_exp, index_lines):
    """rows_in / rows_exp: parallel lists of input and expected words;
    index_lines: parallel debug rows."""
    os.makedirs(outdir, exist_ok=True)
    width_in = max(len(hex(w)[2:]) for w in rows_in)
    width_exp = max(len(hex(w)[2:]) for w in rows_exp)

    with open(os.path.join(outdir, unit + "_in.hex"), "w") as fin, \
         open(os.path.join(outdir, unit + "_exp.hex"), "w") as fex, \
         open(os.path.join(outdir, unit + "_index.txt"), "w") as fid, \
         open(os.path.join(outdir, unit + "_count.hex"), "w") as fcnt:
        # single-line hex count, read with $readmemh by the testbench
        fcnt.write("%X\n" % len(rows_in))
        for word, exp_word, line in zip(rows_in, rows_exp, index_lines):
            fin.write("%0*X\n" % (width_in, word))
            fex.write("%0*X\n" % (width_exp, exp_word))
            fid.write(line + "\n")


def gen_add(outdir):
    rows_in, rows_exp, index = [], [], []
    per_family = {}
    for name, op, vecs, modes in ADD_FAMILIES:
        count = 0
        # Vectors are emitted grouped by rounding mode.  This is NOT a
        # functional requirement (the rounding mode is pipelined with the
        # operands, so each vector carries its own mode and the order can
        # be arbitrary) - the grouping is kept for the readability of the
        # generated files.
        for mode in modes:
            for vec in vecs:
                a, b = vec[0], vec[1]
                ex = vec[2] if len(vec) > 2 else 0
                res, flags = compute(op, a, b, mode, in_flags=ex)
                in_word = (op << 70) | (mode << 68) | (a << 36) | (b << 4) | ex
                idx = len(rows_in)
                rows_in.append(in_word)
                rows_exp.append((res << 4) | flags)
                index.append("%d\t%s\t%s\t%08X\t%08X\tex=%X\tres=%08X\tflg=%X"
                             % (idx, name, MODE_NAMES[mode], a, b, ex, res, flags))
                count += 1
        per_family[name] = count
    write_vectors(outdir, "add", rows_in, rows_exp, index)
    return per_family


def gen_mul(outdir):
    rows_in, rows_exp, index = [], [], []
    per_family = {}
    for name, vecs, modes in MUL_FAMILIES:
        count = 0
        # Vectors are emitted grouped by rounding mode (same as in gen_add:
        # readability only - the mode is pipelined with the operands).
        for mode in modes:
            for vec in vecs:
                a, b = vec[0], vec[1]
                ex = vec[2] if len(vec) > 2 else 0
                res, flags = fmul(a, b, mode, in_flags=ex)
                in_word = (mode << 68) | (a << 36) | (b << 4) | ex
                idx = len(rows_in)
                rows_in.append(in_word)
                rows_exp.append((res << 4) | flags)
                index.append("%d\t%s\t%s\t%08X\t%08X\tex=%X\tres=%08X\tflg=%X"
                             % (idx, name, MODE_NAMES[mode], a, b, ex, res, flags))
                count += 1
        per_family[name] = count
    write_vectors(outdir, "mul", rows_in, rows_exp, index)
    return per_family


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--outdir", default="test/out", help="output directory")
    args = ap.parse_args()

    add_stats = gen_add(args.outdir)
    mul_stats = gen_mul(args.outdir)

    total = 0
    for stats, label in ((add_stats, "fpu_add"), (mul_stats, "fpu_mul")):
        print("=== %s ===" % label)
        for name, count in stats.items():
            print("  %-28s %6d vectors" % (name, count))
        total += sum(stats.values())
        print("  %-28s %6d total" % ("TOTAL", sum(stats.values())))
    print("%d vector files written to %s" % (total, args.outdir))


if __name__ == "__main__":
    main()
