#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# AI-assisted (OpenCode, 2026)

"""The one-command board regression (see README.md).

Runs every suite against the board - the protocol self-tests (link, counter,
ram), both corner suites, both slow suites, both fast suites, and the board
fuzz - streaming each suite's full output live, then prints a combined
PASS/FAIL table from the host-side results. Stops at the first failing suite:
its triage output (the failing index + expected/actual + a ready single-shot
re-send) is already above the table.

The suites are the same commands the make targets run (link-test,
counter-test, ram-test, mul-corner, add-corner, mul-slow, add-slow, mul-fast,
add-fast, fuzz); the board must be flashed with the dual-unit
bitstream (`make hw-run` does bit + flash first, `make run-all` assumes it).
No third-party dependencies.
"""

import argparse
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

# (table name, argv without --tty); @FUZZ_N@ is the fuzz row count.
SUITES = [
    ("link",       ["link.py", "--n", "20"]),
    ("counter",    ["link.py", "counter", "--n", "20"]),
    ("ram",        ["link.py", "ram", "--n", "64", "--rows", "64"]),
    ("mul-corner", ["fpu.py", "mulcorner"]),
    ("add-corner", ["fpu.py", "addcorner"]),
    ("mul-slow",   ["fpu.py", "mulvec", "--all", "--ref"]),
    ("add-slow",   ["fpu.py", "addvec", "--all", "--ref"]),
    ("mul-fast",   ["fpu.py", "mulfast"]),
    ("add-fast",   ["fpu.py", "addfast"]),
    ("fuzz",       ["fpu.py", "fuzz", "--n", "@FUZZ_N@"]),
]


def run_suite(name, argv, tty, fuzz_n):
    """Run one suite, streaming its output live; return (ok, detail) where
    detail is the suite's last non-empty output line (its PASS/FAIL report)."""
    cmd = [sys.executable, os.path.join(HERE, argv[0]), "--tty", tty]
    cmd += [str(fuzz_n) if a == "@FUZZ_N@" else a for a in argv[1:]]
    print("\n=== %s: %s" % (name, " ".join(argv)))
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, bufsize=1)
    detail, fallback = "", ""
    for line in p.stdout:
        sys.stdout.write(line)
        s = line.strip()
        if s:
            fallback = s
            if s.startswith(("PASS", "FAIL")):   # the suite's report line
                detail = s
    detail = detail or fallback
    rc = p.wait()
    return rc == 0, detail


def main():
    ap = argparse.ArgumentParser(
        description="the one-command board regression (all suites)")
    ap.add_argument("--tty", required=True, help="serial port, e.g. /dev/ttyUSB1")
    ap.add_argument("--fuzz-n", type=int, default=20000,
                    help="board fuzz rows (default 20000 = 10000 mul + 10000 add)")
    args = ap.parse_args()

    results = {}   # name -> (ok, detail)
    for name, argv in SUITES:
        ok, detail = run_suite(name, argv, args.tty, args.fuzz_n)
        results[name] = (ok, detail)
        if not ok:
            break

    print("\n==== HW RUN SUMMARY (tty %s) ====" % args.tty)
    width = max(len(n) for n, _ in SUITES)
    n_pass = 0
    for name, _ in SUITES:
        if name not in results:
            print("  %-*s  SKIPPED (a suite failed earlier)" % (width, name))
            continue
        ok, detail = results[name]
        n_pass += 1 if ok else 0
        print("  %-*s  %s" % (width, name, "PASS" if ok else "FAIL"))
        if detail:
            print("      %s" % detail)
    if len(results) == len(SUITES) and n_pass == len(SUITES):
        print("RESULT: ALL PASS (%d/%d suites)" % (n_pass, n_pass))
        return 0
    first_fail = next(n for n, _ in SUITES if n in results and not results[n][0])
    print("RESULT: FAIL at %s (%d/%d suites ran) - triage is above: the "
          "failing index + expected/actual + a single-shot re-send"
          % (first_fail, len(results), len(SUITES)))
    return 1


if __name__ == "__main__":
    sys.exit(main())
