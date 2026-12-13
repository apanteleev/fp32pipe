#!/usr/bin/env bash
#=============================================================================
# Frequency-ceiling sweep for the standalone FPU units (see tcl/unit.tcl):
# the top is the unit itself, no harness, no pins - so the ceiling found
# here is the FPU's own, not the harness' (the harness' worst path was the
# link/counter chain, which these builds don't contain).
#
# For each (unit, backend) config:
#   1. raise the clock constraint in STEP_MHZ steps from START_MHZ until
#      the build first fails timing (WNS < 0, slow corner);
#   2. bisect to the highest MHz that still meets timing;
#   3. one final clean run at the ceiling (its timing/utilization reports
#      are what's left on disk, and feed the summary table).
#
# Artifacts: build/unit/<cfg>/{timing_summary.rpt,utilization.rpt}
#            build/unit/SWEEP.txt (the summary table)
# Per-run logs: build/unit/<cfg>.log
#
# Knobs: START_MHZ (default 140 - the harness met 144/143, so the bare
#        units must close it) and STEP_MHZ (default 10).
#=============================================================================
set -u
cd "$(dirname "$0")"

START_MHZ=${START_MHZ:-140}
STEP_MHZ=${STEP_MHZ:-10}

# config = "<unit>:<backend>" (backend: plain|netlist|dsp)
CONFIGS="fpu_add:plain fpu_mul:netlist fpu_mul:dsp"
UNIT_DIR=build/unit

cfg_dirname() { # $1 unit, $2 backend -> the build/unit/ dir name
    if [ "$1" = fpu_add ]; then echo "fpu_add_plain"; else echo "fpu_mul_${2}"; fi
}

# Run one build; 0 iff WNS >= 0. Prints one status line.
run_build() { # $1 unit, $2 backend, $3 mhz
    local unit=$1 backend=$2 mhz=$3
    local dir=$UNIT_DIR/$(cfg_dirname "$unit" "$backend")
    local mult=netlist; [ "$backend" = dsp ] && mult=dsp
    make unit-bit UNIT=$unit MULTIPLIER=$mult CLK_MHZ=$mhz \
        > "$UNIT_DIR/$(cfg_dirname "$unit" "$backend").log" 2>&1 || {
        echo "  ${mhz} MHz: BUILD ERROR (tail of log:)"
        tail -n 5 "$UNIT_DIR/$(cfg_dirname "$unit" "$backend").log"
        return 1
    }
    local w verdict
    w=$(awk '/Design Timing Summary/{f=1;next} f && /WNS\(ns\)/{getline; getline; print $1; exit}' \
          "$dir/timing_summary.rpt" 2>/dev/null)
    if [ -z "$w" ]; then echo "  ${mhz} MHz: no WNS in report"; return 1; fi
    verdict=$(awk -v w="$w" 'BEGIN{print (w>=0) ? "meets" : "VIOLATED"}')
    echo "  ${mhz} MHz: WNS ${w} ns ($verdict)"
    awk -v w="$w" 'BEGIN{exit !(w>=0)}'
}

# Extract "Slice LUTs / Slice Registers / DSP Slices" counts from a
# utilization report (the 2026.x table format: "| Slice LUTs | <n> | ...").
util_counts() { # $1 dir
    local rpt=$1/utilization.rpt
    [ -f "$rpt" ] || { echo "- - -"; return; }
    local luts ffs dsp
    luts=$(awk '$2=="Slice" && $3=="LUTs"     {print $5; exit}' "$rpt")
    ffs=$(awk '$2=="Slice" && $3=="Registers" {print $5; exit}' "$rpt")
    dsp=$(awk '$2=="DSPs"                     {print $4; exit}' "$rpt")
    echo "${luts:--} ${ffs:--} ${dsp:--}"
}

sweep_cfg() { # $1 unit, $2 backend
    local unit=$1 backend=$2
    local dir=$UNIT_DIR/$(cfg_dirname "$unit" "$backend")
    echo "== $unit ($backend) =="

    # Safety: find a passing low end (should already hold at START_MHZ).
    local lo=$START_MHZ
    while ! run_build "$unit" "$backend" "$lo"; do
        lo=$((lo - STEP_MHZ))
        if [ "$lo" -lt 20 ]; then echo "  $unit ($backend): does not even close $START_MHZ MHz"; return 1; fi
    done

    # Walk up in steps until the first failure.
    local hi=$((lo + STEP_MHZ))
    while run_build "$unit" "$backend" "$hi"; do lo=$hi; hi=$((hi + STEP_MHZ)); done

    # Bisect to 1 MHz.
    while [ $((hi - lo)) -gt 1 ]; do
        local mid=$(((lo + hi) / 2))
        if run_build "$unit" "$backend" "$mid"; then lo=$mid; else hi=$mid; fi
    done

    # One clean final run at the ceiling (leaves its reports on disk).
    run_build "$unit" "$backend" "$lo"
    local counts; counts=$(util_counts "$dir")
    local luts=${counts%% *}; local rest=${counts#* }; local ffs=${rest%% *}; local dsp=${rest##* }
    echo "  => ceiling: ${lo} MHz    (Slice LUTs $luts, Slice Registers $ffs, DSP Slices $dsp)"
    CEILING=$lo; LUTS=$luts; FFS=$ffs; DSP=$dsp
    return 0
}

mkdir -p "$UNIT_DIR"
{
    echo "# FPU unit standalone frequency ceilings (no harness, no pins)"
    echo "# Part xc7a35tcpg236-1 (Basys 3 speed grade -1), Vivado 2026 batch,"
    echo "# slow corner, WNS >= 0. Generated $(date -u '+%Y-%m-%dT%H:%M:%SZ')."
} > "$UNIT_DIR/SWEEP.txt"

summary=""
overall_rc=0
for cfg in $CONFIGS; do
    unit=${cfg%%:*}; backend=${cfg##*:}
    if sweep_cfg "$unit" "$backend"; then
        line=$(printf '%-14s %5s MHz   LUTs %-6s FFs %-6s DSP %s\n' \
            "$unit($backend)" "$CEILING" "$LUTS" "$FFS" "$DSP")
        summary="${summary}${line}
"
    else
        summary="${summary}${unit}($backend): NO CLOSING FREQ
"
        overall_rc=1
    fi
    {
        echo "$(printf '%-14s %5s MHz   LUTs %-6s FFs %-6s DSP %s\n' \
            "$unit($backend)" "${CEILING:-?}" "${LUTS:-?}" "${FFS:-?}" "${DSP:-?}")"
    } >> "$UNIT_DIR/SWEEP.txt"
done

echo
# (the trailing literal newlines above keep the table rows apart - command
# substitution would otherwise strip them)
echo -n "$summary"
echo "Reports per config: build/unit/<unit>_<backend>/{timing_summary.rpt,utilization.rpt}"
echo "Summary:            build/unit/SWEEP.txt"
exit $overall_rc
