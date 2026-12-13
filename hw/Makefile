# SPDX-License-Identifier: MIT
# AI-assisted (OpenCode, 2026)

#############################################################################
# Hardware test harness (Basys 3 / xc7a35t).
# Overview, board quirks, the target table and the bring-up history:
# README.md. Link protocol (frames, commands, statuses): PROTOCOL.md.
#
# Run from this directory.
#
# Toolchain (AMD 2026 lineup):
#   bit   - Vivado (Basic tier, free; covers all 7-series incl. xc7a35t):
#           synth + PnR + bitstream.
#   flash - Vivado Lab Edition (free, no license): program/debug via JTAG.
#           Either tool works for flashing; Lab Edition is sufficient.
#
# Board note: the board's single USB connection carries BOTH JTAG and UART
# (FT2232H dual-channel) at the same time; the jumper stays in the JTAG
# position and `flash` + the board test targets can be used back-to-back.
#
# Note (Fedora 44): Vivado needs libncurses.so.5 -
#           sudo dnf install ncurses-compat-libs
#############################################################################

VIVADO     ?= vivado
VIVADO_LAB ?= vivado_lab
COMPILER   = iverilog

# Build clock (MHz) = the DESIGN clock the FPU + harness run at (the
# default is the board oscillator's 100 MHz). The board oscillator (W5) is
# OSC_MHZ (fixed by the board); when the two differ the chip's MMCM
# converts it - tcl/project.tcl solves the (M, D, O) plan (100 -> 150 MHz
# = M=6, D=1, O=4, Fvco 600 MHz; the tool derives the design clock from
# the macro's parameters, the create_clock stays on the oscillator). If a
# build does not close, lower CLK_MHZ rather than the DUT RTL:
#   make bit CLK_MHZ=150     # overspeed the board via the MMCM
#   make bit CLK_MHZ=75      # or divide down
# then `make flash` as usual. HW_CLK_HZ = the DESIGN clock (the UART/7-seg
# dividers track it; the wire stays 115200).
CLK_MHZ    ?= 100
export CLK_MHZ
OSC_MHZ    ?= 100
export OSC_MHZ

# Retiming (experimental; default = Vivado's auto, which performs NO
# retiming on 7-series). The design is fully sync-reset, so every register
# is a retiming candidate:
#   make bit RETIMING=on   # synth_design -global_retiming on
#   make bit RETIMING=off  # synth_design -global_retiming off (explicit)
RETIMING   ?= auto
export RETIMING

BUILD := build
BIT   := $(BUILD)/hw_top.bit

TTY      ?= /dev/ttyUSB1
BAUD     ?= 115200
UART_SEC ?= 5
LINK_N   ?= 20        # number of PINGs in the link self-test (link-test)
COUNTER_N ?= 20       # number of PINGs in the counter self-test (counter-test)
RAM_N    ?= 64        # WROW_MUL writes in the write-path test (ram-test)
RAM_ROWS ?= 64        # the board build's row RAM depth (MUST match the bit; the
                      # default matches the build - override only if you built
                      # a different ROWS)
FUZZ_N   ?= 20000      # board-fuzz rows in hw-run/run-all (half/half
                      # mul/add; --n is the TOTAL, see host/fpu.py fuzz)

# e2e SIM speed knobs (tb_hw_top only; the BOARD always stays 115200 / 250 Hz):
# the sim wire runs at SIM_BAUD, so DIV = 100 MHz / SIM_BAUD must stay >= 18
# (mid-bit sampling margin, the TB checks it) - i.e. SIM_BAUD <= ~5.5 Mbaud.
# Default 4608000 (a standard rate, DIV = 21): the full UART mechanism is
# exercised, each bit is just held 22 instead of 8690 cycles -> ~50x faster
# sim. SIM_REFRESH = the 7-seg scan rate in sim (dwell = 100 MHz / (4*SIM_REFRESH)).
# `make sim SIM_BAUD=115200 SIM_REFRESH=250` = board-identical timing.
SIM_BAUD    ?= 4608000
SIM_REFRESH ?= 2500

# Multiplier backend:
#   netlist (default) - the synthesized mult_24x24 in LUTs; the de-risking
#                       baseline, known-good from `make test MULTIPLIER=netlist`
#   dsp               - fpu_mul's builtin `*`; Vivado infers DSP48 slices
# The knob is exported into tcl/project.tcl (verilog_define + the source
# list) and drives DUT_DEFS/DUT_SOURCES for the Icarus check/sim targets.
MULTIPLIER ?= netlist
export MULTIPLIER

ifneq ($(MULTIPLIER),netlist)
ifneq ($(MULTIPLIER),dsp)
$(error Unknown MULTIPLIER "$(MULTIPLIER)"; use "netlist" or "dsp")
endif
endif

# DUTs: the scalar FPU models, fpu_mul + fpu_add
# (fpu_add is multiplier-free). Both fpu_mul backends are the SAME 6-stage
# pipeline (mult_24x24 is one register stage; the builtin `*` is latched
# in the mul stage); hw_top adds one pad register after fpu_mul, so
# replay.v's capture timing (the shared 7-edge flight) is unchanged.
ifeq ($(MULTIPLIER),netlist)
DUT_MULT = ../rtl/mult_24x24.v
DUT_DEFS = -DUSE_NETLIST_MULTIPLIER
else
DUT_MULT =
DUT_DEFS =
endif

DUT_SOURCES = \
	../rtl/defines.v \
	../rtl/float_decoder.v \
	../rtl/lzero_encoder.v \
	../rtl/right_jamming_shifter.v \
	$(DUT_MULT) \
	../rtl/fpu_rounder.v \
	../rtl/fpu_mul.v \
	../rtl/fpu_add.v

# defines.v (this dir) = the shared protocol/FPU named constants (backticked
# `CMD_* / `ST_* / `MODE_* / `OP_* / `EX_*). link.v and replay.v CONSUME it
# (`CMD_PING, `ST_OK, ...) and the testbenches use it too, so it MUST be listed
# FIRST here (before link.v/replay.v) so those macros are visible when they are
# read - and no other file in the build uses these names as localparams, so
# there is nothing to collide with. It is a source file, NOT `included` (see
# the CWD `include` gotcha in tcl/project.tcl and defines.v's own header).
RTL_SOURCES = \
	defines.v \
	rtl/hw_top.v \
	rtl/clk_mmcm.v \
	rtl/uart_tx.v \
	rtl/uart_rx.v \
	rtl/link.v \
	rtl/replay.v \
	rtl/seg7.v \
	$(DUT_SOURCES)

TB_UART_TX = \
	rtl/uart_tx.v \
	test/uart_decode.v \
	test/tb_uart_tx.v

TB_UART_RX = \
	rtl/uart_rx.v \
	rtl/uart_tx.v \
	test/tb_uart_rx.v

TB_LINK = \
	defines.v \
	rtl/link.v \
	rtl/replay.v \
	$(DUT_SOURCES) \
	test/tb_link.v

TB_HW_TOP = \
	defines.v \
	rtl/hw_top.v \
	rtl/clk_mmcm.v \
	rtl/uart_tx.v \
	rtl/uart_rx.v \
	rtl/link.v \
	rtl/replay.v \
	rtl/seg7.v \
	$(DUT_SOURCES) \
	test/uart_decode.v \
	test/tb_hw_top.v

.PHONY: hw bit flash unit-bit unit-sweep check check-unit sim uart link-test counter-test ram-test mul-corner add-corner add-slow add-fast mul-fast mul-slow hw-run run-all clean

# One-shot: build the bitstream, then program the board.
# (JTAG and UART are both live at once, so `make uart` can follow immediately.)
hw: bit flash

# Synthesize + implement + bitstream (batch Vivado).
# MULTIPLIER=netlist (default, the LUT mult_24x24) or dsp (the builtin `*`
# -> DSP48 slices); `make hw-run MULTIPLIER=dsp` is the one-command variant
# of bit + flash + the full regression.
bit:
	$(VIVADO) -mode batch -source tcl/project.tcl

# Program the bitstream over USB-JTAG (board must be connected over USB).
flash:
	$(VIVADO_LAB) -mode batch -source tcl/flash.tcl

# Standalone-unit numbers (no harness): the wrapper top (rtl/unit_top.v)
# exposes only clk (on the board oscillator pin W5 - 7-series P&R requires
# every top-level IO on a pad) and drives/captures the unit's data ports
# with internal LFSR glue, so the report is the unit's internal FF-to-FF
# ceiling (+ ~108 FFs / ~9 LUTs of glue, see unit_top.v), not the harness'
# (the harness link/counter chain used to be the worst path - 144/143 MHz -
# until the request decode was pipelined; see rtl/link.v).
#   make unit-bit UNIT=fpu_add                  # one run (CLK_MHZ default 100)
#   make unit-bit UNIT=fpu_mul MULTIPLIER=dsp CLK_MHZ=160
# UNIT is fpu_mul|fpu_add; MULTIPLIER=netlist|dsp applies to fpu_mul only.
# Reports: build/unit/<unit>_<backend>/{timing_summary.rpt,utilization.rpt}
UNIT       ?= fpu_add
export UNIT

unit-bit:
	$(VIVADO) -mode batch -source tcl/unit.tcl

# Lint the Fmax-measurement wrapper with Icarus (fast, no Vivado).
# (defines.v must come first on the command line - it is the first
# entry of DUT_SOURCES.)
check-unit:
	$(COMPILER) -Wall $(DUT_DEFS) -tnull $(DUT_SOURCES) rtl/unit_top.v

# Frequency-ceiling sweep, per (unit, backend): raise CLK_MHZ in
# STEP_MHZ steps from START_MHZ until the build first fails timing (slow
# corner), then bisect to the highest MHz that still meets it. Prints a
# ceiling + utilization table and writes build/unit/SWEEP.txt.
# (~30 Vivado runs; START_MHZ/STEP_MHZ override the search start.)
unit-sweep:
	bash unit_sweep.sh

# Lint/compile the harness RTL with Icarus (no Vivado needed).
# CLK_MMCM_BYPASS: Icarus has no MMCM model - clk_mmcm collapses to a plain
# wire (the TBs drive the design clock directly, the sim semantics are
# unchanged).
check:
	$(COMPILER) -Wall -DCLK_MMCM_BYPASS $(DUT_DEFS) -tnull $(RTL_SOURCES)

# Simulate the units with Icarus (fast; no Vivado needed).
sim:
	@mkdir -p $(BUILD)
	$(COMPILER) -Wall -o $(BUILD)/tb_uart_tx $(TB_UART_TX)
	vvp $(BUILD)/tb_uart_tx
	$(COMPILER) -Wall -o $(BUILD)/tb_uart_rx $(TB_UART_RX)
	vvp $(BUILD)/tb_uart_rx
	$(COMPILER) -Wall $(DUT_DEFS) -o $(BUILD)/tb_link $(TB_LINK)
	vvp $(BUILD)/tb_link
	$(COMPILER) -Wall $(DUT_DEFS) -DCLK_MMCM_BYPASS -DSIM_BAUD=$(SIM_BAUD) -DSIM_REFRESH=$(SIM_REFRESH) -o $(BUILD)/tb_hw_top $(TB_HW_TOP)
	vvp $(BUILD)/tb_hw_top

# Binary-protocol self-test against the board (default TTY=/dev/ttyUSB1):
# N PINGs all verified, one corrupted frame -> BAD_CHK, the next frame clean.
# (Board must be flashed first.)
link-test:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/link.py --tty $(TTY) --n $(LINK_N)

# Command-counter self-test: N verified PINGs between
# two RESETs must show up as exactly N in the RESET response; the 7-seg
# display climbs 0001..N during the PINGs and returns to 0000. BAD_CHK /
# BAD_CMD frames must NOT count.
counter-test:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/link.py --tty $(TTY) counter --n $(COUNTER_N)

# Write-path self-test: WROW_ADD/WROW_MUL/WCLR pointer + ACK semantics
# (N WROW_MULs -> res = 0..N-1 + the wrap, WCLR -> the pointer before the clear
# then <- 0), the BAD_CHK hold-and-retry (a corrupted row is not written,
# the pointer holds, the re-sent row lands at the same address), and the
# command counter across WCLRs (WROW_ADD/WROW_MUL/WCLR count, BAD frames do not).
# (Board must be flashed first.)
ram-test:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/link.py --tty $(TTY) ram --n $(RAM_N) --rows $(RAM_ROWS)

# fpu_mul corner suite (default TTY=/dev/ttyUSB1):
# hand-picked corner cases, each with the idle-hold
# (WROW_MUL -> EXEC {r,1} -> SNAP -> SNAP).
# (Board must be flashed first.)
mul-corner:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/fpu.py --tty $(TTY) mulcorner

# fpu_add corner suite over the same path (the dual-unit build):
# hand-picked SUB/ADD/MIN/MAX corner cases, each with the idle-hold
# (WROW_ADD -> EXEC {r,1} -> SNAP -> SNAP); the rows carry op in byte 9's
# [7:6] (0 ADD, 1 SUB, 2 MIN, 3 MAX).
# (Board must be flashed with the dual-unit bitstream first.)
add-corner:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/fpu.py --tty $(TTY) addcorner

# The WHOLE test/out/add_in.hex suite (3013 vectors: 291 SUB
# (sign/zero/special/sNaN/overflow/input-flag corners), 2560 ADD
# (4 rounding modes + the ex=1..15 input-flag corners), 81 MIN, 81 MAX),
# one single-shot (WROW_ADD + EXEC {r,1}) each vs add_exp.hex + live ref_model
# cross-check (the MIN/MAX rows are RNE/ex=0, so ref_model's in_flags drop
# for them is inapplicable). Report: "ADD SLOW PASS n/n".
add-slow:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/fpu.py --tty $(TTY) addvec --all --ref

# the fast-mode contract at ROWS = 64 on the DUAL-UNIT build:
# a 64-row ADD slice (all four rounding modes + the ex = 1..6 corners +
# MIN + MAX) as ONE 64-row batch (vs add_exp.hex + ref_model); a 64-row
# per-row mode/ex flip on the 1.1+2.2 TIE pair (adjacent rounding modes
# land ONE ulp apart); a 64-row MIXED mul/add batch (the capture mux
# switches units on every row); the fault path (corrupt WROW_ADD mid-load ->
# BAD_CHK -> PING -> re-send -> EXEC); buffer persistence (re-EXEC); and
# the command counter (RESET must report exactly 266 OKs).
add-fast:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/fpu.py --tty $(TTY) addfast

# Fast-mode suite (host-driven): the 64-row slice of mul_in.hex
# (16 rows per rounding mode group, the same slice the sim TB loads) as
# ONE 64-row batch, bit-exact vs mul_exp.hex + live ref_model; a 64-row
# per-row mode/ex flip; the fault path (corrupt WROW_ADD mid-load -> BAD_CHK
# -> PING -> re-send -> EXEC the batch); buffer persistence (re-EXEC
# without re-writing); and the command counter across the whole run
# (RESET must report exactly 200 OKs).
mul-fast:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/fpu.py --tty $(TTY) mulfast

# Slow-mode suite (host-driven): the WHOLE test/out/mul_in.hex (2516
# vectors), one single-shot (WROW_MUL + EXEC {r,1}) each, compared against
# mul_exp.hex, with a live ref_model cross-check.
# Report: "MUL SLOW PASS n/n", or the first failing index + input +
# expected + actual (re-send it as a single-shot).
# Measured 5.3 s with the FTDI chip's latency_timer=1 ms (root, not
# persistent - see README.md); ~40 s at the chip's default 16 ms hold.
mul-slow:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/fpu.py --tty $(TTY) mulvec --all --ref

# One-command build + flash + full board regression -
# the protocol self-tests (link/counter/ram), both corner suites, both slow
# suites, both fast suites, and the board fuzz (the random-operand cell the
# sim fuzz can't reach: per-row mode + per-row op alternation on real
# silicon). One combined PASS/FAIL table; stops at the first failing suite
# (its triage output - index + expected/actual + a single-shot re-send - is
# streamed live above the table).
hw-run: bit flash
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/run_all.py --tty $(TTY) --fuzz-n $(FUZZ_N)

# The regression suites only (the board is already flashed with the
# dual-unit bitstream) - hw-run without bit + flash.
run-all:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	python3 host/run_all.py --tty $(TTY) --fuzz-n $(FUZZ_N)

# Raw byte dump from the board's USB-UART (default TTY=/dev/ttyUSB1).
# Read-only; Ctrl-C also works. (No heartbeat - PING is the liveness probe.)
uart:
	stty -F $(TTY) $(BAUD) cs8 -cstopb -parenb
	timeout $(UART_SEC) cat $(TTY)

# Wipe every build artifact: the Vivado build tree, the batch-mode
# journal/log files (vivado/vivado_lab + the per-run .backup.* copies,
# dropped in this cwd by `make bit`/`flash`/`unit-bit`), the feature-store
# cache, and the timing-report side files Vivado writes next to the Makefile
# (clockInfo.txt, tight_setup_hold_pins.txt) - the same set .gitignore lists.
clean:
	rm -rf $(BUILD) .Xil host/__pycache__
	rm -f vivado*.jou vivado*.log \
	      vivado_featurestore.json clockInfo.txt tight_setup_hold_pins.txt
