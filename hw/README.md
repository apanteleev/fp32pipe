# Hardware Test Harness

Silicon verification harness for the scalar FP32 FPU models (`fpu_mul`,
`fpu_add`) on a Digilent **Basys 3 (xc7a35t)**. It proves that the RTL
synthesizes and that the floating-point math logic (6-stage `fpu_mul`
pipeline, 7-stage `fpu_add`, rounder, special-value handling) matches the
golden reference **in silicon**, in **both** multiplier configurations
(the LUT `mult_24x24` netlist and the DSP-inferred `*`).

Host-to-device link protocol (frame format, commands, statuses): [PROTOCOL.md](PROTOCOL.md)

## Concept

The harness is a **smart host, dumb device** test setup:

- **The host (a Linux PC) is the test controller.** It owns the vectors — the
  same `test/out/*.hex` files the sim framework uses — plus the live golden
  model (`test/ref_model.py`) and the fuzz generator (`test/gen_fuzz.py`). The
  host does **all** golden comparison and reports PASS/FAIL, so a failing
  vector always carries full host-side data (input, expected, actual) and can
  be re-sent as a single shot for inspection.
- **The device is a thin value-transfer machine.** It stores the rows the
  host loads (`WROW_ADD` / `WROW_MUL`), runs them through the DUTs (`EXEC`), and streams the
  results back. The only judgment the device makes on the wire is the
  checksum: no golden compare, no pass/fail counters, no test logic.
- **One bitstream, both DUTs.** `fpu_mul` and `fpu_add` sit in one design and
  share one host-writable row RAM (`ROWS` × 72 bits, default 64). Every row
  carries its own op (MUL/ADD/MIN/MAX), rounding mode and input-exception
  flags; `EXEC` routes each row to the unit it belongs to, so mixed-op
  batches and per-row modes are one code path.
- **Slow and fast are the same path.** Slow mode = `EXEC` one row at a time
  (single-shot + idle-hold, which the lockstep gives for free). Fast mode =
  `EXEC` a full-depth batch: the device feeds rows into the DUT at
  1 result/cycle (the real throughput contract) and streams the results
  back. Device-driven execution exists because the host physically cannot
  feed one vector per cycle over a 115200 UART.
- **UART is the only channel.** The board's built-in FTDI USB-UART (J4),
  115200 8N1, fixed-size binary frames (11 bytes in, 7 out) in strict
  lockstep — every request, corrupted or not, gets exactly one response, so
  the host can never fall out of sync. See [PROTOCOL.md](PROTOCOL.md).
- **Visible progress.** The 4-digit 7-segment is the sign of life — it
  shows a live command counter, so a slow suite visibly climbs
  `0000 → 09D4` while it runs.

### End-to-end simulation at wire speed

`make sim` exercises the *same protocol* in Icarus Verilog, and the e2e
testbench (`test/tb_hw_top.v`) drives the full chain
`uart_rx → link → replay → DUT → uart_tx` through **real 8N1 UART framing**,
so the link and the sim can't drift apart. To keep wall time sane (6 m 52 s
→ ~10 s), the sim wire runs at a high baud — `SIM_BAUD`, default
4 608 000 — instead of the board's 115200. Both ends of the sim link share
one clock and one `DIV = CLOCK_HZ / SIM_BAUD`, so the full UART mechanism
(start/stop framing, mid-bit sampling, idle-HIGH, busy handshake) is still
exercised; the TB enforces `DIV ≥ 18` (mid-bit sampling margin — at
`DIV = 16` the stop-bit sample already misframes), i.e. `SIM_BAUD` ≤ ~5.5
Mbaud. The 7-seg scan rate is `SIM_REFRESH` (default 2500 Hz; the board uses
250 Hz). `make sim SIM_BAUD=115200 SIM_REFRESH=250` restores
board-identical timing. The unit and link TBs run the board-equivalent
behavior at small `ROWS` (8, to exercise the wrap cheaply).

## Hardware and tools

### Board

- Digilent **Basys 3** — confirm the device is **xc7a35t** (many ship as
  xc7a100t). The pin map is the "rev B" map (clk on W5), verified against the
  official reference manual / `Basys3_Master.xdc`; see `constraints/basys3.xdc`.
- **One USB cable does everything:** the board's FT2232H carries **JTAG and
  UART on the same connection**, and both channels are active at the same
  time. Leave the JTAG/UART jumper in the JTAG position; `make flash` and
  `make link-test` run back-to-back with no jumper change.
- On the board: 100 MHz oscillator (W5), a 4-digit 7-segment display,
  the reset button **BTNC (U18), active-HIGH** (0 at rest, 1 when pressed —
  used directly as the harness' active-HIGH sync reset; the FPU units have no
  reset of their own — replay's post-reset idle-row flush defines their state),
  and the UART on J4 (A18 = FPGA TX, B18 = FPGA RX).

### Toolchain

| Step | Tool | Notes |
|---|---|---|
| `make check`, `make sim` | Icarus Verilog (`iverilog`, `vvp`) | no license needed |
| `make bit` (synth → bitstream) | **Vivado, free Basic tier** (2026.2 verified) | covers all 7-series incl. xc7a35t; requires a license file at launch (`XILINXD_LICENSE_FILE`); override with `VIVADO=/path/to/vivado` |
| `make flash` (JTAG program) | **Vivado Lab Edition** (free) | program/debug only, no bitstream generation; override with `VIVADO_LAB=/path/to/vivado_lab` |
| Host drivers | Python 3, **stdlib only** | `termios`/`select` — no pyserial |
| Vectors | `test/out/*.hex` + `test/ref_model.py` | generate from the repo root: `make test-gen` (deterministic) |

### Resource usage

When the entire design (adder, multiplier, test harness) is synthesized together,
it fits comfortably on the xc7a35t: the whole-board design closes timing at
**150 MHz** in both multiplier configurations (the design clock is generated
from the board's 100 MHz oscillator by the on-chip MMCM — see below):

- Netlist multiplier **2404 LUTs / 1561 FFs / 0 DSP**;
- DSP multiplier **1560 LUTs / 1180 FFs / 2 DSP48E1**.

Searching for the true maximum frequency of the entire design is not valuable
because it wouldn't run on the board anyway, so the FPU multiplier and adder
can also be synthesized separately, see the next section.

### Standalone units (no harness)

The numbers above are the whole board design (harness + both DUTs in one
P&R); the unit-sweep numbers below measure each FPU unit in isolation,
which is the cleaner ceiling for the unit logic itself. To
measure the units themselves, `make unit-sweep` builds each unit as the top of
its own Vivado run (`xc7a35tcpg236-1`, same tool and speed grade, retiming
off, no bitstream) and bisects the highest MHz that still meets timing at the
slow corner:

| config | ceiling | Slice LUTs | Slice FFs | DSP48s |
|---|---|---|---|---|
| fpu_add (plain) | **166 MHz** | 403 | 475 | 0 |
| fpu_mul (builtin `*` → DSP48) | **158 MHz** | 397 | 394 | 2 |
| fpu_mul (netlist `mult_24x24`) | **158 MHz** | 1240 | 779 | 0 |

### Testing at frequencies higher than the board's oscillator (e.g. 150 MHz)

The board oscillator is fixed at 100 MHz, but the design can run faster
than the board's crystal: when `CLK_MHZ` (the design clock) differs from
`OSC_MHZ` (the oscillator, board-fixed), `rtl/clk_mmcm.v` converts the pad
clock with the chip's MMCM (`MMCME2_ADV` hard macro) — no external
circuitry, no board change. `tcl/project.tcl` solves the (M, D, O) plan
inside the 7-series limits (Fvco 600–1200 MHz, M 2–64, D 1–106, O 2–128)
and ships it to the macro as defines; the tool derives the design clock
from the macro's parameters (`report_clocks`: `clk_fast` at 6.667 ns for
150 MHz), and the primary `create_clock` stays on the oscillator:

| oscillator → design | M | D | O | Fvco |
|---|---|---|---|---|
| 100 → **150** MHz | 6 | 1 | 4 | 600 MHz |
| 100 → 140 MHz | 7 | 1 | 5 | 700 MHz |
| 100 → 200 MHz | 6 | 1 | 3 | 600 MHz |
| 100 → 75 MHz (down) | 6 | 1 | 8 | 600 MHz |

140 MHz is a specifically MMCM-reachable target: the 7-series **PLL**
VCO is 800–1200 MHz = 100×M (M ∈ 8..12), and none of those divides by an
integer O into exactly 140 MHz.

- `hw_top` clocks all logic off the MMCM output and extends the
  synchronous reset with `~locked` (the macro locks ~50 us after
  configuration; the FPU pipelines are then flushed by replay's idle row,
  exactly as after every reset — the units have no reset of their own).
- Icarus has no MMCM model, so `check`/`sim` define `CLK_MMCM_BYPASS`
  (the module collapses to a plain wire and the TBs drive the design
  clock directly — sim semantics unchanged). The same define is used in
  the ratio-1 build (CLK_MHZ = OSC_MHZ), so the default 100 MHz
  bitstream costs no MMCM site.
- Verified with Vivado 2026.2: 150 MHz **closes timing in both
  backends** — netlist WNS +0.182 ns / WHS +0.101 ns, DSP WNS +0.313 ns
  / WHS +0.079 ns — with 0 critical warnings, and **both backends pass
  the full ten-suite regression in silicon** at 150 MHz
  (`make hw-run CLK_MHZ=150` / `... MULTIPLIER=dsp`; build + flash +
  all suites, one PASS/FAIL table each).

The runs use the measurement wrapper `rtl/unit_top.v` (top =
`fpu_mul_unit_top` / `fpu_add_unit_top`) rather than the bare unit, for two
tool-forced reasons:

1. **7-series P&R refuses top-level ports that sit on no pad** — a bare unit
   top dies in `place_design` with "OBUF is not placed / IO Clock Placer
   failed". Assigning real pins + IOSTANDARD to the unit's data ports instead
   would bolt the chip's I/O arcs (pad delays) and IOBs onto the unit's
   numbers. So the wrapper exposes only `clk` (a clock comes from a pad in any
   real system — assigned to the board oscillator pin W5, like the harness)
   plus one glue bit, and drives and captures ALL of the unit's data ports
   with internal glue: a Fibonacci LFSR (one FF per DUT input bit) drives the
   inputs, and the outputs are captured into sink registers (the
   DUT-output path the report shows) then XOR-reduced into the LFSR feedback,
   keeping every output bit live. The wrapper's data bits never touch the
   unit's internal paths — the report is the unit's own FF-to-FF ceiling
   plus trivial glue.
2. **Vivado 2026.2 synthesis eliminates the entire state cone of a design
   with no observable top-level output** — a wrapper with only `clk`
   synthesizes to an empty netlist ("The design is empty" at P&R), even with
   `keep` on the DUT. The wrapper therefore registers the reduced `alive`
   bit as the top output `alive_q` (IOSTANDARD only, no pin — Vivado picks
   the pad). It is glue, not a DUT path: the DUT-output path still ends at
   the sink registers, and the pad arc is a trivial FF→OBUF.

Glue cost (add to the unit's own when reading the table): W+37 FFs and ~9
LUTs, W = the unit's input bit count (71 for fpu_mul, 72 for fpu_add) + the
`alive_q` register. The unit's own numbers are the raw table figures minus
that glue (the LUT/FF tables also include one BUFG for the clock).

The same caveats as above apply (static timing, P&R-dependent), plus: the
bare-unit ceiling is a **ceiling** — in a real system (any consumer design) the
unit's inputs are driven by, and its outputs captured by, neighbouring
logic, which adds its own arcs on top.

### Board quirks (read before your first run)

1. **The board speaks 115200 baud only** — the FPGA UART baud is fixed at build
   time. Sending at a different rate leaves the link's 11-byte frame phase
   offset, and afterwards every well-formed request is read rotated and
   answered `BAD_CHK`, forever (11-byte frames never re-align 11-byte
   frames). Recovery: press BTNC (hard reset), or run `python3 host/realign.py
   /dev/ttyUSB1`. Don't probe at a mismatched baud.
2. **FTDI 16 ms latency timer.** The chip holds received data up to 16 ms by
   default, so a single-shot round trip costs ~16 ms instead of the ~1.5 ms
   wire time (the 2516-vector slow suite: ~40 s). Mitigations, in order of
   preference:
   - Run the **fast-mode** suites (device-driven streaming keeps the FIFO
     filling; the hold is paid at most once per burst);
   - **Pipelined** writes (N requests back-to-back, then read 7N bytes — the
     hold is paid once per batch, not per vector);
   - Set the timer to 1 ms (root, **not persistent** — a USB re-enumeration
     or power cycle resets it to 16):
     `sudo sh -c 'echo 1 > /sys/bus/usb-serial/devices/ttyUSB1/latency_timer'`
   - Permanently set the timer to 1 ms using a udev rule keyed on the chip's ROM serial
     (survives re-plug and ttyUSB renumbering), e.g. in
     `/etc/udev/rules.d/70-ftdi-latency.rules`:

     ```
     SUBSYSTEM=="usb-serial", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6010", ATTRS{serial}=="<the chip's ROM serial>", ATTR{latency_timer}="1"
     ```

     then `sudo udevadm control --reload-rules && sudo udevadm trigger
     --subsystem-match=usb-serial` (or just re-plug the board). `<the chip's
     ROM serial>` is per-board — the one verified here was `210183C12CF2`;
     find yours with `ls -l /dev/serial/by-id/`.
3. **The bitstream loads into SRAM** (startup status HIGH). A power cycle or
   USB re-enumeration wipes the configuration: display dark, port silent — until
   you `make flash` again.
4. **The port is silent until you send a request.** There is no heartbeat;
   PING (`cmd 0x00`) is the liveness probe.
5. **FTDI can emit a stray byte when the port is (re)opened.** It becomes
   the `cmd` of a malformed request and is answered `BAD_CMD`/`BAD_CHK`; the
   11→7 lockstep keeps the host in sync, the next PING is clean.
6. **Vivado 2026.2 gotchas** (all already handled in `tcl/project.tcl`):
   - `verilog_define` must be a **Tcl list** — one brace string with several
     space-separated defines silently activates **none** of them.
   - The per-file `generic` property is gone in 2026.2 — parameter overrides
     ride a `verilog_define` (hence `HW_CLK_HZ`).
   - Vivado does not process a project-added `.vh` as a preprocessor source —
     so the shared defines ship as a plain **`.v`** (`../rtl/defines.v`,
     defines only, harmless to any tool) and the tcl scripts add it
     **before** the DUT files. (History: while it was a `.vh`, a glue file
     had to `include` it, and Vivado resolves a relative `include` against
     the CWD — from `hw/` that silently pulled the PARENT checkout's
     `defines.vh`, a different file with the same macro names. The rename
     removes the include entirely.)
7. A flash that fails with "no hardware target found": check the USB cable,
   then the JTAG/UART jumper (it must be in the JTAG position).

## Components

**RTL (`hw/rtl/`)**

| File | Role |
|---|---|
| `hw_top.v` | top: clock/refresh dividers (from `CLOCK_HZ`), both DUTs (`fpu_mul`, `fpu_add`), the link↔DUT wiring, the 7-seg display, `ROWS` parameter |
| `uart_tx.v`, `uart_rx.v` | 8N1 UART, parameterized on `CLOCK_HZ`/`BAUD`; RX samples at bit midpoints (~400-cycle margin absorbs full ±2 % baud skew) |
| `link.v` | the binary protocol: 11-byte request collector + checksum (running 8-bit sum, one add per received byte — so the decode stage only compares), response build, the 16-bit command counter (`cmd_cnt`). The request-checksum compare, the decode and the response build are separate registered stages — the un-pipelined version failed the 100 MHz setup check (14 levels / 11.1 ns), and the 10-byte combinational checksum tree was the last WNS (fixed by the running sum) |
| `replay.v` | row RAM (`ROWS`×73: unit bit + `a` + `b` + byte 9) + write pointer; the EXEC run: feeds rows into the DUT that owns each row (the unit-bit mux) at 1/cycle, captures results 1/cycle `PIPE_STAGES` edges behind into the result RAM (`ROWS`×36), streams them to the link |
| `seg7.v` | 4-digit time-multiplexed hex display driver (the command counter), 250 Hz full-frame refresh, active-LOW segments/anodes, `an[0]` = rightmost digit |
| `clk_mmcm.v` | oscillator → design-clock converter: the 7-series MMCM (`MMCME2_ADV`) when `CLK_MHZ ≠ OSC_MHZ` (the (M,D,O) plan arrives as defines from `tcl/project.tcl`), a plain wire under `CLK_MMCM_BYPASS` (Icarus sim and the ratio-1 build) |
| `unit_top.v` | the Fmax-measurement wrapper (see "Standalone units" below): instantiates one FPU unit, drives its inputs from an internal LFSR, captures its outputs into sink registers (kept live via an `alive_q` watchdog bit) — exposes only `clk` + `alive_q`, no data pins |

The DUTs come straight from the project: `../rtl/fpu_mul.v`,
`../rtl/fpu_add.v` and their helpers (`../rtl/mult_24x24.v` in the netlist
build). The two `fpu_mul` backends are the **same 6-stage pipeline**
(`mult_24x24` is one register stage; the `*` product is latched in `mul`);
`hw_top` adds one pad register after `fpu_mul` so both DUTs present the
shared 7-edge flight to `replay.v`, and the capture timing is identical.

**Host drivers (`hw/host/`, Python 3 stdlib only)**

| File | Role |
|---|---|
| `link.py` | frame pack/verify + protocol self-tests: PING/corrupt/resync (default), `counter`, `ram` (WROW_ADD/WROW_MUL/WCLR write path) |
| `fpu.py` | the suite drivers: `mulcorner`, `mulvec`, `mulfast`, `mul` (raw single-shot, the debug loop), `addcorner`, `addvec`, `addfast`, `add`, `fuzz` (the board-only fuzz) |
| `run_all.py` | the full regression runner (`hw-run`/`run-all`): streams each suite live, prints the combined PASS/FAIL table, stops at the first failing suite (its triage — index + expected/actual + a ready single-shot re-send — is above the table) |
| `realign.py` | recovers the RX frame-phase offset after a mismatched-baud incident (see quirk 1) |

**Sim (`hw/test/`)**: `tb_uart_tx.v`, `tb_uart_rx.v` (units), `tb_link.v`
(protocol + `replay` + the real DUTs, `ROWS=8`), `tb_hw_top.v` (end-to-end
over real UART framing with the full `hw_top`), `uart_decode.v` (the TB-side
byte sink).

**Build (`hw/tcl/`, `hw/constraints/`)**: `project.tcl` (Vivado: fileset —
`MULTIPLIER` drives the source list and `USE_NETLIST_MULTIPLIER` —
`CLK_MHZ` drives the generated `clock.xdc` **and** the `HW_CLK_HZ` define so
all dividers track the clock while the wire stays 115200 — synth, PnR,
bitstream), `flash.tcl` (Vivado Lab: connect + program), `basys3.xdc`
(pin map).

## Makefile targets

Run from `hw/`. Board targets need a flashed board and default to
`TTY=/dev/ttyUSB1`.

| Target | What it does |
|---|---|
| `check` | elaborate the full RTL with Icarus — the fast sanity check, no Vivado |
| `check-unit` | elaborate the Fmax-measurement wrapper (`rtl/unit_top.v`) with Icarus — the fast sanity check for it, no Vivado |
| `sim` | all four TBs (units, `tb_link`, and the e2e `tb_hw_top` over real UART framing) |
| `bit` | Vivado batch: synth → PnR → bitstream → `build/hw_top.bit` |
| `unit-bit` | standalone-unit run, **no harness**: the top is the unit itself via the measurement wrapper (`rtl/unit_top.v` — see below); reports the unit's own resource usage and WNS at `CLK_MHZ`. `UNIT=fpu_mul|fpu_add`, `MULTIPLIER=netlist|dsp` (fpu_mul only); reports in `build/unit/<unit>_<backend>/` |
| `unit-sweep` | the frequency-ceiling sweep per (unit, backend): raise `CLK_MHZ` until timing first fails, bisect to 1 MHz (slow corner); ceiling + utilization table on stdout and in `build/unit/SWEEP.txt` |
| `flash` | Vivado Lab batch: program over USB-JTAG (board connected) |
| `hw` | `bit` + `flash` |
| `link-test` | board: N PINGs (all verified, `res = a^b`), one corrupted frame → `BAD_CHK`, the next frame clean. `LINK_N=20` |
| `counter-test` | board: N PINGs between two RESETs read back as exactly N; 7-seg climbs 0001…N → 0000; `BAD_CHK`/`BAD_CMD` don't count. `COUNTER_N=20` |
| `ram-test` | board: the write path — N WROW_MULs → addresses 0..N-1 + wrap, WCLR semantics, `BAD_CHK` hold/re-same-address, counter across WCLRs. `RAM_N=64`, `RAM_ROWS=64` (must match the build) |
| `mul-corner` | board: 11 hand-picked `fpu_mul` corner cases, each with the idle-hold `WROW_MUL → EXEC {r,1} → SNAP → SNAP`, goldens live from `ref_model` |
| `add-corner` | board: 21 `fpu_add` corner cases (SUB/ADD/MIN/MAX, tie roundings), same idle-hold contract |
| `mul-slow` | board: the **whole** 2516-vector `mul_in.hex` suite, one single-shot each, vs `mul_exp.hex` + live `ref_model` cross-check |
| `add-slow` | board: the **whole** 3013-vector `add_in.hex` suite (291 SUB + 2560 ADD + 81 MIN + 81 MAX), same contract |
| `mul-fast` | board: the fast-mode contract — a 64-row batch, a per-row mode/ex flip, a corrupted-WROW_ADD fault path, buffer-persist re-EXEC; RESET must read back exactly 200 OKs |
| `add-fast` | board: the dual-unit fast-mode contract — 64-row batches, the 1.1+2.2 tie flip, a **mixed mul/add** batch (capture mux switches unit every row), fault + persist; RESET = 266 |
| `hw-run` | one command: `bit` + `flash` + **all ten suites** (the six above + link/counter/ram + the board fuzz) → one combined PASS/FAIL table. `FUZZ_N=20000` |
| `run-all` | the suites only — the board is already flashed with the dual-unit bitstream (~84 s) |
| `uart` | raw byte dump from the port for 5 s (read-only; it's silent until you send requests) |
| `clean` | wipe `build/`, `.Xil/`, and other Vivado artifacts |

Knobs: `VIVADO`, `VIVADO_LAB`, `TTY`, `BAUD` (115200 on the board — don't
change it for board targets), `MULTIPLIER` (**`netlist`** default | **`dsp`**
— the backend is a build knob, no RTL change), `CLK_MHZ` (default 100 = the
design clock; `CLK_MHZ=150` runs the design faster than the board's
oscillator via the on-chip MMCM, see the section above; if a build ever
doesn't close, lower it — never the DUT RTL), `OSC_MHZ` (the board oscillator, default 100 — board-fixed; only
matters when `CLK_MHZ ≠ OSC_MHZ`), `LINK_N`/`COUNTER_N`/`RAM_N`/`RAM_ROWS`/
`FUZZ_N`, and the sim-only `SIM_BAUD`/`SIM_REFRESH`.

## Quick start

```sh
# repo root: the vector files (deterministic)
make test-gen

cd hw
make check                      # fast Icarus elaboration
make sim                        # all TBs, incl. e2e over real UART framing

# one-shot: build, flash, run everything, one PASS/FAIL table
make hw-run                     # ~10 suites incl. the 20k-row board fuzz

# ...or step by step (board already flashed):
make link-test && make counter-test && make ram-test
make mul-corner && make add-corner
make mul-slow && make add-slow
make mul-fast && make add-fast

# DSP multiplier variant: same flow, one knob
make hw-run MULTIPLIER=dsp
```

The board fuzz (`fuzz`, in `hw-run`/`run-all`) is the random-data cell only
the board can do: the sim fuzz (`make fuzz` at the repo root) already proves
the RTL on random data; the board fuzz replays the *same seeded generator*
(`test/gen_fuzz.py`, `--seed 1` reproduces `make fuzz` byte-for-byte) as
64-row batches with per-row mode (`i mod 4`) and per-row op alternation
(even rows MUL, odd rows SUB/ADD/MIN/MAX — SUB is the native adder op,
byte-9 `op = 01` on a `WROW_ADD` row; MUL rows use `WROW_MUL` 0x12), goldens
live from `ref_model`.

## Bring-up history (what was done, in order)

The log below is a quick summary of the develompent process of this hardware
testing harness. It was largely an experiment in AI-assisted RTL development
and verification, and was done over the course of about one week.

**Phase 1 — board bring-up, no DUT.** Proved the whole toolchain path —
Vivado batch build, JTAG flash, bidirectional UART — with zero DUT
dependence: a blinking LED cascade, a UART-TX heartbeat, then UART-RX with
ASCII command echo. (The heartbeat and echo were removed in Phase 2 and the
LED cascade was retired afterwards — the 7-seg display is the sign of life
on the board — while the `uart_tx`/`uart_rx` blocks stayed.)

**Phase 2 — binary link protocol, no DUT.** Replaced the ASCII path with the
fixed 11-byte request / 7-byte response protocol (little-endian, 8-bit-sum
checksum, strict lockstep) and made PING the liveness probe. Isolated all
protocol bugs from DUT bugs; the 100 MHz timing fix (pipelined decode/build)
was done here.

**Phase 3 — first DUT: `fpu_mul` single-shot.** `fpu_mul` (netlist
multiplier) entered the bitstream; single-shot + idle-hold (`SNAP`) verified
with 11 corner cases and 256 vectors, compared on the host against
`ref_model` — establishing the smart-host/dumb-device debug loop.

**Phase 4 — full slow-mode suite.** The whole deterministic 2516-vector mul
suite ran in silicon with **no device changes** (one vector at a time +
idle-hold *is* the slow-mode contract), matching the sim baseline and
cross-checked against a live `ref_model`.

**Phase 5 — device-driven fast mode.** The device took over the run side:
5a the write path (host-writable row RAM, `WROW_ADD`/`WCLR`; the single-shot
`MUL` retired — the row RAM is the only path, so nothing can mask a
regression); 5b `EXEC` — feed rows at 1/cycle, capture, stream results
(single-shot batches); 5c full-depth 64-row batches — the fast-mode
contract, no new RTL.

**Phase 6 — second unit: `fpu_add`.** A dual-unit bitstream with per-row op
routing over the shared row RAM (op in byte 9's `[7:6]`; the idle unit
holds, SNAP tracks the last-used unit). 17 add corners, the full
2722-vector slow suite, and mixed mul/add 64-row fast batches — both units
pass their full deterministic suites on one bitstream.

**Phase 7 — one-command run + board fuzz.** `make hw-run` = bit + flash +
all ten suites → one PASS/FAIL table (stops at the first failing suite with
triage above the table), plus the 20k-row board fuzz — random data on real
silicon with per-row mode and op alternation, the cell sim fuzz can't reach.

**Phase 8 — DSP multiplier.** The multiplier backend became a build knob
(`MULTIPLIER=netlist|dsp`, no RTL change). Both backends passed the full
regression in silicon. This phase also exposed the Vivado 2026.2
`verilog_define` bug (see quirk 6) that had silently built the DSP variant
in the earlier "netlist" bitstreams.
