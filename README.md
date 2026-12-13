# fp32pipe — pipelined IEEE 754 FP32 floating-point adder & multiplier

Pipelined RTL models of IEEE 754 single-precision (FP32) floating-point
arithmetic units (FPU): **adder** (with sub/add/min/max operation support, 7 stages) and
**multiplier** (6 stages).

The project includes testing scripts and a VPI interface for cross-validation
with real hardware implementing the same math in a CPU, along with a harness
for verification on a real FPGA over UART.

`fp32pipe` is intended for educational use: it shows a clean, documented and
verified implementation of floating-point add and multiply pipelines, including
special-value handling (denormals, inf, NaN), exception flag generation, and all
four IEEE 754 rounding modes.

## Contents

### RTL (Verilog-2005)

| File | Description |
|---|---|
| [`fpu_add`](rtl/fpu_add.v) | Pipelined FP32 adder, latency is 7 cycles. Supports `SUB`, `ADD`, `MIN`, `MAX` commands (SUB = ADD with op2's sign inverted at the input). |
| [`fpu_mul`](rtl/fpu_mul.v) | Pipelined FP32 multiplier, latency is 6 cycles. |
| [`fpu_rounder`](rtl/fpu_rounder.v) | Shared rounding unit: rounding in all four IEEE 754 modes, overflow/underflow detection, exception flag generation, result packing into the FP32 format. |
| [`float_decoder`](rtl/float_decoder.v) | Shared combinatorial decoder: classifies the value (normal/denormal/inf/NaN), extracts the corrected exponent, the significand with an explicit leading one, and the sign. |
| [`lzero_encoder`](rtl/lzero_encoder.v) | Leading-zero encoder (combinational, recursive structure). |
| [`right_jamming_shifter`](rtl/right_jamming_shifter.v) | Parameterized right shifter with jamming (sticky bit) and optional sign extension. |
| [`mult_24x24`](rtl/mult_24x24.v) | Synthesized 24x24 multiplier netlist (used when `USE_NETLIST_MULTIPLIER` is defined). |
| [`multiplier_gen.py`](rtl/multiplier_gen.py) | Generator for the `mult_24x24` netlist: `python3 multiplier_gen.py -a 24 -b 24 -r 1 -o mult_24x24.v`. |
| [`defines.v`](rtl/defines.v) | Shared Verilog `defines`: format width, command/special-value codes, exception bits, and rounding-mode codes (see [helper_units.md](doc/helper_units.md)). Ships as a `.v` (not `.vh`) so Vivado processes it as a project source. |

### Behavioral (VPI)

| File | Description |
|---|---|
| [`float32.c`](vpi/float32.c) | VPI system functions `$fadd`, `$fsub`, `$fmul`, `$fmin`, `$fmax` — FP32 arithmetic using the host C library. |
| [`test.v`](vpi/test.v) | Smoke test of the VPI functions (special values and X propagation). |

### Documentation

| Document | Description |
|---|---|
| [`fpu_mul.md`](doc/fpu_mul.md) | The FP32 multiplier: ports and all 5 computational stages (unit latency 6). |
| [`fpu_add.md`](doc/fpu_add.md) | The FP32 adder (SUB/ADD/MIN/MAX): ports and all 6 computational stages (unit latency 7). |
| [`helper_units.md`](doc/helper_units.md) | Shared rounding-mode and exception-bit codes, and the auxiliary units. |

The diagrams used in the documentation include their ODG (LibreOffice Draw) source files in [`doc/images`](doc/images).

### Test framework

[`test/`](test) — vector-replay test framework for the RTL units:
- Python golden reference (`ref_model.py`, exact rational arithmetic + single rounding)
- Vector families (`vectors.py`)
- Vector generator (`gen_vectors.py`)
- Icarus testbenches that replay the vectors in slow (one-at-a-time + idle hold) and fast (full throughput) modes.

On top of that, `gen_fuzz.py` generates random operand pairs that the `fuzz_add`
/ `fuzz_mul` testbenches cross-check against BOTH the RTL and the VPI behavioral
functions (delayed to the RTL's latency), strict against the golden reference
and relaxed (+0 == -0, NaN == NaN) against the host C library. See
[`test/README.md`](test/README.md) for the unit contracts, the result-comparison
behavior, and the Icarus workarounds.

### Hardware verification framework

[`hw/`](hw) - FPGA test harness, communication protocol, synthesis and testing scripts.

See the [hardware verification](#hardware-verification) section below for results, or [`hw/README.md`](hw/README.md) for more information.

## Requirements

- Linux host with Make and Python 3
- Icarus Verilog (with VPI support: the `iverilog` package providing `vpi_user.h` and `libvpi.a`)
- A C compiler (gcc) for building the VPI library
- AMD Vivado for synthesis and bitstream generation (hardware verification, `hw/`), plus Vivado Lab Edition (free) for JTAG flashing (tested with version 2026.2)

## Build & test

```sh
make all          # elaborate the RTL + build the VPI library
make check-rtl    # RTL compile/elaborate check (behavioral multiplier)
make check-rtl-netlist   # same, with the synthesized 24x24 multiplier
make vpi          # build vpi/float32.vpi
make vpi-test     # build & run the VPI smoke test
make test         # RTL unit tests: vector replay, both units, slow + fast modes
make ci           # full CI-style check: everything, both multiplier backends, from a clean tree
make test-gen     # (re)generate the vector files
make fuzz         # random-vector cross-check: RTL vs. VPI ($f*) vs. golden
                  #   (FUZZ_N vectors per unit, seed FUZZ_SEED; RNE only)
make clean

# Any check/test/fuzz target can be run against the synthesized mult_24x24
# multiplier instead of the behavioral one (slower simulation):
make test MULTIPLIER=netlist
```

To use the VPI functions in your own simulations, pass the directory and module name to `vvp`:

```sh
vvp -M<vpi dir> -mfloat32 your_sim.vvp
```

## CI

The [CI workflow](.github/workflows/ci.yml) consists of running one `make ci`
command, which you can just run locally:

```sh
make ci
```

To run the full workflow locally and validate the GitHub action config, run the
[act](https://github.com/nektos/act) tool from the repo root (requires Docker):

```sh
act
```

## Usage notes

- `fpu_mul` multiplies significands with either a C `a * b` (default, fast simulation)
  or the synthesized `mult_24x24` netlist (define `USE_NETLIST_MULTIPLIER`, closer to
  synthesizable hardware). Both give identical results.
- All modules are clocked and pipelined; latencies are fixed and documented in the sources.
- The clocked units (`fpu_add`, `fpu_mul`, and the `mult_24x24` netlist) have no
  reset: the pipeline registers start undefined (power-up) and are flushed by the
  first valid row. While idle (`valid_in` low) the input stage HOLDS
  its last values, so the first valid cycle defines the unit's state.
- Exception flags (underflow, overflow, invalid operation, inexact) are generated by
  `fpu_rounder` according to IEEE 754; both `fpu_add` and `fpu_mul` also propagate
  exception flags carried in on their `exceptions_in` input.
- A propagated NaN operand is delivered as the canonical quiet NaN `{sign, 31'h7FC00000}` —
  the payload of the input NaN is not preserved. This is an intentional deviation from the
  *should* in IEEE 754 §6.2.3 (the mandatory *shall* — deliver a quiet NaN — is met);
  preserving the payload would require carrying the full 32-bit operand word through the
  pipeline to the rounder, which was judged not worthwhile.
- Rounding mode is selected per-operation through the `rounding_mode` port
  (`FP_ROUND_*` codes in `rtl/defines.v`) and is propagated through the pipeline
  to the final rounding stage.
- `fpu_add`'s SUB (operation code 1) is ADD with `op2`'s sign bit inverted at the
  input (`x - y = x + (-y)`). IEEE 754 defines no separate SUB ruleset, so SUB
  inherits the unit's pinned ADD conventions — in particular the exact-zero
  result sign (sign of the bigger-magnitude operand, tie → operand 2) rather
  than IEEE §6.3's "sign of x"; the tests pin that.

## Hardware verification

Both units were successfully verified in silicon on a **Digilent Basys 3** board (AMD Artix 7, XC7A35T) using a variety of deterministic and random tests in both multiplier configurations (the LUT `mult_24x24` netlist and the DSP-inferred `*`), both at the board's 100 MHz oscillator clock and at **150 MHz** — the higher frequency is generated from the 100 MHz crystal by the on-chip MMCM (see `hw/README.md`, "Testing at frequencies higher than the board's oscillator"). With the test harness, the design meets its 150 MHz timing in both multiplier configurations.

Resource utilization and frequency ceiling per unit, when synthesized separately on the same device (Vivado 2026.2, slow process corner, including a small measurement wrapper — see `hw/README.md`):

| Unit | Slice LUTs | Slice FFs | DSP | Fmax ceiling |
|---|---|---|---|---|
| `fpu_add` | 403 | 475 | 0 | **166 MHz** |
| `fpu_mul` (DSP multiplier) | 397 | 394 | 2 DSP48 | **158 MHz** |
| `fpu_mul` (netlist multiplier) | 1240 | 779 | 0 | **158 MHz** |

The harness, host protocol, make targets, bring-up history and board quirks are documented in [`hw/README.md`](hw/README.md).

## License

This project is licensed under the MIT License — see [LICENSE](LICENSE).

## Code origins

The RTL implementations of the floating-point adder and multiplier shipped in this project were originally developed in 2011-2013 by Alexey Panteleev
during his PhD work at the Moscow Engineering Physics Institute ([MEPhI](https://eng.mephi.ru/)). They were extracted from a larger project in 2026 and prepared for public release.

Testing scripts, testbenches and build scripts were almost entirely coded by AI tools (OpenCode and Qwen3.8) in 2026, partially based on the original project.
Documentation was modernized and translated into English mostly by the same AI tools.