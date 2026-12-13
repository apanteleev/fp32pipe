# Agent Instructions

## Commands
- **Run Tests**: `make test` (= `test-add` + `test-mul`), vector replay, bit-exact vs. the Python golden model. `make test-gen` (re)generates the vector files first (deterministic).
- **Fuzz**: `make fuzz` (= `fuzz-add` + `fuzz-mul`), cross-checks RTL vs. VPI vs. golden. Tweak with `FUZZ_N=` (default 20000) and `FUZZ_SEED=`.
- **Compile check**: `make check-rtl` (or `check-rtl-netlist`) elaborates the RTL with the null backend — the fastest sanity check.
- **VPI math library**: `make vpi` builds, `make vpi-test` smoke-tests.
- **Full CI**: `make ci` — clean tree, both multiplier backends, everything. This is the single command `.github/workflows/ci.yml` runs, so it works locally with zero GitHub tooling.
- **Cleanup**: `make clean` (wipes `test/out/` and the `vpi` build artifacts).
- Run everything **from the repository root** — the testbenches use relative vector paths.

## Critical Info
- **Multiplier backend**: the builtin (behavioral C `a*b`) multiplier is the default — much faster in simulation than the netlist. Use `MULTIPLIER=netlist` on any make target (e.g. `make test MULTIPLIER=netlist`) to test the synthesized `mult_24x24`; this adds `-DUSE_NETLIST_MULTIPLIER`.
- **Directory Structure**:
  - `rtl/`: Verilog sources (`fpu_add`, `fpu_mul`, helper units).
  - `test/`: Python vector generation (`vectors.py`, `ref_model.py` golden reference), testbenches in `tb/`, generated vectors in `out/` (cleaned by `make clean`). See `test/README.md` for the full framework contract.
  - `vpi/`: behavioral VPI math library (`$fadd`, `$fsub`, `$fmul`, `$fmin`, `$fmax`).
  - `doc/`: Markdown documentation and images (see below).
  - `hw/`: Basys 3 FPGA bring-up/verification harness (see below).
- **Pipeline timing contract**: `fpu_add` is 7 register stages, `fpu_mul` is 6; the test harnesses add one pad register after `fpu_mul` so both units present a uniform 7-edge flight. ALL inputs are pipelined: the mode is latched at the IBUF stage and re-latched at every register stage until the last-stage `fpu_rounder` consumes it. Each vector therefore carries its own mode — vectors can be fed back-to-back in any order. Don't break the stage-by-stage mode chain when touching the rounder or the pipelines (details in `test/README.md`).

## Hardware (FPGA)
- `hw/` is the Basys 3 (xc7a35t) verification harness; overview `hw/README.md`, link protocol `hw/PROTOCOL.md`.
- Two-tool flow (AMD 2026 lineup): **full Vivado** builds the bitstream (`make bit`), **Vivado Lab Edition** programs over JTAG (`make flash`); both from `hw/`, override `VIVADO=` / `VIVADO_LAB=`.
- For 2026.x toolchain specifics (paths, CLI deltas, board pins, gotchas), load the `vivado` skill.

## Documentation
- Documentation is in Markdown in `doc/`: `fpu_add.md`, `fpu_mul.md`, `helper_units.md`.
- Images are centralized in `doc/images/` (`.svg` for embedding, `.odg` as editable sources) — keep both in sync when redrawing.
- Interface tables in Markdown must be synchronized with RTL (`rtl/*.v`) signal names, widths, and types.
- `README.md` (repo root) is the entry point; it carries the usage notes on pinned IEEE conventions (zero sign, canonical quiet NaN) that the tests enforce.
