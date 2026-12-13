# RTL unit tests (vector replay)

Test framework for the `fpu_add` and `fpu_mul` scalar FPU models. The tests
replay predefined vector families against the RTL in Icarus Verilog and
compare the results **bit-exactly** against golden values (result word +
exception flags) computed by an independent Python reference model.

## How it works

```
vectors.py  ──┐
              ├── gen_vectors.py ──> test/out/{add,mul}_{in,exp}.hex
ref_model.py ─┘                     test/out/{add,mul}_index.txt  (debug)
                                    test/out/{add,mul}_count.hex   (count, iverilog workaround)

fpu_add_tb.v / fpu_mul_tb.v  ──  $readmemh  ──  replay + bit-exact compare

gen_fuzz.py (seeded random pairs + ref_model golden)
           ──> test/out/fuzz_{add,mul}_{in,exp,count}.hex + _index.txt

fuzz_add_tb.v / fuzz_mul_tb.v ── RTL vs. golden (strict) + RTL vs. VPI $f* (relaxed)
```

- **`ref_model.py`** — golden reference. Exact dyadic-rational arithmetic
  (`fractions.Fraction`) + a single correctly-rounded conversion per the
  requested rounding mode, which is exactly what the datapath does (the
  shifter/jamming and the multiplier preserve every significant bit,
  `fpu_rounder` performs one rounding). It also reproduces the documented
  unit contracts (below), so a real RTL bug surfaces
  as a test failure rather than a model mismatch.
- **`vectors.py`** — the vector families, with educational comments.
- **`gen_vectors.py`** — expands the families into the hex vector files,
  sweeping all rounding modes, and writes the golden expected values.
- **`tb/fpu_add_tb.v`, `tb/fpu_mul_tb.v`** — replay the vectors and compare.
- **`gen_fuzz.py`** — seeded random operand pairs (uniform bits, random
  sign/exp/man, boundary exponents, specials, guaranteed rounding ties,
  denormals, cancellation pairs), with the golden computed by `ref_model`.
- **`tb/fuzz_add_tb.v`, `tb/fuzz_mul_tb.v`** — cross-check the same vectors
  against the RTL **and** the VPI functions (see the fuzz section below).

## Running

```sh
make test-gen    # (re)generate the vector files (deterministic)
make test-add    # generate + compile + run the fpu_add testbench
make test-mul    # generate + compile + run the fpu_mul testbench
make test        # both
make fuzz        # random-vector cross-check RTL vs. VPI vs. golden (RNE)
                 #   FUZZ_N vectors per unit (default 20000), seed FUZZ_SEED
```

Each testbench run executes **both** test modes in a single invocation:

- **slow** — one vector at a time, plus an *idle* check: with `valid_in = 0`
  the input buffer holds and the outputs must keep the
  last result (power-saving contract).
- **fast** — vectors fed back-to-back, one per cycle, to verify the
  pipeline sustains full throughput (1 result/cycle after the unit's
  latency — see the pipeline timing contract below).

## Pipeline timing contract

`fpu_add` is 7 register stages (IBUF → … → OUT); `fpu_mul` is 6
(IBUF → MUL → LZERO → NORM → ROUND → OUT). Each testbench adds ONE pad
register after the `fpu_mul` DUT, so both units present the SAME 7-posedge
flight to the replay logic: a value latched into the input buffer at edge E
is on the (padded) outputs **7 posedges after the inputs are applied**
(latched on the next posedge, 5 more to the `fpu_mul` output register, 1
more to the pad register). Both replay testbenches rely on this timing
(see `PIPE_STAGES`).

## Vector families

| Family (add)                | Purpose |
|-----------------------------|---------|
| `sub_sign`                  | all four operand-sign combos of `x - y`, both result signs (the sign flip lands) |
| `sub_zero_result`           | exact-zero SUB results (pins the inherited ADD zero-sign contract: bigger operand, tie → op2, op2 sign-inverted) |
| `sub_specials`              | SUB with {0, 1, ±Inf, ±NaN} pairs (op2's sign inverted — sNaN quietness bit must survive) |
| `sub_snan`                  | SUB with a signaling NaN operand (invalid-op flag, Std 6.2/7.2(a)) |
| `sub_overflow`              | `x - (-y)` overflow: the flip turns subtraction into worst-case addition (maxf ± maxf) |
| `sub_input_exceptions`      | SUB input-flag propagation (out = computed \| in) |
| `add_rounding`              | operands near tie boundaries in all 4 rounding modes |
| `add_rounding_overflow`     | results near the overflow boundary, all 4 modes |
| `add_zero_operand`          | zero × nonzero across exponents |
| `add_zero_result`           | exact zero results (sign rule: bigger operand, tie → op2) |
| `add_sign`                  | same-sign / opposite-sign cancellation |
| `add_denormals`             | denormal operands and results, underflow flags |
| `add_specials`              | {0, 1, ±Inf, ±NaN} pairs, all 4 modes |
| `add_snan`                  | signaling NaN operand (invalid-op flag, Std 6.2/7.2(a)), all 4 modes |
| `add_min_specials` / `add_max_specials` | MIN/MAX with special operands (NaN semantics, Std 5.3.1) |
| `add_min_snan` / `add_max_snan` | MIN/MAX with a signaling NaN operand (invalid-op flag, Std 5.3.1/6.2) |
| `add_minmax_denorm_zero`    | MIN/MAX with denormal/zero operands (exact pass-through, no flags; ±0 → the IEEE sign: MIN → −0, MAX → +0) |
| `add_min_negatives` / `add_max_negatives` | MIN/MAX with two negative operands |
| `add_input_exceptions`      | propagation of input exception flags (out = computed | in) |

| Family (mul)                | Purpose |
|-----------------------------|---------|
| `mul_rounding`              | products near tie boundaries, all 4 modes |
| `mul_rounding_overflow`     | overflow boundary, all 4 modes |
| `mul_zero_operand`          | zero × nonzero (incl. underflow on denormal results) |
| `mul_zero_result`           | products rounding to zero |
| `mul_denormals`             | denormal products, left/right normalization paths |
| `mul_specials`              | {0, 1, ±Inf, ±NaN} pairs, all 4 modes |
| `mul_snan`                  | signaling NaN operand (invalid-op flag, Std 6.2/7.2(a)), all 4 modes |

The families intentionally include the unit contracts that are
implementation-defined in IEEE (e.g. exact-zero result sign, NaN sign
selection, the MIN/MAX ±0 sign: MIN → −0, MAX → +0) — the RTL fixes them,
the tests pin them.

## Result comparison

This framework compares the result word bit-exactly, including the sign
bit. That pins the RTL's zero-sign rule (bigger operand; MIN/MAX tie → operand 2)
and the canonical quiet NaN that both units deliver for NaN results (see
the usage notes in the top-level README).

## Fuzz cross-check (RTL vs. VPI)

`make fuzz` (or `make fuzz-add` / `make fuzz-mul`) generates seeded random
operand pairs (`gen_fuzz.py`; `FUZZ_N` per unit, seed `FUZZ_SEED`, default
20000/1) and replays them back-to-back through BOTH the RTL and the VPI
behavioral functions (`$fadd`/`$fsub`/`$fmin`/`$fmax` for the add unit,
`$fmul` for the mul unit) run through a 7-stage delay line matched to the
flight the harness sees (the 6-stage `fpu_mul` plus its pad register — see
the pipeline timing contract above). Each vector is compared twice, which
localizes a failure to exactly one of the three implementations:

| Comparison | What | A mismatch means |
|------------|------|------------------|
| RTL vs. golden | result word **and** flags (strict) | an RTL or golden-model bug |
| RTL vs. VPI | result word only, with the IEEE implementation-defined classes relaxed (+0 == −0, NaN == NaN) | a real RTL-vs-host-library divergence |

The relaxed cases are counted and reported as `relaxed-class differences`
(not failures): the zero-sign and NaN-payload conventions are
implementation-defined, and the RTL's pinned conventions (exact-zero sign of
the bigger operand; MIN/MAX zero tie → the IEEE sign; quiet NaN with the
unit's sign) deliberately differ from glibc's in some cases. Random NaN
payloads are important here: glibc returns non-canonical quiet NaNs (the
payload depends on the operands), which only the NaN-class comparison
absorbs.

Notes:

- **RNE only** — the host C library rounds to nearest-even, so the
  cross-check is only meaningful in that mode; the other three rounding
  modes stay covered by the deterministic vector-replay tests.
- **SUB is a native RTL op** (code 1) — the RTL inverts op2's sign bit at
  its input (so `x - y = x + (-y)`), and the golden is computed the same
  way (`ref_model.fsub` = `fadd(a, b ^ sign)`); the VPI side uses `$fsub`
  on the original operands, so all three SUB paths are exercised.
- **MIN/MAX vectors carry `ex = 0`** — the reference model does not model
  input-flag propagation on the MIN/MAX pass-through path (the RTL ORs the
  input flags into `fpu_rounder`'s `exceptions_out`), so a strict flag comparison
  there would be unfair.
- **Failure lines are self-triaging**: each printed failure shows
  `rtl=… flg=…`, `vpi=…` and `golden=… flg=…`, so you can see immediately
  which of the three is the odd one out. `fuzz_{add,mul}_index.txt` lists
  every vector (op, operands, ex, expected result and flags) for lookup.

## Icarus Verilog workarounds (documented in the testbenches)

- `$readmemh` cannot be used as a function → the vector **count** is
  written to a one-line hex file and read into a 1-element reg array.
- `$fopen`/`$fscanf` are broken ("invalid file descriptor") → not used.
- `-g2012` is required for in-block `integer` declarations.
- **`#1` discipline in the fast mode is load-bearing**: without it,
  `apply()` races the DUT's own edge evaluation (iverilog resumes the
  testbench first, so the DUT samples the *next* vector one edge early),
  and `check()` reads the outputs before the DUT's non-blocking updates
  settle.
