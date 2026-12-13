# Auxiliary Units and Shared Definitions

This file describes the auxiliary units shared by the main units [`fpu_mul`](fpu_mul.md) and
[`fpu_add`](fpu_add.md) — `float_decoder`, `fpu_rounder`, `lzero_encoder`, `right_jamming_shifter`, and
`mult_24x24` — together with the rounding-mode and exception-bit codes that are part of both main
units' interfaces.

## Shared definitions

### Rounding-mode codes

**Table 1. Rounding-mode codes for the `rounding_mode` port.**

| Value | Macro | Description |
|-------|-------|-------------|
| 0 | `FP_ROUND_TIES_TO_EVEN` | Round to nearest, ties to even. |
| 1 | `FP_ROUND_TOWARDS_POSITIVE` | Round toward positive infinity. |
| 2 | `FP_ROUND_TOWARDS_NEGATIVE` | Round toward negative infinity. |
| 3 | `FP_ROUND_TOWARDS_ZERO` | Round toward zero (truncation). |

### Exception bits

**Table 2. Exception bits for the `exceptions_out` port.**

| Bit | Macro | Description |
|-----|-------|-------------|
| 0 | `FP_EXCEPTIONS_UNDERFLOW(x)` | Underflow |
| 1 | `FP_EXCEPTIONS_OVERFLOW(x)` | Overflow |
| 2 | `FP_EXCEPTIONS_INVALID_OP(x)` | Invalid operation |
| 3 | `FP_EXCEPTIONS_INEXACT(x)` | Inexact result |

## The float_decoder Unit

The `float_decoder` unit is a combinational circuit that decomposes a packed floating-point number
into its constituent parts — the significand, the exponent, etc. The significand and the exponent
are corrected for denormalized numbers.

**Table 3. Ports of the float_decoder unit.**

| Port | I/O | Width | Description |
|------|-----|-------|-------------|
| `float` | I | 32 | A floating-point number in the standard format. |
| `special` | O | 2 | The code of a special value (see Table 4). |
| `corrected_exponent` | O | 8 | The exponent value, corrected for the correct representation of denormalized numbers: they are stored with exponent 0, although their true magnitude corresponds to exponent 1. The value 255, which signals special conditions, is changed to 0; instead, special conditions are described by the values of the `special` port. |
| `man_with_leading_one` | O | 24 | The significand with an explicit one in the most significant bit; for denormalized numbers the most significant bit is 0. (In the original packed format the leading one is not stored and is assumed by default.) |
| `is_snan` | O | 1 | Flag indicating that the number is a signaling NaN (exponent all ones, payload nonzero, payload MSB clear); used to signal the invalid-operation exception. |
| `sign` | O | 1 | The sign of the number. |
| `zero` | O | 1 | Flag indicating that the number is zero (used only in the multiplier). |

**Table 4. Special-value codes for the `special` port.**

| Value | Macro | Description |
|-------|-------|-------------|
| 0 | `FP_SPECIAL_NORMAL` | A normal number. |
| 1 | `FP_SPECIAL_DENORM` | A denormalized number. |
| 2 | `FP_SPECIAL_INF` | Infinity. |
| 3 | `FP_SPECIAL_NAN` | Not-a-number (NaN). |

## The fpu_rounder Unit

The `fpu_rounder` unit is a combinational circuit that rounds the computation result according to
the rounding mode specified by the `rounding_mode` port (Table 1) and represents it in the
standard single-precision floating-point format. It provides the representation of denormalized
numbers in accordance with IEEE 754. It forms the exception flags `exceptions_out[3:0]` according
to Table 2, reflecting the exceptional conditions arising when rounding the result and during
the preceding operations (see the descriptions of the `fpu_mul` and `fpu_add` units).

**Table 5. Ports of the fpu_rounder unit.**

| Port | I/O | Width | Description |
|------|-----|-------|-------------|
| `unround_exp` | I | `IN_EXP_WIDTH` (8 for the adder, 9 for the multiplier) | The exponent before rounding. |
| `unround_man` | I | 23 | The significand before rounding, without the leading one. |
| `guard` | I | 1 | The first bit to the right of the significand. |
| `round` | I | 1 | The second bit to the right of the significand. |
| `sticky` | I | 1 | The third bit to the right of the significand, into which all remaining bits further to the right are accumulated. |
| `special` | I | 2 | The code of the special value of the result, determined before rounding. |
| `sign` | I | 1 | The sign of the result. |
| `invalid_op` | I | 1 | The invalid-operation flag — for forming exceptions. |
| `exceptions_in` | I | 4 | Exception flags from preceding operations, for accumulation. |
| `rounding_mode` | I | 2 | The rounding mode; see Table 1 for the mode encoding. |
| `result` | O | 32 | The rounded number in the standard packed format. |
| `exceptions_out` | O | 4 | The exception flags from this operation, combined with the flags from preceding operations by logical OR. |

## The lzero_encoder Unit

**Table 6. Ports of the lzero_encoder unit.**

| Port | I/O | Width | Description |
|------|-----|-------|-------------|
| `data_in` | I | `DATA_WIDTH` (default 32) | The input vector. |
| `leading_zeros` | O | `RESULT_WIDTH` (default 5) | The number of zeros in the leading positions. |

The `lzero_encoder` unit is a combinational circuit that counts the number of zeros in the most
significant positions of the input vector. That is, for example, for the input vector `0010` this
number is 2, and for `1000` it is 0. The unit has parameterizable widths for the input vector and
the result. The zero count is implemented through recursive use of the unit itself: each instance
examines the upper half of the input vector, forms one upper bit of the result, and passes one of
the halves of the input vector to the next instance — and so on, until the input vector is 2 bits
long. Input widths that are not a power of two are first padded on the right with zeros up to the
next power of two (for example, a 28-bit input is padded to 32 bits). Note that if the input vector
is all zeros, the count saturates to 2^RESULT_WIDTH − 1 (for example, 31 for a 32-bit input) — the
true count, equal to the input width, cannot be represented in the result.

The structure of the `lzero_encoder` unit with the parameter `DATA_WIDTH = 8` (for example) is
shown in Figure 1.

![Structure of lzero_encoder](images/lzero_encoder.svg)

*Figure 1. Structure of the lzero_encoder unit for DATA_WIDTH = 8.*

## The right_jamming_shifter Unit

The `right_jamming_shifter` unit is a combinational circuit that shifts the input vector to the
right by a given number of bits. The width of the input vector is set by a parameter, and the shift
result has the same width as the input vector. All bits shifted out beyond the result boundary are
accumulated into the least significant bit of the result by logical OR (the sticky bit). The bits
vacated by the shift at the most significant end of the result are filled with zeros, or with the
sign bit if the optional `SIGN_EXTEND` parameter is set to 1 (the default is 0, i.e. zero fill).
The shift is implemented with a so-called barrel shifter — a circuit of several cascaded multiplexers, each of which performs a shift according to one bit of the shift distance. That is, the
first multiplexer shifts by 0 or 1 bit, the second by 0 or 2, the third by 0 or 4, and so on.

**Table 7. Ports of the right_jamming_shifter unit.**

| Port | I/O | Width | Description |
|------|-----|-------|-------------|
| `data_in` | I | `DATA_WIDTH` (default 24) | The input vector. |
| `shift_amount` | I | `SHIFT_WIDTH` (default 5) | The shift distance. |
| `data_out` | O | `DATA_WIDTH` (default 24) | The shift result. |

## The mult_24x24 Unit

The `mult_24x24` unit implements a pipelined integer multiplication of two unsigned 24-bit
operands. It uses simple partial-product generation and a compression tree of the partial-product
matrix made of 3:2 (full adder) and 2:2 (half adder) compressors, built with Dadda's algorithm
(Dadda tree). The two-row redundant code is converted to binary by a 47-bit ripple-carry adder,
written in the source with the `+` operator. The unit has 2 pipeline stages but only 1 level of
registers: the first and the last stages are purely combinational logic.

The unit's source is generated by a script located in the `rtl` directory. Command line for
generating the source:

```sh
python multiplier_gen.py -a 24 -b 24 -r 1 -o mult_24x24.v
```

**Table 8. Ports of the mult_24x24 unit.**

| Port | I/O | Width | Description |
|------|-----|-------|-------------|
| `clk` | I | 1 | Clock signal. |
| `a`, `b` | I | 24 | The multiplication operands. |
| `out` | O | 48 | The multiplication result. |
