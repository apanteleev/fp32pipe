# SPDX-License-Identifier: MIT
# AI-assisted (OpenCode, 2026)

"""
Golden reference model for the scalar FP32 add / mul units.

The model computes the exact mathematical result using arbitrary-precision
rational arithmetic (fractions.Fraction - all operands are dyadic rationals,
so the exact result is always a p / 2^q with an odd integer p) and performs
a single, correctly-rounded conversion to the FP32 format in the requested
mode.  This is exactly what the RTL does: the adder/jamming-shifter and the
multiplier preserve every significant bit (or jam it into the sticky bit),
and fpu_rounder performs one rounding.

IEEE 754-2008 clauses implemented (the same clauses cited in the RTL comments):
  4.3.1 / 4.3.2  rounding attributes
  5.3.1          MIN / MAX (minimumNumber / maximumNumber) NaN semantics
  7.4 / 7.5 / 7.6  overflow, underflow, inexact

Unit-specific behaviors (implementation-defined in IEEE, fixed by the RTL):
  * SUB is ADD with op2's sign inverted (the RTL flips op2's sign bit at
    the input); it inherits ADD's contracts:
  * ADD exact-zero result: sign of the "bigger" operand (bigger = larger
    {exp, mantissa} bits; on a tie -> operand 2).
  * ADD NaN result: quiet NaN, sign of the "bigger" operand (tie -> operand 2).
  * ADD +Inf + (-Inf): quiet NaN with sign 1, invalid-operation flag.
  * MUL NaN result: quiet NaN; both operands NaN -> XOR of operand signs,
    one NaN -> that operand's sign.
  * MUL 0 * Inf: quiet NaN with sign 1, invalid-operation flag.
  * Underflow flag: raised when the result before rounding is a tiny
    (denormalized) nonzero value AND the rounded result is inexact (Std 7.5
    default handling); an exact result - including an exact denormal -
    raises no underflow and no inexact.
  * MIN / MAX: the selected operand is passed through unchanged - an exact
    result, so no exception flag is raised (denormal or not).
  * Inf/NaN results are exact: no underflow and no inexact flag is raised
    (Std 7.6: an exact Inf result is not inexact; Std 7.5: Inf/NaN are not
    tiny; Std 6.2: qNaN operations signal no exception).  The only
    exceptions on special operands are the invalid-operation cases above
    (the input-flag OR-accumulation of fpu_rounder still applies).
  * Signaling NaN operand (Std 6.2/7.2(a)): the invalid-operation flag is
    raised on EVERY operation (ADD/SUB, MUL, MIN/MAX); the delivered NaN
    is quieted, and the result word is the same as for a quiet NaN.

Exception flag encoding (4 bits, see defines.v):
  bit 0 underflow, bit 1 overflow, bit 2 invalid operation, bit 3 inexact.
"""

from fractions import Fraction

# Rounding modes (defines.v)
RNE = 0  # round to nearest, ties to even
RUP = 1  # round towards +inf
RDN = 2  # round towards -inf
RTZ = 3  # round towards zero
MODES = [RNE, RUP, RDN, RTZ]
MODE_NAMES = {RNE: "rne", RUP: "rup", RDN: "rdn", RTZ: "rtz"}

# Exception flags
FL_UNDERFLOW = 1 << 0
FL_OVERFLOW = 1 << 1
FL_INVALID = 1 << 2
FL_INEXACT = 1 << 3
ALL_FLAGS = 0xF

# Value classes
K_ZERO, K_NORMAL, K_DENORM, K_INF, K_NAN = range(5)


def pack(sign, exp, man):
    """Pack a float from fields (as done by the test generators)."""
    assert 0 <= sign <= 1 and 0 <= exp <= 255 and 0 <= man < (1 << 23)
    return (sign << 31) | (exp << 23) | man


def classify(bits):
    """Return (sign, kind, exact_value) for an FP32 bit pattern.

    exact_value is a Fraction for zero/normal/denormal, None for inf/NaN.
    """
    sign = (bits >> 31) & 1
    exp = (bits >> 23) & 0xFF
    man = bits & 0x7FFFFF
    if exp == 0:
        if man == 0:
            return sign, K_ZERO, Fraction(0)
        return sign, K_DENORM, Fraction(man, 1 << 149)
    if exp == 0xFF:
        if man == 0:
            return sign, K_INF, None
        return sign, K_NAN, None
    # value = (1 + man/2^23) * 2^(exp-127) = (2^23 + man) * 2^(exp-150)
    if exp >= 150:
        return sign, K_NORMAL, Fraction((1 << 23) + man) * (1 << (exp - 150))
    return sign, K_NORMAL, Fraction((1 << 23) + man, 1 << (150 - exp))


def _is_snan(bits):
    """Signaling NaN (Std 6.2.1): exponent all ones, payload nonzero,
    payload MSB (bit 22) clear."""
    return ((bits >> 23) & 0xFF) == 0xFF and (bits & 0x7FFFFF) != 0 \
        and not (bits & (1 << 22))


def _bigger(a, b):
    """RTL 'bigger' operand: larger {exp, mantissa} bits; tie -> operand 2."""
    return a if (a & 0x7FFFFFFF) > (b & 0x7FFFFFFF) else b


def _round_increment(s, G, R, S, sign, mode):
    """Rounding increment for a significand s with round bits G, R, S."""
    if not (G or R or S):
        return 0
    if mode == RNE:
        return 1 if (G and (R or S or (s & 1))) else 0
    if mode == RUP:
        return 1 if sign == 0 else 0
    if mode == RDN:
        return 1 if sign == 1 else 0
    return 0  # RTZ


def _round_finite(v, sign, mode, in_flags=0):
    """Round an exact finite, nonnegative dyadic value v to FP32.

    Returns (bits, flags).  v may be zero.
    """
    fl = in_flags

    if v == 0:
        # exact zero result: no underflow and no inexact, even when a
        # previous operation's inexact flag is present (it propagates
        # through as a sticky flag only)
        return (sign << 31), fl

    # v = p / 2^q, p odd (Fraction is normalized, denominator is a power of two)
    p = v.numerator
    q = v.denominator.bit_length() - 1
    b = p.bit_length()
    e = b - 1 - q          # true binary exponent: v = 1.x * 2^e
    E = e + 127            # stored (biased) exponent if v were a normal

    if E <= 0:
        # ---------------- denormal range ----------------
        # D = v * 2^149 is the exact denormal significand (integer part < 2^23,
        # since v < 2^-126); round the dropped bits by direction.
        k = q - 149
        if k <= 0:
            D = p << (-k)
            G = R = 0
            S = False
        else:
            D = p >> k
            G = (p >> (k - 1)) & 1
            R = (p >> (k - 2)) & 1 if k >= 2 else 0
            S = bool(p & ((1 << (k - 2)) - 1)) if k >= 3 else False
        D += _round_increment(D, G, R, S, sign, mode)

        # Underflow (Std 7.5 default handling): the pre-round value is tiny
        # and nonzero (v != 0 in the denormal range), so the flag follows
        # the exactness of the rounded result - raised iff it is inexact.
        if G or R or S:
            fl |= FL_INEXACT | FL_UNDERFLOW

        if D >= (1 << 23):
            # rounded up to the smallest normal number
            bits = (sign << 31) | (1 << 23)
        else:
            bits = (sign << 31) | D
        return bits, fl

    # ---------------- normal range / overflow ----------------
    drop = b - 24          # bits dropped from the significand
    if drop <= 0:
        s = p << (-drop)
        G = R = 0
        S = False
    else:
        s = p >> drop
        G = (p >> (drop - 1)) & 1
        R = (p >> (drop - 2)) & 1 if drop >= 2 else 0
        S = bool(p & ((1 << (drop - 2)) - 1)) if drop >= 3 else False
    s += _round_increment(s, G, R, S, sign, mode)
    if s == (1 << 24):
        s = 1 << 23        # significand overflow: carry into the exponent
        E += 1

    if E >= 255:
        # overflow (Std 7.4): inf or the greatest finite number, by mode
        fl |= FL_OVERFLOW
        fl |= FL_INEXACT
        to_inf = (mode == RNE) or (mode == RUP and sign == 0) or (mode == RDN and sign == 1)
        if to_inf:
            bits = (sign << 31) | 0x7F800000
        else:
            bits = (sign << 31) | 0x7F7FFFFF
        return bits, fl

    bits = (sign << 31) | (E << 23) | (s & 0x7FFFFF)
    if G or R or S:
        fl |= FL_INEXACT
    return bits, fl


def fadd(a, b, mode=RNE, in_flags=0):
    """Reference for fpu_add with operation ADD."""
    sa, ka, va = classify(a)
    sb, kb, vb = classify(b)

    big_is_a = (a & 0x7FFFFFFF) > (b & 0x7FFFFFFF)
    big = a if big_is_a else b
    small = b if big_is_a else a
    sign_of_big = (big >> 31) & 1

    # A signaling NaN operand signals the invalid operation on every
    # operation (Std 6.2/7.2(a)); the delivered NaN is quieted.
    snan_invalid = FL_INVALID if (_is_snan(a) or _is_snan(b)) else 0

    if K_NAN in (ka, kb):
        # quiet NaN; sign of the bigger operand (unit contract); an exact
        # NaN result signals no exception except for a signaling NaN operand
        return (sign_of_big << 31) | 0x7FC00000, snan_invalid | in_flags

    if K_INF in (ka, kb):
        if ka == K_INF and kb == K_INF and sa != sb:
            # +Inf + (-Inf) = -NaN, invalid operation (unit contract)
            return (1 << 31) | 0x7FC00000, FL_INVALID | snan_invalid | in_flags
        # Inf + finite = Inf; an exact Inf result is not inexact (Std 7.6)
        if ka == K_INF:
            return (sa << 31) | 0x7F800000, snan_invalid | in_flags
        return (sb << 31) | 0x7F800000, snan_invalid | in_flags

    # finite + finite: exact arithmetic, single rounding
    v = (-va if sa else va) + (-vb if sb else vb)
    if v == 0:
        # exact zero: sign of the bigger operand (unit contract)
        sign = sign_of_big
    else:
        sign = 1 if v < 0 else 0
    return _round_finite(abs(v), sign, mode, in_flags)


def fsub(a, b, mode=RNE, in_flags=0):
    """Reference for fpu_add with operation SUB: the RTL inverts op2's sign
    bit at the input and runs the ADD pipeline (x - y = x + (-y)), so this
    is fadd with b pre-inverted - same pinned contracts (zero sign, NaN
    sign, Inf - Inf invalid)."""
    return fadd(a, b ^ (1 << 31), mode, in_flags)


def fmul(a, b, mode=RNE, in_flags=0):
    """Reference for fpu_mul.

    in_flags are the input exception flags (exceptions_in); they are
    OR-accumulated into the output by fpu_rounder, exactly as for fadd.
    """
    sa, ka, va = classify(a)
    sb, kb, vb = classify(b)

    # A signaling NaN operand signals the invalid operation (Std 7.2(a));
    # the delivered NaN is quieted.
    snan_invalid = FL_INVALID if (_is_snan(a) or _is_snan(b)) else 0

    if K_NAN in (ka, kb):
        # unit contract: both NaN -> XOR of signs, one NaN -> that operand's sign;
        # no exception except for a signaling NaN operand
        if ka == K_NAN and kb == K_NAN:
            sign = sa ^ sb
        elif ka == K_NAN:
            sign = sa
        else:
            sign = sb
        return (sign << 31) | 0x7FC00000, snan_invalid | in_flags

    if K_INF in (ka, kb):
        if K_ZERO in (ka, kb):
            # 0 * Inf = -NaN, invalid operation (unit contract)
            return (1 << 31) | 0x7FC00000, FL_INVALID | snan_invalid | in_flags
        # Inf * finite = Inf; an exact Inf result is not inexact (Std 7.6)
        return ((sa ^ sb) << 31) | 0x7F800000, snan_invalid | in_flags

    # finite * finite: exact product (24x24 bits max), single rounding
    v = (va if va != 0 else Fraction(0)) * (vb if vb != 0 else Fraction(0))
    sign = sa ^ sb
    return _round_finite(v, sign, mode, in_flags)


def _minmax(op, a, b):
    """Reference for fpu_add with operation MIN/MAX (Std 5.3.1).

    NaN handling: if one operand is NaN, the other is returned unchanged;
    if both are NaN, the result is a quiet NaN with operand 2's sign (the
    casez table falls through to the op1_is_nan row, which selects op2).
    Otherwise the smaller (MIN) / greater (MAX) value wins; on a tie,
    operand 2.

    The selected operand is passed through unchanged - an exact result
    (no rounding, no tiny inexact value) - so no exception flag is
    raised, denormal or not (Std 7.5 default handling: an exact result
    raises no underflow).  A signaling NaN operand is the one exception:
    the invalid operation is signaled (Std 5.3.1/6.2).
    """
    sa, ka, va = classify(a)
    sb, kb, vb = classify(b)

    # A signaling NaN operand signals the invalid operation (Std 6.2/7.2(a))
    snan_invalid = FL_INVALID if (_is_snan(a) or _is_snan(b)) else 0

    if ka == K_NAN and kb == K_NAN:
        # both NaN: quiet NaN with op2's sign
        return (sb << 31) | 0x7FC00000, snan_invalid
    if ka == K_NAN:
        return b, snan_invalid
    if kb == K_NAN:
        return a, snan_invalid

    mag_a = a & 0x7FFFFFFF
    mag_b = b & 0x7FFFFFFF
    if sa != sb:
        # opposite signs: the negative one is smaller, the positive one is greater
        big = (a if sa == 1 else b) if op == "min" else (a if sa == 0 else b)
    elif mag_a > mag_b:
        # a has the larger magnitude: for negatives that is the SMALLER
        # value (MIN wins), for positives the GREATER value (MAX wins)
        big = (a if op == "min" else b) if sa == 1 else (b if op == "min" else a)
    elif mag_b > mag_a:
        big = (b if op == "min" else a) if sa == 1 else (a if op == "min" else b)
    else:
        # identical values (same sign and magnitude: +0/+0, -0/-0, x/x):
        # the operands compare equal, so either one is the same result.
        # (Note: +0/-0 has opposite signs and is handled above by the
        #  sa != sb branch, giving the IEEE 5.3.1 sign: MIN -> -0, MAX -> +0.)
        big = b
    return big, snan_invalid


def fmin(a, b):
    return _minmax("min", a, b)


def fmax(a, b):
    return _minmax("max", a, b)


def compute(op, a, b, mode=RNE, in_flags=0):
    """Dispatch: op is the fpu_add code (defines.v): 2'b00 (ADD),
    2'b01 (SUB), 2'b10 (MIN), 2'b11 (MAX)."""
    if op == 0:
        return fadd(a, b, mode, in_flags)
    if op == 1:
        return fsub(a, b, mode, in_flags)
    if op == 2:
        return fmin(a, b)
    if op == 3:
        return fmax(a, b)
    raise ValueError("invalid fpu_add operation %r" % op)
