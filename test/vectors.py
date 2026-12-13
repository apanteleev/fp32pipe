# SPDX-License-Identifier: MIT
# AI-assisted (OpenCode, 2026)

"""
Test vector families for the scalar FPU units.

Each family is a list of (a, b) bit pairs plus the fpu_add command code
(FPADD_SUB / FPADD_ADD / FPADD_MIN / FPADD_MAX; fpu_mul ignores the command)
and the set of rounding modes to sweep.

Vector numbering / packing is done by gen_vectors.py.
"""

import random

from ref_model import (MODES, RNE, pack)


def _pack(sign, exp, man):
    return pack(sign, exp, man)


# Special values
ZERO = _pack(0, 0, 0)
ONE = _pack(0, 127, 0)
INF = _pack(0, 255, 0)
NAN = _pack(0, 255, 1 << 22)      # quiet NaN (payload MSB set)
SNAN = _pack(0, 255, 1)           # signaling NaN (payload MSB clear, payload nonzero)
DNORM_MAX = _pack(0, 0, (1 << 23) - 1)
DNORM_MIN = _pack(0, 0, 1)


# ---------------------------------------------------------------------------
# ADD families
# ---------------------------------------------------------------------------

def add_rounding():
    """
    A = 100000000000000000000000
    B = ----1000000000000000000xxxxx
    X = 10001000000000000000000x|xxxx  <- LSB and 4 more bits to round

    Exponents 253/254 also cover the overflow boundary.
    """
    vecs = []
    for sign_b in (0, 1):
        for exp in [127, 253, 254]:
            for low_bits in range(32):
                a = _pack(0, exp, 0)
                b = _pack(sign_b, exp - 4, low_bits)
                vecs.append((a, b))
    return vecs


def add_rounding_overflow():
    """
    Addition overflow:
    A = 111101111111111111111110
    B = ----1000000000000000000xxxxx
    X = 11111111111111111111111x|xxxx
    """
    man_a = 0b11101111111111111111110
    vecs = []
    for sign_b in (0, 1):
        for exp in [127, 253, 254]:
            for low_bits in range(32):
                a = _pack(0, exp, man_a)
                b = _pack(sign_b, exp - 4, low_bits)
                vecs.append((a, b))
    return vecs


def add_zero_operand():
    """Zero as one of the operands (no special values in the other)."""
    vecs = []
    for exp in [0, 1, 2, 127, 254]:
        for man in [0, 1, (1 << 23) - 2, (1 << 23) - 1]:
            for sign_b in (0, 1):
                vecs.append((ZERO, _pack(sign_b, exp, man)))
    return vecs


def add_zero_result():
    """Same value with different signs - the result is exactly zero.

    Pins the unit contract: the zero's sign follows the "bigger" operand
    (on a tie - operand 2), which is why the expected values are
    computed by the reference model rather than hardcoded.
    """
    vecs = []
    for exp in [0, 1, 2, 127, 254]:
        for man in [0, 1, (1 << 23) - 2, (1 << 23) - 1]:
            vecs.append((_pack(0, exp, man), _pack(1, exp, man)))
    return vecs


def add_sign():
    """Addition of very close values with different signs (near-cancellation).

    None of the values are zero - zeros are checked in add_zero_*; the result
    can be normal, denormal or zero depending on the exponent difference.
    """
    random.seed(555)
    vecs = []
    for exp_a in [0, 1, 2, 127, 254]:
        for exp_b in [exp_a - 1, exp_a, exp_a + 1]:
            if not (0 <= exp_b < 255):
                continue
            man_a = random.randint(1, (1 << 23) - 1)
            for man_b in [man_a - 1, man_a, man_a + 1]:
                if man_b >= (1 << 23):
                    continue  # mantissa field is 23 bits; the carry case is covered elsewhere
                vecs.append((_pack(0, exp_a, man_a), _pack(1, exp_b, man_b)))
    return vecs


def add_denormals():
    """
    1) A = 100000000000000000000001, B = -100000000000000000000000
       Subtracting two normals, the exponent is swept so that the result
       moves from the largest denormal down through the denormal range
       (and into the normal range again).
    2) Normal + denormal - operand alignment.
    3) Denormal + denormal - including results that carry into the normal
       range (e.g. max_denormal + max_denormal).
    """
    random.seed(777)
    vecs = []

    for exp in range(25):
        vecs.append((_pack(0, exp, 1), _pack(1, exp, 0)))

    for exp in range(32):
        vecs.append((_pack(0, exp, 0), _pack(0, 0, random.randint(0, (1 << 23) - 1))))

    for _ in range(32):
        vecs.append((_pack(0, 0, random.randint(0, (1 << 23) - 1)),
                     _pack(0, 0, random.randint(0, (1 << 23) - 1))))

    # targeted denormal + denormal corners
    vecs += [
        (DNORM_MAX, DNORM_MAX),
        (DNORM_MAX, DNORM_MIN),
        (_pack(0, 0, 1 << 22), _pack(0, 0, 1 << 22)),
        (_pack(0, 0, (1 << 22) - 1), _pack(0, 0, (1 << 22) - 1)),
        (DNORM_MAX, _pack(0, 0, 1 << 22)),
    ]
    return vecs


def specials_pairs():
    """All combinations of {0, 1, Inf, NaN} with both signs of operand 2."""
    vals = [ZERO, ONE, INF, NAN]
    vecs = []
    for ai in vals:
        for bi in vals:
            vecs.append((ai, bi))
            vecs.append((ai, bi ^ 0x80000000))
    return vecs


def snan_pairs():
    """Signaling NaN as one of the operands (Std 6.2/7.2(a): the
    invalid-operation flag shall be raised on every operation; the
    delivered NaN is quieted, so the result word is the same as for a
    quiet NaN)."""
    vals = [ZERO, ONE, INF, NAN, SNAN]
    vecs = []
    for ai in vals:
        for bi in vals:
            if ai == SNAN or bi == SNAN:
                vecs.append((ai, bi))
                # both signs of the sNaN: the sign of the delivered NaN
                # follows the unit contract, so it must be pinned too
                vecs.append((ai ^ 0x80000000, bi))
                vecs.append((ai, bi ^ 0x80000000))
    return vecs


# ---------------------------------------------------------------------------
# SUB families
#
# SUB is ADD with op2's sign inverted at the input (the RTL's ibuf stage),
# so the math path is the shared ADD hardware and the only SUB-specific
# logic is the sign flip. These families pin that the flip lands (sign of
# the result, the exact-zero sign contract, and the special-value paths
# with op2's sign inverted - the sNaN quietness bit in particular must
# survive the flip).
# ---------------------------------------------------------------------------

def sub_sign():
    """All four operand-sign combinations, both result signs.
    a = +/-1.5, b = +/-0.5: the results are exact (no rounding) and
    exercise every sign path of x - y, including x - (-y)."""
    vecs = [
        (_pack(0, 127, 1 << 22), _pack(0, 127, 0)),   # +1.5 - +0.5 = +1.0
        (_pack(0, 127, 0), _pack(0, 127, 1 << 22)),   # +0.5 - +1.5 = -1.0
        (_pack(1, 127, 1 << 22), _pack(1, 127, 0)),   # -1.5 - -0.5 = -1.0
        (_pack(1, 127, 0), _pack(1, 127, 1 << 22)),   # -0.5 - -1.5 = +1.0
        (_pack(0, 127, 0), _pack(1, 127, 1 << 22)),   # +0.5 - -1.5 = +2.0
        (_pack(1, 127, 0), _pack(0, 127, 1 << 22)),   # -0.5 - +1.5 = -2.0
    ]
    return vecs


def sub_zero_result():
    """Exact-zero results (a - a and the four +/-0 - +/-0 combinations).

    Pins the SUB zero-sign contract: the unit contract is the ADD one -
    sign of the "bigger" operand, tie -> operand 2 - with op2's sign
    inverted (see the unit-contract table in ref_model.py and the
    zero-sign discussion in the README).
    """
    vecs = []
    for exp in [0, 1, 2, 127, 254]:
        for man in [0, 1, (1 << 23) - 2, (1 << 23) - 1]:
            vecs.append((_pack(0, exp, man), _pack(0, exp, man)))   # +x - +x
            vecs.append((_pack(1, exp, man), _pack(1, exp, man)))   # -x - -x
    vecs += [
        (ZERO, ZERO), (ZERO, _pack(1, 0, 0)),
        (_pack(1, 0, 0), ZERO), (_pack(1, 0, 0), _pack(1, 0, 0)),
    ]
    return vecs


def sub_overflow():
    """x - (-y) overflow: both operands the greatest finite number, so
    the flip turns a subtraction into the worst-case addition (maxf + maxf
    = Inf by RNE/RUP; the finite max by RDN/RTZ for the negative sign)."""
    vecs = [
        (_pack(0, 254, (1 << 23) - 1), _pack(1, 254, (1 << 23) - 1)),  # maxf - (-maxf)
        (_pack(1, 254, (1 << 23) - 1), _pack(0, 254, (1 << 23) - 1)),  # -maxf - (+maxf)
        (_pack(0, 254, (1 << 23) - 1), _pack(1, 254, 0)),
        (_pack(0, 254, 0), _pack(1, 254, (1 << 23) - 1)),
    ]
    return vecs


def sub_input_exceptions():
    """Drive the exception input of fpu_add in SUB and check propagation:
    out = computed | in.  1.0 - 1.0 is exact, so only the propagation
    matters."""
    vecs = []
    for ex in range(16):
        vecs.append((ONE, ONE, ex))
    return vecs


def minmax_denorm_zero():
    """MIN/MAX denormal pass-through and +/- zero ties (pins the exact
    pass-through - no exception flags - and the zero-sign selection of
    MIN/MAX)."""
    vecs = [
        (DNORM_MAX, ONE), (ONE, DNORM_MAX),
        (DNORM_MIN, ZERO), (ZERO, DNORM_MIN),
        (DNORM_MAX, DNORM_MIN), (DNORM_MIN, DNORM_MAX),
        (ZERO, _pack(1, 0, 0)), (_pack(1, 0, 0), ZERO),
        (ONE, _pack(1, 127, 0)), (_pack(1, 127, 0), ONE),
        (INF, NAN), (NAN, INF),
        (NAN, NAN), (_pack(1, 255, 1 << 22), NAN),
    ]
    return vecs


def minmax_negatives():
    """MIN/MAX with two negative operands of different magnitudes.

    Pins the IEEE 5.3.1 (minimumNumber/maximumNumber) behavior for
    same-sign-negative operands: MIN must pick the more negative value
    (larger magnitude), MAX the less negative one.  The fpu_add SORT-stage
    casez table gets this right (the 4'b0011 row: MIN uses
    op1_bigger_than_op2, MAX its negation).
    """
    vecs = [
        (_pack(1, 127, 0), _pack(1, 128, 0)),      # -1, -2
        (_pack(1, 128, 0), _pack(1, 127, 0)),      # -2, -1
        (_pack(1, 127, 0), _pack(1, 255, 0)),      # -1, -Inf
        (_pack(1, 255, 0), _pack(1, 127, 0)),      # -Inf, -1
        (_pack(1, 254, (1 << 23) - 1), _pack(1, 127, 0)),  # -maxf, -1
        (_pack(1, 127, 0), _pack(1, 254, (1 << 23) - 1)),  # -1, -maxf
        (_pack(1, 0, 1), _pack(1, 0, (1 << 23) - 1)),      # -dmin, -dmax
        (_pack(1, 0, (1 << 23) - 1), _pack(1, 0, 1)),      # -dmax, -dmin
    ]
    return vecs


# ---------------------------------------------------------------------------
# MUL families
# ---------------------------------------------------------------------------

def mul_rounding():
    """
    A = 100000000000000000000010
    B = 1xxxxx000000000000000000
    X = 1xxxxx00000000000000001x|xxxx  <- LSB and 4 more bits to round
    """
    vecs = []
    for sign_b in (0, 1):
        for low_bits in range(32):
            a = _pack(0, 127, 2)
            b = _pack(sign_b, 127, low_bits << (23 - 5))
            vecs.append((a, b))
    return vecs


def mul_rounding_overflow():
    """
    Multiplication overflow:
    A = 100000010000001000000100
    B = 111111100000000000000000
    X = 111111111111111111111111|11

    Also sweeps the exponent until the result saturates, using mantissa 1
    to check that it is removed when the exponent saturates.
    """
    vecs = []
    for exp in [127, 253, 254]:
        a = _pack(0, exp, 0b00000010000001000000100)
        b = _pack(0, 127, 0b11111100000000000000000)
        vecs.append((a, b))

    for exp in range(180, 200):
        vecs.append((_pack(0, exp, 1), _pack(0, 190, 1)))
    return vecs


def mul_zero_operand():
    vecs = []
    for exp in [0, 1, 2, 127, 254]:
        for man in [0, 1, (1 << 23) - 2, (1 << 23) - 1]:
            for sign_b in (0, 1):
                vecs.append((ZERO, _pack(sign_b, exp, man)))
    return vecs


def mul_zero_result():
    """Underflow to an exact zero product."""
    vecs = []
    exp_a = 64
    for exp_b in range(36, 66):
        vecs.append((_pack(0, exp_a, 0), _pack(0, exp_b, 0)))
    return vecs


def mul_denormals():
    """
    1) normal * normal = denormal (result right-shift path).
    2) normal * denormal = denormal / normal (result left-shift path).
    """
    random.seed(999)
    vecs = []

    for exp in range(127 - 32, 127 + 32):
        vecs.append((_pack(0, 1, random.randint(0, (1 << 23) - 1)),
                     _pack(0, exp, random.randint(0, (1 << 23) - 1))))

    for exp_a in list(range(127 - 4, 127 + 4)) + list(range(127 + 4, 127 + 32, 4)):
        for exp_b in range(23):
            vecs.append((_pack(0, exp_a, 0), _pack(0, 0, 1 << exp_b)))
    return vecs


# ---------------------------------------------------------------------------
# Exception-input families
# ---------------------------------------------------------------------------

def add_input_exceptions():
    """Drive the exception input of fpu_add and check propagation:
    out = computed | in.  1.0 + 1.0 is exact, so only the propagation
    matters."""
    vecs = []
    for ex in range(16):
        vecs.append((ONE, ONE, ex))
    return vecs


def mul_input_exceptions():
    """Drive the exception input of fpu_mul and check propagation:
    out = computed | in.  1.0 * 1.0 is exact, so only the propagation
    matters."""
    vecs = []
    for ex in range(16):
        vecs.append((ONE, ONE, ex))
    return vecs


# ---------------------------------------------------------------------------
# Family registry: name -> (command, vectors, modes, extra)
#   command: fpu_add command code (fpu_mul ignores it)
#   vectors: list of (a, b) or (a, b, ex) for the exception-input families
#   modes:   rounding modes to sweep
# ---------------------------------------------------------------------------

FPADD_ADD, FPADD_SUB, FPADD_MIN, FPADD_MAX = 0, 1, 2, 3

ADD_FAMILIES = [
    ("sub_sign",                FPADD_SUB, sub_sign(),                MODES),
    ("sub_zero_result",         FPADD_SUB, sub_zero_result(),         MODES),
    ("sub_specials",            FPADD_SUB, specials_pairs(),          [RNE]),
    ("sub_snan",                FPADD_SUB, snan_pairs(),              [RNE]),
    ("sub_overflow",            FPADD_SUB, sub_overflow(),            MODES),
    ("sub_input_exceptions",    FPADD_SUB, sub_input_exceptions(),    [RNE]),
    ("add_rounding",            FPADD_ADD, add_rounding(),            MODES),
    ("add_rounding_overflow",   FPADD_ADD, add_rounding_overflow(),   MODES),
    ("add_zero_operand",        FPADD_ADD, add_zero_operand(),        MODES),
    ("add_zero_result",         FPADD_ADD, add_zero_result(),         MODES),
    ("add_sign",                FPADD_ADD, add_sign(),                MODES),
    ("add_denormals",           FPADD_ADD, add_denormals(),           MODES),
    ("add_specials",            FPADD_ADD, specials_pairs(),          MODES),
    ("add_snan",                FPADD_ADD, snan_pairs(),              MODES),
    ("add_min_specials",        FPADD_MIN, specials_pairs(),          [RNE]),
    ("add_max_specials",        FPADD_MAX, specials_pairs(),          [RNE]),
    ("add_min_snan",            FPADD_MIN, snan_pairs(),              [RNE]),
    ("add_max_snan",            FPADD_MAX, snan_pairs(),              [RNE]),
    ("add_minmax_denorm_zero",  FPADD_MIN, minmax_denorm_zero(),      [RNE]),
    ("add_max_minmax_denorm_zero", FPADD_MAX, minmax_denorm_zero(),   [RNE]),
    ("add_min_negatives",       FPADD_MIN, minmax_negatives(),        [RNE]),
    ("add_max_negatives",       FPADD_MAX, minmax_negatives(),        [RNE]),
    ("add_input_exceptions",    FPADD_ADD, add_input_exceptions(),    [RNE]),
]

MUL_FAMILIES = [
    ("mul_rounding",            mul_rounding(),          MODES),
    ("mul_rounding_overflow",   mul_rounding_overflow(), MODES),
    ("mul_zero_operand",        mul_zero_operand(),      MODES),
    ("mul_zero_result",         mul_zero_result(),       MODES),
    ("mul_denormals",           mul_denormals(),         MODES),
    ("mul_specials",            specials_pairs(),        MODES),
    ("mul_snan",                snan_pairs(),            MODES),
    ("mul_input_exceptions",    mul_input_exceptions(),  [RNE]),
]
