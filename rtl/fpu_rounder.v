// SPDX-License-Identifier: MIT
// Copyright (c) 2011-2013, 2026 Alexey Panteleev

`timescale 1ns/100ps

/* 
Rounding module for the floating-point arithmetic units.
Performs rounding, exceptions detection, and result packing.
Input fields are parameterized, but the output is strictly in FP32 format.
*/ 

module fpu_rounder #(
    parameter IN_EXP_WIDTH = 8, // Multiplier's exponent is 1 bit wider than adder's, hence the paremeter
    parameter EXP_W = 7, // Default value from fpu_mul, fpu_add
    parameter MAN_W = 22 // Default value from fpu_mul, fpu_add
) (
    input [IN_EXP_WIDTH-1:0] unround_exp,
    input [MAN_W:0] unround_man,
    input guard,
    input round,
    input sticky,
    input [`FP_SPECIAL_WIDTH-1:0] special,
    input sign,
    input invalid_op,
    input [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_in,
    input [`FP_ROUND_WIDTH-1:0] rounding_mode,
    output [`FLOAT_WIDTH-1:0] result,
    output [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_out
);

wire lsb = unround_man[0];

wire nonzero_round_bits = guard || round || sticky;

// Rounding itself
reg round_increment;
always @*
    case(rounding_mode)
        // Std 4.3.1. Rounding-direction attributes to nearest
        `FP_ROUND_TIES_TO_EVEN:     round_increment = guard && (lsb || round || sticky);
        
        // Std 4.3.2. Directed rounding attributes
        `FP_ROUND_TOWARDS_POSITIVE: round_increment = nonzero_round_bits && !sign;
        `FP_ROUND_TOWARDS_NEGATIVE: round_increment = nonzero_round_bits && sign;
        `FP_ROUND_TOWARDS_ZERO:     round_increment = 1'b0;
        
        // Just in case
        default:                    round_increment = 1'b0; 
    endcase

wire man_overflow;
wire [MAN_W:0] rounded_man;
wire exp_overflow;
wire [EXP_W:0] rounded_exp;

assign {man_overflow, rounded_man} = unround_man + round_increment;
assign {exp_overflow, rounded_exp} = unround_exp + man_overflow;
wire overflow = (rounded_exp == 8'hFF) || (exp_overflow);

// Inf/NaN results are exact by definition: an Inf result is not inexact
// (Std 7.6) and not tiny (Std 7.5), and a qNaN result shall signal no
// exception (Std 6.2) - so the finite-field residue (pipeline garbage on
// the special-result paths) must not raise underflow or inexact.
wire special_result = (special == `FP_SPECIAL_INF) || (special == `FP_SPECIAL_NAN);

// The result is exact only if all the bits right to it are zero, and there's no overflow (Std 7.4)
wire inexact = !special_result && (nonzero_round_bits || overflow);

// Underflow (Std 7.5 default handling): the result before rounding is tiny
// (denormalized) and nonzero, AND the rounded result is inexact - "if the
// rounded result is exact, no flag is raised and no inexact exception is
// signaled".  A previous operation's inexact flag must not force the
// underflow flag on an exact current result; sticky propagation of a
// previously set underflow is done by the OR in exceptions_out below.
wire unround_exp_zero = !(| unround_exp );
wire unround_man_zero = !(| unround_man );
wire underflow = !special_result && unround_exp_zero && (!unround_man_zero || nonzero_round_bits) && inexact;

// Overflow behavior depends on the rounding mode (Std 7.4)
wire overflow_to_inf = overflow && (
    (rounding_mode == `FP_ROUND_TIES_TO_EVEN) || 
    (rounding_mode == `FP_ROUND_TOWARDS_POSITIVE) && !sign || 
    (rounding_mode == `FP_ROUND_TOWARDS_NEGATIVE) && sign
);

wire overflow_to_greatest = overflow && (
    (rounding_mode == `FP_ROUND_TOWARDS_ZERO) || 
    (rounding_mode == `FP_ROUND_TOWARDS_POSITIVE) && sign || 
    (rounding_mode == `FP_ROUND_TOWARDS_NEGATIVE) && !sign
);

wire result_inf = (special == `FP_SPECIAL_INF) || overflow_to_inf;
wire result_nan = (special == `FP_SPECIAL_NAN);

// Now create the actual result word
assign result = 
    result_nan ? {sign, 31'h7FC00000} :
    result_inf ? {sign, 31'h7F800000} :
    overflow_to_greatest ? {sign, 31'h7F7FFFFF} :
    {sign, rounded_exp, rounded_man};

// Output exceptions. The flags are sticky: each output flag is the OR of
// the exception raised by this operation and the corresponding input flag;
// clearing the sticky flags is the integrator's responsibility.
assign `FP_EXCEPTIONS_UNDERFLOW(exceptions_out)     = underflow  || `FP_EXCEPTIONS_UNDERFLOW(exceptions_in);
assign `FP_EXCEPTIONS_OVERFLOW(exceptions_out)      = overflow   || `FP_EXCEPTIONS_OVERFLOW(exceptions_in);
assign `FP_EXCEPTIONS_INVALID_OP(exceptions_out)    = invalid_op || `FP_EXCEPTIONS_INVALID_OP(exceptions_in);
assign `FP_EXCEPTIONS_INEXACT(exceptions_out)       = inexact    || `FP_EXCEPTIONS_INEXACT(exceptions_in);

endmodule
