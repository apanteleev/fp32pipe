// SPDX-License-Identifier: MIT
// Copyright (c) 2011-2013, 2026 Alexey Panteleev

`timescale 1ns/100ps


module fpu_add (
    input clk,
    input valid_in,
    input [`FPADD_CMD_WIDTH-1:0] operation_in,
    input [`FLOAT_WIDTH-1:0] op1_in,
    input [`FLOAT_WIDTH-1:0] op2_in,
    input [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_in,
    input [`FP_ROUND_WIDTH-1:0] rounding_mode,
    output [`FLOAT_WIDTH-1:0] res_out,
    output [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_out
);

localparam SIGN = 31;
localparam EXP_H = 30;
localparam EXP_L = 23;
localparam EXP_W = EXP_H - EXP_L;
localparam MAN_H = 22;
localparam MAN_L = 0;
localparam MAN_W = MAN_H - MAN_L;


// IBUF-stage

reg [`FLOAT_WIDTH-1:0] op1_ibuf;
reg [`FLOAT_WIDTH-1:0] op2_ibuf;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_ibuf;
reg [`FPADD_CMD_WIDTH-1:0] operation_ibuf;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_ibuf;

always @(posedge clk)
begin
    // Power saving
    if (valid_in)
    begin
        op1_ibuf <= op1_in;
        // SUB is ADD with op2's sign inverted (Std: x - y = x + (-y)); the
        // flip happens here, at the input, so the whole pipeline downstream
        // (sign rules, NaN handling, the exact-zero sign contract) is the
        // shared ADD hardware. Only the sign bit is touched - the NaN
        // payload (and thus the sNaN bit) is preserved.
        op2_ibuf <= (operation_in == `FPADD_SUB) ? (op2_in ^ 32'h80000000) : op2_in;
        exceptions_ibuf <= exceptions_in;
        operation_ibuf <= operation_in;
        rounding_mode_ibuf <= rounding_mode;
    end
end


// SORT-Stage
// Decode operands, compare operands, sort.

wire [`FP_SPECIAL_WIDTH-1:0] op1_special;
wire [`FP_SPECIAL_WIDTH-1:0] op2_special;
wire [EXP_W:0] op1_exp;
wire [EXP_W:0] op2_exp;
wire [MAN_W+1:0] op1_man_lo;
wire [MAN_W+1:0] op2_man_lo;
wire op1_sign;
wire op2_sign;
wire op1_is_snan;
wire op2_is_snan;

float_decoder OP1_DECODER (
    .float(op1_ibuf),
    .special(op1_special),
    .corrected_exponent(op1_exp),
    .man_with_leading_one(op1_man_lo),
    .is_snan(op1_is_snan),
    .sign(op1_sign),
    .zero()
);

float_decoder OP2_DECODER (
    .float(op2_ibuf),
    .special(op2_special),
    .corrected_exponent(op2_exp),
    .man_with_leading_one(op2_man_lo),
    .is_snan(op2_is_snan),
    .sign(op2_sign),
    .zero()
);

// compare both exponents and mantissas, but not signs
wire op1_bigger_than_op2 = op1_ibuf[EXP_H:0] > op2_ibuf[EXP_H:0];
wire op1_is_nan = op1_special == `FP_SPECIAL_NAN;
wire op2_is_nan = op2_special == `FP_SPECIAL_NAN;

reg big_is_op1;
reg small_is_zero;

always @*
    case(operation_ibuf)
        // SUB reaches here as ADD: op2's sign was already inverted at the
        // input (the ibuf stage), so the sort is the same as ADD's.
        `FPADD_SUB, `FPADD_ADD: begin
            big_is_op1 = op1_bigger_than_op2;
            small_is_zero = 1'b0;
        end
        
        // According to Std 5.3.1, if one operand of MIN/MAX is a qNaN, return the other operand
        
        `FPADD_MIN: begin
            casez({op1_is_nan, op2_is_nan, op1_sign, op2_sign})
                4'b0000: big_is_op1 = !op1_bigger_than_op2;
                4'b0001: big_is_op1 = 1'b0;
                4'b0010: big_is_op1 = 1'b1;
                4'b0011: big_is_op1 = op1_bigger_than_op2;
                4'b01??: big_is_op1 = 1'b1;
                4'b1???: big_is_op1 = 1'b0;
            endcase
            small_is_zero = 1'b1;
        end
        
        `FPADD_MAX: begin
            casez({op1_is_nan, op2_is_nan, op1_sign, op2_sign})
                4'b0000: big_is_op1 = op1_bigger_than_op2;
                4'b0001: big_is_op1 = 1'b1;
                4'b0010: big_is_op1 = 1'b0;
                4'b0011: big_is_op1 = !op1_bigger_than_op2;
                4'b01??: big_is_op1 = 1'b1;
                4'b1???: big_is_op1 = 1'b0;
            endcase
            small_is_zero = 1'b1;
        end
        
        // No code left unmapped: all four (SUB/ADD/MIN/MAX) are cases
        // above - this branch only covers X at power-up (the valid_in
        // gate holds the registers until the first valid row). Pass the
        // big operand through.
        default: begin
            big_is_op1 = 1'b1;
            small_is_zero = 1'b1;
        end
    endcase

reg [`FP_SPECIAL_WIDTH-1:0] op_big_special_r_sh;
reg [`FP_SPECIAL_WIDTH-1:0] op_small_special_r_sh;
reg [EXP_W:0] op_big_exp_r_sh;
reg [EXP_W:0] op_small_exp_r_sh;
reg [MAN_W+1:0] op_big_man_lo_r_sh;
reg [MAN_W+1:0] op_small_man_lo_r_sh;
reg op_big_sign_r_sh;
reg op_small_sign_r_sh;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_r_sh;
reg invalid_r_sh;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_r_sh;

always @(posedge clk)
begin
    if (big_is_op1)
    begin
        op_big_special_r_sh <= op1_special;
        op_big_exp_r_sh <= op1_exp;
        op_big_man_lo_r_sh <= op1_man_lo;
        op_big_sign_r_sh <= op1_sign;
    end
    else
    begin
        op_big_special_r_sh <= op2_special;
        op_big_exp_r_sh <= op2_exp;
        op_big_man_lo_r_sh <= op2_man_lo;
        op_big_sign_r_sh <= op2_sign;
    end
    
    if(small_is_zero)
    begin
        // Small is 0 - for MIN/MAX
        
        op_small_special_r_sh <= `FP_SPECIAL_DENORM;
        op_small_exp_r_sh <= 8'b00;
        op_small_man_lo_r_sh <= {(MAN_W+1){1'b0}};
        op_small_sign_r_sh <= 0;
    end
    else
    begin
        if(big_is_op1)
        begin
            // Small is op2
            op_small_special_r_sh <= op2_special;
            op_small_exp_r_sh <= op2_exp;
            op_small_man_lo_r_sh <= op2_man_lo;
            op_small_sign_r_sh <= op2_sign;
        end
        else
        begin
            // Small is op1
            op_small_special_r_sh <= op1_special;
            op_small_exp_r_sh <= op1_exp;
            op_small_man_lo_r_sh <= op1_man_lo;
            op_small_sign_r_sh <= op1_sign;
        end
    end
    
    exceptions_r_sh <= exceptions_ibuf;
    // Signaling NaN operand: the invalid operation shall be signaled
    // (Std 6.2/7.2(a)); latched with the rest of the sort-stage fields.
    invalid_r_sh <= op1_is_snan || op2_is_snan;
    rounding_mode_r_sh <= rounding_mode_ibuf;
end


// SHIFT-Stage
// Compute the shift amount, shift the small significand; process special cases (inf, nan).

wire [MAN_W+1:0] big_wide_man_sh   = op_big_man_lo_r_sh; // no extras
wire [MAN_W+4:0] small_wide_man_sh = { op_small_man_lo_r_sh, 3'b000 };

// The operands are sorted (big >= small), so delta_exp >= 0, and the shift
// amount is delta_exp[4:0] when delta_exp < 32, else clamped to 31. Split
// that into the low-5-bit difference (the amount bits) and a PARALLEL
// saturation check on the top 4 exponent bits, instead of an OR-reduce
// over the full 8-bit subtract's top bits: the 8-bit carry chain in series
// with the shifter's muxes was fpu_add's worst path (hw/README.md
// "Standalone units"), and its top carry bit carried the clamp's high
// fanout. With U = top 4 bits, L = low 5 bits (delta = (U-V)*32 + (L-M),
// delta >= 0 implies U >= V, so the wrapped 4-bit subtracts below are safe):
//   sat = delta >= 32 = (U-V >= 2) | (U-V == 1 && L >= M)
wire [3:0] delta_top_b = op_big_exp_r_sh[EXP_W:5];
wire [3:0] delta_top_s = op_small_exp_r_sh[EXP_W:5];
wire [4:0] delta_lo_b  = op_big_exp_r_sh[4:0];
wire [4:0] delta_lo_s  = op_small_exp_r_sh[4:0];
wire [4:0] delta_lo    = delta_lo_b - delta_lo_s;
wire delta_sat = ((delta_top_b - delta_top_s) >= 4'd2)
              |  ((delta_top_b == delta_top_s + 4'd1) & (delta_lo_b >= delta_lo_s));
wire [4:0] shift_amount = delta_sat ? 5'b11111 : delta_lo;

wire [MAN_W+4:0] shifted_wide_man_sh;

right_jamming_shifter #(MAN_W+5, 5, 0) SHIFT (
    .data_in(small_wide_man_sh), 
    .shift_amount(shift_amount), 
    .data_out(shifted_wide_man_sh)
);

reg [`FP_SPECIAL_WIDTH-1:0] special_sh;
reg sign_sh;
always @*
    casez({op_big_sign_r_sh, op_big_special_r_sh, op_small_sign_r_sh, op_small_special_r_sh})
        // NaN propagation
        {1'b?, `FP_SPECIAL_NAN, 1'b?, 2'b??          }: {special_sh, sign_sh} = {`FP_SPECIAL_NAN, op_big_sign_r_sh};
        {1'b?, 2'b??,           1'b?, `FP_SPECIAL_NAN}: {special_sh, sign_sh} = {`FP_SPECIAL_NAN, op_big_sign_r_sh};
        
        // Infinities with different signs result in -NaN
        {1'b0, `FP_SPECIAL_INF, 1'b1, `FP_SPECIAL_INF}: {special_sh, sign_sh} = {`FP_SPECIAL_NAN, 1'b1};
        {1'b1, `FP_SPECIAL_INF, 1'b0, `FP_SPECIAL_INF}: {special_sh, sign_sh} = {`FP_SPECIAL_NAN, 1'b1};
        
        // Infinity overweights any other number
        {1'b?, `FP_SPECIAL_INF, 1'b?, 2'b??          }: {special_sh, sign_sh} = {`FP_SPECIAL_INF, op_big_sign_r_sh};
        {1'b?, 2'b??,           1'b?, `FP_SPECIAL_INF}: {special_sh, sign_sh} = {`FP_SPECIAL_INF, op_big_sign_r_sh};
        
        // Normal case (denormal results are handled separately later)
        default:                                        {special_sh, sign_sh} = {`FP_SPECIAL_NORMAL, op_big_sign_r_sh};
    endcase

// Invalid operation: Inf - Inf, or either operand is a signaling NaN (Std 7.2(a))
wire invalid_sh = 
    (op_big_special_r_sh == `FP_SPECIAL_INF) && 
    (op_small_special_r_sh == `FP_SPECIAL_INF) && 
    (op_big_sign_r_sh != op_small_sign_r_sh) ||
    invalid_r_sh;
    
reg sign_r_op;
reg plus_r_op;
reg [EXP_W:0] big_exp_r_op;
reg [MAN_W+1:0] big_wide_man_r_op;
reg [MAN_W+4:0] shifted_wide_man_r_op;
reg [`FP_SPECIAL_WIDTH-1:0] special_r_op;
reg invalid_r_op;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_r_op;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_r_op;

always @(posedge clk)
begin
    sign_r_op <= sign_sh;
    plus_r_op <= op_big_sign_r_sh == op_small_sign_r_sh;
    big_exp_r_op <= op_big_exp_r_sh;
    big_wide_man_r_op <= big_wide_man_sh;
    shifted_wide_man_r_op <= shifted_wide_man_sh;
    special_r_op <= special_sh;
    invalid_r_op <= invalid_sh;
    exceptions_r_op <= exceptions_r_sh;
    rounding_mode_r_op <= rounding_mode_r_sh;
end


// OPERATION-Stage
// Add or subtract significands. The result cannot be negative because the operands are sorted.

wire [MAN_W+5:0] wide_man_result_op = plus_r_op 
    ? {big_wide_man_r_op, 3'b000} + shifted_wide_man_r_op
    : {big_wide_man_r_op, 3'b000} - shifted_wide_man_r_op;

reg [MAN_W+5:0] wide_man_result_r_lz;
reg sign_r_lz;
reg [EXP_W:0] big_exp_r_lz;
reg [`FP_SPECIAL_WIDTH-1:0] special_r_lz;
reg invalid_r_lz;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_r_lz;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_r_lz;

always @(posedge clk)
begin
    wide_man_result_r_lz <= wide_man_result_op;
    sign_r_lz <= sign_r_op;
    big_exp_r_lz <= big_exp_r_op;
    special_r_lz <= special_r_op;
    invalid_r_lz <= invalid_r_op;
    exceptions_r_lz <= exceptions_r_op;
    rounding_mode_r_lz <= rounding_mode_r_op;
end


// LZERO-Stage
// Determine the number of leading zeros in the result significand.

wire [4:0] count_lz;

lzero_encoder #(MAN_W+6, 5) LZERO_NORM (
    .data_in(wide_man_result_r_lz),
    .leading_zeros(count_lz)
);

// NB: the clamp of count_lz against big_exp is deliberately NOT here to improve timing.
// The raw count_lz is latched into the NORMALIZE stage and the clamp is computed there (see the
// NORMALIZE-stage comment), which splits the chain across the two stages.

reg [MAN_W+5:0] wide_man_result_r_nl;
reg sign_r_nl;
reg [EXP_W+1:0] big_exp_r_nl;      // big_exp + 1 (see the NORMALIZE-stage comment)
reg [`FP_SPECIAL_WIDTH-1:0] special_r_nl;
reg [4:0] count_lz_r_nl;          // the RAW lzero output (the clamp is computed in the next stage)
reg invalid_r_nl;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_r_nl;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_r_nl;

always @(posedge clk)
begin
    wide_man_result_r_nl <= wide_man_result_r_lz;
    sign_r_nl <= sign_r_lz;
    big_exp_r_nl <= big_exp_r_lz + 1'b1;
    special_r_nl <= special_r_lz;
    count_lz_r_nl <= count_lz;
    invalid_r_nl <= invalid_r_lz;
    exceptions_r_nl <= exceptions_r_lz;
    rounding_mode_r_nl <= rounding_mode_r_lz;
end


// NORMALIZE-Stage
// Shift the significand left by the clamp of the leading-zero count.

// The clamp (count_lz vs big_exp) lives in THIS stage, not the LZERO one:
// the previous stage latched the RAW encoder output (count_lz_r_nl) and
// big_exp + 1 (big_exp_r_nl, one bit wider so big_exp = 255 cannot
// overflow). With e = big_exp_r_nl (e >= 1, and e = big_exp + 1), the
// original
//     clamped = (count_lz > big_exp) ? big_exp[4:0] : count_lz
// becomes
//     clamped = (count_lz >= e) ? (e - 1)[4:0] : count_lz
// (both conditions are the same, both branches yield the same value), so
// the value is identical.

wire [EXP_W+1:0] big_exp_n1_minus_one = big_exp_r_nl - 1'b1;
wire [4:0] clamped_count_lz = ({5'b0, count_lz_r_nl} >= big_exp_r_nl)
    ? big_exp_n1_minus_one[4:0] : count_lz_r_nl;

wire [MAN_W+5:0] wide_man_result_nl = wide_man_result_r_nl << clamped_count_lz;
// the RO-stage exponent correction (e - clamped, 8-bit wrapped), see below
wire [EXP_W+1:0] exp_corrected = big_exp_r_nl - clamped_count_lz;

reg [MAN_W+5:0] wide_man_result_r_ro; 
reg [EXP_W:0] result_exp_r_ro;
reg sign_r_ro;
reg [`FP_SPECIAL_WIDTH-1:0] special_r_ro;
reg invalid_r_ro;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_r_ro;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_r_ro;

always @(posedge clk)
begin
    wide_man_result_r_ro <= wide_man_result_nl;
    // big_exp_r_nl is big_exp + 1, so exp_corrected == big_exp - clamped + 1
    // (the original correction, 8-bit wraparound included for big_exp = 255)
    result_exp_r_ro <= exp_corrected[EXP_W:0];
    sign_r_ro <= sign_r_nl;
    special_r_ro <= special_r_nl;
    invalid_r_ro <= invalid_r_nl;
    exceptions_r_ro <= exceptions_r_nl;
    rounding_mode_r_ro <= rounding_mode_r_nl;
end


// ROUND-Stage
// Compute the rounding bit, add it to {exp, mantissa}. Process overflows, pack the result.

wire [EXP_W:0] unround_exp = wide_man_result_r_ro[MAN_W+5] ? result_exp_r_ro : 8'h00;
wire [MAN_W:0] unround_man = wide_man_result_r_ro[MAN_W+4:4];
wire [`FLOAT_WIDTH-1:0] result;
wire [`FP_EXCEPTIONS_WIDTH-1:0] exceptions;

fpu_rounder #(.IN_EXP_WIDTH(EXP_W+1)) ROUND (
    .unround_exp(unround_exp),
    .unround_man(unround_man),
    .guard(wide_man_result_r_ro[3]),
    .round(wide_man_result_r_ro[2]),
    .sticky(wide_man_result_r_ro[1] | wide_man_result_r_ro[0]),
    .special(special_r_ro),
    .sign(sign_r_ro),
    .invalid_op(invalid_r_ro),
    .exceptions_in(exceptions_r_ro),
    .rounding_mode(rounding_mode_r_ro),
    .result(result),
    .exceptions_out(exceptions)
);

// OUTPUT-Stage
    
reg [`FLOAT_WIDTH-1:0] result_r_out;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_r_out;

always @(posedge clk)
begin
    result_r_out <= result;
    exceptions_r_out <= exceptions;
end

// Output

assign res_out = result_r_out;
assign exceptions_out = exceptions_r_out;

endmodule
