// SPDX-License-Identifier: MIT
// Copyright (c) 2011-2013, 2026 Alexey Panteleev

`timescale 1ns/100ps

module fpu_mul (
    input clk,
    input valid_in,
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
localparam BIAS = 7'd127;

localparam MUL_W = (MAN_W+2)*2 - 1;


// IBUF-stage

reg [`FLOAT_WIDTH-1:0] op1_ibuf;
reg [`FLOAT_WIDTH-1:0] op2_ibuf;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_ibuf;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_ibuf;

always @(posedge clk)
begin
    // Power saving
    if (valid_in)
    begin
        op1_ibuf <= op1_in;
        op2_ibuf <= op2_in;
        exceptions_ibuf <= exceptions_in;
        rounding_mode_ibuf <= rounding_mode;
    end
end


// ARRIVE-stage

wire [`FP_SPECIAL_WIDTH-1:0] op1_special;
wire [`FP_SPECIAL_WIDTH-1:0] op2_special;
wire [EXP_W:0] op1_exp;
wire [EXP_W:0] op2_exp;
wire [MAN_W+1:0] op1_man_lo;
wire [MAN_W+1:0] op2_man_lo;
wire op1_sign;
wire op2_sign;
wire op1_zero;
wire op2_zero;
wire op1_is_snan;
wire op2_is_snan;

float_decoder OP1_DECODER (
    .float(op1_ibuf),
    .special(op1_special),
    .corrected_exponent(op1_exp),
    .man_with_leading_one(op1_man_lo),
    .is_snan(op1_is_snan),
    .sign(op1_sign),
    .zero(op1_zero)
);

float_decoder OP2_DECODER (
    .float(op2_ibuf),
    .special(op2_special),
    .corrected_exponent(op2_exp),
    .man_with_leading_one(op2_man_lo),
    .is_snan(op2_is_snan),
    .sign(op2_sign),
    .zero(op2_zero)
);

wire normal_sign_a = op1_sign ^ op2_sign;

reg [`FP_SPECIAL_WIDTH-1:0] res_special;
reg sign_a;

// Invalid operation: 0 * Inf, or either operand is a signaling NaN (Std 7.2(a))
wire invalid_a =
    (op1_special == `FP_SPECIAL_INF) && op2_zero ||
    (op2_special == `FP_SPECIAL_INF) && op1_zero ||
    op1_is_snan || op2_is_snan;

always @*
    casez({op1_zero, op1_special, op2_zero, op2_special})
        // NaN * anything = NaN
        {1'b?, `FP_SPECIAL_NAN, 1'b?, `FP_SPECIAL_NAN}: {res_special, sign_a} = {`FP_SPECIAL_NAN, normal_sign_a};
        {1'b?, `FP_SPECIAL_NAN, 1'b?, 2'b??          }: {res_special, sign_a} = {`FP_SPECIAL_NAN, op1_sign};
        {1'b?, 2'b??,           1'b?, `FP_SPECIAL_NAN}: {res_special, sign_a} = {`FP_SPECIAL_NAN, op2_sign};

        // Inf * 0 = -NaN
        {1'b?, `FP_SPECIAL_INF, 1'b1, 2'b??          }: {res_special, sign_a} = {`FP_SPECIAL_NAN, 1'b1};
        {1'b1, 2'b??,           1'b?, `FP_SPECIAL_INF}: {res_special, sign_a} = {`FP_SPECIAL_NAN, 1'b1};

        // Inf * Inf = Inf
        {1'b?, `FP_SPECIAL_INF, 1'b?, 2'b??          }: {res_special, sign_a} = {`FP_SPECIAL_INF, normal_sign_a};
        {1'b?, 2'b??,           1'b?, `FP_SPECIAL_INF}: {res_special, sign_a} = {`FP_SPECIAL_INF, normal_sign_a};

        // Normal numbers
        default:                                        {res_special, sign_a} = {`FP_SPECIAL_NORMAL, normal_sign_a};
    endcase

`ifdef USE_NETLIST_MULTIPLIER
    // mult_24x24 places ONE register level in the MIDDLE of its CSA tree,
    // aligned with the mul-stage edge below: the AND matrix + the first
    // compression levels run before the edge, the remaining compression
    // levels + the final adder after it. The completed product therefore
    // appears on this wire (plain combinational after the register) and is
    // captured by the LZERO-stage latch below at the mul -> lz edge.
    wire [MUL_W:0] man_mult;
    mult_24x24 MAN_MULT (
        .clk(clk),
        .a(op1_man_lo),
        .b(op2_man_lo),
        .out(man_mult)
    );
`else
    wire [MUL_W:0] mul_a = op1_man_lo * op2_man_lo;
`endif

// MUL-stage

reg sign_r_mul;
reg [EXP_W+2:0] exp_r_mul;   // the exponent sum (op1 + op2 - BIAS), latched here
reg [`FP_SPECIAL_WIDTH-1:0] special_r_mul;
reg invalid_r_mul;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_r_mul;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_r_mul;
`ifndef USE_NETLIST_MULTIPLIER
    reg [MUL_W:0] man_r_mul;
`endif

always @(posedge clk)
begin
    sign_r_mul <= sign_a;
    exp_r_mul <= op1_exp + op2_exp - (BIAS);
    special_r_mul <= res_special;
    invalid_r_mul <= invalid_a;
    exceptions_r_mul <= exceptions_ibuf;
    rounding_mode_r_mul <= rounding_mode_ibuf;
    `ifndef USE_NETLIST_MULTIPLIER
        man_r_mul <= mul_a;
    `endif
end

// LZERO-stage

reg sign_r_lz;
reg [EXP_W+2:0] exp_r_lz;
reg [MUL_W:0] man_r_lz;
reg [`FP_SPECIAL_WIDTH-1:0] special_r_lz;
reg invalid_r_lz;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_r_lz;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_r_lz;

always @(posedge clk)
begin
    sign_r_lz <= sign_r_mul;
    exp_r_lz <= exp_r_mul;
    `ifdef USE_NETLIST_MULTIPLIER
        man_r_lz <= man_mult;
    `else
        man_r_lz <= man_r_mul;
    `endif
    special_r_lz <= special_r_mul;
    invalid_r_lz <= invalid_r_mul;
    exceptions_r_lz <= exceptions_r_mul;
    rounding_mode_r_lz <= rounding_mode_r_mul;
end

wire [EXP_W+2:0] exp_plus_one = exp_r_lz + 1'b1;
wire exp_negative = exp_r_lz[EXP_W+2];
wire [4:0] count_lz;

// Perform search of '1' among the first 32 bits - no need to go further
lzero_encoder #(32, 5) LZERO_NORM (
    .data_in(man_r_lz[MUL_W : MUL_W-31]),
    .leading_zeros(count_lz)
);

// NB: the clamp of count_lz against big_exp is deliberately NOT here to improve timing.
// The raw count_lz is latched into the NORMALIZE stage and the clamp is computed there (see the
// NORMALIZE-stage comment), which splits the chain across the two stages.

wire [EXP_W+1:0] right_shift = exp_negative ? (-exp_r_lz[EXP_W+1:0]) : {EXP_W+2{1'b0}};

wire [4:0] clamped_right_shift = |( right_shift[EXP_W+1:5] ) ? 5'b11111 : right_shift[4:0];

wire [EXP_W+1:0] positive_exp = exp_negative ? 10'b1 : exp_plus_one[EXP_W+1:0];

wire use_rsh_value = exp_negative;


// NORM-Stage

reg [EXP_W+1:0] exp_r_norm;
reg [4:0] count_lz_r_norm;        // the RAW lzero output (the clamp is computed in the next stage)
reg [4:0] clamped_right_shift_r_norm;
reg [MUL_W:0] man_r_norm;
reg sign_r_norm;
reg use_rsh_value_r_norm;
reg [`FP_SPECIAL_WIDTH-1:0] special_r_norm;
reg invalid_r_norm;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_r_norm;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_r_norm;

always @(posedge clk)
begin
    sign_r_norm <= sign_r_lz;
    exp_r_norm <= positive_exp;
    man_r_norm <= man_r_lz;
    count_lz_r_norm <= count_lz;
    clamped_right_shift_r_norm <= clamped_right_shift;
    use_rsh_value_r_norm <= use_rsh_value;
    special_r_norm <= special_r_lz;
    invalid_r_norm <= invalid_r_lz;
    exceptions_r_norm <= exceptions_r_lz;
    rounding_mode_r_norm <= rounding_mode_r_lz;
end

// The clamp (count_lz vs the exponent) lives in THIS stage, not the LZERO
// one: the previous stage latched the RAW encoder output (count_lz_r_norm)
// and the positive exponent exp_r_norm (= exp_r_lz + 1, or 1 when the
// exponent is negative). With e = exp_r_norm (e >= 1, and e = 1 exactly when
// exp_negative), the original
//     clamped = exp_negative ? 0 : (count_lz > exp_r_lz) ? exp_r_lz[4:0] : count_lz
// becomes  (exp_r_lz = e - 1):
//     clamped = (count_lz >= e) ? (e - 1)[4:0] : count_lz
// (for e = 1 both branches yield 0 - the same as before), so the value is
// identical.

wire [EXP_W+1:0] exp_norm_minus_one = exp_r_norm - 1'b1;
wire [4:0] clamped_count_lz = ({5'b0, count_lz_r_norm} >= exp_r_norm)
    ? exp_norm_minus_one[4:0] : count_lz_r_norm;

// shift left as is
wire [MUL_W:0] man_lsh = man_r_norm << clamped_count_lz;
// compress after shifting left
wire [MAN_W+4:0] man_lsh_narrow = {man_lsh[MUL_W : MUL_W - (MAN_W+3)], |( man_lsh[MUL_W - (MAN_W+4) : 0] )};

// compress into mantissa with round bits before shifting right
wire [MAN_W+4:0] man_pre_rsh = {man_r_norm[MUL_W : MUL_W - (MAN_W+3)], |( man_r_norm[MUL_W - (MAN_W+4) : 0] )};
wire [MAN_W+4:0] man_rsh;

right_jamming_shifter #(MAN_W+5, 5, 0) NORM_RIGHT (
    .data_in(man_pre_rsh),
    .shift_amount(clamped_right_shift_r_norm),
    .data_out(man_rsh)
);

// NB: the direction mux (use_rsh ? man_rsh : man_lsh_narrow) is deliberately
// NOT here - it lives in the ROUND stage (see below) to improve timing.
// Both branch results are latched into the ro registers and selected there.
wire [EXP_W+1:0] exp_normalized = exp_r_norm - clamped_count_lz;


// ROUND-Stage

reg [MAN_W+4:0] man_lsh_r_ro;   // left-shift (normalize) branch result, from NORM
reg [MAN_W+4:0] man_rsh_r_ro;   // right-shift (denormal) branch result, from NORM
reg use_rsh_value_r_ro;         // direction select, for the ROUND-stage mux
reg [EXP_W+1:0] exp_r_ro;
reg sign_r_ro;
reg [`FP_SPECIAL_WIDTH-1:0] special_r_ro;
reg invalid_r_ro;
reg [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_r_ro;
reg [`FP_ROUND_WIDTH-1:0] rounding_mode_r_ro;

always @(posedge clk)
begin
    sign_r_ro <= sign_r_norm;
    exp_r_ro <= exp_normalized;
    man_lsh_r_ro <= man_lsh_narrow;
    man_rsh_r_ro <= man_rsh;
    use_rsh_value_r_ro <= use_rsh_value_r_norm;
    special_r_ro <= special_r_norm;
    invalid_r_ro <= invalid_r_norm;
    exceptions_r_ro <= exceptions_r_norm;
    rounding_mode_r_ro <= rounding_mode_r_norm;
end


// The direction mux lives HERE (not in NORM): select between the two branch
// results latched from NORM, then feed the rounder. Keeping the final select
// out of the NORM stage shortens its clamp+shift critical path.
wire [MAN_W+4:0] man_normalized = use_rsh_value_r_ro ? man_rsh_r_ro : man_lsh_r_ro;
wire [EXP_W+1:0] unround_exp = man_normalized[MAN_W+4] ? exp_r_ro : 9'b0;
wire [MAN_W:0] unround_man = man_normalized[MAN_W+3:3];
wire [`FLOAT_WIDTH-1:0] result;
wire [`FP_EXCEPTIONS_WIDTH-1:0] exceptions;

fpu_rounder #(.IN_EXP_WIDTH(EXP_W+2)) ROUND (
    .unround_exp(unround_exp),
    .unround_man(unround_man),
    .guard(man_normalized[2]),
    .round(man_normalized[1]),
    .sticky(man_normalized[0]),
    .special(special_r_ro),
    .sign(sign_r_ro),
    .invalid_op(invalid_r_ro),
    .exceptions_in(exceptions_r_ro),
    .rounding_mode(rounding_mode_r_ro),
    .result(result),
    .exceptions_out(exceptions)
);


// OUTPUT-stage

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

