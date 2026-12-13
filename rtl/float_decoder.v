// SPDX-License-Identifier: MIT
// Copyright (c) 2011-2013, 2026 Alexey Panteleev

`timescale 1ns/100ps

/*
Floating-point number decoder.
This combinatorial circuit takes one float and decodes it into:
- Specials code: denormal/normal/inf/nan;
- Exponent, corrected to reflect specials;
- Significand: mantissa with explicit leading one (or zero for denormals/specials);
- Signaling NaN indicator (Std 6.2.1: exponent all ones, payload nonzero,
  payload MSB clear);
- Sign, one bit.
*/

module float_decoder (
    input [`FLOAT_WIDTH-1:0] float,
    output [`FP_SPECIAL_WIDTH-1:0] special,
    output [7:0] corrected_exponent,
    output [23:0] man_with_leading_one,
    output is_snan,
    output sign,
    output zero
);

localparam SIGN = 31;
localparam EXP_H = 30;
localparam EXP_L = 23;
localparam MAN_H = 22;
localparam MAN_L = 0;
	
wire exp_zero = ~|( float[EXP_H:EXP_L] );
wire exp_one = &( float[EXP_H:EXP_L] );
wire man_zero = ~|( float[MAN_H:MAN_L] );

assign special = 
    exp_zero ? `FP_SPECIAL_DENORM :
    exp_one ? (man_zero  ? `FP_SPECIAL_INF : `FP_SPECIAL_NAN) :
    `FP_SPECIAL_NORMAL;
    
assign corrected_exponent =
    exp_zero ? 8'h01 :  // denormals have actual exponent = 1
    exp_one  ? 8'h00 :  // consider specials as 0's
    float[EXP_H:EXP_L]; // normals
    
assign man_with_leading_one = { ~exp_zero, float[MAN_H:MAN_L] };

assign sign = float[SIGN];

// Signaling NaN: exponent all ones, payload nonzero, payload MSB (bit 22)
// clear (Std 6.2.1).  Quiet NaNs have the payload MSB set.
assign is_snan = exp_one && !man_zero && !float[MAN_H];

assign zero = exp_zero && man_zero;
    
endmodule
