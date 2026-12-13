// SPDX-License-Identifier: MIT
// Copyright (c) 2011-2013, 2026 Alexey Panteleev

`timescale 1ns / 1ps

module right_jamming_shifter #(
    parameter DATA_WIDTH = 24,
    parameter SHIFT_WIDTH = 5,
    parameter SIGN_EXTEND = 0
) (
    input [DATA_WIDTH-1:0] data_in,
    input [SHIFT_WIDTH-1:0] shift_amount,
    output [DATA_WIDTH-1:0] data_out
);

wire [DATA_WIDTH-1:0] shift_stages [SHIFT_WIDTH:0];
assign shift_stages[0] = data_in;

genvar Stage;
generate
    for (Stage = 0; Stage < SHIFT_WIDTH; Stage = Stage + 1) 
    begin: SHIFT_STEP
    
        wire [DATA_WIDTH-1:0] unshifted_value = shift_stages[Stage];
        
        wire sticky_bit = |( unshifted_value[(1 << Stage) : 0] );
        wire sign_bit = SIGN_EXTEND ? unshifted_value[DATA_WIDTH-1] : 1'b0;
        wire [(1 << Stage)-1:0] extension = {(1 << Stage){ sign_bit }};
        
        wire [DATA_WIDTH-1:0] shifted_value = {
            extension, 
            unshifted_value[DATA_WIDTH-1 : (1 << Stage) + 1], 
            sticky_bit
        };
        
        assign shift_stages[Stage + 1] = shift_amount[Stage] ? shifted_value : unshifted_value;
        
    end
endgenerate

// The last shifter stage is the result.
assign data_out = shift_stages[SHIFT_WIDTH];


endmodule
