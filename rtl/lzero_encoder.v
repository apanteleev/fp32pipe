// SPDX-License-Identifier: MIT
// Copyright (c) 2011-2013, 2026 Alexey Panteleev

`timescale 1ns / 1ps

/*
Leading zero encoder. Returns the number of leading zero bits.
Examples for DATA_WIDTH = 6, RESULT_WIDTH = 3:
    data_in = 1xxxxx, leading_zeros = 000 = 0
    data_in = 01xxxx, leading_zeros = 001 = 1
    data_in = 000001, leading_zeros = 101 = 5
    data_in = 000000, leading_zeros = 111 = 7  <-- note this case!
*/

module lzero_encoder #(
    parameter DATA_WIDTH = 32,
    parameter RESULT_WIDTH = 5
) (
    input [DATA_WIDTH-1:0] data_in,
    output [RESULT_WIDTH-1:0] leading_zeros
);

localparam PADDED_DATA_W = (1 << RESULT_WIDTH);
localparam HALF_DATA_W = PADDED_DATA_W / 2;


wire [PADDED_DATA_W-1:0] padded_data;

// Generate the logic

generate

    // Pad input data on the right to the nearest power of 2
    if(PADDED_DATA_W == DATA_WIDTH)
    begin: NO_PADDING
        assign padded_data = data_in;
    end
    else 
    begin: PADDING
        assign padded_data = { data_in, {(PADDED_DATA_W - DATA_WIDTH){1'b0}} };
    end
    
    if(RESULT_WIDTH != 1)
    begin: NEXT
        
        // Use upper HALF_DATA_W bits of data to determine the upper bit of the result
        wire upper_bit = ~|( padded_data[PADDED_DATA_W-1 : HALF_DATA_W] );
        wire [RESULT_WIDTH-2:0] lower_bits;
        
        // Compute data for the lower bits
        wire [HALF_DATA_W-1:0] lower_data = upper_bit 
            ? padded_data[HALF_DATA_W-1 : 0] 
            : padded_data[PADDED_DATA_W-1 : HALF_DATA_W];
        
        // Recursive instantiation of lzero_encoder to process lower result bits
        lzero_encoder #(HALF_DATA_W, RESULT_WIDTH-1) NEXT_BITS (
            .data_in(lower_data), 
            .leading_zeros(lower_bits)
        );
        
        // Combine the result
        assign leading_zeros = {upper_bit, lower_bits};
        
    end else begin: LAST
    
        // Recursion terminates when the input is 2-bit
        assign leading_zeros = ~padded_data[PADDED_DATA_W-1];
        
    end
endgenerate

endmodule
