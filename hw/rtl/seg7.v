// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// seg7 - 4-digit multiplexed hex display driver (Basys 3; displays the
// command counter - see PROTOCOL.md).
//
// The Basys 3 7-segment display is time-multiplexed (reference manual /
// Basys3_Master.xdc): one digit at a time, selected by an active-LOW
// digit-enable (an[0..3] = AN0..AN3 - the board transistors invert the
// common anode, so AN low enables the digit), with the segment cathodes
// shared by all four digits (seg[0..6] = CA..CG = a..g, dp = DP).
// Segments and anodes are active-LOW: a segment is lit when its cathode
// pin is LOW and its digit is enabled. an[0] is the rightmost digit, so a
// 16-bit value reads as a 4-digit hex number (data[3:0] rightmost).
//
// The driver scans the digits at REFRESH_HZ full frames (all four digits),
// decoding the 4-bit nibble of the currently selected digit into the
// 7-segment pattern. Commands arrive at most a few hundred per second
// (UART), far slower than the ~250 Hz frame rate, so the counter is
// always reflected within a frame.
//
// While reset is held: all digits disabled (an = 4'b1111) and all segments
// off - the display is dark (which also suppresses the faint leakage glow
// the board shows when the display pins are unconnected; see the vivado
// skill's pin reference).
//=============================================================================

module seg7 #(
    parameter CLOCK_HZ   = 100_000_000,  // board clock (Basys 3 100 MHz)
    parameter REFRESH_HZ = 250           // full-frame refresh rate (Hz)
) (
    input  wire       clk,
    input  wire       reset,     // synchronous, active-HIGH (sampled at the clock edge)
    input  wire [15:0] data,     // 4 hex digits; [3:0] = rightmost (an[0])
    output wire [6:0] seg,       // CA..CG (a..g), active-LOW (lit when low)
    output wire       dp,        // DP, active-LOW (always off in this design)
    output wire [3:0] an         // AN0..AN3 digit enables, active-LOW
);

    // Dwell per digit: REFRESH_HZ full frames/s, 4 digits per frame.
    // @ 100 MHz / 250 Hz: 100_000 cycles = 1 ms per digit, no flicker.
    localparam DWELL = CLOCK_HZ / (REFRESH_HZ * 4);
    localparam CW    = $clog2(DWELL);

    //=========================================================================
    // Digit scan: one digit enabled for DWELL cycles, then the next.
    //=========================================================================
    reg  [CW-1:0] div;
    reg  [1:0]    digit;
    always @(posedge clk)
        if (reset) begin
            div   <= {CW{1'b0}};
            digit <= 2'd0;
        end
        else if (div == DWELL-1) begin
            div   <= {CW{1'b0}};
            digit <= digit + 2'd1;
        end
        else
            div <= div + 1'b1;

    //=========================================================================
    // 4-bit hex -> 7-segment pattern (active-LOW: 0 = lit; seg[0]=a ..
    // seg[6]=g, i.e. the value bits are {g f e d c b a}).
    //
    // Lit-segment sets (standard 7-seg hex table):
    //   0:abcdef 1:bc 2:abdeg 3:abcdg 4:bcfg 5:acdfg 6:acdefg 7:abc
    //   8:abcdefg 9:abcdfg A:abcefg b:cdefg C:adef d:bcdeg E:adefg F:aefg
    //=========================================================================
    function [6:0] segpat;
        input [3:0] nib;
        begin
            case (nib)
                4'h0: segpat = 7'b1000000;   // abcdef
                4'h1: segpat = 7'b1111001;   // bc
                4'h2: segpat = 7'b0100100;   // abdeg
                4'h3: segpat = 7'b0110000;   // abcdg
                4'h4: segpat = 7'b0011001;   // bcfg
                4'h5: segpat = 7'b0010010;   // acdfg
                4'h6: segpat = 7'b0000010;   // acdefg
                4'h7: segpat = 7'b1111000;   // abc
                4'h8: segpat = 7'b0000000;   // abcdefg
                4'h9: segpat = 7'b0010000;   // abcdfg
                4'hA: segpat = 7'b0001000;   // abcefg
                4'hb: segpat = 7'b0000011;   // cdefg
                4'hC: segpat = 7'b1000110;   // adef
                4'hd: segpat = 7'b0100001;   // bcdeg
                4'hE: segpat = 7'b0000110;   // adefg
                4'hF: segpat = 7'b0001110;   // aefg
                default: segpat = 7'b1111111; // blank (all off)
            endcase
        end
    endfunction

    //=========================================================================
    // Registered outputs (one cycle behind the scan; irrelevant at 1 ms
    // dwell, and keeps the pins well-defined while reset is held: dark).
    //=========================================================================
    reg [6:0] seg_r;
    reg       dp_r;
    reg [3:0] an_r;
    always @(posedge clk)
        if (reset) begin
            seg_r <= 7'b1111111;   // all segments off
            dp_r  <= 1'b1;         // decimal point off
            an_r  <= 4'b1111;      // all digits disabled (display dark)
        end
        else begin
            seg_r <= segpat(data[4*digit +: 4]);
            dp_r  <= 1'b1;
            an_r  <= ~(4'b1 << digit);   // active-LOW one-hot digit enable
        end

    assign seg = seg_r;
    assign dp  = dp_r;
    assign an  = an_r;

endmodule
