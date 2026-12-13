// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// uart_decode - testbench-side 8N1 receiver (NOT for synthesis).
//
// Shares the clock domain with the DUT under test, which lets it sample
// each bit exactly in the middle of its DIV-cycle window: first sample
// DIV/2 cycles after the falling edge (start bit), then every DIV cycles
// (8 data bits LSB first, then the stop bit). A valid frame asserts
// byte_v (one cycle) with the byte on `byte`; any bad start/stop bit sets
// frame_err alongside byte_v.
//
// Assumes the DUT holds every bit for exactly CLOCK_HZ/BAUD cycles (true
// of rtl/uart_tx.v) and the sender is idle-HIGH between frames.
//=============================================================================

module uart_decode #(
    parameter CLOCK_HZ = 100_000_000,
    parameter BAUD     = 115_200
) (
    input  wire       clk,
    input  wire       rst,     // asynchronous, active-HIGH
    input  wire       rx,      // UART line
    output reg  [7:0] byte,
    output reg        byte_v,  // 1 cycle per received frame
    output reg        frame_err // 1 if start/stop bit was wrong
);

    localparam DIV  = CLOCK_HZ / BAUD;
    localparam HALF = DIV / 2;

    reg        capturing;
    reg        first;          // first sample (HALF into the frame)
    reg [19:0] cnt;
    reg [3:0]  bit_idx;        // 0 = start, 1..8 = data, 9 = stop
    reg [7:0]  acc;
    reg        err;
    reg        rx_d1;

    always @(posedge clk or posedge rst)
        rx_d1 <= rst ? 1'b1 : rx;

    wire fall = rx_d1 && !rx;

    always @(posedge clk or posedge rst)
    begin
        if (rst)
        begin
            capturing <= 1'b0;
            first     <= 1'b0;
            cnt       <= 20'd0;
            bit_idx   <= 4'd0;
            acc       <= 8'd0;
            err       <= 1'b0;
            byte      <= 8'd0;
            byte_v    <= 1'b0;
            frame_err <= 1'b0;
        end
        else
        begin
            byte_v    <= 1'b0;
            frame_err <= 1'b0;

            if (!capturing)
            begin
                if (fall)
                begin
                    capturing <= 1'b1;
                    first     <= 1'b1;
                    cnt       <= 20'd0;
                    bit_idx   <= 4'd0;
                    acc       <= 8'd0;
                    err       <= 1'b0;
                end
            end
            else
            begin
                cnt <= cnt + 20'd1;
                if (cnt == (first ? HALF : DIV))
                begin
                    cnt     <= 20'd0;
                    first   <= 1'b0;
                    if (bit_idx == 4'd0)
                        err <= rx;                        // start must be 0
                    else if (bit_idx <= 4'd8)
                        acc[bit_idx - 1] <= rx;           // LSB first
                    else
                    begin
                        err <= err || !rx;                // stop must be 1
                        byte      <= acc;
                        byte_v    <= 1'b1;
                        frame_err <= err;
                        capturing <= 1'b0;
                    end
                    bit_idx <= bit_idx + 4'd1;
                end
            end
        end
    end

endmodule
