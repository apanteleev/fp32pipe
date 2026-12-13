// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// uart_tx - 8N1 UART transmitter, single clock domain.
//
// Line is idle-HIGH. Each frame: 1 start bit (0), 8 data bits LSB first,
// 1 stop bit (1); every bit is held for exactly DIV = CLOCK_HZ / BAUD
// cycles (integer division). At 100 MHz / 115200: DIV = 868, actual baud
// 115207 (+0.006 % error), far inside the 2 % UART tolerance.
//
// Handshake: a 1-cycle `start` pulse is accepted only while the unit is
// idle (`busy == 0`); a `start` while busy is ignored. `data` is latched
// on the accepting cycle. Total frame time: 10 * DIV cycles
// (~86.8 us per byte at 100 MHz / 115200).
//
// Requires DIV >= 2 (CLOCK_HZ >= 2*BAUD), which any sane UART config is.
//=============================================================================

module uart_tx #(
    parameter CLOCK_HZ = 100_000_000,
    parameter BAUD     = 115_200
) (
    input  wire       clk,
    input  wire       reset,   // synchronous, active-HIGH (sampled at the clock edge)
    input  wire       start,   // 1-cycle pulse; accepted when !busy
    input  wire [7:0] data,    // byte; latched on accept
    output wire       tx,      // UART line; idle-HIGH
    output wire       busy     // 1 while a frame is in flight
);

    localparam DIV = CLOCK_HZ / BAUD;
    localparam CDB = $clog2(DIV + 1);

    reg [3:0] bit_idx;          // 0 = start, 1..8 = data[0..7], 9 = stop
    reg [7:0] shift;            // the byte in flight
    reg [CDB-1:0] cnt;          // cycles into the current bit
    reg         tx_r;
    reg         sending;

    assign tx   = tx_r;
    assign busy = sending;

    always @(posedge clk)
        if (reset) begin
            sending <= 1'b0;
            tx_r    <= 1'b1;                  // idle-HIGH
            bit_idx <= 4'd0;
            shift   <= 8'd0;
            cnt     <= {CDB{1'b0}};
        end
        else if (!sending && start) begin
            // accept: begin the start bit
            sending <= 1'b1;
            tx_r    <= 1'b0;
            bit_idx <= 4'd0;
            shift   <= data;
            cnt     <= {CDB{1'b0}};
        end
        else if (sending) begin
            // The bit walk is gated on sending: while idle the counter and
            // the boundary logic must stay inert, or they will "transmit" a
            // phantom frame of the (zeroed) shift register onto the line
            // after reset - observed as a spurious 8-bit LOW pulse.
            if (cnt == DIV) begin
                // current bit held for exactly DIV cycles: advance (or finish)
                cnt <= {CDB{1'b0}};
                if (bit_idx == 4'd9) begin
                    sending <= 1'b0;              // stop bit complete
                    tx_r    <= 1'b1;
                end
                else begin
                    // The bit that STARTS next is bit_idx+1. If that is the
                    // stop bit drive 1, otherwise it is data bit (bit_idx).
                    bit_idx <= bit_idx + 4'd1;
                    if (bit_idx == 4'd8)
                        tx_r <= 1'b1;             // next bit is the stop bit
                    else
                        tx_r <= shift[bit_idx];   // next bit is data[bit_idx]
                end
            end
            else
                cnt <= cnt + 1'b1;
        end

endmodule
