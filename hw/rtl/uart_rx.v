// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// uart_rx - 8N1 UART receiver, single clock domain.
//
// The line is idle-HIGH. On a falling edge the unit walks one frame:
// it first re-samples the start bit half a bit later (a spurious pulse
// that has already ended reads HIGH and is flagged), then the 8 data
// bits LSB first, then the stop bit (a LOW stop sets frame_err).
//
// Sampling: the idle check runs on every clock edge, so a falling edge
// is caught within one clock (plus the 2-stage synchronizer) of when it
// lands on the line; every bit is then sampled at the middle of its bit
// period, i.e. within a few cycles of the true midpoint. That leaves
// ~400+ cycles of margin on either side of every sample, so full ±2 %
// baud skew between the two ends is absorbed easily.
//
// Outputs (registered; byte_v is a 1-cycle pulse):
//   byte_v    - a frame completed
//   data      - the byte (valid on byte_v)
//   frame_err - set with byte_v if the start re-sample or the stop bit
//               was not as expected; callers may discard such bytes
//   busy      - 1 while a frame is in flight
//
// `rx` is asynchronous (it comes from an external chip) and is sampled
// through a 2-stage synchronizer. The synchronizer is reset to idle-HIGH
// so a power-up can never start a phantom frame.
//=============================================================================

module uart_rx #(
    parameter CLOCK_HZ = 100_000_000,
    parameter BAUD     = 115_200
) (
    input  wire       clk,
    input  wire       reset,   // synchronous, active-HIGH (sampled at the clock edge)
    input  wire       rx,      // UART line; idle-HIGH
    output reg        byte_v,  // 1 cycle: a frame completed
    output reg  [7:0] data,    // valid on byte_v
    output reg        frame_err,
    output wire       busy     // 1 while a frame is in flight
);

    localparam DIV   = CLOCK_HZ / BAUD;
    localparam HALF  = DIV / 2;
    localparam CDIV  = $clog2(DIV + 1);

    //--- synchronizer ---------------------------------------------------------
    reg [1:0] rx_sync;
    always @(posedge clk)
        if (reset)
            rx_sync <= 2'b11;          // idle-HIGH: no phantom frame at power-up
        else
            rx_sync <= {rx_sync[0], rx};
    wire rx_s = rx_sync[1];

    reg [3:0] bit;                     // 0 = start re-sample, 1..8 = data[0..7], 9 = stop
    reg [CDIV-1:0] cnt;
    reg [7:0] rdata;
    reg       rerr;
    reg       receiving;

    assign busy = receiving;

    // The first sampling slot is HALF long (midpoint of the start bit);
    // every later slot is DIV long (midpoint of the next bit).
    wire slot_end = (bit == 4'd0) ? (cnt == (HALF - 1)) : (cnt == (DIV - 1));

    always @(posedge clk)
        if (reset) begin
            receiving <= 1'b0;
            bit       <= 4'd0;
            cnt       <= {CDIV{1'b0}};
            rdata     <= 8'd0;
            rerr      <= 1'b0;
            byte_v    <= 1'b0;
            data      <= 8'd0;
            frame_err <= 1'b0;
        end
        else begin
            byte_v <= 1'b0;            // the pulse is exactly one cycle
            if (!receiving && rx_s == 1'b0) begin
                // falling edge (the line was idle-HIGH): begin a frame
                receiving <= 1'b1;
                bit       <= 4'd0;
                cnt       <= {CDIV{1'b0}};
                rdata     <= 8'd0;
                rerr      <= 1'b0;
            end
            else if (receiving) begin
                if (slot_end) begin
                    if (bit == 4'd0) begin
                        if (rx_s == 1'b1)
                            rerr <= 1'b1;   // start bit no longer LOW (glitch)
                    end
                    else if (bit <= 4'd8)
                        rdata[bit - 1] <= rx_s;      // data, LSB first
                    if (bit == 4'd9) begin
                        // stop bit sampled: the frame is complete.
                        // The stop check is evaluated from the live sample
                        // here (not via rerr): rerr would be written on this
                        // very cycle, so capturing it would read the stale
                        // value (non-blocking) and the error would be lost.
                        receiving <= 1'b0;
                        byte_v    <= 1'b1;
                        data      <= rdata;
                        frame_err <= rerr | (rx_s == 1'b0);
                    end
                    else begin
                        bit <= bit + 1'b1;
                        cnt <= {CDIV{1'b0}};
                    end
                end
                else
                    cnt <= cnt + 1'b1;
            end
        end

endmodule
