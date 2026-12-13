// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// tb_uart_tx - unit test for rtl/uart_tx.v.
//
// Checks:
//   1. bytes are transmitted bit-exactly (a single byte, then a string);
//   2. a `start` issued while the unit is busy is ignored;
//   3. the line is idle-HIGH and !busy after draining;
//   4. while reset is held the line is idle-HIGH;
//   5. after a fresh reset the unit stays idle (no phantom frame on the line
//      while no byte has been started - regression guard for the ungated
//      bit-walk).
// Run: from hw/  iverilog -Wall -o build/tb_uart_tx rtl/uart_tx.v \
//                        test/uart_decode.v test/tb_uart_tx.v && vvp build/tb_uart_tx
//=============================================================================

module tb_uart_tx;

    localparam CLOCK_HZ = 100_000_000;
    localparam BAUD     = 115_200;
    localparam DIV      = CLOCK_HZ / BAUD;
    // One frame = 10 bits * DIV cycles; at 100 MHz one cycle is 10 ns.
    localparam FRAME_NS = DIV * 10 * 10;

    reg        clk, reset;
    reg  [7:0] data;
    reg        start;
    wire       tx, busy;

    uart_tx #(.CLOCK_HZ(CLOCK_HZ), .BAUD(BAUD)) dut (
        .clk(clk), .reset(reset), .start(start), .data(data),
        .tx(tx), .busy(busy)
    );

    wire       d_v, d_err;
    wire [7:0] d_byte;
    uart_decode #(.CLOCK_HZ(CLOCK_HZ), .BAUD(BAUD)) dec (
        .clk(clk), .rst(reset), .rx(tx),
        .byte(d_byte), .byte_v(d_v), .frame_err(d_err)
    );

    always #5 clk = ~clk;      // 10 ns period = 100 MHz

    integer i, errors, n_got;
    reg [7:0] got [0:31];

    always @(posedge clk)
        if (d_v)
        begin
            if (d_err) begin
                errors = errors + 1;
                $display("FAIL: framing error on byte %0d (got %02x)", n_got, d_byte);
            end
            else if (n_got < 32)
                got[n_got] = d_byte;
            n_got = n_got + 1;
        end

    // send one byte; waits for the unit to be idle first. The `start`
    // pulse is driven negedge-aligned (mid-cycle) so the DUT's posedge
    // sample sees a stable full-cycle pulse - the same shape link.v
    // produces in hardware (tx_start held for one whole cycle). Driving
    // it on a posedge would race the DUT's sampling in the event
    // scheduler. On timeout it records an error and sends nothing (the
    // watchdog fails the run).
    task send_byte(input [7:0] b);
        integer t, timed_out;
        begin
            t = 0;
            timed_out = 1'b0;
            while (busy && !timed_out) begin
                @(negedge clk);
                t = t + 1;
                if (t > 100000) begin
                    timed_out = 1'b1;
                    $display("FAIL: uart_tx stuck busy");
                    errors = errors + 1;
                end
            end
            if (!timed_out) begin
                @(negedge clk);
                data  = b;
                start = 1;
                @(negedge clk);
                start = 0;
            end
        end
    endtask

    // Expected stream, in order:
    //   55                    single byte
    //   48 57 2D 4F 4B 20 31 32 0A   "HW-OK 12\n"
    //   7E                    real byte (a spurious 0xAA start mid-frame must be dropped)
    //   30 39 0A              "09\n"
    reg [7:0] exp [0:13];
    initial begin
        exp[0]=8'h55; exp[1]=8'h48; exp[2]=8'h57; exp[3]=8'h2D; exp[4]=8'h4F;
        exp[5]=8'h4B; exp[6]=8'h20; exp[7]=8'h31; exp[8]=8'h32; exp[9]=8'h0A;
        exp[10]=8'h7E; exp[11]=8'h30; exp[12]=8'h39; exp[13]=8'h0A;
    end

    initial begin
        clk = 0; reset = 1; start = 0; data = 0;
        errors = 0; n_got = 0;

        // 4) reset holds the line idle-HIGH
        #20;
        if (tx !== 1'b1) begin errors = errors + 1; $display("FAIL: tx not HIGH in reset"); end

        reset = 0;
        #20;

        // 4b) after reset the unit must stay idle-HIGH while idle (no
        //     phantom frame from the bit-walk); check well beyond one full
        //     phantom-walk period (10 bits * DIV cycles)
        #(FRAME_NS * 12);
        if (tx !== 1'b1) begin errors = errors + 1; $display("FAIL: tx not idle-HIGH after fresh-reset idle"); end
        if (busy !== 1'b0) begin errors = errors + 1; $display("FAIL: busy asserted while idle"); end
        if (n_got != 0) begin errors = errors + 1; $display("FAIL: %0d phantom bytes after fresh reset", n_got); end

        // 1) single byte + a string
        send_byte(8'h55);
        send_byte(8'h48); send_byte(8'h57); send_byte(8'h2D);
        send_byte(8'h4F); send_byte(8'h4B); send_byte(8'h20);
        send_byte(8'h31); send_byte(8'h32); send_byte(8'h0A);

        // 2) a `start` mid-frame must be ignored:
        //    start a real byte, then (while busy) re-issue start with 0xAA.
        send_byte(8'h7E);                 // leaves the unit transmitting
        @(negedge clk);                   // mid-frame, mid-cycle
        data = 8'hAA; start = 1;
        @(negedge clk);
        start = 0;
        send_byte(8'h30); send_byte(8'h39); send_byte(8'h0A);

        // drain: two full frames (the last byte takes one)
        #(FRAME_NS * 2);

        // 3) post-condition
        if (busy !== 1'b0) begin errors = errors + 1; $display("FAIL: still busy after drain"); end
        if (tx !== 1'b1) begin errors = errors + 1; $display("FAIL: tx not idle-HIGH after drain"); end

        if (n_got != 14) begin
            errors = errors + 1;
            $display("FAIL: expected 14 bytes, received %0d", n_got);
        end
        for (i = 0; i < 14 && n_got > i; i = i + 1)
            if (got[i] !== exp[i]) begin
                errors = errors + 1;
                $display("FAIL: byte[%0d] = %02x, expected %02x", i, got[i], exp[i]);
            end

        if (errors == 0)
            $display("PASS: tb_uart_tx (14/14 bytes, busy-start ignored, idle-HIGH ok)");
        else
            $display("FAIL: tb_uart_tx (%0d errors)", errors);
        $finish;
    end

    // watchdog: the whole run needs ~30 frames (incl. the 12-frame idle soak); keep margin
    initial begin
        #(FRAME_NS * 40);
        $display("FAIL: tb_uart_tx watchdog timeout");
        $finish;
    end

endmodule
