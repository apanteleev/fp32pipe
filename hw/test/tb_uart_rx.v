// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// tb_uart_rx - unit test for rtl/uart_rx.v.
//
// Topology: rtl/uart_tx.v plays a well-behaved host (bit-exact 8N1 frames
// at the same DIV timing the board sees); a second, manual driver covers
// the cases uart_tx cannot produce: a bad stop bit, a short spurious
// pulse, and a falling edge that lands mid clock cycle.
//
// Checks:
//   1. after a fresh reset the unit is idle and emits no phantom bytes;
//   2. a single byte (0xA3, a non-palindrome - catches LSB/MSB mixups);
//   3. a string, byte-exact and in order;
//   4. back-to-back extreme bytes (0x00, 0xFF, 0xA5) with no idle gap;
//   5. a frame whose falling edge lands mid clock cycle (7 ns offset);
//   6. a bad stop bit -> byte_v with frame_err, correct data; the
//      trailing LOW of the bad stop (still low when the unit finishes)
//      re-triggers one spurious frame, which must also be error-flagged;
//   7. a short spurious pulse (a quarter bit) while idle -> exactly one
//      byte, error-flagged (the start re-sample reads the idle line);
//   8. clean bytes before/after the error frames (resync, busy drops).
// Run: from hw/  make sim
//=============================================================================

module tb_uart_rx;

    localparam CLOCK_HZ = 100_000_000;
    localparam BAUD     = 115_200;
    localparam DIV      = CLOCK_HZ / BAUD;
    // One frame = 10 bits * DIV cycles; at 100 MHz one cycle is 10 ns.
    localparam FRAME_NS = DIV * 10 * 10;

    reg        clk, reset;

    //--- host: uart_tx as a well-behaved sender ------------------------------
    reg        [7:0] h_data;
    reg           h_start;
    wire          h_busy;
    wire          h_tx;
    uart_tx #(.CLOCK_HZ(CLOCK_HZ), .BAUD(BAUD)) host (
        .clk(clk), .reset(reset), .start(h_start), .data(h_data),
        .tx(h_tx), .busy(h_busy)
    );

    //--- manual driver (idle-HIGH at rest) ------------------------------------
    reg  line_man;
    reg  use_man;
    wire rx_line = use_man ? line_man : h_tx;

    //--- DUT -------------------------------------------------------------------
    wire       d_v, d_err, d_busy;
    wire [7:0] d_byte;
    uart_rx #(.CLOCK_HZ(CLOCK_HZ), .BAUD(BAUD)) dut (
        .clk(clk), .reset(reset), .rx(rx_line),
        .byte_v(d_v), .data(d_byte), .frame_err(d_err), .busy(d_busy)
    );

    always #5 clk = ~clk;      // 10 ns period = 100 MHz

    //--- received-byte collector ----------------------------------------------
    reg [7:0] got_b [0:63];
    reg       got_e [0:63];
    integer   n_got;
    always @(posedge clk)
        if (d_v) begin
            if (n_got < 64) begin
                got_b[n_got] = d_byte;
                got_e[n_got] = d_err;
            end
            n_got = n_got + 1;
        end

    //--- expected window (set between the wait/check pair) --------------------
    integer errors;
    integer n_base;                 // received count before the window
    reg [7:0] exp_b [0:15];
    reg       exp_e [0:15];
    integer   n_exp;

    task expect(input [7:0] b, input err);
        begin
            exp_b[n_exp] = b;
            exp_e[n_exp] = err;
            n_exp = n_exp + 1;
        end
    endtask

    // wait until the window is full (timeout = test failure)
    task wait_window;
        integer t;
        begin
            t = 0;
            while (n_got < n_base + n_exp && t < 200000) begin
                @(posedge clk);
                t = t + 1;
            end
            if (n_got < n_base + n_exp) begin
                errors = errors + 1;
                $display("FAIL: timeout waiting for %0d bytes (got %0d)",
                         n_exp, n_got - n_base);
            end
        end
    endtask

    // compare the window, then close it
    task check_window;
        integer k;
        integer n_have;
        begin
            n_have = n_got - n_base;
            if (n_have != n_exp) begin
                errors = errors + 1;
                $display("FAIL: expected %0d bytes in window, got %0d", n_exp, n_have);
            end
            for (k = 0; k < n_exp && k < n_have; k = k + 1)
                if (got_b[n_base + k] !== exp_b[k] ||
                    got_e[n_base + k] !== exp_e[k]) begin
                    errors = errors + 1;
                    $display("FAIL: byte[%0d] = %02x err=%b, expected %02x err=%b",
                             k, got_b[n_base + k], got_e[n_base + k],
                             exp_b[k], exp_e[k]);
                end
            n_exp = 0;
        end
    endtask

    // host sends one byte (waits for the host to be idle first). The
    // start pulse is negedge-aligned (mid-cycle) so the host uart_tx
    // samples a stable full-cycle pulse on its posedge (driving it on a
    // posedge would race the DUT's sampling in the event scheduler).
    task send_host(input [7:0] b);
        integer t;
        begin
            t = 0;
            while (h_busy && t < 200000) begin
                @(negedge clk);
                t = t + 1;
            end
            @(negedge clk);
            h_data  = b;
            h_start = 1;
            @(negedge clk);
            h_start = 0;
        end
    endtask

    // manual bit-exact frame (aligned to the clock grid); the stop bit is
    // held for `stop_hold` cycles, then the line returns to idle-HIGH
    task send_manual(input [7:0] b, input stopbit, input [15:0] stop_hold);
        integer k;
        begin
            line_man = 1'b0;                  // start
            #(DIV * 10);
            for (k = 0; k < 8; k = k + 1) begin
                line_man = b[k];              // data, LSB first
                #(DIV * 10);
            end
            line_man = stopbit;
            #(stop_hold * 10);
            line_man = 1'b1;                  // back to idle-HIGH
        end
    endtask

    // wait until the receiver is idle and quiescent (no more bytes can
    // arrive once it is idle and the line is idle-HIGH)
    task drain_idle;
        integer t;
        begin
            t = 0;
            while (d_busy && t < 200000) begin
                @(posedge clk);
                t = t + 1;
            end
            #(FRAME_NS);
        end
    endtask

    // manual frame with the falling edge 7 ns after a clock edge
    // (mid-cycle, like a real external transmitter with a different phase)
    task send_phase(input [7:0] b);
        integer k;
        begin
            @(posedge clk);
            #7;
            line_man = 1'b0;                  // start
            #(DIV * 10);
            for (k = 0; k < 8; k = k + 1) begin
                line_man = b[k];
                #(DIV * 10);
            end
            line_man = 1'b1;                  // stop
            #(DIV * 10);
        end
    endtask

    initial begin
        clk = 0; reset = 1;
        h_start = 0; h_data = 0;
        line_man = 1; use_man = 0;
        errors = 0; n_got = 0; n_exp = 0; n_base = 0;

        // 1) fresh reset: idle, no phantom bytes, busy deasserted
        #20;
        reset = 0;
        n_base = n_got;
        #(FRAME_NS * 3);
        if (n_got != n_base) begin
            errors = errors + 1;
            $display("FAIL: %0d phantom bytes after fresh reset", n_got - n_base);
        end
        if (d_busy !== 1'b0) begin
            errors = errors + 1;
            $display("FAIL: busy asserted while idle");
        end
        check_window;

        // 2) single byte, non-palindrome (catches LSB/MSB mixups)
        n_base = n_got;
        send_host(8'hA3);
        expect(8'hA3, 1'b0);
        wait_window;
        check_window;

        // 3) a string, byte-exact and in order
        n_base = n_got;
        send_host(8'h48); send_host(8'h57); send_host(8'h2D); send_host(8'h4F);
        send_host(8'h4B); send_host(8'h20); send_host(8'h31); send_host(8'h32);
        send_host(8'h0A);
        expect(8'h48, 0); expect(8'h57, 0); expect(8'h2D, 0); expect(8'h4F, 0);
        expect(8'h4B, 0); expect(8'h20, 0); expect(8'h31, 0); expect(8'h32, 0);
        expect(8'h0A, 0);
        wait_window;
        check_window;

        // 4) back-to-back extreme bytes, no idle gap between frames
        n_base = n_got;
        send_host(8'h00); send_host(8'hFF); send_host(8'hA5);
        expect(8'h00, 0); expect(8'hFF, 0); expect(8'hA5, 0);
        wait_window;
        check_window;

        // 5) falling edge mid clock cycle
        use_man = 1;
        n_base = n_got;
        send_phase(8'hC5);
        expect(8'hC5, 1'b0);
        wait_window;
        check_window;

        // 6) bad stop bit -> framing error, correct data. The bad stop is
        //    held 650 cycles (the DUT samples it ~437+9*DIV in, well inside
        //    that hold, then the line goes idle-HIGH again): the DUT
        //    finishes its frame while the stop bit is still LOW, so it
        //    re-triggers on that trailing LOW and emits one spurious frame
        //    whose start re-sample reads the idle-HIGH line -> error.
        n_base = n_got;
        send_manual(8'h5A, 1'b0, 650);
        expect(8'h5A, 1'b1);
        expect(8'hFF, 1'b1);          // spurious frame from the trailing LOW
        wait_window;
        check_window;
        drain_idle;

        // 7) short spurious pulse (a quarter bit) while the unit is idle:
        //    the start re-sample reads the idle-HIGH line again -> exactly
        //    one byte, error-flagged.
        n_base = n_got;
        line_man = 1'b0;
        #(DIV * 10 / 4);
        line_man = 1'b1;
        expect(8'hFF, 1'b1);
        wait_window;
        check_window;
        drain_idle;
        use_man = 0;

        // 8) resync: clean bytes again after the error frames
        n_base = n_got;
        send_host(8'h7E);
        expect(8'h7E, 1'b0);
        wait_window;
        check_window;

        if (d_busy !== 1'b0) begin
            errors = errors + 1;
            $display("FAIL: still busy at the end");
        end

        if (errors == 0)
            $display("PASS: tb_uart_rx (18 clean bytes, framing + glitch flagged, phase ok)");
        else
            $display("FAIL: tb_uart_rx (%0d errors)", errors);
        $finish;
    end

    // watchdog
    initial begin
        #(FRAME_NS * 60);
        $display("FAIL: tb_uart_rx watchdog timeout");
        $finish;
    end

endmodule
