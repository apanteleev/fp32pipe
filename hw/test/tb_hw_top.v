// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// tb_hw_top - binary-link test over REAL UART framing
// (write path + the single-shot execute).
//
// Runs the full hw_top (uart_rx + link + replay + the fpu_mul DUT - driven
// by replay's DUT bridge for the EXEC runs - + uart_tx) at 100 MHz. The board speaks 115200, but this sim runs the wire
// at a much higher baud (SIM_BAUD, default 4608000) so the run stays short:
// both ends share one clock and the same DIV = CLOCK_HZ/BAUD, so the FULL
// UART mechanism (8N1 framing, mid-bit sampling, idle-HIGH, busy handshake)
// is exercised exactly as on the board - each bit is just held DIV+1
// cycles instead of 8690. DIV must stay >= 18: the receiver slots are
// HALF then DIV long while the sender holds each bit DIV+1, so the
// mid-bit sample drifts ~1 cycle per bit; at DIV=16 the stop-bit sample
// already lands on the data[7] tail and bytes with MSB=0 get flagged
// (a 256-byte sweep across rates confirmed this). Checked below.
// `make sim SIM_BAUD=115200` restores the board-identical wire time.
//
// hw_top is instantiated with ROWS = 8 (a small row RAM), so the pointer
// WRAP is exercised cheaply over the wire; the board build uses ROWS = 64
// (the same parameter, the same contract).
//
// The "host" is a well-behaved uart_tx driving the DUT's RX line;
// the DUT's TX line is decoded by the TB-side receiver (uart_decode) into
// bytes. The host is lockstep: it sends an 11-byte request, then reads the
// 7-byte response, then sends the next request (mirroring the real host
// discipline, send-11 / read-7).
//
// Covers:
//  - PING (res = a ^ b), a corrupted request -> BAD_CHK, an unknown cmd
//    (0x08) -> BAD_CMD, a clean PING right after a BAD_CHK (re-sync),
//    random PINGs;
//  - the RETIRED single-shot: MUL (0x01) now answers BAD_CMD (no fallback
//    to mask a regression - the row RAM is the only path);
//  - SNAP: before any EXEC the DUT is idle (never made valid; the DUTs have
//    no reset, replay's post-reset idle-row flush converges their
//    pipelines) -> 0/0; AFTER an EXEC it holds the last row's result (the
//    idle-hold contract over the new path: WROW_ADD / WROW_MUL -> EXEC {r,1} -> R,
//    SNAP -> R, SNAP -> R);
//  - WROW_MUL: the ACK res = the address written (0..7, then the wrap to 0),
//    the row is stored (read back from dut.u_replay.row_ram); a BAD_CHK
//    WROW_ADD is not written (slot still X) and the pointer holds (the re-sent
//    row lands at the same address);
//  - WCLR: the ACK res = the pointer BEFORE the clear, then the pointer
//    <- 0 (the next WROW_MUL takes address 0);
//  - EXEC: WROW_ADD / WROW_MUL -> EXEC {r,1} -> R, SNAP -> R, SNAP -> R (the
//    retired-MUL corner sequence's new home, over the wire); a multi-row
//    run with per-row rounding modes (the inexact 0.1 x 0.1 vector, RUP
//    vs RDN); a BAD_CHK EXEC (single frame, nothing streamed) and a range
//    violation (start + count > ROWS -> a single BAD_CMD frame); the
//    counter: an EXEC counts once per request;
//  - the command counter: WROW_ADD/WROW_MUL/WCLR/EXEC count, BAD_CHK/BAD_CMD do not, a
//    PING burst between two WCLRs still counts (WCLR does not touch the
//    counter), RESET reports + clears; the 7-seg display driven from it;
//  - fpu_add in the loop (the dual-unit build) - the
//    rows carry op in byte 9's [7:6] (0 ADD, 1 SUB, 2 MIN, 3 MAX),
//    each row runs on its unit, SNAP tracks the last-used unit (unit
//    switches both ways), a mixed-op FULL-DEPTH batch (count = ROWS)
//    streams all results in feed order, and the EXEC counter counts once.
//
// Run: from hw/  make sim
//=============================================================================

module tb_hw_top;

    localparam CLOCK_HZ   = 100_000_000;
`ifdef SIM_BAUD
    localparam BAUD       = `SIM_BAUD;
`else
    localparam BAUD       = 4_608_000;   // sim-only wire speed; the board stays 115200
`endif

    // 7-seg scan rate in sim (board: 250 Hz). Faster dwell -> shorter
    // check_digit waits; the decode/mux logic under test is unchanged.
`ifdef SIM_REFRESH
    localparam REFRESH_HZ = `SIM_REFRESH;
`else
    localparam REFRESH_HZ = 2500;
`endif

    localparam ROWS = 8;   // a small row RAM: the pointer wrap is exercised cheaply

    // EXEC goldens (ref_model.fmul, test/ref_model.py): 1.5 x 2.0 is exact;
    // 0.1 x 0.1 is inexact (INEXACT, bit 3) - RUP rounds up (..F5C),
    // RDN rounds down (..F5B).
    localparam [31:0] G_15x2     = 32'h40400000;   // 1.5 x 2.0 = 3.0
    localparam [31:0] G_10x10_RUP = 32'h40068F5C;  // 0.1 x 0.1, RUP
    localparam [31:0] G_10x10_RDN = 32'h40068F5B;  // 0.1 x 0.1, RDN
    localparam [3:0]  G_10x10_FLG = 4'h8;          // INEXACT

    reg        clk, reset;
    wire [6:0] seg;      // 7-seg segments (a..g), active-LOW
    wire       dp;       // 7-seg decimal point, active-LOW
    wire [3:0] an;       // 7-seg digit enables (AN0..AN3), active-LOW
    wire       uart_tx_o;

    //--- host: a well-behaved 8N1 sender driving the DUT RX line --------------
    reg  [7:0] h_data;
    reg        h_start;
    wire       h_busy, h_tx;
    uart_tx #(.CLOCK_HZ(CLOCK_HZ), .BAUD(BAUD)) host (
        .clk(clk), .reset(reset), .start(h_start), .data(h_data),
        .tx(h_tx), .busy(h_busy)
    );
    wire rx_line = h_tx;

    hw_top #(.CLOCK_HZ(CLOCK_HZ), .BAUD(BAUD), .REFRESH_HZ(REFRESH_HZ), .ROWS(ROWS)) dut (
        .clk(clk), .rst_btn(reset),
        .seg(seg), .dp(dp), .an(an),
        .uart_tx_o(uart_tx_o), .uart_rx_i(rx_line)
    );

    //--- DUT TX decoder (TB-side receiver) ------------------------------------
    wire       d_v, d_err;
    wire [7:0] d_byte;
    uart_decode #(.CLOCK_HZ(CLOCK_HZ), .BAUD(BAUD)) dec (
        .clk(clk), .rst(reset), .rx(uart_tx_o),
        .byte(d_byte), .byte_v(d_v), .frame_err(d_err)
    );

    always #5 clk = ~clk;      // 10 ns period = 100 MHz

    //=========================================================================
    // DUT byte collection (flat buffer + count + framing-error count)
    //=========================================================================
    reg  [7:0] dbuf [0:1023];    // the full suite streams ~520 bytes; keep headroom
    integer    dcount;
    integer    dbad;
    always @(posedge clk)
        if (d_v) begin
            dbuf[dcount] <= d_byte;
            dcount <= dcount + 1;
            if (d_err)
                dbad = dbad + 1;
        end

    //--- shared state (declared before the tasks that use it) ------------------
    integer    errors;
    integer    i, k;
    reg  [7:0]  st;
    reg  [31:0] rv;
    reg  [3:0]  rf;
    reg  [7:0]  rc;
    reg  [31:0] ra, rb;
    // 7-seg expected patterns (active-LOW; seg[0]=a..seg[6]=g; bits g f e d c
    // b a). Must match rtl/seg7.v segpat().
    reg  [6:0] SEGPAT [0:15];

    //=========================================================================
    // host byte push (waits for the host UART to be idle, then sends one)
    //=========================================================================
    task host_push(input [7:0] b);
        integer t;
        begin
            t = 0;
            // start pulse is negedge-aligned (mid-cycle) so the host
            // uart_tx samples a stable full-cycle pulse on its posedge
            while (h_busy && t < 400_000) begin @(negedge clk); t = t + 1; end
            @(negedge clk);
            h_data  = b;
            h_start = 1;
            @(negedge clk);
            h_start = 0;
        end
    endtask

    // Send an 11-byte request: cmd, a LE, b LE, byte9, chk.
    // byte9 = {2'b00, mode[1:0], ex[3:0]}  (ex low nibble, mode bits [5:4],
    // op bits [7:6] = 0: the MUL rows (cmd 0x12, op field ignored) and the
    // non-row commands, whose payloads ignore byte9).
    task send_req(input [7:0] cmd, input [31:0] a, input [31:0] b,
                  input [7:0] ex, input [1:0] mode);
        reg [7:0] byte9;
        reg [7:0] chk;
        begin
            byte9 = {2'b00, mode, ex[3:0]};   // [5:4]=mode, [3:0]=ex, [7:6]=0
            chk = cmd + a[7:0] + a[15:8] + a[23:16] + a[31:24]
                + b[7:0] + b[15:8] + b[23:16] + b[31:24] + byte9;
            host_push(cmd);
            host_push(a[7:0]); host_push(a[15:8]); host_push(a[23:16]); host_push(a[31:24]);
            host_push(b[7:0]); host_push(b[15:8]); host_push(b[23:16]); host_push(b[31:24]);
            host_push(byte9);
            host_push(chk);
        end
    endtask

    // the same request shape with the op bits (byte9 = {op, mode,
    // ex}): an ADDER row (cmd 0x10) with op = the fpu_add code
    // (0 ADD, 1 SUB, 2 MIN, 3 MAX). send_req above sends op = 0 (MUL
    // rows use cmd 0x12; the other commands ignore byte9).
    task send_req_op(input [7:0] cmd, input [31:0] a, input [31:0] b,
                     input [7:0] ex, input [1:0] mode, input [1:0] op);
        reg [7:0] byte9;
        reg [7:0] chk;
        begin
            byte9 = {op, mode, ex[3:0]};   // [7:6]=op, [5:4]=mode, [3:0]=ex
            chk = cmd + a[7:0] + a[15:8] + a[23:16] + a[31:24]
                + b[7:0] + b[15:8] + b[23:16] + b[31:24] + byte9;
            host_push(cmd);
            host_push(a[7:0]); host_push(a[15:8]); host_push(a[23:16]); host_push(a[31:24]);
            host_push(b[7:0]); host_push(b[15:8]); host_push(b[23:16]); host_push(b[31:24]);
            host_push(byte9);
            host_push(chk);
        end
    endtask

    // Send a WROW_ADD with one payload byte corrupted (-> BAD_CHK: the row is
    // NOT written and the pointer HOLDS).
    task wrow_bad(input [31:0] a, input [31:0] b, input [7:0] ex, input [1:0] mode);
        reg [7:0] byte9;
        reg [7:0] chk;
        reg [7:0] f [0:10];
        integer   k;
        begin
            byte9 = {2'b00, mode, ex[3:0]};
            chk = `CMD_WROW_ADD + a[7:0] + a[15:8] + a[23:16] + a[31:24]
                + b[7:0] + b[15:8] + b[23:16] + b[31:24] + byte9;
            f[0]=`CMD_WROW_ADD;
            f[1]=a[7:0]; f[2]=a[15:8]; f[3]=a[23:16]; f[4]=a[31:24];
            f[5]=b[7:0]; f[6]=b[15:8]; f[7]=b[23:16]; f[8]=b[31:24];
            f[9]=byte9; f[10]=chk;
            f[3] = f[3] ^ 8'hFF;                          // corrupt one payload byte
            for (k = 0; k < 11; k = k + 1) host_push(f[k]);
        end
    endtask

    // The 73-bit row word the link presents to replay.v for a MUL row
    // (a,b,ex,mode): is_mul . a[31:0] . b[31:0] . byte9{2'b00, mode, ex}
    // (the op field is 0 - ignored by fpu_mul).
    function [72:0] row_word;
        input [31:0] a;
        input [31:0] b;
        input [3:0]  ex;
        input [1:0]  mode;
        begin
            row_word = {1'b1, a, b, {2'b00, mode, ex[3:0]}};
        end
    endfunction

    // the same row word for an adder row (is_mul = 0, byte9 = {op, mode,
    // ex}).
    function [72:0] row_word_op;
        input [31:0] a;
        input [31:0] b;
        input [3:0]  ex;
        input [1:0]  mode;
        input [1:0]  op;
        begin
            row_word_op = {1'b0, a, b, {op, mode, ex[3:0]}};
        end
    endfunction

    // Wait until dcount reaches `target` (with a watchdog).
    task wait_dbytes(input integer target);
        integer t;
        begin
            t = 0;
            while (dcount < target && t < 20_000_000) begin @(posedge clk); t = t + 1; end
        end
    endtask

    // Read the next 7-byte response.
    task get_resp(output [7:0] status, output [31:0] res, output [3:0] flg, output [7:0] chk);
        integer base;
        begin
            base = dcount;
            wait_dbytes(base + 7);
            if (dcount < base + 7) begin
                $display("FAIL: timeout, only %0d of 7 response bytes", dcount - base);
                errors = errors + 1;
                status = 8'hFF; res = 32'h0; flg = 4'h0; chk = 8'hFF;
            end
            else begin
                status = dbuf[base];
                res    = {dbuf[base+4], dbuf[base+3], dbuf[base+2], dbuf[base+1]};
                flg    = dbuf[base+5][3:0];
                chk    = dbuf[base+6];
            end
        end
    endtask

    // Verify a response against expected values (and its own checksum).
    task check(input integer tc, input [7:0] status, input [31:0] res,
               input [3:0] flg, input [7:0] chk,
               input [7:0] exp_status, input [31:0] exp_res, input [3:0] exp_flg);
        reg [7:0] exp_chk;
        begin
            exp_chk = exp_status + exp_res[7:0] + exp_res[15:8] + exp_res[23:16]
                    + exp_res[31:24] + {4'd0, exp_flg};
            if (status !== exp_status) begin
                errors = errors + 1;
                $display("FAIL[tc%0d]: status=%02x expected %02x", tc, status, exp_status);
            end
            if (res !== exp_res) begin
                errors = errors + 1;
                $display("FAIL[tc%0d]: res=%08x expected %08x", tc, res, exp_res);
            end
            if (flg !== exp_flg) begin
                errors = errors + 1;
                $display("FAIL[tc%0d]: flg=%0x expected %0x", tc, flg, exp_flg);
            end
            if (chk !== exp_chk) begin
                errors = errors + 1;
                $display("FAIL[tc%0d]: chk=%02x expected %02x", tc, chk, exp_chk);
            end
        end
    endtask

    // Verify one row of the device row RAM (read back hierarchically).
    task check_row(input integer tc, input integer addr,
                   input [31:0] a, input [31:0] b, input [3:0] ex, input [1:0] mode);
        begin
            if (dut.u_replay.row_ram[addr] !== row_word(a, b, ex, mode)) begin
                errors = errors + 1;
                $display("FAIL[tc%0d]: row_ram[%0d]=%012x expected %012x",
                         tc, addr, dut.u_replay.row_ram[addr], row_word(a, b, ex, mode));
            end
        end
    endtask

    // the op-aware row check (row word a.b.byte9{op, mode, ex}).
    task check_row_op(input integer tc, input integer addr,
                      input [31:0] a, input [31:0] b, input [3:0] ex,
                      input [1:0] mode, input [1:0] op);
        begin
            if (dut.u_replay.row_ram[addr] !== row_word_op(a, b, ex, mode, op)) begin
                errors = errors + 1;
                $display("FAIL[tc%0d]: row_ram[%0d]=%012x expected %012x (op=%d)",
                         tc, addr, dut.u_replay.row_ram[addr],
                         row_word_op(a, b, ex, mode, op), op);
            end
        end
    endtask

    //=========================================================================
    // Display check: wait until digit k is selected by the multiplexer
    // (an is active-LOW one-hot), then sample seg[6:0]/dp and compare them
    // to the expected pattern for the hex nibble. The counter is stable
    // here (the host is lockstep - no request in flight), so the displayed
    // value is the counter's digit-k nibble.
    //=========================================================================
    task check_digit(input integer tc, input [1:0] k, input [3:0] nib);
        integer t;
        reg     selected;
        begin
            t = 0;
            while ((an !== (~(4'b1 << k))) && (t < 4_000_000)) begin
                @(posedge clk);
                t = t + 1;
            end
            selected = (an === (~(4'b1 << k)));
            if (!selected) begin
                errors = errors + 1;
                $display("FAIL[tc%0d]: digit %0d never selected (an=%b, timeout)", tc, k, an);
            end
            else begin
                @(negedge clk);                   // sample at a stable point
                if (dp !== 1'b1) begin
                    errors = errors + 1;
                    $display("FAIL[tc%0d]: dp=%b expected off (1)", tc, dp);
                end
                if (seg !== SEGPAT[nib]) begin
                    errors = errors + 1;
                    $display("FAIL[tc%0d]: digit %0d seg=%b expected %b (nib=%x)",
                             tc, k, seg, SEGPAT[nib], nib);
                end
            end
        end
    endtask

    initial begin
        // guard: DIV = CLOCK_HZ/BAUD must stay >= 18 (mid-bit sampling
        // margin, see the module header) - catch a too-high SIM_BAUD early
        if (CLOCK_HZ / BAUD < 18) begin
            $display("FAIL: SIM_BAUD too high: DIV = CLOCK_HZ/BAUD = %0d (need >= 18)",
                     CLOCK_HZ / BAUD);
            $finish;
        end

        clk = 0; reset = 1;
        h_start = 0; h_data = 0;
        dcount = 0; dbad = 0; errors = 0;

        // 7-seg patterns (must match rtl/seg7.v segpat())
        SEGPAT[0]  = 7'b1000000; SEGPAT[1]  = 7'b1111001;
        SEGPAT[2]  = 7'b0100100; SEGPAT[3]  = 7'b0110000;
        SEGPAT[4]  = 7'b0011001; SEGPAT[5]  = 7'b0010010;
        SEGPAT[6]  = 7'b0000010; SEGPAT[7]  = 7'b1111000;
        SEGPAT[8]  = 7'b0000000; SEGPAT[9]  = 7'b0010000;
        SEGPAT[10] = 7'b0001000; SEGPAT[11] = 7'b0000011;
        SEGPAT[12] = 7'b1000110; SEGPAT[13] = 7'b0100001;
        SEGPAT[14] = 7'b0000110; SEGPAT[15] = 7'b0001110;

        // reset held: DUT TX must sit idle-HIGH, no traffic
        #100;
        if (uart_tx_o !== 1'b1) begin errors = errors + 1; $display("FAIL: tx not idle-HIGH in reset"); end

        reset = 0;

        // let both UARTs settle after reset (no bytes should appear):
        // 1000 bit-times of quiet (100 bytes), scaled with the sim BAUD.
        // Divide first - the multiply would overflow 32-bit constants.
        #( (1_000_000_000 / BAUD) * 1_000 );
        if (dcount != 0) begin errors = errors + 1; $display("FAIL: %0d stray bytes after reset", dcount); end

        //---------------------------------------------------------------------
        // tc1: PING basic - res = a ^ b, flg = 0, status OK
        send_req(`CMD_PING, 32'h1234_5678, 32'h9ABC_DEF0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1, st, rv, rf, rc, `ST_OK, 32'h1234_5678 ^ 32'h9ABC_DEF0, 4'h0);

        // tc2: PING zeros
        send_req(`CMD_PING, 32'h0000_0000, 32'h0000_0000, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2, st, rv, rf, rc, `ST_OK, 32'h0000_0000, 4'h0);

        //---------------------------------------------------------------------
        // tc3: corrupted request byte -> BAD_CHK (payload zeroed)
        wrow_bad(32'hDEAD_BEEF, 32'h0, 8'h0, `MODE_RNE);   // BAD_CHK fails before the
        get_resp(st, rv, rf, rc);                      // cmd is decoded - any cmd shape
        check(3, st, rv, rf, rc, `ST_BAD_CHK, 32'h0000_0000, 4'h0);

        // tc4: unknown cmd 0x08 (valid checksum) -> BAD_CMD, res[7:0]=0x08.
        // (0x08 is intentionally undefined - the link test's BAD_CMD probe.)
        send_req(`CMD_UNDEF, 32'h1111_1111, 32'h2222_2222, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(4, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0008, 4'h0);

        //---------------------------------------------------------------------
        // tc5: a clean PING right after the BAD_CHK -> protocol stayed in sync
        send_req(`CMD_PING, 32'h0F0F_0F0F, 32'hF0F0_F0F0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(5, st, rv, rf, rc, `ST_OK, 32'h0F0F_0F0F ^ 32'hF0F0_F0F0, 4'h0);

        //---------------------------------------------------------------------
        // tc6: 5 random PINGs (host-side model: res = a ^ b)
        for (i = 0; i < 5; i = i + 1) begin
            ra = $random;
            rb = $random;
            send_req(`CMD_PING, ra, rb, 8'h00, `MODE_RNE);
            get_resp(st, rv, rf, rc);
            check(6+i, st, rv, rf, rc, `ST_OK, ra ^ rb, 4'h0);
        end

        //=====================================================================
        // the write path over the wire (ROWS = 8 here).
        //
        // tc7: the RETIRED single-shot - MUL (0x01) must answer BAD_CMD
        // (the row RAM is the only path, so nothing can mask a regression).
        //=====================================================================
        send_req(`CMD_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(7, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0001, 4'h0);

        //---------------------------------------------------------------------
        // tc8-tc10: WROW_MUL #0..#2 - the ACK res = the address written (0, 1,
        // 2), the rows are stored - read back from the device row RAM.
        send_req(`CMD_WROW_MUL, 32'h1111_0001, 32'h2222_0002, `EX_UNDERFLOW, `MODE_RUP);
        get_resp(st, rv, rf, rc);
        check(8, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        check_row(8, 0, 32'h1111_0001, 32'h2222_0002, `EX_UNDERFLOW, `MODE_RUP);
        send_req(`CMD_WROW_MUL, 32'h1111_0002, 32'h2222_0003, `EX_OVERFLOW, `MODE_RDN);
        get_resp(st, rv, rf, rc);
        check(9, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);
        check_row(9, 1, 32'h1111_0002, 32'h2222_0003, `EX_OVERFLOW, `MODE_RDN);
        send_req(`CMD_WROW_MUL, 32'h1111_0003, 32'h2222_0004, `EX_UNDERFLOW | `EX_OVERFLOW, `MODE_RTZ);
        get_resp(st, rv, rf, rc);
        check(10, st, rv, rf, rc, `ST_OK, 32'd2, 4'h0);
        check_row(10, 2, 32'h1111_0003, 32'h2222_0004, `EX_UNDERFLOW | `EX_OVERFLOW, `MODE_RTZ);

        //---------------------------------------------------------------------
        // tc11-tc12: a BAD_CHK WROW_ADD is NOT written (slot 3 still X) and the
        // pointer HOLDS (3); the host re-sends that one row and it lands at
        // the same address.
        wrow_bad(32'h1111_0004, 32'h2222_0005, `EX_INVALID_OP, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(11, st, rv, rf, rc, `ST_BAD_CHK, 32'h0000_0000, 4'h0);
        if (dut.u_replay.row_ram[3] !== {73{1'bx}}) begin
            errors = errors + 1;
            $display("FAIL[tc11]: row_ram[3]=%012x must be untouched (all-X)",
                     dut.u_replay.row_ram[3]);
        end
        if (dut.u_replay.wptr_r !== 3'd3) begin
            errors = errors + 1;
            $display("FAIL[tc11]: write pointer=%0d expected 3 (held)", dut.u_replay.wptr_r);
        end
        send_req(`CMD_WROW_MUL, 32'h1111_0004, 32'h2222_0005, `EX_INVALID_OP, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(12, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);
        check_row(12, 3, 32'h1111_0004, 32'h2222_0005, `EX_INVALID_OP, `MODE_RNE);

        //---------------------------------------------------------------------
        // tc13-tc17: fill the buffer (res = 4..7) and WRAP - the 9th write
        // takes address 0 and overwrites the first row.
        send_req(`CMD_WROW_MUL, 32'h1111_0005, 32'h2222_0006, `EX_UNDERFLOW | `EX_INVALID_OP, `MODE_RUP);
        get_resp(st, rv, rf, rc);
        check(13, st, rv, rf, rc, `ST_OK, 32'd4, 4'h0);
        check_row(13, 4, 32'h1111_0005, 32'h2222_0006, `EX_UNDERFLOW | `EX_INVALID_OP, `MODE_RUP);
        send_req(`CMD_WROW_MUL, 32'h1111_0006, 32'h2222_0007, `EX_OVERFLOW | `EX_INVALID_OP, `MODE_RDN);
        get_resp(st, rv, rf, rc);
        check(14, st, rv, rf, rc, `ST_OK, 32'd5, 4'h0);
        check_row(14, 5, 32'h1111_0006, 32'h2222_0007, `EX_OVERFLOW | `EX_INVALID_OP, `MODE_RDN);
        send_req(`CMD_WROW_MUL, 32'h1111_0007, 32'h2222_0008, `EX_UNDERFLOW | `EX_OVERFLOW | `EX_INVALID_OP, `MODE_RTZ);
        get_resp(st, rv, rf, rc);
        check(15, st, rv, rf, rc, `ST_OK, 32'd6, 4'h0);
        check_row(15, 6, 32'h1111_0007, 32'h2222_0008, `EX_UNDERFLOW | `EX_OVERFLOW | `EX_INVALID_OP, `MODE_RTZ);
        send_req(`CMD_WROW_MUL, 32'h1111_0008, 32'h2222_0009, `EX_INEXACT, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(16, st, rv, rf, rc, `ST_OK, 32'd7, 4'h0);
        check_row(16, 7, 32'h1111_0008, 32'h2222_0009, `EX_INEXACT, `MODE_RNE);
        send_req(`CMD_WROW_MUL, 32'hAAAA_0001, 32'hBBBB_0001, `EX_UNDERFLOW, `MODE_RUP);
        get_resp(st, rv, rf, rc);
        check(17, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        check_row(17, 0, 32'hAAAA_0001, 32'hBBBB_0001, `EX_UNDERFLOW, `MODE_RUP);

        //---------------------------------------------------------------------
        // tc18-tc20: WCLR - the ACK res = the pointer BEFORE the clear, then
        // the pointer <- 0 (the next WROW_MUL takes address 0).
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(18, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);   // pointer was 1
        if (dut.u_replay.wptr_r !== 3'd0) begin
            errors = errors + 1;
            $display("FAIL[tc18]: write pointer=%0d expected 0 after WCLR", dut.u_replay.wptr_r);
        end
        send_req(`CMD_WROW_MUL, 32'hCCCC_0001, 32'hDDDD_0001, `EX_OVERFLOW, `MODE_RDN);
        get_resp(st, rv, rf, rc);
        check(19, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);   // the cleared pointer
        check_row(19, 0, 32'hCCCC_0001, 32'hDDDD_0001, `EX_OVERFLOW, `MODE_RDN);
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(20, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);   // pointer was 1

        //---------------------------------------------------------------------
        // tc21: SNAP - the DUT is idle in the 5a bitstream (inputs tied,
        // never made valid; the no-reset DUTs were converged by replay's
        // post-reset idle-row flush): it must read 0/0.
        // (From 5b it holds the last EXEC result.)
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(21, st, rv, rf, rc, `ST_OK, 32'h0000_0000, 4'h0);

        //=====================================================================
        // Monitoring: the command counter + the 7-seg display it drives.
        //
        // Count so far (OK responses since power-up; BAD_CHK/BAD_CMD do not
        // count): tc1,tc2,tc5 PINGs (3) + tc6 5 PINGs (5) + tc8-tc10,
        // tc12-tc17 WROW_MULs (9; tc11 is the BAD_CHK WROW_ADD) + tc18,tc20 WCLRs (2)
        // + tc19 WROW_MUL (1) + tc21 SNAP (1) = 21.
        //=====================================================================

        //---------------------------------------------------------------------
        // m1: RESET reports the count (21) and clears it -> display 0000.
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1000, st, rv, rf, rc, `ST_OK, 32'd21, 4'h0);
        // display now reads 0000: rightmost digit = '0', leftmost = '0'
        check_digit(1001, 2'd0, 4'h0);
        check_digit(1002, 2'd3, 4'h0);

        //---------------------------------------------------------------------
        // m2: the counter scenario - a PING burst between two WCLRs still
        // counts (WCLR does not touch the counter): WCLR, 3 PINGs, WCLR ->
        // 5 OK responses. The display climbs 0001..0005.
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1003, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);   // WCLR (pointer is 0)
        send_req(`CMD_PING, 32'h1, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1004, st, rv, rf, rc, `ST_OK, 32'h1, 4'h0);
        send_req(`CMD_PING, 32'h2, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1005, st, rv, rf, rc, `ST_OK, 32'h2, 4'h0);
        send_req(`CMD_PING, 32'h3, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1006, st, rv, rf, rc, `ST_OK, 32'h3, 4'h0);
        // display reads 0004: digit0 = '4'
        check_digit(1007, 2'd0, 4'h4);
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1008, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);   // WCLR (pointer is 0)
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1009, st, rv, rf, rc, `ST_OK, 32'd5, 4'h0);   // exactly 5 OKs

        //---------------------------------------------------------------------
        // m3: failed frames do NOT count - a BAD_CHK WROW_ADD and the retired
        // MUL (BAD_CMD), then one PING -> RESET reports exactly 1.
        wrow_bad(32'hEE00_0001, 32'hFF00_0001, `EX_UNDERFLOW | `EX_INEXACT, `MODE_RDN);
        get_resp(st, rv, rf, rc);
        check(1010, st, rv, rf, rc, `ST_BAD_CHK, 32'h0000_0000, 4'h0);
        send_req(`CMD_MUL, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1011, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0001, 4'h0);
        send_req(`CMD_PING, 32'hD4, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1012, st, rv, rf, rc, `ST_OK, 32'hD4, 4'h0);
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1013, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);

        //=====================================================================
        // over the wire: EXEC (the single-shot execute). The DUT
        // bridge in replay.v feeds the rows 1/cycle into the real (netlist)
        // fpu_mul, captures the results 1/cycle (PIPE_STAGES edges behind
        // the feed), and streams them back. The retired-MUL corner sequence
        // gets its new home here: WROW_MUL -> EXEC {r,1} -> R, SNAP -> R,
        // SNAP -> R (the idle-hold contract over the new path).
        //
        // The write pointer is 0 here (m2's WCLRs + m3's held BAD_CHK
        // WROW_ADD), so the WROW_MULs below take addresses 0, 1, 2.
        //=====================================================================

        //---------------------------------------------------------------------
        // x1: WROW_MUL row0 (1.5 x 2.0, RNE) -> the ACK res = the address 0.
        send_req(`CMD_WROW_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2000, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        check_row(2000, 0, 32'h3FC0_0000, 32'h4000_0000, 4'h0, `MODE_RNE);

        //---------------------------------------------------------------------
        // x2: EXEC {0,1} - the response IS the stream: one result frame
        // (3.0 exact) + ONE DONE frame (res = the count = 1).
        send_req(`CMD_EXEC, 32'd0, 32'd1, 8'h0, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2001, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);
        get_resp(st, rv, rf, rc);
        check(2002, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);   // DONE (count = 1)

        //---------------------------------------------------------------------
        // x3: SNAP twice - the DUT is idle but HOLDS the last row's result
        // (the idle-hold contract over the new path, over real framing).
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2003, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2004, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);

        //---------------------------------------------------------------------
        // x4: a multi-row run (count = 2, start = 1) with a DIFFERENT
        // ROUNDING MODE per row: the inexact 0.1 x 0.1 vector, RUP (..F5C)
        // then RDN (..F5B), INEXACT in both -> 2 result frames in order +
        // DONE (res = 2).
        send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, `MODE_RUP);   // row1, RUP
        get_resp(st, rv, rf, rc);
        check(2005, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);
        check_row(2005, 1, 32'h3FB9_9999, 32'h3FB9_9999, 4'h0, `MODE_RUP);
        send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, `MODE_RDN);   // row2, RDN
        get_resp(st, rv, rf, rc);
        check(2006, st, rv, rf, rc, `ST_OK, 32'd2, 4'h0);
        check_row(2006, 2, 32'h3FB9_9999, 32'h3FB9_9999, 4'h0, `MODE_RDN);
        send_req(`CMD_EXEC, 32'd1, 32'd2, 8'h0, `MODE_RNE);                   // EXEC {1,2}
        get_resp(st, rv, rf, rc);
        check(2007, st, rv, rf, rc, `ST_OK, G_10x10_RUP, G_10x10_FLG);
        get_resp(st, rv, rf, rc);
        check(2008, st, rv, rf, rc, `ST_OK, G_10x10_RDN, G_10x10_FLG);
        get_resp(st, rv, rf, rc);
        check(2009, st, rv, rf, rc, `ST_DONE, 32'd2, 4'h0);             // DONE (count = 2)

        //---------------------------------------------------------------------
        // x5: a BAD_CHK EXEC -> a single BAD_CHK frame, nothing streamed;
        // the very next frame is a clean PING (protocol in sync).
        wrow_bad(32'h0, 32'h2, 8'h0, `MODE_RNE);      // the EXEC-shape corrupt frame
        // (wrow_bad hard-codes cmd 0x10 - the checksum fails before the cmd
        // is decoded, so the BAD_CHK path is identical for the EXEC shape;
        // the EXEC-specific reject paths are the range violations below.)
        get_resp(st, rv, rf, rc);
        check(2010, st, rv, rf, rc, `ST_BAD_CHK, 32'h0000_0000, 4'h0);
        send_req(`CMD_PING, 32'hAA, 32'hBB, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2011, st, rv, rf, rc, `ST_OK, 32'hAA ^ 32'hBB, 4'h0);

        //---------------------------------------------------------------------
        // x6: an EXEC range violation (start + count > ROWS = 8) -> a single
        // BAD_CMD frame (res[7:0] = 0x11), nothing streamed; then a clean
        // PING (protocol in sync).
        send_req(`CMD_EXEC, 32'd5, 32'd10, 8'h0, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2012, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0011, 4'h0);
        send_req(`CMD_PING, 32'hAA, 32'hBB, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2013, st, rv, rf, rc, `ST_OK, 32'hAA ^ 32'hBB, 4'h0);

        //---------------------------------------------------------------------
        // x7: the counter over the new path - an EXEC counts ONCE (the
        // stream frames are not requests). Since m3's final RESET the OK
        // count is: x1 WROW_MUL (1) + x2 EXEC (1) + x3 SNAPx2 (2) +
        // x4 WROW_MULx2 (2) + x4 EXEC (1) + x5 PING (1) + x6 PING (1) = 9.
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2014, st, rv, rf, rc, `ST_OK, 32'd9, 4'h0);
        // and the new count: WROW_MUL + EXEC {0,1} + PING -> exactly 3.
        send_req(`CMD_WROW_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2015, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);             // addr 3 (x1 + x4's rows)
        send_req(`CMD_EXEC, 32'd0, 32'd1, 8'h0, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2016, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);
        get_resp(st, rv, rf, rc);
        check(2017, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);
        send_req(`CMD_PING, 32'h77, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2018, st, rv, rf, rc, `ST_OK, 32'h77, 4'h0);
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2019, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);

        //---------------------------------------------------------------------
        // x8: a FULL-DEPTH batch (count = ROWS = 8) over real
        // UART framing: a per-row mode-flip pattern (the inexact 0.1 x 0.1,
        // row k with mode = k mod 4) + EXEC {0,8} -> 8 contiguous results
        // (the RUP rows round one ulp above) + DONE (res = 8). The board
        // runs the same shape at ROWS = 64 in mul-fast.
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);                  // WCLR
        get_resp(st, rv, rf, rc);
        // the pointer is 4 here (x7's WROW_MUL took address 3): the ACK
        // echoes it before the clear
        check(2100, st, rv, rf, rc, `ST_OK, 32'd4, 4'h0);
        for (k = 0; k < 8; k = k + 1) begin
            send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, k[1:0]);
            get_resp(st, rv, rf, rc);
            check(2101 + k, st, rv, rf, rc, `ST_OK, k, 4'h0);
            check_row(2101 + k, k, 32'h3FB9_9999, 32'h3FB9_9999, 4'h0, k[1:0]);
        end
        send_req(`CMD_EXEC, 32'd0, 32'd8, 8'h0, `MODE_RNE);                   // EXEC {0,8}
        for (k = 0; k < 8; k = k + 1) begin
            get_resp(st, rv, rf, rc);
            check(2110 + k, st, rv, rf, rc, `ST_OK,
                  (k[1:0] == 2'd1) ? G_10x10_RUP : G_10x10_RDN, G_10x10_FLG);
        end
        get_resp(st, rv, rf, rc);
        check(2118, st, rv, rf, rc, `ST_DONE, 32'd8, 4'h0);             // DONE (count = 8)

        //=====================================================================
        // over the wire: fpu_add in the loop - the
        // dual-unit build. The rows carry their unit in the command:
        // MUL rows use WROW_MUL (0x12, op field 0, ignored); ADDER rows
        // use WROW_ADD (0x10) with the fpu_add code in byte 9's [7:6]
        // (0 ADD, 1 SUB, 2 MIN, 3 MAX). replay routes each row to its unit
        // (fpu_mul: valid_in; fpu_add: valid_in +
        // operation_in; the idle unit HOLDS), the capture mux stores the
        // owning unit's
        // result, and SNAP tracks the last-used unit.
        //
        // State entering here: the write pointer is 0 (x8's WCLR + 8 WROW_MULs
        // wrapped mod 8); the counter has x8's WCLR + 8 WROW_MULs + EXEC = 10
        // OK responses since x7's RESET.
        //
        // Goldens (ref_model.compute, test/ref_model.py):
        //   SUB 1.5-2.0      = -0.5         0xBF000000 flg 0
        //   ADD 1.1+2.2 RNE  TIE, inexact   0x40533334 flg 8 (RDN/RTZ: 0x40533333)
        //   MIN 1.5,-2.0     = -2.0         0xC0000000 flg 0
        //   MAX -1.5,2.0     =  2.0         0x40000000 flg 0
        //   (MUL: G_15x2, G_10x10_RUP/RDN/FLG as above)
        //=====================================================================

        //---------------------------------------------------------------------
        // a1: WCLR + a SUB row (op = 1, WROW_ADD) + EXEC {0,1} + SNAP x2 - the
        // 5b single-shot contract (idle-hold) over the new path, on the
        // ADDER: the result comes from fpu_add (routed by the row's unit
        // bit), and SNAP must hold the ADDER's result (the bridge's mux
        // picks the last-used unit). op = 1 is the native SUB code; ADD
        // rows carry op = 0 - the SAME value a MUL row (cmd 0x12) sends,
        // so the command (not the op field) selects the unit.
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);                  // WCLR
        get_resp(st, rv, rf, rc);
        check(3000, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);             // pointer was 0
        send_req_op(`CMD_WROW_ADD, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE, `OP_SUB); // SUB 1.5-2.0
        get_resp(st, rv, rf, rc);
        check(3001, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);             // ACK addr 0
        check_row_op(3001, 0, 32'h3FC0_0000, 32'h4000_0000, 4'h0, `MODE_RNE, `OP_SUB);
        send_req(`CMD_EXEC, 32'd0, 32'd1, 8'h0, `MODE_RNE);                   // EXEC {0,1}
        get_resp(st, rv, rf, rc);
        check(3002, st, rv, rf, rc, `ST_OK, 32'hBF00_0000, 4'h0);     // -0.5 (the ADDER's)
        get_resp(st, rv, rf, rc);
        check(3003, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);             // DONE (count = 1)
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(3004, st, rv, rf, rc, `ST_OK, 32'hBF00_0000, 4'h0);     // SNAP (adder holds)
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(3005, st, rv, rf, rc, `ST_OK, 32'hBF00_0000, 4'h0);     // SNAP (still)

        //---------------------------------------------------------------------
        // a2: SNAP tracks the LAST-USED UNIT across switches: a MUL row
        // after the ADD row -> SNAP returns the MUL result (the mux must
        // pick fpu_mul now, even though the adder still holds its own);
        // then an ADD row -> SNAP returns the ADDER result again.
        send_req(`CMD_WROW_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE); // MUL 1.5x2.0
        get_resp(st, rv, rf, rc);
        check(3010, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);             // ACK addr 1
        send_req(`CMD_EXEC, 32'd1, 32'd1, 8'h0, `MODE_RNE);                   // EXEC {1,1}
        get_resp(st, rv, rf, rc);
        check(3011, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);            // the MUL's 3.0
        get_resp(st, rv, rf, rc);
        check(3012, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);             // DONE
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(3013, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);            // SNAP -> MUL (switched)
        send_req_op(`CMD_WROW_ADD, 32'h3F8CCCCD, 32'h400CCCCD, 8'h0, `MODE_RNE, `OP_ADD); // ADD 1.1+2.2
        get_resp(st, rv, rf, rc);
        check(3014, st, rv, rf, rc, `ST_OK, 32'd2, 4'h0);             // ACK addr 2
        check_row_op(3014, 2, 32'h3F8CCCCD, 32'h400CCCCD, 4'h0, `MODE_RNE, `OP_ADD); // row RAM intact?
        send_req(`CMD_EXEC, 32'd2, 32'd1, 8'h0, `MODE_RNE);                   // EXEC {2,1}
        get_resp(st, rv, rf, rc);
        check(3015, st, rv, rf, rc, `ST_OK, 32'h4053_3334, `EX_INEXACT);     // inexact ADD (tie, RNE->up)
        get_resp(st, rv, rf, rc);
        check(3016, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);             // DONE
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(3017, st, rv, rf, rc, `ST_OK, 32'h4053_3334, `EX_INEXACT);     // SNAP -> ADDER (back)

        //---------------------------------------------------------------------
        // a3: a MIXED-OP FULL-DEPTH batch (count = ROWS = 8): the shared
        // row RAM holds MUL + ADD/MIN/MAX rows side by side; one EXEC
        // streams all 8 results in feed order (each from its unit) + ONE
        // DONE. Per-row mode still applies (the MUL rows use RUP/RDN).
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);                  // WCLR
        get_resp(st, rv, rf, rc);
        check(3020, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);             // pointer was 3
        send_req(`CMD_WROW_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE); // 0: MUL 1.5x2.0
        get_resp(st, rv, rf, rc);
        check(3021, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        check_row(3021, 0, 32'h3FC0_0000, 32'h4000_0000, 4'h0, `MODE_RNE); // MUL-row word
        send_req_op(`CMD_WROW_ADD, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE, `OP_ADD); // 1: ADD 1.5+2.0
        get_resp(st, rv, rf, rc);
        check(3022, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, `MODE_RUP); // 2: MUL inexact RUP
        get_resp(st, rv, rf, rc);
        check(3023, st, rv, rf, rc, `ST_OK, 32'd2, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3FC0_0000, 32'hC000_0000, 8'h0, `MODE_RNE, `OP_MIN); // 3: MIN 1.5,-2.0
        get_resp(st, rv, rf, rc);
        check(3024, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, `MODE_RDN); // 4: MUL inexact RDN
        get_resp(st, rv, rf, rc);
        check(3025, st, rv, rf, rc, `ST_OK, 32'd4, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'hBFC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE, `OP_MAX); // 5: MAX -1.5,2.0
        get_resp(st, rv, rf, rc);
        check(3026, st, rv, rf, rc, `ST_OK, 32'd5, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3F8CCCCD, 32'h400CCCCD, 8'h0, `MODE_RNE, `OP_ADD); // 6: ADD 1.1+2.2
        get_resp(st, rv, rf, rc);
        check(3027, st, rv, rf, rc, `ST_OK, 32'd6, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE); // 7: MUL 1.5x2.0
        get_resp(st, rv, rf, rc);
        check(3028, st, rv, rf, rc, `ST_OK, 32'd7, 4'h0);
        send_req(`CMD_EXEC, 32'd0, 32'd8, 8'h0, `MODE_RNE);                   // EXEC {0,8}
        get_resp(st, rv, rf, rc);
        check(3030, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);            // 0: MUL 3.0
        get_resp(st, rv, rf, rc);
        check(3031, st, rv, rf, rc, `ST_OK, 32'h4060_0000, 4'h0);     // 1: ADD 3.5
        get_resp(st, rv, rf, rc);
        check(3032, st, rv, rf, rc, `ST_OK, G_10x10_RUP, G_10x10_FLG);// 2: MUL inexact RUP
        get_resp(st, rv, rf, rc);
        check(3033, st, rv, rf, rc, `ST_OK, 32'hC000_0000, 4'h0);     // 3: MIN -2.0
        get_resp(st, rv, rf, rc);
        check(3034, st, rv, rf, rc, `ST_OK, G_10x10_RDN, G_10x10_FLG);// 4: MUL inexact RDN
        get_resp(st, rv, rf, rc);
        check(3035, st, rv, rf, rc, `ST_OK, 32'h4000_0000, 4'h0);     // 5: MAX 2.0
        get_resp(st, rv, rf, rc);
        check(3036, st, rv, rf, rc, `ST_OK, 32'h4053_3334, `EX_INEXACT);     // 6: ADD inexact (tie)
        get_resp(st, rv, rf, rc);
        check(3037, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);            // 7: MUL 3.0
        get_resp(st, rv, rf, rc);
        check(3038, st, rv, rf, rc, `ST_DONE, 32'd8, 4'h0);             // DONE (count = 8)

        //---------------------------------------------------------------------
        // a4: the counter over the 6a path - an EXEC counts ONCE, the
        // stream frames do not. Since x7's RESET: x8 = WCLR + 8 WROW_MULs +
        // EXEC = 10; a1 = WCLR + WROW_ADD + EXEC + SNAP x2 = 5;
        // a2 = (WROW_MUL + EXEC + SNAP) + (WROW_ADD + EXEC + SNAP) = 6;
        // a3 = WCLR + 8 rows (4 WROW_MUL + 4 WROW_ADD) + EXEC = 10
        // -> 31.
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(3040, st, rv, rf, rc, `ST_OK, 32'd31, 4'h0);

        if (dbad != 0) begin
            errors = errors + 1;
            $display("FAIL: %0d DUT TX bytes with framing errors", dbad);
        end

        if (errors == 0)
            $display("PASS: tb_hw_top (binary link over UART: PING/BAD_CHK/BAD_CMD/re-sync + retired MUL + WROW_ADD/WROW_MUL/WCLR pointer & wrap + BAD_CHK hold/retry + SNAP 0/0 + EXEC single-shot (idle-hold, per-row modes, reject paths, counter-once) + 5c full-depth EXEC batch (count = ROWS, per-row modes) + 6a fpu_add in the loop (ADD/MIN/MAX op routing, SNAP last-unit switch, mixed-op full-depth batch, counter-once) + cmd counter/RESET + 7-seg display)");
        else
            $display("FAIL: tb_hw_top (%0d errors)", errors);
        $finish;
    end

    // watchdog (the run is ~5 ms of sim time at the default SIM_BAUD,
    // ~230 ms at SIM_BAUD=115200; both are far inside the limit)
    initial begin
        #500_000_000_000;
        $display("FAIL: tb_hw_top watchdog timeout");
        $finish;
    end

endmodule
