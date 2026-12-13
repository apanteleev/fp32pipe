// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// tb_link - unit test for the binary link protocol + the write
// path + the EXEC (PROTOCOL.md).
//
// Drives link.v at the byte interface (no UART), with the REAL replay.v
// attached exactly as hw_top wires it - a small ROWS = 8 buffer, so the
// pointer wrap is exercised cheaply - and the REAL fpu_mul DUT (netlist
// multiplier, the harness convention), driven by replay.v's DUT bridge.
// A byte source asserts byte_v/byte_d one cycle per frame; a byte sink
// captures tx_data on each tx_start. tx_busy is held LOW (the real uart_tx
// holds it HIGH for a full frame; the protocol logic is the same either
// way).
//
// Covers:
//  - PING: res = a ^ b (checksum + LE words + flg, host-side model);
//  - a deliberately corrupted request byte -> BAD_CHK (payload zeroed);
//  - unknown / retired cmds -> BAD_CMD: 0x01 (MUL, retired in 5a), 0x03,
//    0x08 (intentionally undefined); an EXEC range violation (count = 0)
//    -> a single BAD_CMD frame, nothing streamed;
//  - a clean PING right after a BAD_CHK -> the protocol stayed in sync;
//  - random PINGs back-to-back;
//  - SNAP: 0/0 before any EXEC (the DUTs have no reset; replay's
//    post-reset idle-row flush converges their pipelines to 0/0; the DUT
//    is idle until an EXEC);
//  - WROW_ADD / WROW_MUL: the row is stored in replay.v's RAM (read back hierarchically),
//    the ACK res = the address written (0..N-1), the pointer advances and
//    wraps mod ROWS (ROWS = 8 here);
//  - a BAD_CHK WROW_ADD: NOT written (the RAM slot is still all-X), the
//    pointer HOLDS, and the re-sent row lands at the same address
//    (per-row retry, zero cross-frame state);
//  - WCLR: res = the pointer BEFORE the clear, then the pointer <- 0;
//  - the command counter: WROW_ADD/WROW_MUL/WCLR count, BAD_CHK/BAD_CMD do not, and a
//    PING burst between two WCLRs still counts (WCLR does not touch the
//    counter, see PROTOCOL.md); RESET reports + clears;
//  - EXEC: WROW_ADD / WROW_MUL -> EXEC {r,1} -> R, SNAP -> R, SNAP -> R (the
//    idle-hold contract over the new path); multi-row runs (start index +
//    count, 1/cycle feed, per-row mode - incl. the inexact 0.1 x 0.1
//    vector in all four rounding modes); the capture timing (fr_valid
//    exactly PIPE_STAGES + 2 + count cycles after the exec decode); a
//    BAD_CHK EXEC (single frame, no stream); the range violations
//    (count = 0, start + count > ROWS, ex != 0); the defensive BUSY for a
//    request that completes mid-stream (served after the DONE frame); and
//    the counter: an EXEC counts ONCE (the stream frames do not).
//
// The end-to-end test (tb_hw_top, real framing over UART + the full hw_top)
// is the authoritative check of the same contract.
//
// Run: from hw/  make sim
//=============================================================================

module tb_link;

    localparam ROWS = 8;        // a small buffer: the wrap is exercised cheaply

    // EXEC goldens (ref_model.fmul, test/ref_model.py): 0.1 x 0.1 is
    // inexact - RUP rounds up (..F5C), RNE/RDN/RTZ round down (..F5B);
    // INEXACT (bit 3) is set in all four. The others are exact products.
    localparam [31:0] G_15x2  = 32'h40400000;  // 1.5 x 2.0  =  3.0
    localparam [31:0] G_2x2   = 32'h40800000;  // 2.0 x 2.0  =  4.0
    localparam [31:0] G_half4 = 32'h40000000;  // 0.5 x 4.0  =  2.0
    localparam [31:0] G_10x10_RNE = 32'h40068F5B;
    localparam [31:0] G_10x10_RUP = 32'h40068F5C;
    localparam [31:0] G_10x10_RDN = 32'h40068F5B;
    localparam [31:0] G_10x10_RTZ = 32'h40068F5B;
    localparam [3:0]  G_10x10_FLG = 4'h8;      // INEXACT

    // the 64-row slice of test/out/mul_in.hex (16 rows per
    // rounding mode: vec 0-15 RNE, 64-79 RUP, 128-143 RDN, 192-207 RTZ)
    // with the expected {res[31:0], flg[3:0]} from test/out/mul_exp.hex.
    // The same slice the board's mul-fast loads as ONE 64-row batch; the
    // sim (ROWS = 8) loads and EXECs it as eight full-depth batches of 8.
    // (All ex = 0; the mode is the discriminator: the RUP rows round up
    // one ulp where the other three modes agree, e.g. row 1: ..002 vs
    // row 17: ..003.)
    reg  [71:0] sl_row [0:63];
    reg  [35:0] sl_exp [0:63];
    initial begin
    sl_row[ 0] = 72'h3F800002_3F800000_00;  sl_exp[ 0] = 36'h3F800002_0;  // vec 0 (mode 0)
    sl_row[ 1] = 72'h3F800002_3F840000_00;  sl_exp[ 1] = 36'h3F840002_8;  // vec 1 (mode 0)
    sl_row[ 2] = 72'h3F800002_3F880000_00;  sl_exp[ 2] = 36'h3F880002_8;  // vec 2 (mode 0)
    sl_row[ 3] = 72'h3F800002_3F8C0000_00;  sl_exp[ 3] = 36'h3F8C0002_8;  // vec 3 (mode 0)
    sl_row[ 4] = 72'h3F800002_3F900000_00;  sl_exp[ 4] = 36'h3F900002_8;  // vec 4 (mode 0)
    sl_row[ 5] = 72'h3F800002_3F940000_00;  sl_exp[ 5] = 36'h3F940002_8;  // vec 5 (mode 0)
    sl_row[ 6] = 72'h3F800002_3F980000_00;  sl_exp[ 6] = 36'h3F980002_8;  // vec 6 (mode 0)
    sl_row[ 7] = 72'h3F800002_3F9C0000_00;  sl_exp[ 7] = 36'h3F9C0002_8;  // vec 7 (mode 0)
    sl_row[ 8] = 72'h3F800002_3FA00000_00;  sl_exp[ 8] = 36'h3FA00002_8;  // vec 8 (mode 0)
    sl_row[ 9] = 72'h3F800002_3FA40000_00;  sl_exp[ 9] = 36'h3FA40003_8;  // vec 9 (mode 0)
    sl_row[10] = 72'h3F800002_3FA80000_00;  sl_exp[10] = 36'h3FA80003_8;  // vec 10 (mode 0)
    sl_row[11] = 72'h3F800002_3FAC0000_00;  sl_exp[11] = 36'h3FAC0003_8;  // vec 11 (mode 0)
    sl_row[12] = 72'h3F800002_3FB00000_00;  sl_exp[12] = 36'h3FB00003_8;  // vec 12 (mode 0)
    sl_row[13] = 72'h3F800002_3FB40000_00;  sl_exp[13] = 36'h3FB40003_8;  // vec 13 (mode 0)
    sl_row[14] = 72'h3F800002_3FB80000_00;  sl_exp[14] = 36'h3FB80003_8;  // vec 14 (mode 0)
    sl_row[15] = 72'h3F800002_3FBC0000_00;  sl_exp[15] = 36'h3FBC0003_8;  // vec 15 (mode 0)
    sl_row[16] = 72'h3F800002_3F800000_10;  sl_exp[16] = 36'h3F800002_0;  // vec 64 (mode 1)
    sl_row[17] = 72'h3F800002_3F840000_10;  sl_exp[17] = 36'h3F840003_8;  // vec 65 (mode 1)
    sl_row[18] = 72'h3F800002_3F880000_10;  sl_exp[18] = 36'h3F880003_8;  // vec 66 (mode 1)
    sl_row[19] = 72'h3F800002_3F8C0000_10;  sl_exp[19] = 36'h3F8C0003_8;  // vec 67 (mode 1)
    sl_row[20] = 72'h3F800002_3F900000_10;  sl_exp[20] = 36'h3F900003_8;  // vec 68 (mode 1)
    sl_row[21] = 72'h3F800002_3F940000_10;  sl_exp[21] = 36'h3F940003_8;  // vec 69 (mode 1)
    sl_row[22] = 72'h3F800002_3F980000_10;  sl_exp[22] = 36'h3F980003_8;  // vec 70 (mode 1)
    sl_row[23] = 72'h3F800002_3F9C0000_10;  sl_exp[23] = 36'h3F9C0003_8;  // vec 71 (mode 1)
    sl_row[24] = 72'h3F800002_3FA00000_10;  sl_exp[24] = 36'h3FA00003_8;  // vec 72 (mode 1)
    sl_row[25] = 72'h3F800002_3FA40000_10;  sl_exp[25] = 36'h3FA40003_8;  // vec 73 (mode 1)
    sl_row[26] = 72'h3F800002_3FA80000_10;  sl_exp[26] = 36'h3FA80003_8;  // vec 74 (mode 1)
    sl_row[27] = 72'h3F800002_3FAC0000_10;  sl_exp[27] = 36'h3FAC0003_8;  // vec 75 (mode 1)
    sl_row[28] = 72'h3F800002_3FB00000_10;  sl_exp[28] = 36'h3FB00003_8;  // vec 76 (mode 1)
    sl_row[29] = 72'h3F800002_3FB40000_10;  sl_exp[29] = 36'h3FB40003_8;  // vec 77 (mode 1)
    sl_row[30] = 72'h3F800002_3FB80000_10;  sl_exp[30] = 36'h3FB80003_8;  // vec 78 (mode 1)
    sl_row[31] = 72'h3F800002_3FBC0000_10;  sl_exp[31] = 36'h3FBC0003_8;  // vec 79 (mode 1)
    sl_row[32] = 72'h3F800002_3F800000_20;  sl_exp[32] = 36'h3F800002_0;  // vec 128 (mode 2)
    sl_row[33] = 72'h3F800002_3F840000_20;  sl_exp[33] = 36'h3F840002_8;  // vec 129 (mode 2)
    sl_row[34] = 72'h3F800002_3F880000_20;  sl_exp[34] = 36'h3F880002_8;  // vec 130 (mode 2)
    sl_row[35] = 72'h3F800002_3F8C0000_20;  sl_exp[35] = 36'h3F8C0002_8;  // vec 131 (mode 2)
    sl_row[36] = 72'h3F800002_3F900000_20;  sl_exp[36] = 36'h3F900002_8;  // vec 132 (mode 2)
    sl_row[37] = 72'h3F800002_3F940000_20;  sl_exp[37] = 36'h3F940002_8;  // vec 133 (mode 2)
    sl_row[38] = 72'h3F800002_3F980000_20;  sl_exp[38] = 36'h3F980002_8;  // vec 134 (mode 2)
    sl_row[39] = 72'h3F800002_3F9C0000_20;  sl_exp[39] = 36'h3F9C0002_8;  // vec 135 (mode 2)
    sl_row[40] = 72'h3F800002_3FA00000_20;  sl_exp[40] = 36'h3FA00002_8;  // vec 136 (mode 2)
    sl_row[41] = 72'h3F800002_3FA40000_20;  sl_exp[41] = 36'h3FA40002_8;  // vec 137 (mode 2)
    sl_row[42] = 72'h3F800002_3FA80000_20;  sl_exp[42] = 36'h3FA80002_8;  // vec 138 (mode 2)
    sl_row[43] = 72'h3F800002_3FAC0000_20;  sl_exp[43] = 36'h3FAC0002_8;  // vec 139 (mode 2)
    sl_row[44] = 72'h3F800002_3FB00000_20;  sl_exp[44] = 36'h3FB00002_8;  // vec 140 (mode 2)
    sl_row[45] = 72'h3F800002_3FB40000_20;  sl_exp[45] = 36'h3FB40002_8;  // vec 141 (mode 2)
    sl_row[46] = 72'h3F800002_3FB80000_20;  sl_exp[46] = 36'h3FB80002_8;  // vec 142 (mode 2)
    sl_row[47] = 72'h3F800002_3FBC0000_20;  sl_exp[47] = 36'h3FBC0002_8;  // vec 143 (mode 2)
    sl_row[48] = 72'h3F800002_3F800000_30;  sl_exp[48] = 36'h3F800002_0;  // vec 192 (mode 3)
    sl_row[49] = 72'h3F800002_3F840000_30;  sl_exp[49] = 36'h3F840002_8;  // vec 193 (mode 3)
    sl_row[50] = 72'h3F800002_3F880000_30;  sl_exp[50] = 36'h3F880002_8;  // vec 194 (mode 3)
    sl_row[51] = 72'h3F800002_3F8C0000_30;  sl_exp[51] = 36'h3F8C0002_8;  // vec 195 (mode 3)
    sl_row[52] = 72'h3F800002_3F900000_30;  sl_exp[52] = 36'h3F900002_8;  // vec 196 (mode 3)
    sl_row[53] = 72'h3F800002_3F940000_30;  sl_exp[53] = 36'h3F940002_8;  // vec 197 (mode 3)
    sl_row[54] = 72'h3F800002_3F980000_30;  sl_exp[54] = 36'h3F980002_8;  // vec 198 (mode 3)
    sl_row[55] = 72'h3F800002_3F9C0000_30;  sl_exp[55] = 36'h3F9C0002_8;  // vec 199 (mode 3)
    sl_row[56] = 72'h3F800002_3FA00000_30;  sl_exp[56] = 36'h3FA00002_8;  // vec 200 (mode 3)
    sl_row[57] = 72'h3F800002_3FA40000_30;  sl_exp[57] = 36'h3FA40002_8;  // vec 201 (mode 3)
    sl_row[58] = 72'h3F800002_3FA80000_30;  sl_exp[58] = 36'h3FA80002_8;  // vec 202 (mode 3)
    sl_row[59] = 72'h3F800002_3FAC0000_30;  sl_exp[59] = 36'h3FAC0002_8;  // vec 203 (mode 3)
    sl_row[60] = 72'h3F800002_3FB00000_30;  sl_exp[60] = 36'h3FB00002_8;  // vec 204 (mode 3)
    sl_row[61] = 72'h3F800002_3FB40000_30;  sl_exp[61] = 36'h3FB40002_8;  // vec 205 (mode 3)
    sl_row[62] = 72'h3F800002_3FB80000_30;  sl_exp[62] = 36'h3FB80002_8;  // vec 206 (mode 3)
    sl_row[63] = 72'h3F800002_3FBC0000_30;  sl_exp[63] = 36'h3FBC0002_8;  // vec 207 (mode 3)
    end

    reg        clk, reset;
    // source -> link
    reg        byte_v;
    reg  [7:0] byte_d;
    // link -> sink
    wire       tx_start;
    wire [7:0] tx_data;
    reg        tx_busy;     // TB-driven (no real uart_tx here)
    // link <-> replay: the write path + the EXEC run (wired as in hw_top)
    wire        wr_valid;
    wire [72:0] wr_row;
    wire        ptr_clr;
    wire [7:0]  wptr;
    wire        exec_start;
    wire [7:0]  exec_idx;
    wire [8:0]  exec_cnt;
    wire        fr_valid;
    wire [7:0]  fr_status;
    wire [31:0] fr_res;
    wire [3:0]  fr_flg;
    wire        fr_last;
    wire        fr_take;
    // link <-> DUTs (the dual-unit build): the REAL fpu_mul +
    // fpu_add, both driven by replay's DUT bridge (per-row op routing);
    // the link reads the bridge's muxed SNAP readout (d_res/d_flg).
    wire        m_en;
    wire [31:0] m_a, m_b;
    wire [3:0]  m_ex;
    wire [1:0]  m_mode;
    wire [31:0] m_res_dut;   // fpu_mul's raw outputs (the pad stage follows)
    wire [3:0]  m_flg_dut;
    reg  [31:0] m_res;       // the pad stage's outputs (declared here, used by u_replay)
    reg  [3:0]  m_flg;
    wire        a_v;
    wire [1:0]  a_op;
    wire [31:0] a_a, a_b;
    wire [3:0]  a_ex;
    wire [1:0]  a_mode;
    wire [31:0] a_res;
    wire [3:0]  a_flg;
    wire [31:0] d_res;      // the bridge's SNAP readout (muxed, last unit)
    wire [3:0]  d_flg;
    // link -> display
    wire [15:0] cmd_cnt;

    link #(.ROWS(ROWS)) u_link (
        .clk      (clk),
        .reset    (reset),
        .byte_v   (byte_v),
        .byte_d   (byte_d),
        .tx_start (tx_start),
        .tx_data  (tx_data),
        .tx_busy  (tx_busy),
        .dut_res  (d_res),
        .dut_flg  (d_flg),
        .wr_valid (wr_valid),
        .wr_row   (wr_row),
        .ptr_clr  (ptr_clr),
        .wptr     (wptr),
        .exec_start (exec_start),
        .exec_idx   (exec_idx),
        .exec_cnt   (exec_cnt),
        .fr_valid   (fr_valid),
        .fr_status  (fr_status),
        .fr_res     (fr_res),
        .fr_flg     (fr_flg),
        .fr_last    (fr_last),
        .fr_take    (fr_take),
        .cmd_cnt  (cmd_cnt)
    );

    replay #(.ROWS(ROWS)) u_replay (
        .clk      (clk),
        .reset    (reset),
        .wr_valid (wr_valid),
        .wr_row   (wr_row),
        .ptr_clr  (ptr_clr),
        .wptr     (wptr),
        .exec_start (exec_start),
        .exec_idx   (exec_idx),
        .exec_cnt   (exec_cnt),
        .fr_valid   (fr_valid),
        .fr_take    (fr_take),
        .fr_status  (fr_status),
        .fr_res     (fr_res),
        .fr_flg     (fr_flg),
        .fr_last    (fr_last),
        .mul_en     (m_en),
        .mul_a      (m_a),
        .mul_b      (m_b),
        .mul_ex     (m_ex),
        .mul_mode   (m_mode),
        .mul_res    (m_res),
        .mul_flg    (m_flg),
        .add_valid  (a_v),
        .add_op     (a_op),
        .add_a      (a_a),
        .add_b      (a_b),
        .add_ex     (a_ex),
        .add_mode   (a_mode),
        .add_res    (a_res),
        .add_flg    (a_flg),
        .dut_res    (d_res),
        .dut_flg    (d_flg)
    );

    fpu_mul u_mul (
        .clk            (clk),
        .valid_in       (m_en),
        .op1_in         (m_a),
        .op2_in         (m_b),
        .exceptions_in  (m_ex),
        .rounding_mode  (m_mode),
        .res_out        (m_res_dut),
        .exceptions_out (m_flg_dut)
    );

    // The same pad stage as in hw_top (which this TB bypasses): fpu_mul is
    // 6 stages, so even the flight out to replay's shared 7-edge contract.
    always @(posedge clk)
    begin
        m_res <= m_res_dut;
        m_flg <= m_flg_dut;
    end

    fpu_add u_add (
        .clk            (clk),
        .valid_in       (a_v),
        .operation_in   (a_op),
        .op1_in         (a_a),
        .op2_in         (a_b),
        .exceptions_in  (a_ex),
        .rounding_mode  (a_mode),
        .res_out        (a_res),
        .exceptions_out (a_flg)
    );

    always #5 clk = ~clk;     // 10 ns period

    //=========================================================================
    // byte sink: capture the byte on every tx_start (a 1-cycle pulse)
    //=========================================================================
    reg  [7:0] rbuf [0:4095];    // the full suite streams ~1900 bytes; keep headroom
    integer    rcount;
    always @(posedge clk)
        if (tx_start) begin
            rbuf[rcount] <= tx_data;
            rcount <= rcount + 1;
        end

    //=========================================================================
    // EXEC capture-timing monitor: fr_valid first goes high
    // exactly 1 (feed latch) + PIPE_STAGES (the flight) + 1 (capture
    // store) + count cycles after the exec decode cycle. The monitor
    // records both cycle indices race-free (NBA cycle counter, sampled in
    // the active region before the edge's register updates).
    //=========================================================================
    integer   cyc = 0;
    always @(posedge clk)
        cyc <= cyc + 1;

    reg       t_arm;         // 1 cycle: clear the latches
    reg       exec_seen;
    integer   exec_cyc;
    reg       fv_seen;
    integer   fv_cyc;
    always @(posedge clk)
        if (t_arm) begin
            exec_seen <= 1'b0;
            fv_seen   <= 1'b0;
        end
        else begin
            if (u_link.exec_go && !exec_seen) begin
                exec_seen <= 1'b1;
                exec_cyc  <= cyc;
            end
            if (fr_valid && !fv_seen) begin
                fv_seen   <= 1'b1;
                fv_cyc    <= cyc;
            end
        end

    //--- shared state (declared before the tasks that use it) ------------------
    integer    errors;
    integer    i, j, k;
    reg  [7:0]  st;
    reg  [31:0] rv;
    reg  [3:0]  rf;
    reg  [7:0]  rc;
    reg  [31:0] ra2, rb2;    // random operands

    //=========================================================================
    // byte source: assert one byte for exactly one posedge
    //=========================================================================
    task push(input [7:0] b);
        begin
            @(negedge clk);
            byte_v = 1'b1;
            byte_d = b;
            @(negedge clk);
            byte_v = 1'b0;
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
            push(cmd);
            push(a[7:0]); push(a[15:8]); push(a[23:16]); push(a[31:24]);
            push(b[7:0]); push(b[15:8]); push(b[23:16]); push(b[31:24]);
            push(byte9);
            push(chk);
        end
    endtask

    // Send an 11-byte request with one payload byte corrupted (-> BAD_CHK:
    // a WROW_ADD is not written and the pointer holds; any other cmd is a
    // single BAD_CHK frame, nothing streamed).
    task req_bad(input [7:0] cmd, input [31:0] a, input [31:0] b,
                 input [7:0] ex, input [1:0] mode);
        reg [7:0] byte9;
        reg [7:0] chk;
        reg [7:0] f [0:10];
        integer   k;
        begin
            byte9 = {2'b00, mode, ex[3:0]};
            chk = cmd + a[7:0] + a[15:8] + a[23:16] + a[31:24]
                + b[7:0] + b[15:8] + b[23:16] + b[31:24] + byte9;
            f[0]=cmd;
            f[1]=a[7:0]; f[2]=a[15:8]; f[3]=a[23:16]; f[4]=a[31:24];
            f[5]=b[7:0]; f[6]=b[15:8]; f[7]=b[23:16]; f[8]=b[31:24];
            f[9]=byte9; f[10]=chk;
            f[3] = f[3] ^ 8'hFF;                          // corrupt one payload byte
            for (k = 0; k < 11; k = k + 1) push(f[k]);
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

    // the same request shape with the op bits (byte9 = {op, mode,
    // ex}): an ADDER row (cmd 0x10) with op = the fpu_add code
    // (0 ADD, 1 SUB, 2 MIN, 3 MAX) - the tasks above send op = 0 (MUL
    // rows use cmd 0x12; the other commands ignore byte9).
    task send_req_op(input [7:0] cmd, input [31:0] a, input [31:0] b,
                     input [7:0] ex, input [1:0] mode, input [1:0] op);
        reg [7:0] byte9;
        reg [7:0] chk;
        begin
            byte9 = {op, mode, ex[3:0]};   // [7:6]=op, [5:4]=mode, [3:0]=ex
            chk = cmd + a[7:0] + a[15:8] + a[23:16] + a[31:24]
                + b[7:0] + b[15:8] + b[23:16] + b[31:24] + byte9;
            push(cmd);
            push(a[7:0]); push(a[15:8]); push(a[23:16]); push(a[31:24]);
            push(b[7:0]); push(b[15:8]); push(b[23:16]); push(b[31:24]);
            push(byte9);
            push(chk);
        end
    endtask

    // The 73-bit row word for an adder row: is_mul=0 . a . b .
    // byte9{op, mode, ex}.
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

    // Wait until rcount reaches `target` (with a watchdog).
    task wait_bytes(input integer target);
        integer t;
        begin
            t = 0;
            while (rcount < target && t < 200_000) begin
                @(posedge clk);
                t = t + 1;
            end
        end
    endtask

    // Read the NEXT 7-byte response (in send order - the host's own read
    // pointer, independent of the sink's capture counter: the device may
    // already have streamed ahead when the host calls, e.g. an EXEC's
    // stream while the host is still sending the following request).
    integer hcount;          // the host's read position in rbuf
    task get_resp(output [7:0] status, output [31:0] res, output [3:0] flg, output [7:0] chk);
        integer base;
        begin
            base = hcount;
            wait_bytes(base + 7);
            if (rcount < base + 7) begin
                $display("FAIL: timeout, only %0d of 7 response bytes", rcount - base);
                errors = errors + 1;
                status = 8'hFF; res = 32'h0; flg = 4'h0; chk = 8'hFF;
            end
            else begin
                status = rbuf[base];
                res    = {rbuf[base+4], rbuf[base+3], rbuf[base+2], rbuf[base+1]};
                flg    = rbuf[base+5][3:0];
                chk    = rbuf[base+6];
            end
            hcount = base + 7;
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

    initial begin
        clk = 0; reset = 1;
        byte_v = 0; byte_d = 0; tx_busy = 0;
        rcount = 0; hcount = 0; errors = 0;
        t_arm = 0; exec_seen = 0; fv_seen = 0; exec_cyc = 0; fv_cyc = 0;

        // reset held: no TX activity, no capture
        #100;
        if (tx_start !== 1'b0) begin errors = errors + 1; $display("FAIL: tx_start active in reset"); end

        reset = 0;
        #20;

        //---------------------------------------------------------------------
        // t1: PING basic - res = a ^ b, flg = 0, status OK
        send_req(`CMD_PING, 32'h1234_5678, 32'h9ABC_DEF0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(1, st, rv, rf, rc, `ST_OK, 32'h1234_5678 ^ 32'h9ABC_DEF0, 4'h0);

        // t2: PING zeros
        send_req(`CMD_PING, 32'h0000_0000, 32'h0000_0000, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(2, st, rv, rf, rc, `ST_OK, 32'h0000_0000, 4'h0);

        //---------------------------------------------------------------------
        // t3: corrupted request byte -> BAD_CHK (payload zeroed)
        req_bad(`CMD_WROW_ADD, 32'hDEAD_BEEF, 32'h0, 8'h0, `MODE_RNE);
        // (the corrupt helper corrupts one payload byte; the checksum fails
        // before the cmd is decoded - covered again in the write-path / EXEC
        // sections with the row-write (WROW_ADD/WROW_MUL) and EXEC shapes.)
        get_resp(st, rv, rf, rc);
        check(3, st, rv, rf, rc, `ST_BAD_CHK, 32'h0000_0000, 4'h0);

        // t4: unknown cmd 0x08 (valid checksum) -> BAD_CMD, res[7:0]=0x08
        // (0x08 is intentionally undefined - the link test's BAD_CMD probe).
        send_req(`CMD_UNDEF, 32'h1111_1111, 32'h2222_2222, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(4, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0008, 4'h0);

        //---------------------------------------------------------------------
        // t5-t7: retired / rejected cmds -> a single BAD_CMD frame each.
        send_req(`CMD_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h00, `MODE_RNE);   // MUL (retired)
        get_resp(st, rv, rf, rc);
        check(5, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0001, 4'h0);
        send_req(8'h03, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(6, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0003, 4'h0);
        // EXEC with count = 0: a range violation -> a single BAD_CMD frame
        // (res[7:0] = 0x11), nothing is streamed.
        send_req(`CMD_EXEC, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(7, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0011, 4'h0);

        //---------------------------------------------------------------------
        // t8: a clean PING right after the error paths -> protocol in sync
        send_req(`CMD_PING, 32'h0F0F_0F0F, 32'hF0F0_F0F0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(8, st, rv, rf, rc, `ST_OK, 32'h0F0F_0F0F ^ 32'hF0F0_F0F0, 4'h0);

        //---------------------------------------------------------------------
        // t9-t10: SNAP returns the CURRENT DUT outputs. The DUT is real and
        // idle (never made valid yet; replay's post-reset idle-row flush has
        // converged its undefined pipeline) -> 0/0.
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);   // payload ignored
        get_resp(st, rv, rf, rc);
        check(9, st, rv, rf, rc, `ST_OK, 32'h0000_0000, 4'h0);
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(10, st, rv, rf, rc, `ST_OK, 32'h0000_0000, 4'h0);

        //---------------------------------------------------------------------
        // t11: 5 random PINGs back-to-back (host-side model: res = a ^ b)
        for (i = 0; i < 5; i = i + 1) begin
            ra2 = $random;
            rb2 = $random;
            send_req(`CMD_PING, ra2, rb2, 8'h00, `MODE_RNE);
            get_resp(st, rv, rf, rc);
            check(11+i, st, rv, rf, rc, `ST_OK, ra2 ^ rb2, 4'h0);
        end

        //=====================================================================
        // the write path (WROW_ADD / WROW_MUL / WCLR / the write pointer), with
        // the row RAM read back directly from replay.v (u_replay.row_ram).
        // ROWS = 8, so the wrap lands on row 0 cheaply.
        //=====================================================================

        //---------------------------------------------------------------------
        // w1: WROW_MUL #0 - the ACK res = the address written (0), the row is
        // stored (a, b, byte9) - read back from the RAM.
        send_req(`CMD_WROW_MUL, 32'h1111_0001, 32'h2222_0002, `EX_UNDERFLOW, `MODE_RUP);
        get_resp(st, rv, rf, rc);
        check(20, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        if (u_replay.row_ram[0] !== row_word(32'h1111_0001, 32'h2222_0002, `EX_UNDERFLOW, `MODE_RUP)) begin
            errors = errors + 1;
            $display("FAIL[w1]: row_ram[0]=%012x expected %012x",
                     u_replay.row_ram[0], row_word(32'h1111_0001, 32'h2222_0002, `EX_UNDERFLOW, `MODE_RUP));
        end

        //---------------------------------------------------------------------
        // w2-w3: sequential writes - the pointer advances (res = 1, 2).
        send_req(`CMD_WROW_MUL, 32'h1111_0002, 32'h2222_0003, `EX_OVERFLOW, `MODE_RDN);
        get_resp(st, rv, rf, rc);
        check(21, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);
        if (u_replay.row_ram[1] !== row_word(32'h1111_0002, 32'h2222_0003, `EX_OVERFLOW, `MODE_RDN)) begin
            errors = errors + 1; $display("FAIL[w2]: row_ram[1] wrong");
        end
        send_req(`CMD_WROW_MUL, 32'h1111_0003, 32'h2222_0004, `EX_UNDERFLOW | `EX_OVERFLOW, `MODE_RTZ);
        get_resp(st, rv, rf, rc);
        check(22, st, rv, rf, rc, `ST_OK, 32'd2, 4'h0);
        if (u_replay.row_ram[2] !== row_word(32'h1111_0003, 32'h2222_0004, `EX_UNDERFLOW | `EX_OVERFLOW, `MODE_RTZ)) begin
            errors = errors + 1; $display("FAIL[w3]: row_ram[2] wrong");
        end

        //---------------------------------------------------------------------
        // w4: a BAD_CHK WROW_ADD is NOT written (the RAM slot is still all-X)
        // and the pointer HOLDS (still 3).
        req_bad(`CMD_WROW_ADD, 32'h1111_0004, 32'h2222_0005, `EX_INVALID_OP, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(23, st, rv, rf, rc, `ST_BAD_CHK, 32'h0000_0000, 4'h0);
        if (u_replay.row_ram[3] !== {73{1'bx}}) begin
            errors = errors + 1;
            $display("FAIL[w4]: row_ram[3]=%012x must be untouched (all-X)", u_replay.row_ram[3]);
        end
        if (wptr !== 8'd3) begin
            errors = errors + 1;
            $display("FAIL[w4]: wptr=%0d expected 3 (the pointer held)", wptr);
        end

        //---------------------------------------------------------------------
        // w5: the host re-sends that one row -> it lands at the same
        // address (3) and the pointer advances.
        send_req(`CMD_WROW_MUL, 32'h1111_0004, 32'h2222_0005, `EX_INVALID_OP, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(24, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);
        if (u_replay.row_ram[3] !== row_word(32'h1111_0004, 32'h2222_0005, `EX_INVALID_OP, `MODE_RNE)) begin
            errors = errors + 1;
            $display("FAIL[w5]: row_ram[3]=%012x expected %012x",
                     u_replay.row_ram[3], row_word(32'h1111_0004, 32'h2222_0005, `EX_INVALID_OP, `MODE_RNE));
        end

        //---------------------------------------------------------------------
        // w6-w9: fill the buffer to the edge (res = 4, 5, 6, 7) - the
        // pointer then wraps to 0.
        send_req(`CMD_WROW_MUL, 32'h1111_0005, 32'h2222_0006, `EX_UNDERFLOW | `EX_INVALID_OP, `MODE_RUP);
        get_resp(st, rv, rf, rc);
        check(25, st, rv, rf, rc, `ST_OK, 32'd4, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h1111_0006, 32'h2222_0007, `EX_OVERFLOW | `EX_INVALID_OP, `MODE_RDN);
        get_resp(st, rv, rf, rc);
        check(26, st, rv, rf, rc, `ST_OK, 32'd5, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h1111_0007, 32'h2222_0008, `EX_UNDERFLOW | `EX_OVERFLOW | `EX_INVALID_OP, `MODE_RTZ);
        get_resp(st, rv, rf, rc);
        check(27, st, rv, rf, rc, `ST_OK, 32'd6, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h1111_0008, 32'h2222_0009, `EX_INEXACT, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(28, st, rv, rf, rc, `ST_OK, 32'd7, 4'h0);
        if (u_replay.row_ram[4] !== row_word(32'h1111_0005, 32'h2222_0006, `EX_UNDERFLOW | `EX_INVALID_OP, `MODE_RUP) ||
            u_replay.row_ram[5] !== row_word(32'h1111_0006, 32'h2222_0007, `EX_OVERFLOW | `EX_INVALID_OP, `MODE_RDN) ||
            u_replay.row_ram[6] !== row_word(32'h1111_0007, 32'h2222_0008, `EX_UNDERFLOW | `EX_OVERFLOW | `EX_INVALID_OP, `MODE_RTZ) ||
            u_replay.row_ram[7] !== row_word(32'h1111_0008, 32'h2222_0009, `EX_INEXACT, `MODE_RNE)) begin
            errors = errors + 1; $display("FAIL[w6-w9]: row_ram[4..7] wrong");
        end

        //---------------------------------------------------------------------
        // w10: the buffer is full - the next WROW_MUL WRAPS to address 0 and
        // overwrites the first row.
        send_req(`CMD_WROW_MUL, 32'hAAAA_0001, 32'hBBBB_0001, `EX_UNDERFLOW, `MODE_RUP);
        get_resp(st, rv, rf, rc);
        check(29, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        if (u_replay.row_ram[0] !== row_word(32'hAAAA_0001, 32'hBBBB_0001, `EX_UNDERFLOW, `MODE_RUP)) begin
            errors = errors + 1;
            $display("FAIL[w10]: row_ram[0]=%012x expected %012x (wrap overwrite)",
                     u_replay.row_ram[0], row_word(32'hAAAA_0001, 32'hBBBB_0001, `EX_UNDERFLOW, `MODE_RUP));
        end
        if (wptr !== 8'd1) begin
            errors = errors + 1;
            $display("FAIL[w10]: wptr=%0d expected 1 after the wrap write", wptr);
        end

        //---------------------------------------------------------------------
        // w11: WCLR - the ACK res = the pointer BEFORE the clear (1), then
        // the pointer <- 0. Nothing else is touched (RAM, counter).
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(30, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);
        if (wptr !== 8'd0) begin
            errors = errors + 1;
            $display("FAIL[w11]: wptr=%0d expected 0 after WCLR", wptr);
        end

        //---------------------------------------------------------------------
        // w12: after the WCLR the next WROW_MUL takes address 0 again.
        send_req(`CMD_WROW_MUL, 32'hCCCC_0001, 32'hDDDD_0001, `EX_OVERFLOW, `MODE_RDN);
        get_resp(st, rv, rf, rc);
        check(31, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        if (u_replay.row_ram[0] !== row_word(32'hCCCC_0001, 32'hDDDD_0001, `EX_OVERFLOW, `MODE_RDN)) begin
            errors = errors + 1; $display("FAIL[w12]: row_ram[0] wrong after WCLR+WROW_MUL");
        end

        //---------------------------------------------------------------------
        // w13: WCLR again - res = the pointer before the clear (now 1).
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(32, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);

        //=====================================================================
        // Command counter (cmd_cnt, see PROTOCOL.md) with the
        // ops: WROW_ADD / WROW_MUL / WCLR count, BAD_CHK / BAD_CMD do not, RESET reports
        // the count (before reset) and clears it.
        //
        // Count so far (OK responses since power-up):
        //   t1,t2,t8,t9,t10 + t11 (5 PINGs)   = 10
        //   w1,w2,w3,w5,w6,w7,w8,w9,w10        =  9   (w4 is BAD_CHK)
        //   w11,w12,w13 (WCLR/WROW_MUL/WCLR)      =  3
        //   => 22
        //=====================================================================

        //---------------------------------------------------------------------
        // t14: RESET reports the count so far (22) and clears it.
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(40, st, rv, rf, rc, `ST_OK, 32'd22, 4'h0);
        if (cmd_cnt !== 16'd0) begin
            errors = errors + 1;
            $display("FAIL[t14]: cmd_cnt=%04x expected 0000 after RESET", cmd_cnt);
        end

        //---------------------------------------------------------------------
        // t15-t19: the counter scenario - a PING burst between two WCLRs
        // still counts: WCLR, 3 PINGs, WCLR -> 5 OK responses.
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(41, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);     // WCLR (pointer is 0)
        send_req(`CMD_PING, 32'hA1, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(42, st, rv, rf, rc, `ST_OK, 32'hA1, 4'h0);
        send_req(`CMD_PING, 32'hB2, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(43, st, rv, rf, rc, `ST_OK, 32'hB2, 4'h0);
        send_req(`CMD_PING, 32'hC3, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(44, st, rv, rf, rc, `ST_OK, 32'hC3, 4'h0);
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        // the pointer is still 0 (PINGs don't advance it) - WCLR echoes it
        check(45, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);     // WCLR (pointer is 0)

        //---------------------------------------------------------------------
        // t20-t22: failed frames do NOT count - a BAD_CHK WROW_ADD (the pointer
        // holds again) and a BAD_CMD (0x01, the retired MUL), then one PING.
        req_bad(`CMD_WROW_ADD, 32'hEE00_0001, 32'hFF00_0001, `EX_UNDERFLOW | `EX_INEXACT, `MODE_RDN);
        get_resp(st, rv, rf, rc);
        check(46, st, rv, rf, rc, `ST_BAD_CHK, 32'h0000_0000, 4'h0);
        if (wptr !== 8'd0) begin
            errors = errors + 1;
            $display("FAIL[t20]: wptr=%0d expected 0 (held by the BAD_CHK WROW_ADD)", wptr);
        end
        send_req(`CMD_MUL, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(47, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0001, 4'h0);
        send_req(`CMD_PING, 32'hD4, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(48, st, rv, rf, rc, `ST_OK, 32'hD4, 4'h0);
        if (cmd_cnt !== 16'd6) begin
            errors = errors + 1;
            $display("FAIL[t22]: cmd_cnt=%04x expected 0006 (only the OKs count)", cmd_cnt);
        end

        //---------------------------------------------------------------------
        // t23: RESET reports 6 and clears.
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(49, st, rv, rf, rc, `ST_OK, 32'd6, 4'h0);

        //---------------------------------------------------------------------
        // t24: a clean PING after all the error paths -> protocol in sync
        send_req(`CMD_PING, 32'hA5A5_A5A5, 32'h5A5A_5A5A, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(50, st, rv, rf, rc, `ST_OK, 32'hA5A5_A5A5 ^ 32'h5A5A_5A5A, 4'h0);

        //=====================================================================
        // EXEC (the single-shot execute; the DUT bridge in
        // replay.v feeds the rows 1/cycle, captures the results 1/cycle,
        // PIPE_STAGES edges behind the feed, and streams them back).
        //
        // The retired-MUL corner sequence gets its new home here:
        //   WROW_MUL -> EXEC {r,1} -> R, SNAP -> R, SNAP -> R  (idle-hold).
        //=====================================================================

        //---------------------------------------------------------------------
        // e0: RESET reports the count so far (t24's PING = 1) and clears it.
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(60, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);

        //---------------------------------------------------------------------
        // e1: WROW_MUL -> EXEC {0,1} -> R, then the DONE frame (res = the count
        // = 1). The response is the stream itself - no leading ACK.
        send_req(`CMD_WROW_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE);   // 1.5 x 2.0, RNE
        get_resp(st, rv, rf, rc);
        check(61, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);               // ACK addr 0
        if (u_replay.row_ram[0] !== row_word(32'h3FC0_0000, 32'h4000_0000, 4'h0, `MODE_RNE)) begin
            errors = errors + 1; $display("FAIL[e1]: row_ram[0] wrong");
        end
        send_req(`CMD_EXEC, 32'd0, 32'd1, 8'h0, `MODE_RNE);                   // EXEC {0,1}
        get_resp(st, rv, rf, rc);
        check(62, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);             // result 1/1
        get_resp(st, rv, rf, rc);
        check(63, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);              // DONE (count = 1)

        //---------------------------------------------------------------------
        // e2: SNAP twice - the DUT is idle but HOLDS the last row's result
        // (the idle-hold contract over the new path: EXEC -> R, SNAP -> R,
        // SNAP -> R).
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(64, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(65, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);

        //---------------------------------------------------------------------
        // e3: a multi-row run (count = 3, start = 1) with a DIFFERENT
        // ROUNDING MODE per row (per-row mode, pipelined with the vector):
        //   row1 = 2.0 x 2.0 RUP, row2 = 0.5 x 4.0 RDN, row3 = -1.0 x 2.0 RTZ
        // -> 3 result frames IN ORDER + DONE (res = 3).
        send_req(`CMD_WROW_MUL, 32'h4000_0000, 32'h4000_0000, 8'h0, `MODE_RUP);   // row1, RUP
        get_resp(st, rv, rf, rc);
        check(66, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h3F00_0000, 32'h4080_0000, 8'h0, `MODE_RDN);   // row2, RDN
        get_resp(st, rv, rf, rc);
        check(67, st, rv, rf, rc, `ST_OK, 32'd2, 4'h0);
        send_req(`CMD_WROW_MUL, 32'hBF80_0000, 32'h4000_0000, 8'h0, `MODE_RTZ);   // row3, RTZ
        get_resp(st, rv, rf, rc);
        check(68, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);
        send_req(`CMD_EXEC, 32'd1, 32'd3, 8'h0, `MODE_RNE);                   // EXEC {1,3}
        get_resp(st, rv, rf, rc);
        check(69, st, rv, rf, rc, `ST_OK, G_2x2, 4'h0);               // 2.0 x 2.0
        get_resp(st, rv, rf, rc);
        check(70, st, rv, rf, rc, `ST_OK, G_half4, 4'h0);             // 0.5 x 4.0
        get_resp(st, rv, rf, rc);
        check(71, st, rv, rf, rc, `ST_OK, 32'hC000_0000, 4'h0);       // -1.0 x 2.0
        get_resp(st, rv, rf, rc);
        check(72, st, rv, rf, rc, `ST_DONE, 32'd3, 4'h0);               // DONE (count = 3)

        //---------------------------------------------------------------------
        // e4: the inexact vector 0.1 x 0.1 in ALL FOUR rounding modes
        // (per-row mode with a mode-sensitive result - RUP rounds up, the
        // other three round down; INEXACT in all): WCLR (the pointer is at
        // 4 after e3) then 4 WROW_MULs (addresses 0..3) + EXEC {0,4}.
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);                  // WCLR
        get_resp(st, rv, rf, rc);
        check(73, st, rv, rf, rc, `ST_OK, 32'd4, 4'h0);               // pointer before clear
        send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, `MODE_RNE);   // row0, RNE
        get_resp(st, rv, rf, rc);
        check(74, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, `MODE_RUP);   // row1, RUP
        get_resp(st, rv, rf, rc);
        check(75, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, `MODE_RDN);   // row2, RDN
        get_resp(st, rv, rf, rc);
        check(76, st, rv, rf, rc, `ST_OK, 32'd2, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, `MODE_RTZ);   // row3, RTZ
        get_resp(st, rv, rf, rc);
        check(77, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);
        send_req(`CMD_EXEC, 32'd0, 32'd4, 8'h0, `MODE_RNE);                   // EXEC {0,4}
        get_resp(st, rv, rf, rc);
        check(78, st, rv, rf, rc, `ST_OK, G_10x10_RNE, G_10x10_FLG);  // RNE
        get_resp(st, rv, rf, rc);
        check(79, st, rv, rf, rc, `ST_OK, G_10x10_RUP, G_10x10_FLG); // RUP (..F5C)
        get_resp(st, rv, rf, rc);
        check(80, st, rv, rf, rc, `ST_OK, G_10x10_RDN, G_10x10_FLG); // RDN (..F5B)
        get_resp(st, rv, rf, rc);
        check(81, st, rv, rf, rc, `ST_OK, G_10x10_RTZ, G_10x10_FLG); // RTZ (..F5B)
        get_resp(st, rv, rf, rc);
        check(82, st, rv, rf, rc, `ST_DONE, 32'd4, 4'h0);               // DONE (count = 4)

        //=====================================================================
        // e5: the capture timing (PIPE_STAGES). fr_valid first
        // goes high exactly 1 (feed latch) + PIPE_STAGES (6) + 1 (capture
        // store) + count cycles after the EXEC decode cycle.
        //=====================================================================

        // e5a: count = 1 -> +9 cycles.
        t_arm = 1'b1;
        #20;
        t_arm = 1'b0;
        send_req(`CMD_EXEC, 32'd0, 32'd1, 8'h0, `MODE_RNE);                   // EXEC {0,1}
        get_resp(st, rv, rf, rc);
        check(83, st, rv, rf, rc, `ST_OK, G_10x10_RNE, G_10x10_FLG);  // row0 (still loaded)
        get_resp(st, rv, rf, rc);
        check(84, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);
        #20;
        if (!exec_seen || !fv_seen) begin
            errors = errors + 1;
            $display("FAIL[e5a]: exec_go/fr_valid never observed");
        end
        else if (fv_cyc - exec_cyc !== 8 + 1) begin
            errors = errors + 1;
            $display("FAIL[e5a]: fr_valid at +%0d cycles after the exec decode (expected +%0d = PIPE_STAGES + 2 + count)",
                     fv_cyc - exec_cyc, 8 + 1);
        end

        // e5b: count = 2 -> +10 cycles.
        t_arm = 1'b1;
        #20;
        t_arm = 1'b0;
        send_req(`CMD_EXEC, 32'd0, 32'd2, 8'h0, `MODE_RNE);                   // EXEC {0,2}
        get_resp(st, rv, rf, rc);
        check(85, st, rv, rf, rc, `ST_OK, G_10x10_RNE, G_10x10_FLG);
        get_resp(st, rv, rf, rc);
        check(86, st, rv, rf, rc, `ST_OK, G_10x10_RUP, G_10x10_FLG);
        get_resp(st, rv, rf, rc);
        check(87, st, rv, rf, rc, `ST_DONE, 32'd2, 4'h0);
        #20;
        if (fv_cyc - exec_cyc !== 8 + 2) begin
            errors = errors + 1;
            $display("FAIL[e5b]: fr_valid at +%0d cycles after the exec decode (expected +%0d)",
                     fv_cyc - exec_cyc, 8 + 2);
        end

        //---------------------------------------------------------------------
        // e6: a BAD_CHK EXEC -> a single BAD_CHK frame, nothing streamed;
        // the very next frame is a clean PING (protocol in sync).
        req_bad(`CMD_EXEC, 32'd0, 32'd2, 8'h0, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(88, st, rv, rf, rc, `ST_BAD_CHK, 32'h0000_0000, 4'h0);
        send_req(`CMD_PING, 32'hAA, 32'hBB, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(89, st, rv, rf, rc, `ST_OK, 32'hAA ^ 32'hBB, 4'h0);

        //---------------------------------------------------------------------
        // e7: EXEC range violations -> a single BAD_CMD frame each
        // (res[7:0] = 0x11), nothing streamed; then a clean PING (in sync).
        send_req(`CMD_EXEC, 32'd5, 32'd10, 8'h0, `MODE_RNE);                  // 5 + 10 > ROWS
        get_resp(st, rv, rf, rc);
        check(90, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0011, 4'h0);
        send_req(`CMD_EXEC, 32'd8, 32'd1, 8'h0, `MODE_RNE);                  // start = ROWS
        get_resp(st, rv, rf, rc);
        check(91, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0011, 4'h0);
        send_req(`CMD_EXEC, 32'd0, 32'd1, `EX_UNDERFLOW, `MODE_RNE);                  // ex != 0
        get_resp(st, rv, rf, rc);
        check(92, st, rv, rf, rc, `ST_BAD_CMD, 32'h0000_0011, 4'h0);
        send_req(`CMD_PING, 32'hAA, 32'hBB, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(93, st, rv, rf, rc, `ST_OK, 32'hAA ^ 32'hBB, 4'h0);

        //---------------------------------------------------------------------
        // e8: the defensive BUSY - a request that completes MID-STREAM is
        // answered BUSY, served AFTER the DONE frame (the result frames stay
        // contiguous). The PING is sent right after the EXEC, so it lands
        // while frames 1..4 are still streaming.
        send_req(`CMD_EXEC, 32'd0, 32'd3, 8'h0, `MODE_RNE);                   // EXEC {0,3}
        send_req(`CMD_PING, 32'hA5, 32'h5A, 8'h00, `MODE_RNE);               // the mid-stream PING
        get_resp(st, rv, rf, rc);
        check(94, st, rv, rf, rc, `ST_OK, G_10x10_RNE, G_10x10_FLG); // result 1/3
        get_resp(st, rv, rf, rc);
        check(95, st, rv, rf, rc, `ST_OK, G_10x10_RUP, G_10x10_FLG); // result 2/3
        get_resp(st, rv, rf, rc);
        check(96, st, rv, rf, rc, `ST_OK, G_10x10_RDN, G_10x10_FLG); // result 3/3
        get_resp(st, rv, rf, rc);
        check(97, st, rv, rf, rc, `ST_DONE, 32'd3, 4'h0);              // DONE (count = 3)
        get_resp(st, rv, rf, rc);
        check(98, st, rv, rf, rc, `ST_BUSY, 32'h0000_0000, 4'h0);      // BUSY (the PING)


        //---------------------------------------------------------------------
        // e9: the counter - an EXEC counts ONCE (the stream frames are not
        // requests; the mid-stream PING answered BUSY does not count either).
        // Since e0's RESET the counter is: e1 WROW_MUL+EXEC (2) + e2 SNAPx2 (2)
        // + e3 WROW_MULx3+EXEC (4) + e4 WCLR+WROW_MULx4+EXEC (6) + e5a EXEC (1) +
        // e5b EXEC (1) + e6 PING (1) + e7 PING (1) + e8 EXEC (1) = 19.
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(99, st, rv, rf, rc, `ST_OK, 32'd19, 4'h0);
        // and the new count: WROW_MUL (address 4 - the pointer after e4) +
        // EXEC {0,1} (row 0 = e4's RNE row) + PING -> exactly 3 (the EXEC
        // once, not per streamed frame).
        send_req(`CMD_WROW_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE);  // WROW_MUL
        get_resp(st, rv, rf, rc);
        check(100, st, rv, rf, rc, `ST_OK, 32'd4, 4'h0);
        send_req(`CMD_EXEC, 32'd0, 32'd1, 8'h0, `MODE_RNE);                  // EXEC {0,1}
        get_resp(st, rv, rf, rc);
        check(101, st, rv, rf, rc, `ST_OK, G_10x10_RNE, G_10x10_FLG);
        get_resp(st, rv, rf, rc);
        check(102, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);
        send_req(`CMD_PING, 32'h77, 32'h0, 8'h00, `MODE_RNE);                // PING
        get_resp(st, rv, rf, rc);
        check(103, st, rv, rf, rc, `ST_OK, 32'h77, 4'h0);
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);                 // exactly 3 OKs
        get_resp(st, rv, rf, rc);
        check(104, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);

        //=====================================================================
        // batch execute (count = ROWS) - the fast-mode contract
        // at full buffer depth. The counter was cleared by e9's RESET.

        // e10: the 64-row slice of mul_in.hex (16 rows per rounding mode -
        // all four mode groups; the RUP rows round one ulp above the other
        // three where inexact), loaded and EXECed as eight FULL-DEPTH
        // batches of ROWS = 8 (the board runs the same slice as one 64-row
        // batch in mul-fast). Each batch: WCLR, 8 WROW_MULs (addr 0..7),
        // EXEC {0,8} -> 8 contiguous results + ONE DONE (res = 8).
        for (j = 0; j < 8; j = j + 1) begin
            send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);             // WCLR
            get_resp(st, rv, rf, rc);
            // batch 0 clears the pointer carried in from e9's WROW_MUL (5);
            // the later batches start at 0 (8 WROW_MULs wrap mod ROWS = 8)
            check(105 + 20*j, st, rv, rf, rc, `ST_OK, (j == 0) ? 32'd5 : 32'd0, 4'h0);
            for (k = 0; k < 8; k = k + 1) begin
                send_req(`CMD_WROW_MUL, sl_row[8*j+k][71:40], sl_row[8*j+k][39:8],
                         sl_row[8*j+k][3:0], sl_row[8*j+k][5:4]);
                get_resp(st, rv, rf, rc);
                check(106 + 20*j + k, st, rv, rf, rc, `ST_OK, k, 4'h0);
            end
            send_req(`CMD_EXEC, 32'd0, 32'd8, 8'h0, `MODE_RNE);              // EXEC {0,8}
            for (k = 0; k < 8; k = k + 1) begin
                get_resp(st, rv, rf, rc);
                check(114 + 20*j + k, st, rv, rf, rc, `ST_OK,
                      sl_exp[8*j+k][35:4], sl_exp[8*j+k][3:0]);
            end
            get_resp(st, rv, rf, rc);
            check(122 + 20*j, st, rv, rf, rc, `ST_DONE, 32'd8, 4'h0);  // DONE
        end

        // e11: per-cycle mode AND ex flip at full depth - the strongest
        // stress on the pipelined mode: 8 rows of the inexact 0.1 x 0.1,
        // row k with mode = k mod 4 and ex = k mod 2 (every row changes
        // both, RUP adjacent to RDN/RTZ/RNE in the flight). Expected: RNE /
        // RDN / RTZ -> 0x40068F5B, RUP -> 0x40068F5C, flg = INEXACT | ex.
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);                 // WCLR
        get_resp(st, rv, rf, rc);
        check(270, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        for (k = 0; k < 8; k = k + 1) begin
            send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, k & 8'h1, k[1:0]);
            get_resp(st, rv, rf, rc);
            check(271 + k, st, rv, rf, rc, `ST_OK, k, 4'h0);
        end
        send_req(`CMD_EXEC, 32'd0, 32'd8, 8'h0, `MODE_RNE);                  // EXEC {0,8}
        for (k = 0; k < 8; k = k + 1) begin
            get_resp(st, rv, rf, rc);
            check(280 + k, st, rv, rf, rc, `ST_OK,
                  (k[1:0] == 2'd1) ? G_10x10_RUP : G_10x10_RNE,
                  (k[0]) ? 4'h9 : 4'h8);
        end
        get_resp(st, rv, rf, rc);
        check(288, st, rv, rf, rc, `ST_DONE, 32'd8, 4'h0);             // DONE

        // e12: the fault path over a full batch: a corrupted WROW_ADD mid-load
        // (BAD_CHK: not written, pointer holds), a PING (liveness), the
        // re-sent row landing at the SAME address, then the FULL-DEPTH
        // EXEC of the slice - the buffer persists, the batch must be
        // exactly the loaded 8 rows.
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);                 // WCLR
        get_resp(st, rv, rf, rc);
        check(290, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        send_req(`CMD_WROW_MUL, sl_row[0][71:40], sl_row[0][39:8], sl_row[0][3:0], sl_row[0][5:4]);
        get_resp(st, rv, rf, rc);
        check(291, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);             // row 0
        req_bad(`CMD_WROW_ADD, sl_row[1][71:40], sl_row[1][39:8], sl_row[1][3:0], sl_row[1][5:4]);
        get_resp(st, rv, rf, rc);
        check(292, st, rv, rf, rc, `ST_BAD_CHK, 32'h0000_0000, 4'h0);     // BAD_CHK (not written)
        send_req(`CMD_PING, 32'hA5, 32'h5A, 8'h00, `MODE_RNE);               // PING
        get_resp(st, rv, rf, rc);
        check(293, st, rv, rf, rc, `ST_OK, 32'hA5 ^ 32'h5A, 4'h0);
        send_req(`CMD_WROW_MUL, sl_row[1][71:40], sl_row[1][39:8], sl_row[1][3:0], sl_row[1][5:4]);
        get_resp(st, rv, rf, rc);
        check(294, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);             // retry -> addr 1 (held)
        for (k = 2; k < 8; k = k + 1) begin
            send_req(`CMD_WROW_MUL, sl_row[k][71:40], sl_row[k][39:8], sl_row[k][3:0], sl_row[k][5:4]);
            get_resp(st, rv, rf, rc);
            check(295 + k, st, rv, rf, rc, `ST_OK, k, 4'h0);
        end
        send_req(`CMD_EXEC, 32'd0, 32'd8, 8'h0, `MODE_RNE);                  // EXEC {0,8}
        for (k = 0; k < 8; k = k + 1) begin
            get_resp(st, rv, rf, rc);
            check(303 + k, st, rv, rf, rc, `ST_OK, sl_exp[k][35:4], sl_exp[k][3:0]);
        end
        get_resp(st, rv, rf, rc);
        check(311, st, rv, rf, rc, `ST_DONE, 32'd8, 4'h0);             // DONE

        // e13: the buffer persists - re-EXEC the SAME slice without
        // re-writing (the rows are still in the RAM): identical 8 results
        // + DONE. Re-issue is cheap: the host pays only the stream.
        send_req(`CMD_EXEC, 32'd0, 32'd8, 8'h0, `MODE_RNE);                  // EXEC {0,8} again
        for (k = 0; k < 8; k = k + 1) begin
            get_resp(st, rv, rf, rc);
            check(320 + k, st, rv, rf, rc, `ST_OK, sl_exp[k][35:4], sl_exp[k][3:0]);
        end
        get_resp(st, rv, rf, rc);
        check(328, st, rv, rf, rc, `ST_DONE, 32'd8, 4'h0);             // DONE

        // e14: the counter over the 5c batch path - each EXEC counts
        // ONCE. Since e9's RESET: e10 8 x (WCLR + 8 WROW_MUL + EXEC) = 80 +
        // e11 (WCLR + 8 WROW_MUL + EXEC) = 10 + e12 (WCLR + 7 OK WROW_MULs + PING
        // + EXEC; the BAD_CHK WROW_ADD does not count) = 11 + e13 (EXEC) = 1
        // -> 102.
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(330, st, rv, rf, rc, `ST_OK, 32'd102, 4'h0);

        //=====================================================================
        // fpu_add in the loop (the dual-unit build).
        // The rows carry their unit in the command: MUL rows use
        // WROW_MUL (0x12, the op field is 0 and ignored); ADDER rows use
        // WROW_ADD (0x10) and carry the fpu_add code in byte 9's [7:6]
        // (0 ADD, 1 SUB, 2 MIN, 3 MAX) - replay routes each row to its unit
        // (fpu_mul: valid_in; fpu_add: valid_in + operation_in), the
        // capture mux stores the owning unit's result, and SNAP tracks the
        // last-used unit. The counter was cleared by e14's RESET (baseline 0).
        //
        // Goldens (ref_model.compute, test/ref_model.py):
        //   SUB 1.5-2.0     = -0.5 exact         0xBF000000 flg 0
        //   ADD 1.1+2.2     TIE, inexact (RNE/RUP 0x40533334, RDN/RTZ
        //                    0x40533333), flg INEXACT(8) | ex
        //   MIN 1.5,-2.0    = -2.0               0xC0000000 flg 0
        //   MAX -1.5,2.0    =  2.0               0x40000000 flg 0
        //   (the MUL goldens above: G_15x2, G_10x10_*)
        //=====================================================================

        //---------------------------------------------------------------------
        // p1: fpu_add corners with the idle-hold contract - WROW_ADD(op) ->
        // EXEC {r,1} -> R, SNAP -> R, SNAP -> R. SNAP must return the
        // ADDER's results (the bridge's mux picks the last-used unit).
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);                  // WCLR (pointer 0)
        get_resp(st, rv, rf, rc);
        check(400, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);

        // SUB corner (op = 1): the row routes to fpu_add with
        // operation_in = 1 - the native SUB code. Disambiguation note:
        // ADD rows carry op = 0, the SAME op field value as a MUL row
        // (cmd 0x12) sends - the command (WROW_ADD vs WROW_MUL), not the op
        // field, selects the unit; pinned by this row + the ADD/MUL rows.
        send_req_op(`CMD_WROW_ADD, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE, `OP_SUB); // SUB 1.5-2.0
        get_resp(st, rv, rf, rc);
        check(401, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);               // ACK addr 0
        if (u_replay.row_ram[0] !== row_word_op(32'h3FC0_0000, 32'h4000_0000, 4'h0, `MODE_RNE, `OP_SUB)) begin
            errors = errors + 1; $display("FAIL[p1]: row_ram[0] (op bits) wrong");
        end
        send_req(`CMD_EXEC, 32'd0, 32'd1, 8'h0, `MODE_RNE);                   // EXEC {0,1}
        get_resp(st, rv, rf, rc);
        check(402, st, rv, rf, rc, `ST_OK, 32'hBF00_0000, 4'h0);      // -0.5 (the ADDER's)
        get_resp(st, rv, rf, rc);
        check(403, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);              // DONE
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);                  // SNAP (adder holds)
        get_resp(st, rv, rf, rc);
        check(404, st, rv, rf, rc, `ST_OK, 32'hBF00_0000, 4'h0);
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(405, st, rv, rf, rc, `ST_OK, 32'hBF00_0000, 4'h0);

        // MIN corner (op = 2): the row routes to fpu_add with operation_in = 2
        send_req_op(`CMD_WROW_ADD, 32'h3FC0_0000, 32'hC000_0000, 8'h0, `MODE_RNE, `OP_MIN);
        get_resp(st, rv, rf, rc);
        check(406, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);
        send_req(`CMD_EXEC, 32'd1, 32'd1, 8'h0, `MODE_RNE);                   // EXEC {1,1}
        get_resp(st, rv, rf, rc);
        check(407, st, rv, rf, rc, `ST_OK, 32'hC000_0000, 4'h0);      // min = -2.0
        get_resp(st, rv, rf, rc);
        check(408, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(409, st, rv, rf, rc, `ST_OK, 32'hC000_0000, 4'h0);      // SNAP (adder)

        // MAX corner (op = 3)
        send_req_op(`CMD_WROW_ADD, 32'hBFC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE, `OP_MAX);
        get_resp(st, rv, rf, rc);
        check(410, st, rv, rf, rc, `ST_OK, 32'd2, 4'h0);
        send_req(`CMD_EXEC, 32'd2, 32'd1, 8'h0, `MODE_RNE);                   // EXEC {2,1}
        get_resp(st, rv, rf, rc);
        check(411, st, rv, rf, rc, `ST_OK, 32'h4000_0000, 4'h0);      // max = 2.0
        get_resp(st, rv, rf, rc);
        check(412, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(413, st, rv, rf, rc, `ST_OK, 32'h4000_0000, 4'h0);      // SNAP (adder)

        //---------------------------------------------------------------------
        // p2: SNAP tracks the LAST-USED UNIT across switches: a MUL row
        // after the ADD/MIN/MAX rows -> SNAP returns the MUL result (the
        // adder still holds its own - the mux must pick fpu_mul now);
        // then an ADD row -> SNAP returns the ADDER result again.
        send_req(`CMD_WROW_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE); // MUL 1.5x2.0 (WROW_MUL)
        get_resp(st, rv, rf, rc);
        check(414, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);
        send_req(`CMD_EXEC, 32'd3, 32'd1, 8'h0, `MODE_RNE);                   // EXEC {3,1}
        get_resp(st, rv, rf, rc);
        check(415, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);             // the MUL's 3.0
        get_resp(st, rv, rf, rc);
        check(416, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(417, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);             // SNAP -> MUL (switched)
        send_req_op(`CMD_WROW_ADD, 32'h3F8CCCCD, 32'h400CCCCD, 8'h0, `MODE_RNE, `OP_ADD); // ADD 1.1+2.2
        get_resp(st, rv, rf, rc);
        check(418, st, rv, rf, rc, `ST_OK, 32'd4, 4'h0);
        send_req(`CMD_EXEC, 32'd4, 32'd1, 8'h0, `MODE_RNE);                   // EXEC {4,1}
        get_resp(st, rv, rf, rc);
        check(419, st, rv, rf, rc, `ST_OK, 32'h4053_3334, `EX_INEXACT);      // inexact ADD (tie, RNE->up)
        get_resp(st, rv, rf, rc);
        check(420, st, rv, rf, rc, `ST_DONE, 32'd1, 4'h0);
        send_req(`CMD_SNAP, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(421, st, rv, rf, rc, `ST_OK, 32'h4053_3334, `EX_INEXACT);      // SNAP -> ADDER (switched back)

        //---------------------------------------------------------------------
        // p3: a MIXED-OP FULL-DEPTH batch (count = ROWS = 8): the shared
        // row RAM holds MUL + ADD/MIN/MAX rows side by side; one EXEC
        // streams all 8 results in feed order (each from its unit) + ONE
        // DONE. Per-row mode still applies (the MUL rows use RUP/RDN).
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);                  // WCLR
        get_resp(st, rv, rf, rc);
        check(422, st, rv, rf, rc, `ST_OK, 32'd5, 4'h0);              // pointer (p2's rows 0..4)
        send_req(`CMD_WROW_MUL, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE); // 0: MUL 1.5x2.0
        get_resp(st, rv, rf, rc);
        check(423, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3FC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE, `OP_ADD); // 1: ADD 1.5+2.0
        get_resp(st, rv, rf, rc);
        check(424, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, `MODE_RUP); // 2: MUL inexact RUP
        get_resp(st, rv, rf, rc);
        check(425, st, rv, rf, rc, `ST_OK, 32'd2, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3FC0_0000, 32'hC000_0000, 8'h0, `MODE_RNE, `OP_MIN); // 3: MIN 1.5,-2.0
        get_resp(st, rv, rf, rc);
        check(426, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h4000_0000, 32'h4000_0000, 8'h0, `MODE_RNE); // 4: MUL 2x2
        get_resp(st, rv, rf, rc);
        check(427, st, rv, rf, rc, `ST_OK, 32'd4, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'hBFC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE, `OP_MAX); // 5: MAX -1.5,2.0
        get_resp(st, rv, rf, rc);
        check(428, st, rv, rf, rc, `ST_OK, 32'd5, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3F8CCCCD, 32'h400CCCCD, 8'h0, `MODE_RNE, `OP_ADD); // 6: ADD 1.1+2.2
        get_resp(st, rv, rf, rc);
        check(429, st, rv, rf, rc, `ST_OK, 32'd6, 4'h0);
        send_req(`CMD_WROW_MUL, 32'h3FB9_9999, 32'h3FB9_9999, 8'h0, `MODE_RDN); // 7: MUL inexact RDN
        get_resp(st, rv, rf, rc);
        check(430, st, rv, rf, rc, `ST_OK, 32'd7, 4'h0);
        send_req(`CMD_EXEC, 32'd0, 32'd8, 8'h0, `MODE_RNE);                   // EXEC {0,8}
        get_resp(st, rv, rf, rc);
        check(431, st, rv, rf, rc, `ST_OK, G_15x2, 4'h0);             // 0: MUL 3.0
        get_resp(st, rv, rf, rc);
        check(432, st, rv, rf, rc, `ST_OK, 32'h4060_0000, 4'h0);      // 1: ADD 3.5
        get_resp(st, rv, rf, rc);
        check(433, st, rv, rf, rc, `ST_OK, G_10x10_RUP, G_10x10_FLG); // 2: MUL RUP
        get_resp(st, rv, rf, rc);
        check(434, st, rv, rf, rc, `ST_OK, 32'hC000_0000, 4'h0);      // 3: MIN -2.0
        get_resp(st, rv, rf, rc);
        check(435, st, rv, rf, rc, `ST_OK, G_2x2, 4'h0);              // 4: MUL 4.0
        get_resp(st, rv, rf, rc);
        check(436, st, rv, rf, rc, `ST_OK, 32'h4000_0000, 4'h0);      // 5: MAX 2.0
        get_resp(st, rv, rf, rc);
        check(437, st, rv, rf, rc, `ST_OK, 32'h4053_3334, `EX_INEXACT);      // 6: ADD inexact (tie)
        get_resp(st, rv, rf, rc);
        check(438, st, rv, rf, rc, `ST_OK, G_10x10_RDN, G_10x10_FLG); // 7: MUL RDN
        get_resp(st, rv, rf, rc);
        check(439, st, rv, rf, rc, `ST_DONE, 32'd8, 4'h0);              // DONE (count = 8)

        //---------------------------------------------------------------------
        // p4: per-row OP stress - op changes on EVERY row (ADD, MIN, MAX,
        // ADD, MIN, MAX, ADD, MIN; the ADD rows carry per-row mode + ex,
        // the MIN/MAX rows are exact passthroughs): the strongest stress
        // on the dual-unit routing (the capture mux flips unit-to-unit in
        // the middle of the flight).
        send_req(`CMD_WCLR, 32'h0, 32'h0, 8'h00, `MODE_RNE);                  // WCLR
        get_resp(st, rv, rf, rc);
        check(440, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3F8CCCCD, 32'h400CCCCD, 8'h0, `MODE_RNE, `OP_ADD); // 0: ADD RNE ex=0
        get_resp(st, rv, rf, rc);
        check(441, st, rv, rf, rc, `ST_OK, 32'd0, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3FC0_0000, 32'hC000_0000, 8'h0, `MODE_RNE, `OP_MIN); // 1: MIN
        get_resp(st, rv, rf, rc);
        check(442, st, rv, rf, rc, `ST_OK, 32'd1, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'hBFC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE, `OP_MAX); // 2: MAX
        get_resp(st, rv, rf, rc);
        check(443, st, rv, rf, rc, `ST_OK, 32'd2, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3F8CCCCD, 32'h400CCCCD, `EX_UNDERFLOW, `MODE_RUP, `OP_ADD); // 3: ADD RUP ex=1
        get_resp(st, rv, rf, rc);
        check(444, st, rv, rf, rc, `ST_OK, 32'd3, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3FC0_0000, 32'hC000_0000, 8'h0, `MODE_RNE, `OP_MIN); // 4: MIN
        get_resp(st, rv, rf, rc);
        check(445, st, rv, rf, rc, `ST_OK, 32'd4, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'hBFC0_0000, 32'h4000_0000, 8'h0, `MODE_RNE, `OP_MAX); // 5: MAX
        get_resp(st, rv, rf, rc);
        check(446, st, rv, rf, rc, `ST_OK, 32'd5, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3F8CCCCD, 32'h400CCCCD, 8'h0, `MODE_RDN, `OP_ADD); // 6: ADD RDN ex=0
        get_resp(st, rv, rf, rc);
        check(447, st, rv, rf, rc, `ST_OK, 32'd6, 4'h0);
        send_req_op(`CMD_WROW_ADD, 32'h3FC0_0000, 32'hC000_0000, 8'h0, `MODE_RNE, `OP_MIN); // 7: MIN
        get_resp(st, rv, rf, rc);
        check(448, st, rv, rf, rc, `ST_OK, 32'd7, 4'h0);
        send_req(`CMD_EXEC, 32'd0, 32'd8, 8'h0, `MODE_RNE);                   // EXEC {0,8}
        get_resp(st, rv, rf, rc);
        check(449, st, rv, rf, rc, `ST_OK, 32'h4053_3334, `EX_INEXACT);      // 0: ADD RNE (tie->up)
        get_resp(st, rv, rf, rc);
        check(450, st, rv, rf, rc, `ST_OK, 32'hC000_0000, 4'h0);      // 1: MIN
        get_resp(st, rv, rf, rc);
        check(451, st, rv, rf, rc, `ST_OK, 32'h4000_0000, 4'h0);      // 2: MAX
        get_resp(st, rv, rf, rc);
        check(452, st, rv, rf, rc, `ST_OK, 32'h4053_3334, `EX_UNDERFLOW | `EX_INEXACT);      // 3: ADD RUP (tie->up), flg INEX|UF
        get_resp(st, rv, rf, rc);
        check(453, st, rv, rf, rc, `ST_OK, 32'hC000_0000, 4'h0);      // 4: MIN
        get_resp(st, rv, rf, rc);
        check(454, st, rv, rf, rc, `ST_OK, 32'h4000_0000, 4'h0);      // 5: MAX
        get_resp(st, rv, rf, rc);
        check(455, st, rv, rf, rc, `ST_OK, 32'h4053_3333, `EX_INEXACT);      // 6: ADD RDN (tie->down)
        get_resp(st, rv, rf, rc);
        check(456, st, rv, rf, rc, `ST_OK, 32'hC000_0000, 4'h0);      // 7: MIN
        get_resp(st, rv, rf, rc);
        check(457, st, rv, rf, rc, `ST_DONE, 32'd8, 4'h0);              // DONE (count = 8)

        //---------------------------------------------------------------------
        // p5: the counter over the 6a path (since e14's RESET):
        //   p1: WCLR (1) + 3 x (WROW_ADD + EXEC + SNAP x1..2) = 1 + 4 + 3 + 3 = 11
        //   p2: 2 x (WROW_ADD + EXEC + SNAP) = 6
        //   p3: WCLR + 8 WROW_ADD + EXEC = 10
        //   p4: WCLR + 8 WROW_ADD + EXEC = 10
        //   -> 37 (each EXEC once, SNAP/WROW_ADD each once; no BAD frames).
        send_req(`CMD_RESET, 32'h0, 32'h0, 8'h00, `MODE_RNE);
        get_resp(st, rv, rf, rc);
        check(460, st, rv, rf, rc, `ST_OK, 32'd37, 4'h0);

        if (errors == 0)
            $display("PASS: tb_link (PING/BAD_CHK/BAD_CMD/re-sync + retired MUL + SNAP + WROW_ADD/WROW_MUL/WCLR pointer & wrap + BAD_CHK hold/retry + cmd counter + EXEC single-shot: idle-hold, multi-row/per-row-mode, capture timing, BUSY mid-stream, counter-once + 5c batch: full-depth slice (all four mode groups), per-cycle mode/ex flip, fault-retry, buffer-persist re-EXEC, counter)");
        else
            $display("FAIL: tb_link (%0d errors)", errors);
        $finish;
    end

    // watchdog
    initial begin
        #5_000_000_000;
        $display("FAIL: tb_link watchdog timeout");
        $finish;
    end

endmodule
