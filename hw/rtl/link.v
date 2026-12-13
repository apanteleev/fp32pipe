// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// link - binary host-link protocol (see PROTOCOL.md).
//
// The link carries VALUES, not text: a fixed 11-byte request in, a fixed
// 7-byte response out, little-endian 32-bit words, strict lockstep (every
// request produces exactly one response, so the host's send-11 / read-7
// discipline can never drift). There are no start/length/escape bytes: the
// receive path is a byte counter + a checksum register, the send path is a
// 7-byte register streamed one byte at a time through the uart_tx handshake.
//
//   Request  (11 bytes): [0]=cmd [1:4]=a LE [5:8]=b LE [9]=op|mode|ex [10]=chk
//     byte 9: bits [3:0]=ex, bits [5:4]=mode (rounding), bits [7:6]=op
//     (the fpu_add operation code on the WROW_ADD adder rows - 0 ADD, 1 SUB,
//     2 MIN, 3 MAX; ignored on the WROW_MUL rows)
//   Response ( 7 bytes): [0]=status [1:4]=res LE [5]=flg [6]=chk
//     chk = 8-bit sum (mod 256) of all preceding bytes.
//
// Ops and their semantics (commands, statuses, the EXEC stream contract,
// the retired and intentionally-undefined cmds): PROTOCOL.md. The DUT is
// driven by the EXEC run, not by the link - the bridge lives in replay.v.
//
// Command counter (see PROTOCOL.md): a 16-bit count of the requests that
// receive an OK response (PING / SNAP / WCLR / WROW_ADD / WROW_MUL / EXEC), exposed on
// cmd_cnt for the board's 4-digit hex display.
// BAD_CHK, BAD_CMD and BUSY do NOT count. It wraps mod 2^16 (four hex
// digits) and is cleared by RESET and by a hard reset (rst_btn).
//
// The row-RAM write path: the link presents at most one row per
// accepted WROW_ADD / WROW_MUL - wr_valid is high for the S_IDLE decode
// cycle only, and wr_row = the 9 payload bytes as the row plus the
// unit bit from the command (is_mul . a[31:0] . b[31:0] . byte9).
// replay.v (sibling, see hw_top) owns the row RAM + the write pointer, the
// DUT bridge (the EXEC feed/capture), the result RAM and the stream FSM;
// the ACK payload (res) is the wptr readout captured at decode
// time (WROW_ADD/WROW_MUL: the address being written; WCLR: the pointer
// before the clear - both the pre-write register value). A BAD_CHK
// WROW_ADD/WROW_MUL decodes to a non-row-write action (the checksum fails
// first), so it never reaches the write port and the pointer holds.
//
// The EXEC stream: the link decodes EXEC in S_IDLE (chk, ex = 0,
// 1 <= count, start + count <= ROWS - the ROWS parameter is shared with
// hw_top, so the range check is combinational and needs no handshake) and
// pulses exec_start for that one decode cycle (replay latches it in its
// S_IDLE state - the invariant holds because the link is single-request
// lockstep: no EXEC can decode while a stream is in flight, and replay is
// back in S_IDLE before the next one). The response is then FETCHED frame
// by frame: S_FETCH waits for fr_valid, latches the frame (status/res/flg,
// fr_last) and pulses fr_take; S_PREP/S_SEND send it; after the last
// frame (fr_last = the DONE frame) the link returns to S_IDLE. A request
// completing mid-stream sets busy_pend, served AFTER the DONE frame.
// The EXEC request counts ONCE on the command counter (the stream frames
// are not requests).
//
// Integrity: the byte counter counts EVERY received frame, including ones
// the receiver flags with a framing error, so the 11->7 invariant is
// preserved under any line condition. A framing-glitched byte simply lands
// as a wrong value and the checksum rejects it (BAD_CHK). The checksum is
// the integrity mechanism; the framing layer is not allowed to break the
// byte-count contract.
//
// All defined cmd bytes are < 0x20, and PING is the liveness probe, so
// there is no ASCII path to demux against: every byte on the RX line
// belongs to a binary frame. A stray byte just becomes the cmd of a (bad)
// request and is answered BAD_CMD/BAD_CHK, after which the 11->7 invariant
// keeps the host in sync.
//
// Timing: the decode (request checksum + op select) and the response byte
// build (response checksum) are SEPARATE registered stages (S_IDLE latches
// the decoded values, S_PREP builds the bytes), and the REQUEST checksum is
// accumulated per received byte (chk_run), so the decode stage only carries
// an 8-bit comparator, not the 10-byte adder tree (which was the WNS: the
// un-pipelined version measured 14 logic levels / 11.1 ns and failed setup;
// the registered version closed 100 MHz). The request decode is additionally
// pipelined into a register stage (dec_*_r): the FSM reads a REGISTERED
// decode, never the live combinational one - the un-registered version's
// WNS at 150 MHz was the req[] -> exec_ok range check -> FSM -> d_res
// capture-enable chain (9 logic levels, -0.286 ns on the DSP backend; see
// "Decode pipeline register" below). The FSM is otherwise
// clock-frequency independent (a pure byte-in / byte-out protocol layer
// between uart_rx and uart_tx; the row write is a registered handshake, not
// an extra FSM stage).
//=============================================================================

module link #(
    parameter ROWS = 64    // the build's row RAM depth (shared with hw_top;
                           // used for the EXEC range check: start + count <= ROWS)
) (
    input  wire       clk,
    input  wire       reset,     // synchronous, active-HIGH (sampled at the clock edge)
    // RX byte interface (from uart_rx)
    input  wire       byte_v,    // 1 cycle per received frame (clean or not)
    input  wire [7:0] byte_d,    // the byte
    // TX byte interface (to uart_tx)
    output wire       tx_start,  // 1-cycle pulse; accepted by uart_tx when !busy
    output wire [7:0] tx_data,   // the byte to send (latched by uart_tx on accept)
    input  wire       tx_busy,   // 1 while uart_tx has a frame in flight
    // SNAP readout (the idle-hold contract): the CURRENT DUT outputs.
    // In 5a nothing drives the DUT (MUL is retired) -> 0/0 after a hard
    // reset; from 5b the DUT holds the last EXEC result.
    input  wire [31:0] dut_res,  // <- res_out
    input  wire [3:0]  dut_flg,  // <- exceptions_out
    // row-RAM write path: one row per accepted WROW_ADD or WROW_MUL at
    // the write pointer, WCLR clears the pointer. replay.v owns the RAM +
    // pointer; the link captures wptr into the ACK payload at decode time.
    output wire        wr_valid, // 1 cycle: store wr_row at the pointer, advance
    output wire [72:0] wr_row,   // the row: is_mul . a[31:0] . b[31:0] . byte9
    output wire        ptr_clr,  // 1 cycle: the write pointer <- 0
    input  wire [7:0]  wptr,     // the write pointer (the address the next
                                 // WROW_ADD or WROW_MUL will take; see replay.v)
    // Command counter (monitoring; see the module header). Drives the
    // board's 4-digit hex 7-segment display via hw_top.
    // EXEC: the link decodes the request and starts the
    // run; replay.v runs it (the DUT bridge) and streams the frames back.
    // The pulses are exactly one cycle, in the S_IDLE decode cycle (the
    // same rule as wr_valid); replay latches them in its S_IDLE state.
    output wire        exec_start, // 1 cycle: start the run at exec_idx
    output wire [7:0]  exec_idx,   // start row (valid with exec_start)
    output wire [8:0]  exec_cnt,   // rows to execute (1..ROWS)
    input  wire        fr_valid,   // a result/DONE frame is ready to fetch
    input  wire [7:0]  fr_status,  // ST_OK (result) / ST_DONE (last frame)
    input  wire [31:0] fr_res,
    input  wire [3:0]  fr_flg,
    input  wire        fr_last,    // 1 on the DONE frame (the last of the run)
    output wire        fr_take,    // 1 cycle: the link latched the frame
    output reg  [15:0] cmd_cnt   // # of requests answered OK since last reset (EXEC counts once)
);

    //--- command / status codes (PROTOCOL.md) ----------------------------------
    // The cmd / status codes come from the shared header (defines.v), which is
    // listed BEFORE this file in every build - so the device and the sim share
    // ONE spelling: `CMD_PING, `CMD_SNAP, `CMD_RESET, `CMD_WCLR, `CMD_WROW_ADD,
    // `CMD_EXEC, `CMD_WROW_MUL, and `ST_OK, `ST_BAD_CHK, `ST_BAD_CMD, `ST_BUSY,
    // `ST_DONE. 0x01-0x05 are retired (BAD_CMD), 0x08 is intentionally undefined
    // (the link test's BAD_CMD probe). (The ACT_* action codes below are
    // link-internal, not protocol constants - they stay localparams here.)

    //=========================================================================
    // Request collector: a byte counter over 11 slots (0 = cmd .. 10 = chk).
    // Every received frame is counted and stored (framing errors included),
    // so the 11->7 invariant holds no matter what the line did.
    //
    // req_valid_r pulses ONE cycle after the 11th byte is latched; at that
    // point all 11 slots are stable (the 11th was written the cycle before),
    // so the decode below can read the whole request.
    //=========================================================================
    reg [7:0] req [0:10];
    reg [3:0] ridx;                          // 0..10
    wire      req_done = (ridx == 4'd10) && byte_v;
    reg       req_valid_r;

    always @(posedge clk)
        if (reset)
            ridx <= 4'd0;
        else if (byte_v) begin
            req[ridx] <= byte_d;
            ridx <= (ridx == 4'd10) ? 4'd0 : (ridx + 4'd1);
        end

    always @(posedge clk)
        if (reset)
            req_valid_r <= 1'b0;
        else
            req_valid_r <= req_done;

    // Running request checksum: the 8-bit sum (mod 256) of bytes 0..9,
    // accumulated ONE 8-bit add per received byte (spread over the whole
    // frame reception) instead of summed combinationally at decode time -
    // the 10-byte adder tree in the decode -> chk_ok -> wr_valid path was
    // the design's WNS at 100 MHz. The first byte of each 11-byte group
    // (ridx == 0) restarts the sum; on the chk byte (ridx == 10) the sum is
    // HELD, so the decode cycle after it (req_valid_r) sees SUM(0..9) and
    // compares it against req[10]. Framing-glitched bytes are accumulated
    // as-is, exactly as the old combinational sum saw the stored slots.
    reg [7:0] chk_run;
    always @(posedge clk)
        if (reset)
            chk_run <= 8'd0;
        else if (byte_v && ridx != 4'd10)
            chk_run <= (ridx == 4'd0) ? byte_d : chk_run + byte_d;

    //=========================================================================
    // Stage 1 - response decode (combinational, valid when req_valid_r is
    // high and req[] is stable). Latched into d_* in S_IDLE, so the request
    // checksum compare does not chain into the response checksum build.
    //
    //   chk_ok = (chk_run == req[10]): chk_run is the running 8-bit sum
    //   (mod 256) of bytes 0..9, accumulated per received byte in the
    //   collector above (so this decode stage carries an 8-bit COMPARATOR,
    //   not a 10-byte adder tree - the tree was the design's WNS at
    //   100 MHz).
    //
    //   !chk_ok          -> BAD_CHK, payload zeroed (a WROW_ADD or WROW_MUL with a
    //                       bad chk decodes as a non-row-write action, so it is NOT
    //                       written and the pointer holds)
    //   cmd == PING      -> OK, res = a ^ b, flg = 0
    //   cmd == SNAP      -> OK, res/flg = the CURRENT DUT outputs (idle-hold)
    //   cmd == RESET     -> res = the command counter (handled in S_IDLE, so
    //                       the response carries the value just latched)
    //   cmd == WCLR      -> OK, res = wptr (the pointer BEFORE the clear)
    //   cmd == WROW_ADD  -> OK, res = wptr (the address being written)
    //   cmd == WROW_MUL  -> OK, res = wptr (the address being written)
    //   cmd == EXEC      -> OK: start the run (exec_start pulse, S_IDLE->
    //                       S_FETCH); the response is the count+1 frame
    //                       STREAM (see the module header). A range
    //                       violation (count = 0, start + count > ROWS,
    //                       ex != 0) -> a single BAD_CMD frame, no stream.
    //   otherwise        -> BAD_CMD, res[7:0] = the offending cmd
    //
    //   byte 9: bits [3:0] = ex, bits [5:4] = mode, bits [7:6] = op
    //   (0 in the fpu_mul build; the checksum covers it).
    //=========================================================================
    wire [7:0]  cmd      = req[0];
    wire [31:0] a        = {req[4], req[3], req[2], req[1]};   // LE
    wire [31:0] b        = {req[8], req[7], req[6], req[5]};   // LE
    wire [3:0]  ex       = req[9][3:0];                        // byte 9's low nibble
    wire        chk_ok   = (chk_run == req[10]);
    // EXEC range check (PROTOCOL.md): 1 <= count, start + count <= ROWS,
    // ex = 0. With both operands bounded by ROWS (< 256 in every build),
    // "a + b <= ROWS" reduces to the 8-bit "a <= ROWS - b" - the 32-bit
    // a+b adder in the decode path was the design's next WNS at 100 MHz,
    // so the comparison is kept in 8 bits (valid for ROWS < 256).
    wire [7:0]  a_lo      = a[7:0];
    wire [7:0]  b_lo      = b[7:0];
    wire        exec_ok   = (a[31:8] == 16'd0) && (b[31:8] == 16'd0)
                          && (b_lo >= 8'd1) && (b_lo <= ROWS[7:0])
                          && (a_lo <= ROWS[7:0] - b_lo) && (ex == 4'd0);

    localparam [2:0] ACT_PING     = 3'd0,
                     ACT_SNAP     = 3'd1,
                     ACT_RESET    = 3'd2,
                     ACT_WCLR     = 3'd3,
                     ACT_WROW_ADD = 3'd4,
                     ACT_EXEC     = 3'd5;

    reg  [2:0]  dec_act;      // what an OK response does
    reg  [7:0]  dec_status;   // ST_OK / ST_BAD_CHK / ST_BAD_CMD
    reg  [31:0] dec_res;      // PING: a^b; WCLR/WROW_ADD/WROW_MUL: wptr; BAD_CMD: {24'd0,cmd}
    reg  [3:0]  dec_flg;
    always @(*) begin
        dec_act    = ACT_PING;
        dec_status = `ST_OK;
        dec_res    = 32'd0;
        dec_flg    = 4'd0;
        if (!chk_ok) begin
            dec_status = `ST_BAD_CHK;              // payload zeroed
        end
        else if (cmd == `CMD_PING) begin
            dec_res    = a ^ b;                   // depends on both operands
        end
        else if (cmd == `CMD_SNAP) begin
            dec_act    = ACT_SNAP;                // current DUT outputs
        end
        else if (cmd == `CMD_RESET) begin
            dec_act    = ACT_RESET;               // res = cmd_cnt (in S_IDLE)
        end
        else if (cmd == `CMD_WCLR) begin
            dec_act    = ACT_WCLR;
            dec_res    = {24'd0, wptr};           // the pointer BEFORE the clear
        end
        else if ((cmd == `CMD_WROW_ADD) || (cmd == `CMD_WROW_MUL)) begin
            dec_act    = ACT_WROW_ADD;
            dec_res    = {24'd0, wptr};           // the address being written
        end
        else if (cmd == `CMD_EXEC) begin
            if (exec_ok)
                dec_act    = ACT_EXEC;            // the stream (see S_FETCH)
            else begin
                // a violation: a single BAD_CMD frame, nothing is streamed
                dec_status = `ST_BAD_CMD;          // res[7:0] = offending cmd
                dec_res    = {24'd0, cmd};
            end
        end
        else begin
            dec_status = `ST_BAD_CMD;              // res[7:0] = offending cmd
            dec_res    = {24'd0, cmd};
        end
    end

    //=========================================================================
    // Decode pipeline register (stage 1.5): the combinational decode above
    // is LATCHED here, one cycle after req_valid_r, and the FSM below reads
    // the REGISTERED decode (dec_*_r), never the live combinational one.
    //
    // This is the third pipelining of the request path (after the running
    // checksum and the decode -> S_PREP split): the un-registered version's
    // WNS at 150 MHz was the req[] -> exec_ok range check -> FSM -> d_res
    // capture-enable chain (9 logic levels, -0.286 ns on the DSP backend).
    // Registering the decode splits it into two registered halves:
    //   req[]/chk_run -> decode logic -> dec_*_r   (the range check, ~4 levels)
    //   dec_*_r       -> FSM next-state / enables   (shallow: the FSM reads
    //                                                a register, not the
    //                                                live decode)
    // Cost: one cycle of request->response latency - invisible on the wire
    // (115200 baud holds each byte ~13000 design cycles) - and ~48 FFs.
    //
    // Alignment: dec_valid_r is req_valid_r delayed one cycle, so when it is
    // high the dec_*_r registers hold exactly the decode of the request whose
    // 11th byte was latched the cycle before req_valid_r rose. req[] and
    // chk_run are stable while req_valid_r is high (the next frame's first
    // byte is ~13000 cycles away on the wire), so the capture is race-free -
    // the same argument that makes wr_row/exec_idx safe combinationally.
    //=========================================================================
    reg         dec_valid_r;
    reg  [2:0] dec_act_r;
    reg  [7:0] dec_status_r;
    reg  [31:0] dec_res_r;
    reg  [3:0] dec_flg_r;

    always @(posedge clk)
        if (reset) begin
            dec_valid_r  <= 1'b0;
            dec_act_r    <= ACT_PING;
            dec_status_r <= 8'd0;
            dec_res_r    <= 32'd0;
            dec_flg_r    <= 4'd0;
        end else begin
            dec_valid_r  <= req_valid_r;
            dec_act_r    <= dec_act;
            dec_status_r <= dec_status;
            dec_res_r    <= dec_res;
            dec_flg_r    <= dec_flg;
        end

    //=========================================================================
    // Send pipeline (4 states):
    //
    //   S_IDLE  - wait for a request (or a queued BUSY); latch the decoded
    //             response (or the BUSY frame) into d_*. An EXEC instead
    //             starts the run (exec_start pulse) and enters S_FETCH.
    //   S_FETCH - wait for the next stream frame (fr_valid),
    //             latch it into d_* (status/res/flg + fr_last), pulse
    //             fr_take. The DUT flight itself lives in replay.v, not
    //             here - this is just the frame-by-frame handoff.
    //   S_PREP  - build the 7 response bytes from d_* (including the
    //             response checksum), latch into cur[].
    //   S_SEND  - stream cur[0..6] through the uart_tx handshake; after
    //             the last byte, serve the NEXT stream frame (exec_pend &&
    //             !exec_last -> S_FETCH), else a queued BUSY (defensive),
    //             else S_IDLE.
    //
    // d_* and cur[] are each registered, so no combinational path chains the
    // request-checksum adder into the response-checksum adder.
    //
    // Handshake with uart_tx (see the module): a 1-cycle `tx_start` is
    // accepted only while `tx_busy == 0`, and `tx_data` is latched on the
    // accepting cycle. So:
    //   - !byte_go && !tx_busy -> fire start for cur[sidx], byte_go set;
    //   -  byte_go &&  !tx_busy -> that byte finished, advance sidx;
    //   - last byte done -> serve a queued BUSY (defensive) or go to IDLE.
    //
    // The start pulse is exactly one cycle wide: it is asserted while
    // byte_go==0 and byte_go is set on the same cycle, so it can never
    // re-fire for the same byte.
    //
    //   BUSY (0x03) is the defensive answer to a request that completes while
    //   a response is still in flight (a host lockstep violation). Over real
    //   UART framing this is unreachable: a request takes ~955 us to arrive
    //   on the wire, longer than the ~608 us a response takes to send, so the
    //   11th request byte can never land mid-response. It is implemented
    //   anyway so the status space is complete and a misbehaving host gets
    //   an answer. A request arriving while a response is in flight is NOT
    //   written (wr_valid is S_IDLE-gated), so even a WROW_ADD or WROW_MUL can't corrupt the
    //   buffer while the link is busy.
    //=========================================================================
    localparam [1:0] S_IDLE  = 2'd0,
                     S_PREP  = 2'd1,
                     S_SEND  = 2'd2,
                     S_FETCH = 2'd3;      // wait for a stream frame

    reg  [1:0]  st;
    reg  [2:0]  sidx;           // 0..6, the response byte in flight
    reg         byte_go;        // start fired for cur[sidx], waiting for completion
    reg         busy_pend;      // defensive: a BUSY response is queued
    reg  [7:0]  d_status;       // decoded response (stage 1)
    reg  [31:0] d_res;
    reg  [3:0]  d_flg;
    reg         exec_pend;      // 5b: an EXEC stream is in progress
    reg         exec_last;      // 5b: the frame just fetched was the DONE
    reg  [7:0]  cur [0:6];      // the 7 response bytes (stage 2)

    always @(posedge clk)
        if (reset) begin
            st        <= S_IDLE;
            sidx      <= 3'd0;
            byte_go   <= 1'b0;
            busy_pend <= 1'b0;
            d_status  <= 8'd0;
            d_res     <= 32'd0;
            d_flg     <= 4'd0;
            exec_pend <= 1'b0;
            exec_last <= 1'b0;
            cmd_cnt   <= 16'd0;   // counter cleared by a hard reset
            cur[0] <= 8'd0; cur[1] <= 8'd0; cur[2] <= 8'd0; cur[3] <= 8'd0;
            cur[4] <= 8'd0; cur[5] <= 8'd0; cur[6] <= 8'd0;
        end
        else
            case (st)
        //-------------------------------------------------------------------
            S_IDLE: begin
                if (busy_pend) begin
                    // defensive: serve the queued BUSY frame first
                    busy_pend <= 1'b0;
                    d_status  <= `ST_BUSY;
                    d_res     <= 32'd0;
                    d_flg     <= 4'd0;
                    st        <= S_PREP;
                end
                else if (dec_valid_r) begin
                    if (dec_act_r == ACT_RESET) begin
                        // Monitoring: report the counter (the reset itself is
                        // NOT counted), then clear it. The response carries
                        // the value just latched, so the two never race.
                        d_status <= `ST_OK;
                        d_res    <= {16'd0, cmd_cnt};
                        d_flg    <= 4'd0;
                        cmd_cnt  <= 16'd0;
                        st       <= S_PREP;
                    end
                    else if (dec_act_r == ACT_EXEC) begin
                        // start the run (the exec_start pulse and
                        // the start/count are the combinational wires below,
                        // valid this decode cycle - replay latches them in
                        // its S_IDLE state). The response is the STREAM:
                        // count result frames + one DONE (the first result
                        // frame is the acceptance signal - no leading ACK).
                        // The EXEC request counts ONCE (the stream frames
                        // are not requests).
                        exec_pend <= 1'b1;
                        cmd_cnt   <= cmd_cnt + 16'd1;
                        st        <= S_FETCH;
                    end
                    else begin
                        // latch the decoded response (stage 1); count only
                        // the requests that will be answered OK (PING/SNAP/
                        // WCLR/WROW_ADD/WROW_MUL)
                        d_status <= dec_status_r;
                        if (dec_act_r == ACT_SNAP) begin
                            d_res  <= dut_res;      // current DUT outputs
                            d_flg  <= dut_flg;      // (idle-hold contract)
                        end
                        else begin
                            d_res  <= dec_res_r;
                            d_flg  <= dec_flg_r;
                        end
                        if (dec_status_r == `ST_OK)
                            cmd_cnt <= cmd_cnt + 16'd1;
                        st       <= S_PREP;
                    end
                end
            end
        //-------------------------------------------------------------------
            S_FETCH: begin
                // wait for the next stream frame (replay.v holds
                // it on fr_* until fr_take). A request completing here is
                // queued the same way as in S_SEND (defensive BUSY, served
                // after the DONE frame).
                if (dec_valid_r)
                    busy_pend <= 1'b1;      // defensive: request mid-stream
                if (fr_valid) begin
                    d_status  <= fr_status; // ST_OK (result) / ST_DONE (last)
                    d_res     <= fr_res;
                    d_flg     <= fr_flg;
                    exec_last <= fr_last;
                    st        <= S_PREP;
                end
            end
        //-------------------------------------------------------------------
            S_PREP: begin
                // build the 7 response bytes: status, res LE, flg, chk
                if (dec_valid_r)
                    busy_pend <= 1'b1;      // defensive: request mid-frame
                cur[0] <= d_status;
                cur[1] <= d_res[7:0];
                cur[2] <= d_res[15:8];
                cur[3] <= d_res[23:16];
                cur[4] <= d_res[31:24];
                cur[5] <= {4'd0, d_flg};
                cur[6] <= d_status + d_res[7:0] + d_res[15:8] + d_res[23:16]
                        + d_res[31:24] + {4'd0, d_flg};
                sidx    <= 3'd0;
                byte_go <= 1'b0;
                st      <= S_SEND;
            end
        //-------------------------------------------------------------------
            S_SEND: begin
                if (dec_valid_r)
                    busy_pend <= 1'b1;      // defensive: request while in flight
                if (byte_go && !tx_busy) begin
                    byte_go <= 1'b0;        // the byte just finished
                    if (sidx == 3'd6) begin
                        if (exec_pend && !exec_last) begin
                            // more stream frames - the result
                            // frames stay contiguous (the queued BUSY, if
                            // any, waits for the DONE frame)
                            st <= S_FETCH;
                        end
                        else begin
                            exec_pend <= 1'b0;  // stream complete (or none)
                            if (busy_pend) begin
                                // defensive: serve the queued BUSY frame
                                busy_pend <= 1'b0;
                                d_status  <= `ST_BUSY;
                                d_res     <= 32'd0;
                                d_flg     <= 4'd0;
                                st        <= S_PREP;
                            end
                            else
                                st <= S_IDLE;
                        end
                    end
                    else
                        sidx <= sidx + 3'd1;
                end
                else if (!byte_go && !tx_busy)
                    byte_go <= 1'b1;        // fire start for cur[sidx]
            end
        //-------------------------------------------------------------------
                default: st <= S_IDLE;
            endcase

    //=========================================================================
    // The row-RAM write path: one write per accepted WROW_ADD or WROW_MUL.
    //
    // Active for exactly the one cycle dec_valid_r is high (the registered
    // decode of the request whose 11th byte was latched the cycle before
    // req_valid_r rose), so replay.v stores the row at the pointer and
    // advances it at the same edge the link latches the ACK payload
    // (d_res = the pre-write wptr - both sides read the same register
    // value, no race). A BAD_CHK WROW_ADD/WROW_MUL decodes as ACT_PING
    // (the checksum fails first) and a busy request never gets this far, so
    // neither reaches the write port: the row is not stored and the pointer
    // holds (the host re-sends that one row).
    //
    // The enables read the REGISTERED decode (dec_act_r): with the decode
    // pipelined (stage 1.5 above), dec_act_r is a register, so the
    // range-check carry chain can no longer reach these paths combinationally
    // - the concern that motivated the primitive chk_ok/cmd conditions in
    // the un-pipelined version is gone. (dec_act_r == ACT_WROW_ADD is
    // value-identical to chk_ok && (cmd == CMD_WROW_ADD || cmd ==
    // CMD_WROW_MUL); likewise ACT_WCLR / ACT_EXEC with exec_ok.)
    //=========================================================================
    wire wrow_go = (st == S_IDLE) && !busy_pend && dec_valid_r && (dec_act_r == ACT_WROW_ADD);
    wire wclr_go = (st == S_IDLE) && !busy_pend && dec_valid_r && (dec_act_r == ACT_WCLR);

    assign wr_valid = wrow_go;
    assign wr_row   = {(cmd == `CMD_WROW_MUL), a, b, req[9]};
                            // the row: is_mul . a[31:0] . b[31:0] . byte9
                            // (is_mul routes the row in replay.v: 1 = fpu_mul,
                            // 0 = the fpu_add operation code in byte9[7:6])
    assign ptr_clr  = wclr_go;

    //=========================================================================
    // The EXEC run control: the same one-decode-cycle rule as the
    // write path - exec_start is high for the one cycle dec_valid_r is
    // high (the request is accepted, so the range check has passed:
    // 1 <= count, start + count <= ROWS, ex = 0 - encoded in
    // dec_act_r == ACT_EXEC), and replay.v - which is in its own
    // S_IDLE state - latches exec_start / exec_idx / exec_cnt at that edge.
    // a and b are stable while dec_valid_r is high (all 11 slots latched,
    // the next frame's first byte is ~13000 design cycles away on the wire),
    // so the presentation is race-free, like wr_row.
    //=========================================================================
    wire exec_go = (st == S_IDLE) && !busy_pend && dec_valid_r && (dec_act_r == ACT_EXEC);

    assign exec_start = exec_go;
    assign exec_idx   = a[7:0];      // start row (a <= ROWS - 1 < 256)
    assign exec_cnt   = b[8:0];      // count (1..ROWS <= 256)
    assign fr_take    = (st == S_FETCH) && fr_valid;   // the frame is latched

    //--- tx handshake ---------------------------------------------------------
    assign tx_start = (st == S_SEND) && !byte_go && !tx_busy;
    assign tx_data  = cur[sidx];

endmodule
