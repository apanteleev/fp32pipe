// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// replay - the host-writable row RAM, the write pointer, the DUT bridge -
// the EXEC feed/capture - and the result stream (the protocol is
// PROTOCOL.md).
//
// The row RAM holds the vectors the host loads at run time (no build-time
// ROM, no $readmemh - the rows come over the link). A row is the WROW_ADD /
// WROW_MUL request's payload (bytes 1-9) plus the unit bit the link
// derives from the command, in the link's request byte order:
//
//   row[72]    = unit bit (1 = a fpu_mul row, 0 = an fpu_add row)
//   row[71:40] = a[31:0]   (op1, the request's little-endian word, as a word)
//   row[39:8]  = b[31:0]   (op2)
//   row[7:0]   = request byte 9 = {op[1:0], mode[1:0], ex[3:0]}
//
// The unit bit ROUTES the row: 1 -> fpu_mul, 0 -> fpu_add with
// operation_in = byte 9's op field (0 ADD, 1 SUB, 2 MIN, 3 MAX - the
// fpu_add codes verbatim; on MUL rows the op field is ignored). The
// shared row RAM holds mixed mul/add rows and EXEC runs each row on its
// unit.
//
// Write-pointer semantics:
//   - WROW_ADD / WROW_MUL store the row at the write pointer and the pointer advances
//     (wraps mod ROWS). The link's ACK echoes the address written (the
//     pointer value before the advance).
//   - a WROW_ADD or WROW_MUL that fails the checksum never reaches this port: the link
//     filters it (its decode keeps the write port silent), so the row is
//     not stored, the pointer holds, and the host re-sends that one row;
//   - WCLR clears the write pointer to 0 and touches NOTHING else (the
//     command counter, the DUT, the result RAM, the EXEC run), so the
//     counter keeps running through the whole suite (the counter is
//     cleared by RESET, not WCLR - see PROTOCOL.md).
//
// EXEC: the link decodes `EXEC {start, count}` (1 <=
// count, start + count <= ROWS) and pulses exec_start; replay then runs a
// clean three-phase job and streams the frames back:
//
//   1. FEED (S_RUN)    - one row per cycle, 1/cycle back-to-back (mode/ex
//                        change row-to-row: the fast-mode contract), into
//                        the DUT bridge below;
//   2. CAPTURE (S_RUN) - one result per cycle, PIPE_STAGES edges behind the
//                        matching feed (see the DUT contract below); the
//                        feed and the capture OVERLAP in the same S_RUN
//                        state (a row enters the top of the pipeline and a
//                        result leaves the bottom on the same cycle), so a
//                        batch of any size 1..ROWS runs in
//                        count + PIPE_STAGES + 1 cycles with no back-
//                        pressure (the result RAM depth is ROWS);
//   3. STREAM (S_STREAM) - the captured results, one frame per fr_take,
//      followed by exactly ONE DONE frame (ST_DONE, res = the count).
//
// DUT contract (mirrored from test/tb/fpu_mul_tb.v and test/tb/fpu_add_tb.v):
// the DUT latches its inputs at the posedge
// that follows the apply, and the result is on the outputs PIPE_STAGES
// edges after that latch. Both units present this contract (a 7-edge flight;
// the adder is 7 register stages, the multiplier 6 - the ONE pad register
// after fpu_mul in hw_top.v evens the flight out; both units gate their
// input registers with a valid_in bit, idle-hold is valid low), so the ONE
// feed/capture bookkeeping below serves both.
//
// Dual-unit routing: each row is routed by its unit bit (row[72]) to
// exactly one unit - MUL row -> fpu_mul (valid_in high), adder row ->
// fpu_add (valid_in high, operation_in = byte-9 op: SUB/ADD/MIN/MAX); the
// idle unit is held (valid_in low) and its outputs HOLD. The capture
// mux picks the unit that owns the row being captured (capture order ==
// feed order, both flights PIPE_STAGES - in-order); the SNAP readout
// (dut_res/dut_flg) tracks the last-used unit (the last row fed).
//
// The link is the ONLY caller: exec_start pulses exactly one cycle, and
// only while replay is in S_IDLE (the link is single-request lockstep, so
// a second EXEC can only decode after this stream is done - at which
// point replay has returned to S_IDLE). fr_valid stays high while frames
// remain; fr_take (one cycle, from the link's fetch) advances the stream.
//=============================================================================

module replay #(
    parameter ROWS = 64        // row RAM depth (a power of 2; the build uses 64)
) (
    input  wire        clk,
    input  wire        reset,      // synchronous, active-HIGH (sampled at the clock edge)
    //--- write path ------------------------------------------------------------
    // one row per valid cycle, stored at the write pointer (which then
    // advances, wrapping mod ROWS). The link pulses this only in S_IDLE,
    // so at most one write per accepted request.
    input  wire        wr_valid,
    input  wire [72:0] wr_row,   // is_mul . a[31:0] . b[31:0] . byte9
    // WCLR: the write pointer <- 0 (the link drives it mutually exclusive
    // with wr_valid; the clear wins if both were ever asserted).
    input  wire        ptr_clr,
    // the write pointer: the address the NEXT WROW_ADD or WROW_MUL will take. 8 bits wide
    // (covers ROWS <= 256) so the link can embed it in the 32-bit ACK
    // payload without knowing ROWS.
    output wire [7:0]  wptr,
    //--- EXEC: the run control -------------------------------------------------
    // A one-cycle pulse, valid only while replay is in S_IDLE (see the
    // module header): start the run at exec_idx with exec_cnt rows.
    input  wire        exec_start,
    input  wire [7:0]  exec_idx,   // start row (exec_idx + exec_cnt <= ROWS)
    input  wire [8:0]  exec_cnt,   // rows to execute (1..ROWS)
    //--- the result stream -----------------------------------------------------
    // One frame per fr_take, in order: the count results (ST_OK), then ONE
    // DONE frame (ST_DONE, res = the count, flg = 0) - fr_last marks it.
    output wire        fr_valid,   // high while a frame is ready
    input  wire        fr_take,    // the link latched the frame -> advance
    output wire [7:0]  fr_status,  // ST_OK (result) / ST_DONE (the last frame)
    output wire [31:0] fr_res,
    output wire [3:0]  fr_flg,
    output wire        fr_last,
    //--- the DUT bridge (dual-unit) --------------------------------------------
    // The harness wires these to the two DUTs (fpu_mul + fpu_add in hw_top).
    // The bridge drives each unit's inputs from the row RAM (stable per
    // cycle) and captures the results PIPE_STAGES edges behind the feed.
    // A row is routed by its unit bit (row[72]): MUL row -> mul_en high
    // for that feed (fpu_add idles, valid_in low); adder row -> add_valid
    // high, add_op = byte-9 op field (SUB/ADD/MIN/MAX - the fpu_add codes
    // verbatim), fpu_mul idles. The idle unit's outputs HOLD (the units'
    // idle contract).
    output reg        mul_en,      // -> fpu_mul.valid_in (1 on a MUL-row feed)
    output reg  [31:0] mul_a,      // -> fpu_mul.op1_in
    output reg  [31:0] mul_b,      // -> fpu_mul.op2_in
    output reg  [3:0]  mul_ex,     // -> fpu_mul.exceptions_in
    output reg  [1:0]  mul_mode,   // -> fpu_mul.rounding_mode
    input  wire [31:0] mul_res,    // <- fpu_mul.res_out
    input  wire [3:0]  mul_flg,    // <- fpu_mul.exceptions_out
    output reg        add_valid,  // -> fpu_add.valid_in (1 on an ADD-row feed)
    output reg  [1:0]  add_op,     // -> fpu_add.operation_in
    output reg  [31:0] add_a,      // -> fpu_add.op1_in
    output reg  [31:0] add_b,      // -> fpu_add.op2_in
    output reg  [3:0]  add_ex,     // -> fpu_add.exceptions_in
    output reg  [1:0]  add_mode,   // -> fpu_add.rounding_mode
    input  wire [31:0] add_res,    // <- fpu_add.res_out
    input  wire [3:0]  add_flg,    // <- fpu_add.exceptions_out
    // The SNAP readout: the LAST row's result, whichever unit produced it
    // (SNAP tracks the last-used unit; after a hard reset both
    // units' outputs are 0 by their reset contract, so SNAP reads 0/0).
    output wire [31:0] dut_res,
    output wire [3:0]  dut_flg
);

    //--- status codes (shared with link.v; PROTOCOL.md) -------------------------
    // From the shared header (defines.v), listed before this file: `ST_OK /
    // `ST_DONE - so the device, the sim, and replay all share one spelling.

    //--- DUT flight timing (mirrored from test/tb/fpu_mul_tb.v) ---------------
    // DUT pipeline: a value latched into the input buffer at edge E is on
    // the (padded) outputs after edge E + PIPE_STAGES (fpu_mul:
    // ibuf -> mul -> lzero -> norm -> round -> out, plus the pad register in
    // hw_top; fpu_add: 7 stages - both present the same 7-edge flight). The
    // first row the bridge presents is latched at the FIRST posedge after
    // exec_start, so its result is valid PIPE_STAGES edges later; lat
    // counts that out (+1 for the feed latch cycle) before the capture may
    // start.
    localparam PIPE_STAGES = 6;

    localparam AW = (ROWS > 1) ? $clog2(ROWS) : 1;

    //=========================================================================
    // Write path.
    //=========================================================================
    reg [AW-1:0] wptr_r;
    always @(posedge clk)
        if (reset)
            wptr_r <= {AW{1'b0}};
        else if (ptr_clr)
            wptr_r <= {AW{1'b0}};
        else if (wr_valid)
            wptr_r <= wptr_r + 1'b1;      // AW bits wrap mod ROWS (ROWS = 2**AW)

    // the row RAM (write path: the host loads it with WROW_ADD / WROW_MUL;
    // the EXEC feed reads it; the link never reads it back - PROTOCOL.md).
    reg [72:0] row_ram [0:ROWS-1];   // is_mul . a[31:0] . b[31:0] . byte9
    always @(posedge clk)
        if (wr_valid)
            row_ram[wptr_r] <= wr_row;

    // zero-extend the pointer to the 8-bit ACK width (assignment
    // truncation keeps the low 8 bits of {8'b0, wptr_r}, i.e. wptr_r for
    // ROWS <= 256).
    assign wptr = { {8{1'b0}}, wptr_r };

    //=========================================================================
    // EXEC: the DUT bridge + the result RAM + the stream.
    //
    //   S_IDLE    - exec_start: latch start/count, present the first row
    //               (enable high), go to S_RUN.
    //   S_RUN     - feed one row per cycle while rows remain (the DUT
    //               latches it at the cycle's posedge) AND capture one
    //               result per cycle while any is in flight (valid
    //               PIPE_STAGES edges behind its feed). The two overlap:
    //               a batch of N rows runs in N + PIPE_STAGES + 1 cycles,
    //               1/cycle in, 1/cycle out, no backpressure.
    //   S_STREAM  - present the captured results, one per fr_take, then
    //               the single DONE frame (ST_DONE, res = the count).
    //
    // In-flight bookkeeping: cap_left = rows latched by the DUT but not
    // yet captured. A feed adds one at the latch edge, a capture removes
    // one; the run is done when the feed is complete and the last result
    // has been captured (feed_left == 0 && cap_left == 1 && capturing).
    //=========================================================================
    localparam [1:0] S_IDLE   = 2'd0,
                     S_RUN    = 2'd1,
                     S_STREAM = 2'd2;

    reg  [1:0]  st;
    reg  [AW-1:0] rd_ptr;        // the row currently presented (feed pointer)
    reg  [8:0]  feed_left;       // rows still to feed (incl. the one presented)
    reg  [8:0]  cap_left;        // results in flight (latched, not yet captured)
    reg  [2:0]  lat;             // cycles until the first fed row's result is valid
    reg  [AW-1:0] cap_ptr;       // result RAM write pointer (capture)
    reg  [AW-1:0] cap_row;       // the row currently being captured
    reg  [8:0]  fr_left;         // frames left in the stream (count + the DONE)
    reg  [AW-1:0] fr_ptr;        // result RAM read pointer (stream)
    reg  [8:0]  done_cnt;        // the DONE payload (the count streamed)
    reg         last_add;        // the last row fed was an add-unit row (SNAP mux)
    reg         flush;           // one-cycle idle-row flush after reset (no-reset FPU)

    // the result RAM (36 bits: res[31:0] . flg[3:0]).
    reg [35:0] res_ram [0:ROWS-1];

    wire feed_go = (st == S_RUN) && (feed_left > 9'd0);
    wire cap_go  = (st == S_RUN) && (lat == 3'd0) && (cap_left > 9'd0);

    //--- the capture mux -------------------------------------------------------
    // The row currently being captured: captures happen in feed order
    // (both units' flights are PIPE_STAGES, in-order), so the k-th capture
    // is the (k-1)-th row fed - cap_row walks the row RAM in lockstep with
    // the captures (row_ram is stable during the run: WROW_ADD/WROW_MUL only
    // happen in S_IDLE). Its unit bit selects the unit whose outputs to store.
    wire cap_is_add = !row_ram[cap_row][72];        // 0 = adder row -> fpu_add

    // NOTE: keep reset OUT of this block's sensitivity list. The block
    // contains the result RAM (res_ram); a RAM inside an async-reset-
    // sensitive always block cannot be implemented as BRAM/LUTRAM
    // (Vivado 8-4767) and falls back to ~2300 flip-flops. The reset branch
    // below still clears the control registers - sampled at the clock edge
    // (reset is held >= 1 cycle in all flows).
    always @(posedge clk)
        if (reset) begin
            st        <= S_IDLE;
            rd_ptr    <= {AW{1'b0}};
            feed_left <= 9'd0;
            cap_left  <= 9'd0;
            lat       <= 3'd0;
            cap_ptr   <= {AW{1'b0}};
            cap_row   <= {AW{1'b0}};
            fr_left   <= 9'd0;
            fr_ptr    <= {AW{1'b0}};
            done_cnt  <= 9'd0;
            // the FPU units have NO reset: after reset their pipelines are
            // undefined (the idle-hold gates keep the power-up values). The
            // flush below pushes one idle (zero) row through each unit so
            // their outputs settle to a defined 0/0 -> SNAP returns 0/0.
            flush    <= 1'b1;
            // both units idle (valid low)
            mul_en   <= 1'b0;
            mul_a    <= 32'd0;
            mul_b    <= 32'd0;
            mul_ex   <= 4'd0;
            mul_mode <= 2'd0;
            add_valid <= 1'b0;
            add_op    <= 2'b00;
            add_a    <= 32'd0;
            add_b    <= 32'd0;
            add_ex   <= 4'd0;
            add_mode <= 2'd0;
            last_add <= 1'b0;
        end
        else
            case (st)
        //-------------------------------------------------------------------
            S_IDLE:
                if (exec_start) begin
                    flush <= 1'b0;  // the run's own rows flush the units
                    // Latch the run and present the FIRST row now (the unit
                    // that owns it latches it at the next posedge). Routing
                    // by the row's unit bit: MUL row -> fpu_mul
                    // (valid_in high), adder row -> fpu_add (valid_in high,
                    // operation_in = byte-9 op); on a MUL row the adder's
                    // valid_in is low, so it idles and holds.
                    rd_ptr    <= exec_idx[AW-1:0];
                    feed_left <= exec_cnt;          // incl. the first row
                    cap_left  <= 9'd0;
                    lat       <= PIPE_STAGES + 1;   // first result valid that long
                    cap_ptr   <= {AW{1'b0}};
                    cap_row   <= exec_idx[AW-1:0];  // the first capture is row exec_idx
                    done_cnt  <= exec_cnt;          // the DONE payload
                    mul_en    <= row_ram[exec_idx[AW-1:0]][72];
                    add_valid <= !row_ram[exec_idx[AW-1:0]][72];
                    add_op    <= row_ram[exec_idx[AW-1:0]][7:6];
                    mul_a     <= row_ram[exec_idx[AW-1:0]][71:40];
                    mul_b     <= row_ram[exec_idx[AW-1:0]][39:8];
                    mul_ex    <= row_ram[exec_idx[AW-1:0]][3:0];
                    mul_mode  <= row_ram[exec_idx[AW-1:0]][5:4];
                    add_a     <= row_ram[exec_idx[AW-1:0]][71:40];
                    add_b     <= row_ram[exec_idx[AW-1:0]][39:8];
                    add_ex    <= row_ram[exec_idx[AW-1:0]][3:0];
                    add_mode  <= row_ram[exec_idx[AW-1:0]][5:4];
                    last_add <= !row_ram[exec_idx[AW-1:0]][72];
                    st       <= S_RUN;
                end
                else if (flush) begin
                    // The FPU units have no reset: push ONE idle (zero) row
                    // through each - MUL with valid_in high, ADD with
                    // valid_in high + an ADD op (that un-gates the adder's
                    // IBUF). A few cycles later both outputs hold the defined
                    // 0/0 (the SNAP contract); a real run overwrites this
                    // anyway.
                    mul_en    <= 1'b1;
                    add_valid <= 1'b1;
                    add_op    <= 2'b01;   // ADD, a=b=0
                    flush     <= 1'b0;
                end
                else begin
                    mul_en    <= 1'b0;
                    add_valid <= 1'b0;
                    add_op    <= 2'b00;
                end
        //-------------------------------------------------------------------
            S_RUN: begin
                // -- feed: one row per cycle while rows remain -------------
                if (feed_go) begin
                    if (feed_left > 9'd1) begin
                        // present the next row (rd_ptr advances to it),
                        // routed by its unit bit: MUL row ->
                        // fpu_mul valid, adder row -> fpu_add valid +
                        // operation_in; both units get the operands (the
                        // idle unit's IBUF holds - its gate is closed)
                        rd_ptr    <= rd_ptr + 1'b1;
                        feed_left <= feed_left - 9'd1;
                        mul_en    <= row_ram[rd_ptr + 1'b1][72];
                        add_valid <= !row_ram[rd_ptr + 1'b1][72];
                        add_op    <= row_ram[rd_ptr + 1'b1][7:6];
                        mul_a     <= row_ram[rd_ptr + 1'b1][71:40];
                        mul_b     <= row_ram[rd_ptr + 1'b1][39:8];
                        mul_ex    <= row_ram[rd_ptr + 1'b1][3:0];
                        mul_mode  <= row_ram[rd_ptr + 1'b1][5:4];
                        add_a     <= row_ram[rd_ptr + 1'b1][71:40];
                        add_b     <= row_ram[rd_ptr + 1'b1][39:8];
                        add_ex    <= row_ram[rd_ptr + 1'b1][3:0];
                        add_mode  <= row_ram[rd_ptr + 1'b1][5:4];
                        last_add  <= !row_ram[rd_ptr + 1'b1][72];
                    end
                    else begin
                        // the last row: the owning unit latches it at this
                        // edge, then both units idle (outputs HOLD)
                        feed_left <= 9'd0;
                        mul_en    <= 1'b0;
                        add_valid <= 1'b0;
                        add_op    <= 2'b00;
                    end
                end
                // -- latency countdown (first result valid at lat == 0) ----
                if (lat > 3'd0)
                    lat <= lat - 3'd1;
                // -- capture: one result per cycle while any is in flight --
                // (store the unit that owns the row being captured,
                // cap_row walking in lockstep with the captures)
                if (cap_go) begin
                    res_ram[cap_ptr] <= cap_is_add ? {add_res, add_flg}
                                                   : {mul_res, mul_flg};
                    cap_row <= cap_row + 1'b1;
                    if (cap_left == 9'd1) begin
                        // last result captured - the stream starts now
                        fr_left <= done_cnt + 9'd1; // count results + the DONE
                        fr_ptr  <= {AW{1'b0}};
                        st      <= S_STREAM;
                    end
                    else
                        cap_ptr <= cap_ptr + 1'b1;
                end
                // -- in-flight bookkeeping (feed +1, capture -1) -----------
                cap_left <= cap_left + (feed_go ? 9'd1 : 9'd0)
                                     - (cap_go  ? 9'd1 : 9'd0);
            end
        //-------------------------------------------------------------------
            S_STREAM:
                if (fr_take) begin
                    if (fr_left == 9'd1) begin
                        // the DONE frame was consumed - the run is over
                        fr_left <= 9'd0;
                        st      <= S_IDLE;
                    end
                    else begin
                        fr_ptr  <= fr_ptr + 1'b1;
                        fr_left <= fr_left - 9'd1;
                    end
                end
        //-------------------------------------------------------------------
                default: st <= S_IDLE;
            endcase

    //=========================================================================
    // Stream presentation (combinational, stable while fr_valid is high and
    // held until the fr_take that consumes it): count result frames, then
    // the single DONE frame (ST_DONE, res = the count, flg = 0).
    //=========================================================================
    wire result_frame = (st == S_STREAM) && (fr_left > 9'd1);

    assign fr_valid  = (st == S_STREAM);
    assign fr_status = result_frame ? `ST_OK : `ST_DONE;
    // the RAM word is {res[31:0], flg[3:0]} (36 bits) - res is the TOP 32.
    assign fr_res    = result_frame ? res_ram[fr_ptr][35:4] : {16'd0, done_cnt};
    assign fr_flg    = result_frame ? res_ram[fr_ptr][3:0]  : 4'd0;
    assign fr_last   = !result_frame;

    //=========================================================================
    // The SNAP readout (SNAP tracks the last-used unit).
    //
    // The idle-hold contract is per unit: after the last feed each unit's
    // outputs HOLD its own last result (both with valid_in = 0).
    // last_add marks which unit the LAST row fed belongs to, so the
    // mux returns exactly the last row's result: WROW_ADD/WROW_MUL -> EXEC {r,1} -> R,
    // SNAP -> R, SNAP -> R holds across unit switches (MUL row -> ADD row).
    // After a hard reset both units read 0 (their reset contract), so the
    // mux value is 0/0 either way (last_add = 0 then too).
    //=========================================================================
    assign dut_res = last_add ? add_res : mul_res;
    assign dut_flg = last_add ? add_flg : mul_flg;

endmodule
