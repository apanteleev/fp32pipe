// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// Hardware test harness - top level (see README.md; the link protocol is
// PROTOCOL.md).
//
// Contents:
//   - the binary protocol of link.v on the built-in FTDI USB-UART (J4),
//     115200 8N1, both directions: an 11-byte request in, a 7-byte response
//     out (little-endian words, 8-bit-sum checksum); the commands, statuses
//     and semantics live in PROTOCOL.md;
//   - the row RAM + write pointer + the DUT bridge (replay.v): rows are
//     host-loaded at run time (no build-time ROM, no $readmemh); EXEC runs
//     them through the DUTs and streams the results back;
//   - monitoring: the 4-digit 7-segment display (seg/dp/an, active-LOW,
//     time-multiplexed) shows the command counter - the visible sign of
//     life on the board while the host works over the link; the display
//     is dark while reset is held.
//
// The DUTs: fpu_mul AND fpu_add (the adder is multiplier-free). The fpu_mul
// multiplier backend is the build's MULTIPLIER knob: netlist mult_24x24
// (default) or the builtin `*` on DSP48E1 slices (MULTIPLIER=dsp). Each row
// is routed by its unit bit (row[72], set by the command): WROW_MUL rows
// (cmd 0x12) -> fpu_mul (valid_in); WROW_ADD rows (cmd 0x10) -> fpu_add
// (valid_in + operation_in = byte-9 op: 0 ADD, 1 SUB, 2 MIN, 3 MAX);
// one shared row RAM holds mixed batches. The DUT bridge in replay.v presents
// the rows 1/cycle and captures the results 1/cycle, PIPE_STAGES edges
// behind the feed (both units present the same 7-edge flight to the
// bridge: fpu_add is 7 stages, fpu_mul is 6 plus the pad stage in this
// top); the owning unit's outputs HOLD the last row's result, which SNAP
// returns (tracking the last-used unit).
//
// There is no ASCII path: PING is the liveness probe, and every byte on the
// RX line belongs to a binary frame (all cmd bytes are < 0x20). See link.v
// for the protocol contract.
//
// Reset: the board centre button (rst_btn) is active-HIGH (0 at rest, 1
// when pressed - reference manual p.15) and is used directly. While held:
// the display is dark, no link traffic, both UART lines idle (TX
// idle-HIGH, the RX synchronizer reset to idle-HIGH).
//=============================================================================

module hw_top #(
    // The DESIGN clock (what this top runs on). The Vivado build sets it
    // with `HW_CLK_HZ (verilog_define, tcl/project.tcl: CLK_MHZ=140 ->
    // 140 MHz): every divider in this top derives from CLOCK_HZ, so the
    // wire rate (115200) is unchanged. The board oscillator on W5 is the
    // separate OSC_MHZ (fixed 100); when the two differ, the on-chip MMCM
    // (clk_mmcm) converts it. Icarus sims pass an explicit parameter at
    // instantiation (and bypass the MMCM), so the default never matters
    // there.
`ifdef HW_CLK_HZ
    parameter CLOCK_HZ   = `HW_CLK_HZ,
`else
    parameter CLOCK_HZ   = 100_000_000,
`endif
    parameter BAUD       = 115_200,       // UART baud rate
    parameter REFRESH_HZ = 250,           // 7-seg full-frame refresh rate (Hz)
    parameter ROWS       = 64             // row RAM depth (the board build and the host
                                          // both use 64 - the sim may pick a smaller
                                          // value to exercise the pointer wrap)
) (
    input  wire       clk,      // board oscillator (W5, OSC_MHZ); the MMCM
                                // (clk_mmcm) converts it to the design clock
    input  wire       rst_btn,  // board reset button (btnC); active-HIGH
    output wire [6:0] seg,      // 7-seg segments CA..CG (a..g), active-LOW
    output wire       dp,       // 7-seg decimal point DP (always off)
    output wire [3:0] an,       // 7-seg digit enables AN0..AN3, active-LOW
    output wire       uart_tx_o,// UART TX -> FTDI bridge, pin A18 (manual: "UART TXD")
    input  wire       uart_rx_i // UART RX <- FTDI bridge, pin B18 (manual: "UART RXD")
);

    //=========================================================================
    // Design clock: everything in this top (DUTs, link, UART, 7-seg) runs on
    // clk_fast = CLOCK_HZ. The pad oscillator (clk, W5) is OSC_MHZ (the
    // board's fixed 100 MHz); when the two differ, the chip's MMCM converts
    // it (rtl/clk_mmcm.v - the (M,D,O) plan is a build knob, tcl/project.tcl:
    // CLK_MHZ vs OSC_MHZ). In Icarus sim CLK_MMCM_BYPASS makes clk_mmcm a
    // plain wire, so the TBs drive the design clock directly and the sim
    // semantics are unchanged.
    //
    // Reset convention: the FPU units have NO reset (their registers start
    // undefined and are flushed by the first enabled row - replay pushes one
    // idle row after each reset, see rtl/replay.v). The harness units use a
    // synchronous, active-HIGH reset (sampled at the clock edge), which keeps
    // every register a retiming candidate. The board button is active-HIGH
    // (measured on the physical board, 2026-12-06), no inversion; the reset
    // is extended by the MMCM's LOCKED (quasi-static, ~50 us after
    // configuration) so nothing runs on clk_fast before the converted clock
    // is stable - the FPU pipeline is then flushed by replay's idle row, as
    // after every reset.
    //=========================================================================
    wire clk_fast;      // design clock (CLOCK_HZ)
    wire mmcm_locked;   // 1 once the MMCM has locked

    clk_mmcm u_clk (
        .clk_in  (clk),
        .clk_out (clk_fast),
        .locked  (mmcm_locked)
    );

    wire reset = rst_btn | ~mmcm_locked;

    //=========================================================================
    // UART RX - 8N1 receive from the host (see rtl/uart_rx.v).
    //
    // Note: frame_err is deliberately NOT used by the link. The link counts
    // every delivered frame (framing errors included) so the 11->7 invariant
    // can't break; the checksum is the integrity check (a glitched byte just
    // lands as a wrong value and is answered BAD_CHK).
    //=========================================================================
    wire       byte_v, frame_err;
    wire [7:0] rdata;

    uart_rx #(
        .CLOCK_HZ (CLOCK_HZ),
        .BAUD     (BAUD)
    ) u_rx (
        .clk       (clk_fast),
        .reset     (reset),
        .rx        (uart_rx_i),
        .byte_v    (byte_v),
        .data      (rdata),
        .frame_err (frame_err),   // intentionally unused by the link (see above)
        .busy      (/* not used at this level */)
    );

    //=========================================================================
    // The DUTs - fpu_mul (multiplier backend set by the build: the netlist
    // mult_24x24 by default, or the builtin `*` on DSP48 slices with
    // MULTIPLIER=dsp) + fpu_add (multiplier-free).
    //
    // Driven by replay.v's DUT bridge (the EXEC feed/capture,
    // see rtl/replay.v). Each unit's inputs are gated by the row's op field
    // (the bridge drives valid_in / operation_in per row); the idle unit
    // HOLDS its last result when idle - SNAP (link.v) reads the bridge's
    // muxed readout (dut_res/dut_flg: the last row's result, tracking the
    // last-used unit; 0/0 after a hard reset - replay's post-reset idle-row
    // flush, since the units have no reset of their own).
    //=========================================================================
    wire        mul_en;
    wire [31:0] mul_a;
    wire [31:0] mul_b;
    wire [3:0]  mul_ex;
    wire [1:0]  mul_mode;
    wire [31:0] mul_res_dut;
    wire [3:0]  mul_flg_dut;
    wire        add_valid;
    wire [1:0]  add_op;
    wire [31:0] add_a;
    wire [31:0] add_b;
    wire [3:0]  add_ex;
    wire [1:0]  add_mode;
    wire [31:0] add_res;
    wire [3:0]  add_flg;
    wire [31:0] dut_res;      // the bridge's SNAP readout (muxed, last unit)
    wire [3:0]  dut_flg;

    fpu_mul u_mul (
        .clk            (clk_fast),
        .valid_in       (mul_en),
        .op1_in         (mul_a),
        .op2_in         (mul_b),
        .exceptions_in  (mul_ex),
        .rounding_mode  (mul_mode),
        .res_out        (mul_res_dut),
        .exceptions_out (mul_flg_dut)
    );

    // Harness pad stage: fpu_mul is 6 pipeline stages, fpu_add is 7. These
    // two registers even the mul flight out to the SHARED 7-edge contract
    // that replay.v's feed/capture bookkeeping assumes (both units' flights
    // equal, in-order), so the capture timing and the SNAP readout are
    // uniform. (While the DUT is idle these keep latching the DUT's held
    // outputs - the idle-hold contract is preserved.)
    reg [31:0] mul_res;
    reg [3:0]  mul_flg;
    always @(posedge clk_fast)
    begin
        mul_res <= mul_res_dut;
        mul_flg <= mul_flg_dut;
    end

    fpu_add u_add (
        .clk            (clk_fast),
        .valid_in       (add_valid),
        .operation_in   (add_op),
        .op1_in         (add_a),
        .op2_in         (add_b),
        .exceptions_in  (add_ex),
        .rounding_mode  (add_mode),
        .res_out        (add_res),
        .exceptions_out (add_flg)
    );

    //=========================================================================
    // The row RAM + write pointer + the dual-unit DUT bridge
    // (see rtl/replay.v). The link presents one row per accepted
    // WROW_ADD / WROW_MUL (wr_valid / wr_row, including the row's unit bit)
    // and clears the pointer on WCLR (ptr_clr); it reads wptr for the
    // WROW_ADD/WROW_MUL/WCLR ACK payloads (the address written / the pointer before
    // the clear). For EXEC it pulses exec_start (start/count) and fetches
    // the run's frames one by one (fr_* / fr_take); replay routes each row
    // to fpu_mul or fpu_add (the unit bit), captures the owning unit's
    // result, and presents the SNAP readout (dut_*).
    //=========================================================================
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

    replay #(.ROWS(ROWS)) u_replay (
        .clk      (clk_fast),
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
        .mul_en     (mul_en),
        .mul_a      (mul_a),
        .mul_b      (mul_b),
        .mul_ex     (mul_ex),
        .mul_mode   (mul_mode),
        .mul_res    (mul_res),
        .mul_flg    (mul_flg),
        .add_valid  (add_valid),
        .add_op     (add_op),
        .add_a      (add_a),
        .add_b      (add_b),
        .add_ex     (add_ex),
        .add_mode   (add_mode),
        .add_res    (add_res),
        .add_flg    (add_flg),
        .dut_res    (dut_res),
        .dut_flg    (dut_flg)
    );

    //=========================================================================
    // Binary link protocol (see rtl/link.v; PROTOCOL.md).
    //=========================================================================
    wire       tx_start, tx_busy;
    wire [7:0] tx_data;
    wire [15:0] cmd_cnt;   // link -> 7-seg display (see the Monitoring block)

    link #(.ROWS(ROWS)) u_link (
        .clk      (clk_fast),
        .reset    (reset),
        .byte_v   (byte_v),
        .byte_d   (rdata),
        .tx_start (tx_start),
        .tx_data  (tx_data),
        .tx_busy  (tx_busy),
        .dut_res  (dut_res),
        .dut_flg  (dut_flg),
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

    //=========================================================================
    // Monitoring: the command counter on the 4-digit hex display.
    //
    // The link counts every request that receives an OK response (PING /
    // SNAP / WCLR / WROW_ADD / WROW_MUL / EXEC - the EXEC counts once per request, not per
    // streamed frame; a RESET reports the count and clears it - see link.v).
    // WCLR resets the write pointer but NOT this counter, so it keeps
    // running through the whole suite.
    // seg7 scans the digits and decodes each nibble (an[0] = rightmost
    // digit), so the counter reads as a 4-digit hex number: a live view of
    // test progress on the board (e.g. a 68-row load climbs 0000 -> 0044).
    // Dark while reset is held.
    //=========================================================================
    seg7 #(.CLOCK_HZ(CLOCK_HZ), .REFRESH_HZ(REFRESH_HZ)) u_disp (
        .clk   (clk_fast),
        .reset (reset),
        .data  (cmd_cnt),
        .seg   (seg),
        .dp    (dp),
        .an    (an)
    );

    //=========================================================================
    // UART TX - 8N1 transmit to the host (see rtl/uart_tx.v).
    //=========================================================================
    uart_tx #(
        .CLOCK_HZ (CLOCK_HZ),
        .BAUD     (BAUD)
    ) u_tx (
        .clk    (clk_fast),
        .reset  (reset),
        .start  (tx_start),
        .data   (tx_data),
        .tx     (uart_tx_o),
        .busy   (tx_busy)
    );

endmodule
