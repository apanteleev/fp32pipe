// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// Fmax-measurement wrapper (see tcl/unit.tcl, `make unit-bit` / unit-sweep).
//
// Why a wrapper: a unit with bare floating top-level ports does not pass
// P&R on 7-series - the placer requires EVERY top-level IO to sit on a pad
// ("OBUF is not placed" / "IO Clock Placer failed"), and assigning pins +
// IOSTANDARD would bolt the chip's I/O arcs (pad delays) and IOBs onto the
// unit's own numbers.
//
// So the wrapper exposes only `clk` (a clock comes from a pad in any real
// system - it is assigned to the board's oscillator pin, W5) plus one
// glue bit `alive_q` (given an IOSTANDARD, no pin - Vivado picks the pad),
// and drives and captures ALL of the unit's data ports with internal glue:
//   - a Fibonacci LFSR (one FF per DUT input bit) drives every input. Its
//     state is data-dependent (via `alive`), so synthesis cannot
//     constant-propagate the unit away;
//   - the unit's outputs are captured into sink registers (a realistic
//     "next-stage" capture - this is the DUT-output path the timing report
//     shows for the unit), then XOR-reduced (<= 3 LUT levels) into the
//     LFSR feedback, which keeps EVERY output bit live;
//   - `alive_q` registers the reduced `alive` bit: an observable top-level
//     output is REQUIRED - Vivado 2026.2 synthesis eliminates the whole
//     unobservable state cone of a design with no top-level outputs
//     ("The design is empty" at P&R), even with `keep` on the DUT.
//
// Neither glue port ever touches a DUT path: the DUT's output path ends
// at the sink registers (internal), and alive_q is driven by the reduction
// glue, not by the DUT. Glue cost: W+37 FFs and ~9 LUTs (W = the unit's
// input bit count).
//=============================================================================

module fpu_mul_unit_top (
    input        clk,
    output reg   alive_q
);

    // The unit's outputs (driven by the DUT below).
    wire [`FLOAT_WIDTH-1:0] res_out;
    wire [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_out;

    // ---- Keep the outputs live: capture, then reduce (<= 3 LUT levels) --
    localparam OUT_W = `FLOAT_WIDTH + `FP_EXCEPTIONS_WIDTH; // 36
    localparam GRP_N = OUT_W / 6;                            // 6 groups x 6 bits

    reg [OUT_W-1:0] sink;
    always @(posedge clk)
        sink <= {res_out, exceptions_out};

    wire [GRP_N-1:0] grp;
    genvar i;
    generate
        for (i = 0; i < GRP_N; i = i + 1) begin
            assign grp[i] = ^sink[i*6 +: 6];   // each 6-bit XOR fits one LUT6
        end
    endgenerate
    wire alive = ^grp;                         // one LUT6

    // Observable top output (see the header): keeps the whole cone live in
    // synthesis. Registered, so the DUT-output path stays clean (ends at
    // the sink) and the pad arc is a trivial FF -> OBUF.
    always @(posedge clk)
        alive_q <= alive;

    // ---- Stimulus: Fibonacci LFSR, one FF per DUT input bit ------------
    localparam W = 1 + 2*`FLOAT_WIDTH + `FP_EXCEPTIONS_WIDTH + `FP_ROUND_WIDTH;

    reg [W-1:0] st;
    wire fdbk = st[W-1] ^ st[5] ^ alive;
    always @(posedge clk)
        st <= {st[W-2:0], fdbk};

    // The LFSR feeds the DUT's input registers with bare wires (no logic in
    // between), so no glue depth lands on the DUT-input paths. keep: the DUT
    // is the thing under measurement - never let the optimizer touch it.
    (* keep = "true" *)
    fpu_mul dut (
        .clk            (clk),
        .valid_in       (st[0]),
        .op1_in         (st[1 +: `FLOAT_WIDTH]),
        .op2_in         (st[1 + `FLOAT_WIDTH +: `FLOAT_WIDTH]),
        .exceptions_in  (st[1 + 2*`FLOAT_WIDTH +: `FP_EXCEPTIONS_WIDTH]),
        .rounding_mode  (st[1 + 2*`FLOAT_WIDTH + `FP_EXCEPTIONS_WIDTH +: `FP_ROUND_WIDTH]),
        .res_out        (res_out),
        .exceptions_out (exceptions_out)
    );
endmodule


module fpu_add_unit_top (
    input        clk,
    output reg   alive_q
);

    wire [`FLOAT_WIDTH-1:0] res_out;
    wire [`FP_EXCEPTIONS_WIDTH-1:0] exceptions_out;

    localparam OUT_W = `FLOAT_WIDTH + `FP_EXCEPTIONS_WIDTH; // 36
    localparam GRP_N = OUT_W / 6;                            // 6 groups x 6 bits

    reg [OUT_W-1:0] sink;
    always @(posedge clk)
        sink <= {res_out, exceptions_out};

    wire [GRP_N-1:0] grp;
    genvar i;
    generate
        for (i = 0; i < GRP_N; i = i + 1) begin
            assign grp[i] = ^sink[i*6 +: 6];
        end
    endgenerate
    wire alive = ^grp;

    always @(posedge clk)
        alive_q <= alive;

    localparam W = 1 + `FPADD_CMD_WIDTH + 2*`FLOAT_WIDTH + `FP_EXCEPTIONS_WIDTH + `FP_ROUND_WIDTH;

    reg [W-1:0] st;
    wire fdbk = st[W-1] ^ st[5] ^ alive;
    always @(posedge clk)
        st <= {st[W-2:0], fdbk};

    (* keep = "true" *)
    fpu_add dut (
        .clk            (clk),
        .valid_in       (st[0]),
        .operation_in   (st[1 +: `FPADD_CMD_WIDTH]),
        .op1_in         (st[1 + `FPADD_CMD_WIDTH +: `FLOAT_WIDTH]),
        .op2_in         (st[1 + `FPADD_CMD_WIDTH + `FLOAT_WIDTH +: `FLOAT_WIDTH]),
        .exceptions_in  (st[1 + `FPADD_CMD_WIDTH + 2*`FLOAT_WIDTH +: `FP_EXCEPTIONS_WIDTH]),
        .rounding_mode  (st[1 + `FPADD_CMD_WIDTH + 2*`FLOAT_WIDTH + `FP_EXCEPTIONS_WIDTH +: `FP_ROUND_WIDTH]),
        .res_out        (res_out),
        .exceptions_out (exceptions_out)
    );
endmodule
