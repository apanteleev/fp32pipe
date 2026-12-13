// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// Fuzz cross-check testbench for fpu_add.
//
// Replays the random vectors from test/gen_fuzz.py against BOTH the RTL
// (fpu_add) and the VPI behavioral functions ($fadd/$fsub/$fmin/$fmax,
// delayed by a 7-stage line to match the RTL latency), and compares:
//
//   RTL vs golden   strict: result word AND exception flags
//                   (a mismatch = an RTL or golden-model bug)
//   RTL vs VPI      relaxed: result word only, with +0 == -0 and
//                   NaN == NaN (a mismatch OUTSIDE those classes = a real
//                   divergence between the RTL and the host C library)
//
// Rounding: RNE only - the host C library computes round-to-nearest-even;
// the other modes are covered by the deterministic vector-replay tests.
//
// Latency: the RTL result for a vector is valid 7 posedges after the
// vector is applied (latched on the 1st posedge, 6 more to the output
// register - the same PIPE_STAGES=6 contract as the existing fpu_add_tb),
// and the 7-stage VPI delay line below is aligned the same way (verified
// against the RTL in both slow and fast modes): at the end of iteration i
// both sides show the result of vector i - (L-1).
//
// Vector in-word (gen_fuzz.py): {op[2:0], a[31:0], b[31:0], ex[3:0]}
// packed compactly, 71 bits: op at [70:68], a at [67:36], b at [35:4],
// ex at [3:0] (same convention as the existing add_in.hex layout).
//   op: 1 ADD, 2 SUB, 3 MIN, 4 MAX
//   SUB is the native RTL command (FPADD_SUB = 0b01): the RTL inverts
//   op2's sign bit at its input, and the VPI side uses $fsub on the
//   original operands - both SUB paths are exercised.
//=============================================================================

module fuzz_add_tb;

`include "defines.v"

reg clk;
initial clk = 0;
always #5 clk = ~clk;

localparam L    = 7;               // delay-line depth == RTL pipeline latency
localparam MAXV = 65536;

reg [70:0] in_mem  [0:MAXV-1];
reg [35:0] exp_mem [0:MAXV-1];
reg [31:0] cnt_mem [0:0];          // vector count, loaded from fuzz_add_count.hex
integer n_vec = 0;
integer i, k;

//----------------------------------------------------------------------------
// DUT
//----------------------------------------------------------------------------
reg        v_valid;
reg [1:0]  v_op;
reg [31:0] v_a, v_b;
reg [3:0]  v_ex;
wire [31:0] rtl_res;
wire [3:0]  rtl_flg;

fpu_add DUT (
    .clk(clk),
    .valid_in(v_valid),
    .operation_in(v_op),
    .op1_in(v_a),
    .op2_in(v_b),
    .exceptions_in(v_ex),
    .rounding_mode(`FP_ROUND_TIES_TO_EVEN),
    .res_out(rtl_res),
    .exceptions_out(rtl_flg)
);

//----------------------------------------------------------------------------
// VPI model: one uniform delay line over the behavioral functions
//----------------------------------------------------------------------------
reg [31:0] op_a, op_b;
reg [2:0]  op_code;
reg [3:0]  li;
reg [31:0] line [0:L-1];
wire [31:0] vpi_res = line[L-1];

always @(posedge clk)
begin
    case (op_code)
        3'd1: line[0] <= $fadd(op_a, op_b);
        3'd2: line[0] <= $fsub(op_a, op_b);
        3'd3: line[0] <= $fmin(op_a, op_b);
        3'd4: line[0] <= $fmax(op_a, op_b);
        default: line[0] <= {32{1'bX}};
    endcase
    for (li = 0; li < L-1; li = li + 1)
        line[li+1] <= line[li];
end

//----------------------------------------------------------------------------
// Comparison helpers
//----------------------------------------------------------------------------
// IEEE leaves the bit pattern of some results implementation-defined.  The
// RTL's pinned rules (zero sign: value order, tie -> operand 2; NaN: quiet
// NaN with the unit's own sign) deviate from the host C library in those
// cases, so the RTL-vs-VPI comparison treats:
//   +0 == -0   and   NaN == NaN   (class equality)
function is_zero(input [31:0] x);
    begin
        is_zero = (x == 32'h00000000) || (x == 32'h80000000);
    end
endfunction

function is_nan(input [31:0] x);
    begin
        is_nan = (x[30:23] == 8'hFF) && (x[22:0] != 32'h0);
    end
endfunction

function rel_eq(input [31:0] x, input [31:0] y);
    begin
        rel_eq = (x === y) || (is_zero(x) && is_zero(y)) ||
                 (is_nan(x) && is_nan(y));
    end
endfunction

//----------------------------------------------------------------------------
// Checking
//----------------------------------------------------------------------------
integer n_fail_rg   = 0;           // RTL vs golden (strict)
integer n_fail_rv   = 0;           // RTL vs VPI (outside the relaxed classes)
integer n_relaxed   = 0;           // RTL vs VPI: differ, but within the relaxed classes
integer n_printed   = 0;
localparam MAX_PRINT = 50;

task print_fail(input [15:0] idx, input [31:0] got, input [31:0] vpi_v,
                input [3:0] got_flg, input [3:0] exp_flg);
    reg [70:0] w;
    begin
        if (n_printed < MAX_PRINT)
        begin
            n_printed = n_printed + 1;
            w = in_mem[idx];
            $display("  vec[%0d] op=%0d a=%h b=%h ex=%h : rtl=%h flg=%b, vpi=%h, golden=%h flg=%b",
                     idx, w[70:68], w[67:36], w[35:4], w[3:0],
                     got, got_flg, vpi_v, exp_mem[idx][35:4], exp_flg);
        end
    end
endtask

task check(input [15:0] idx);
    begin
        // strict: RTL vs golden (result AND flags)
        if (rtl_res !== exp_mem[idx][35:4] || rtl_flg !== exp_mem[idx][3:0])
        begin
            n_fail_rg = n_fail_rg + 1;
            print_fail(idx, rtl_res, vpi_res, rtl_flg, exp_mem[idx][3:0]);
        end
        // relaxed: RTL vs VPI (result word only)
        if (!rel_eq(rtl_res, vpi_res))
        begin
            n_fail_rv = n_fail_rv + 1;
            print_fail(idx, rtl_res, vpi_res, rtl_flg, exp_mem[idx][3:0]);
        end
        else if (rtl_res !== vpi_res)
            n_relaxed = n_relaxed + 1;
    end
endtask

//----------------------------------------------------------------------------
// Apply / run
//----------------------------------------------------------------------------
task apply(input [70:0] word);
    begin
        op_code = word[70:68];
        op_a = word[67:36];
        op_b = word[35:4];
        v_ex = word[3:0];
        case (word[70:68])
            3'd1: v_op = `FPADD_ADD;
            3'd2: v_op = `FPADD_SUB;      // native SUB (the RTL flips op2's sign)
            3'd3: v_op = `FPADD_MIN;
            3'd4: v_op = `FPADD_MAX;
            default: v_op = `FPADD_ADD;   // the row is not latched (valid low)
        endcase
        v_valid = (word[70:68] >= 3'd1) && (word[70:68] <= 3'd4);
        v_a = word[67:36];
        v_b = word[35:4];
    end
endtask

task run_fast;
    begin
        // Feed the vectors back-to-back (full throughput).
        //
        // The "#1" delays are load-bearing (same as in fpu_add_tb):
        //  - before apply(): puts the input change strictly between clock
        //    edges, otherwise the DUT would sample the next vector early;
        //  - after @(posedge clk): lets the DUT's non-blocking updates
        //    settle before check() reads the outputs.
        for (i = 0; i < n_vec; i = i + 1)
        begin
            #1;
            apply(in_mem[i]);
            @(posedge clk);
            // the result of vector i-(L-1) is valid now (L edges after
            // its application: its own latching edge + L-1 more)
            if (i >= L - 1)
            begin
                #1;
                check(i - (L-1));
            end
        end

        // Drain: the last L-1 vectors are still in flight.  Idle the DUT
        // (valid low); the VPI line keeps its last operands (it re-injects
        // the same value, which is harmless - the in-flight results have
        // already been shifted past it).
        v_valid = 1'b0;
        for (k = 0; k < L-1; k = k + 1)
        begin
            @(posedge clk);
            #1;
            if (n_vec - (L-1) + k >= 0)
                check(n_vec - (L-1) + k);
        end
    end
endtask

initial
begin
    v_valid = 1'b0; v_op = 2'b00; v_a = 32'h0; v_b = 32'h0; v_ex = 4'h0;
    op_code = 3'd0; op_a = 32'h0; op_b = 32'h0;

    // (no reset: the DUT registers start undefined, but the back-to-back
    // replay flushes the pipeline with real data - each vector's output,
    // checked PIPE_STAGES edges after its latch, is a pure function of that
    // vector regardless of the power-up state)

    $readmemh("test/out/fuzz_add_count.hex", cnt_mem);
    n_vec = cnt_mem[0];
    if (n_vec == 0 || n_vec > MAXV)
    begin
        $display("FATAL: bad vector count %0d (max %0d) - run 'make fuzz' first",
                 n_vec, MAXV);
        $finish;
    end
    $readmemh("test/out/fuzz_add_in.hex", in_mem);
    $readmemh("test/out/fuzz_add_exp.hex", exp_mem);
    $display("Loaded %0d fuzz vectors (see test/out/fuzz_add_index.txt for the list)", n_vec);

    repeat (L + 2) @(posedge clk);   // let the lines fill / the DUT settle

    $display("== fuzz: back-to-back, full throughput (RNE)");
    run_fast();

    if (n_fail_rg == 0 && n_fail_rv == 0)
        $display("PASS: fuzz_add - %0d vectors (rtl/vpi relaxed-class differences: %0d)",
                 n_vec, n_relaxed);
    else
        $display("FAIL: fuzz_add - %0d vectors; rtl vs golden: %0d; rtl vs vpi: %0d (relaxed-class: %0d)",
                 n_vec, n_fail_rg, n_fail_rv, n_relaxed);
    $finish;
end

endmodule
