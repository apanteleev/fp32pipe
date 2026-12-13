// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// Fuzz cross-check testbench for fpu_mul.
//
// Replays the random vectors from test/gen_fuzz.py against BOTH the RTL
// (fpu_mul, plus one harness pad register after the DUT to even the flight
// out with the adder's 7 stages) and the VPI behavioral function ($fmul,
// delayed by a 7-stage line to match that flight), and compares:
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
// vector is applied (latched on the 1st posedge, 5 more to the DUT's
// 6-stage output register, 1 more to the harness pad register - the same
// 7-edge contract as the existing fpu_mul_tb), and the 7-stage VPI delay
// line below is aligned the same way: at the end of iteration i both sides
// show the result of vector i - (L-1).
//
// Vector in-word (gen_fuzz.py): {a[31:0], b[31:0], ex[3:0]}
//=============================================================================

module fuzz_mul_tb;

`include "defines.v"

reg clk;
initial clk = 0;
always #5 clk = ~clk;

localparam L    = 7;               // delay-line depth == RTL pipeline latency
localparam MAXV = 65536;

reg [67:0] in_mem  [0:MAXV-1];
reg [35:0] exp_mem [0:MAXV-1];
reg [31:0] cnt_mem [0:0];          // vector count, loaded from fuzz_mul_count.hex
integer n_vec = 0;
integer i, k;

//----------------------------------------------------------------------------
// DUT
//----------------------------------------------------------------------------
reg [31:0] v_a, v_b;
reg [3:0]  v_ex;
reg        v_en;
wire [31:0] rtl_res_raw;
wire [3:0]  rtl_flg_raw;

fpu_mul DUT (
    .clk(clk),
    .valid_in(v_en),
    .op1_in(v_a),
    .op2_in(v_b),
    .exceptions_in(v_ex),
    .rounding_mode(`FP_ROUND_TIES_TO_EVEN),
    .res_out(rtl_res_raw),
    .exceptions_out(rtl_flg_raw)
);

// Harness pad stage: fpu_mul is 6 stages; this register evens the flight
// out to the shared 7-edge contract (the VPI line below is L = 7 deep).
reg [31:0] rtl_res;
reg [3:0]  rtl_flg;

always @(posedge clk)
begin
    rtl_res <= rtl_res_raw;
    rtl_flg <= rtl_flg_raw;
end

//----------------------------------------------------------------------------
// VPI model: 7-stage delay line over $fmul
//----------------------------------------------------------------------------
reg [31:0] op_a, op_b;
reg [3:0]  li;
reg [31:0] line [0:L-1];
wire [31:0] vpi_res = line[L-1];

always @(posedge clk)
begin
    line[0] <= $fmul(op_a, op_b);
    for (li = 0; li < L-1; li = li + 1)
        line[li+1] <= line[li];
end

//----------------------------------------------------------------------------
// Comparison helpers (same semantics as fuzz_add_tb)
//----------------------------------------------------------------------------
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
    reg [67:0] w;
    begin
        if (n_printed < MAX_PRINT)
        begin
            n_printed = n_printed + 1;
            w = in_mem[idx];
            $display("  vec[%0d] a=%h b=%h ex=%h : rtl=%h flg=%b, vpi=%h, golden=%h flg=%b",
                     idx, w[67:36], w[35:4], w[3:0],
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
task apply(input [67:0] word);
    begin
        op_a = word[67:36];
        op_b = word[35:4];
        v_a = word[67:36];
        v_b = word[35:4];
        v_ex = word[3:0];
        v_en = 1'b1;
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
        // (valid = 0); the VPI line keeps its last operands (it re-injects
        // the same value, which is harmless - the in-flight results have
        // already been shifted past it).
        v_en = 1'b0;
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
    v_a = 32'h0; v_b = 32'h0; v_ex = 4'h0; v_en = 1'b0;
    op_a = 32'h0; op_b = 32'h0;

    // (no reset: the DUT registers start undefined, but the back-to-back
    // replay flushes the pipeline with real data - each vector's output,
    // checked PIPE_STAGES edges after its latch, is a pure function of that
    // vector regardless of the power-up state)

    $readmemh("test/out/fuzz_mul_count.hex", cnt_mem);
    n_vec = cnt_mem[0];
    if (n_vec == 0 || n_vec > MAXV)
    begin
        $display("FATAL: bad vector count %0d (max %0d) - run 'make fuzz' first",
                 n_vec, MAXV);
        $finish;
    end
    $readmemh("test/out/fuzz_mul_in.hex", in_mem);
    $readmemh("test/out/fuzz_mul_exp.hex", exp_mem);
    $display("Loaded %0d fuzz vectors (see test/out/fuzz_mul_index.txt for the list)", n_vec);

    repeat (L + 2) @(posedge clk);   // let the line fill / the DUT settle

    $display("== fuzz: back-to-back, full throughput (RNE)");
    run_fast();

    if (n_fail_rg == 0 && n_fail_rv == 0)
        $display("PASS: fuzz_mul - %0d vectors (rtl/vpi relaxed-class differences: %0d)",
                 n_vec, n_relaxed);
    else
        $display("FAIL: fuzz_mul - %0d vectors; rtl vs golden: %0d; rtl vs vpi: %0d (relaxed-class: %0d)",
                 n_vec, n_fail_rg, n_fail_rv, n_relaxed);
    $finish;
end

endmodule
