// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

`timescale 1ns/100ps

//=============================================================================
// clk_mmcm - board-oscillator -> design-clock converter (7-series MMCM).
//
// The Basys 3 oscillator on pin W5 is a fixed 100 MHz, but the design may
// run faster (e.g. 140 MHz). This module converts the pad clock to the
// design clock with the chip's MMCM hard macro:
//
//   Fvco = Fin * M / D         (must sit in 600..1200 MHz, xc7a35t -1)
//   Fout = Fvco / O
//
// The (M, D, O) plan is chosen by tcl/project.tcl (env CLK_MHZ vs OSC_MHZ)
// and shipped as the verilog_defines CLKMMCM_M / CLKMMCM_D / CLKMMCM_O /
// CLKMMCM_PERIOD - the same define channel as HW_CLK_HZ. CLKMMCM_PERIOD
// is the OSCILLATOR period in ns (it feeds the macro's jitter math; the
// frequency is set by M/D/O).
//
// Two builds bypass the macro:
//   - Icarus sim (no MMCM model): the Makefile defines CLK_MMCM_BYPASS on
//     every compile that includes this file, so the module collapses to a
//     plain wire and the TBs keep driving the design clock directly;
//   - the ratio-1 build (CLK_MHZ == OSC_MHZ): tcl defines the same
//     CLK_MMCM_BYPASS, so the default 100 MHz bitstream costs no MMCM site.
//
// `locked` is the MMCM lock indicator (quasi-static; asserted ~50 us after
// configuration) - hw_top ORs its inverse into the synchronous reset, so
// nothing in the design runs until the converted clock is stable.
//=============================================================================

module clk_mmcm (
    input  wire clk_in,   // board oscillator (pin W5)
    output wire clk_out,  // design clock (the MMCM's CLKOUT0)
    output wire locked    // 1 once the MMCM has locked
);

`ifdef CLK_MMCM_BYPASS
    // Simulation, or a ratio-1 build: the design clock IS the pad clock,
    // and the clock is trivially "locked".
    assign clk_out = clk_in;
    assign locked  = 1'b1;
`else
    // 7-series MMCM (the MMCME2_ADV primitive; the 2026.x unisim set has
    // no lowercase `mmcm alias). The (M, D, O) plan above; the feedback
    // divider is external on this macro (CLKFBIN <- CLKFBOUT).
    wire clkfbout;

    MMCME2_ADV #(
        .BANDWIDTH          ("OPTIMIZED"),
        .CLKFBOUT_MULT_F    (`CLKMMCM_M),        // M: 2..64
        .CLKFBOUT_PHASE     (0.0),
        .CLKIN1_PERIOD      (`CLKMMCM_PERIOD),   // oscillator period, ns
        .CLKOUT0_DIVIDE_F   (`CLKMMCM_O),        // O: 2..128
        .CLKOUT0_PHASE      (0.0),
        .DIVCLK_DIVIDE      (`CLKMMCM_D),        // D: 1..106
        .COMPENSATION       ("ZHOLD"),  // 2026.2: ZHOLD/BUF_IN/EXTERNAL/INTERNAL
        .IS_PWRDWN_INVERTED (1'b0),
        .IS_RST_INVERTED    (1'b0)
    ) u_mmcm (
        .CLKIN1    (clk_in),
        .CLKFBIN   (clkfbout),
        .CLKFBOUT  (clkfbout),
        .CLKOUT0   (clk_out),
        .LOCKED    (locked),
        .PWRDWN    (1'b0),
        .RST       (1'b0)
    );
`endif

endmodule
