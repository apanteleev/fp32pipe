// SPDX-License-Identifier: MIT
// AI-assisted (OpenCode, 2026)

// =============================================================================
// hw/defines.v - shared named constants for the binary link protocol
// (PROTOCOL.md) and the FPU row fields the harness exercises.
//
// ONE SOURCE OF TRUTH for the codes the test code in test/ used to carry as
// raw literals (8'h10, 8'h02, 2'd1, 4'h8, ...). The testbenches, the host
// drivers (host/link.py, host/fpu.py) and the device (rtl/link.v,
// rtl/replay.v) all spell the SAME values - there is exactly ONE Verilog
// spelling, and it lives here.
//
// HOW IT IS COMPILED (do not `include` this):
//   It is added to the build as a .v source file and listed FIRST - BEFORE
//   rtl/link.v and rtl/replay.v (which consume the macros: `CMD_PING,
//   `ST_OK, ...) and the testbenches - so those macros are visible when those
//   files are read. No other file in the build uses these names as
//   localparams, so there is nothing to collide with. See RTL_SOURCES /
//   TB_LINK / TB_HW_TOP in the Makefile and the add_files order in
//   tcl/project.tcl. We deliberately do NOT `include` it (and add it as a
//   project source with an absolute path, not a relative `include): Vivado
//   resolves a relative `include against the CWD and once silently pulled the
//   PARENT checkout's same-named defines file (see tcl/project.tcl and
//   README.md). Shipping it as a .v source sidesteps that entirely.
//
// VALUES:
//   - The FPU op / rounding-mode codes are ALIASED to ../rtl/defines.v
//     (FPADD_*, FP_ROUND_*), so the FPU RTL remains the single value source
//     and this file can't drift from it.
//   - The link cmd/status codes mirror the localparams in rtl/link.v and the
//     CMD_*/ST_* in host/link.py (the protocol contract in PROTOCOL.md).
// =============================================================================

`ifndef _hw_defines_v_
`define _hw_defines_v_

//=============================================================================
// Request command codes (PROTOCOL.md "Commands").
// All defined cmds are < 0x20 (the link has no ASCII path to demux against).
//=============================================================================
`define CMD_PING       8'h00   // liveness probe: res = a ^ b
`define CMD_SNAP       8'h06   // current DUT outputs (idle-hold); payload ignored
`define CMD_RESET      8'h07   // res = the cmd counter before the clear, then clear
`define CMD_WCLR       8'h09   // res = the write pointer before the clear, then <- 0
`define CMD_WROW_ADD   8'h10   // payload IS one adder row (op in byte9[7:6])
`define CMD_EXEC       8'h11   // a = start, b = count; the response IS the stream
`define CMD_WROW_MUL   8'h12   // payload IS one MUL row (byte9[7:6] ignored)
// retired / intentionally-undefined codes the tests probe for BAD_CMD:
`define CMD_MUL        8'h01   // retired single-shot MUL (0x01-0x05 are retired)
`define CMD_UNDEF      8'h08   // deliberately undefined (the link test's BAD_CMD probe)

//=============================================================================
// Response status codes (PROTOCOL.md "Response").
//=============================================================================
`define ST_OK          8'h00
`define ST_BAD_CHK     8'h01   // checksum failed (payload zeroed)
`define ST_BAD_CMD     8'h02   // unknown / retired / range-violating cmd
`define ST_BUSY        8'h03   // defensive: request completed mid-response
`define ST_DONE        8'h04   // the EXEC stream's last frame (res = count)

//=============================================================================
// Rounding-mode codes (byte9[5:4]) - ALIASED to ../rtl/defines.v so the FPU
// RTL is the single value source. 0 RNE, 1 RUP, 2 RDN, 3 RTZ.
//=============================================================================
`define MODE_RNE  `FP_ROUND_TIES_TO_EVEN
`define MODE_RUP  `FP_ROUND_TOWARDS_POSITIVE
`define MODE_RDN  `FP_ROUND_TOWARDS_NEGATIVE
`define MODE_RTZ  `FP_ROUND_TOWARDS_ZERO

//=============================================================================
// fpu_add operation codes (byte9[7:6] on a WROW_ADD adder row) - ALIASED to
// ../rtl/defines.v. 0 ADD, 1 SUB, 2 MIN, 3 MAX.
//=============================================================================
`define OP_ADD  `FPADD_ADD
`define OP_SUB  `FPADD_SUB
`define OP_MIN  `FPADD_MIN
`define OP_MAX  `FPADD_MAX

//=============================================================================
// Exception-flag bits (response flg[3:0]; request ex[3:0] carries input flags).
// Bit positions match ../rtl/defines.v FP_EXCEPTIONS_* accessors. These are
// 4-bit values (zero-extend into the 8-bit ex / flg byte); combine with |.
//=============================================================================
`define EX_UNDERFLOW    4'b0001   // bit 0
`define EX_OVERFLOW     4'b0010   // bit 1
`define EX_INVALID_OP   4'b0100   // bit 2
`define EX_INEXACT      4'b1000   // bit 3

`endif // _hw_defines_v_
