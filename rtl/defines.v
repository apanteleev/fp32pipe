// SPDX-License-Identifier: MIT
// Copyright (c) 2011-2013, 2026 Alexey Panteleev

`ifndef _defines_v_
`define _defines_v_


// Floating-point format: IEEE 754 single precision
`define FLOAT_WIDTH 32


// fpu_add commands. Latching of an operation is governed by the unit's
// valid_in input, not by the code.
`define FPADD_CMD_WIDTH     2
`define FPADD_ADD           2'b00
`define FPADD_SUB           2'b01
`define FPADD_MIN           2'b10
`define FPADD_MAX           2'b11


// Special values classification
`define FP_SPECIAL_WIDTH    2
`define FP_SPECIAL_NORMAL   2'b00
`define FP_SPECIAL_DENORM   2'b01
`define FP_SPECIAL_INF      2'b10
`define FP_SPECIAL_NAN      2'b11


// Floating-point exceptions (one bit each)
`define FP_EXCEPTIONS_WIDTH               4
`define FP_EXCEPTIONS_UNDERFLOW(x)        x[0]
`define FP_EXCEPTIONS_OVERFLOW(x)         x[1]
`define FP_EXCEPTIONS_INVALID_OP(x)       x[2]
`define FP_EXCEPTIONS_INEXACT(x)          x[3]


// Rounding modes
`define FP_ROUND_WIDTH                  2
`define FP_ROUND_TIES_TO_EVEN           2'd0
`define FP_ROUND_TOWARDS_POSITIVE       2'd1
`define FP_ROUND_TOWARDS_NEGATIVE       2'd2
`define FP_ROUND_TOWARDS_ZERO           2'd3


`endif // _defines_vh_
