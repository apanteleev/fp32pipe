# SPDX-License-Identifier: MIT
# AI-assisted (OpenCode, 2026)

#############################################################################
# Scalar FPU models (FP32 add & multiply)
#############################################################################

COMPILER = iverilog
PYTHON   = python3
TEST_OUT = test/out

FUZZ_N    ?= 20000
FUZZ_SEED ?= 1

# Multiplier backend for simulation:
#   builtin - behavioral C `a * b` (fast simulation)
#   netlist - synthesized mult_24x24 (closer to hardware, slower)
# Override from the command line, e.g. `make test MULTIPLIER=netlist`.
MULTIPLIER ?= builtin

ifneq ($(MULTIPLIER),builtin)
ifneq ($(MULTIPLIER),netlist)
$(error Unknown MULTIPLIER "$(MULTIPLIER)"; use "builtin" or "netlist")
endif
endif

ifeq ($(MULTIPLIER),netlist)
MULT_DEFS := -DUSE_NETLIST_MULTIPLIER
else
MULT_DEFS :=
endif

RTL_SOURCES = \
	rtl/defines.v \
	rtl/float_decoder.v \
	rtl/lzero_encoder.v \
	rtl/right_jamming_shifter.v \
	rtl/mult_24x24.v \
	rtl/fpu_rounder.v \
	rtl/fpu_add.v \
	rtl/fpu_mul.v

TB_SOURCES = $(RTL_SOURCES)

.PHONY: all check-rtl check-rtl-netlist vpi vpi-test \
        test test-gen test-add test-mul \
        fuzz fuzz-add fuzz-mul ci clean

all: check-rtl vpi

# Full CI-style verification: everything, both multiplier backends,
# always from a clean tree (like a fresh CI checkout, so stale local
# build artifacts can't leak in - e.g. a .vvp built by a different
# iverilog version when running inside the CI docker image).
# This is the single command the CI workflow runs (see
# .github/workflows/ci.yml), so it can be executed and debugged locally
# with zero GitHub-specific tooling.
ci:
	$(MAKE) clean
	$(MAKE) all vpi-test check-rtl-netlist
	$(MAKE) test
	$(MAKE) fuzz
	$(MAKE) test MULTIPLIER=netlist
	$(MAKE) fuzz MULTIPLIER=netlist

# Compile & elaborate the RTL (null output backend) with the selected
# multiplier backend (MULTIPLIER=builtin by default; MULTIPLIER=netlist
# uses the synthesized mult_24x24).
check-rtl:
	$(COMPILER) -Wall $(MULT_DEFS) -tnull $(RTL_SOURCES)

# Same, but with the synthesized 24x24 multiplier netlist.
check-rtl-netlist:
	$(COMPILER) -Wall -DUSE_NETLIST_MULTIPLIER -tnull $(RTL_SOURCES)

# Behavioral VPI math library ($fadd, $fsub, $fmul, $fmin, $fmax)
vpi:
	$(MAKE) -C vpi all

# Smoke test of the VPI math library
vpi-test:
	$(MAKE) -C vpi test

#------------------------------------------------------------------------------
# RTL unit tests (vector replay, see test/README.md)
# Run from the repository root - the testbenches use relative vector paths.
#------------------------------------------------------------------------------

test: test-add test-mul

# Generate the vector files (inputs + golden expected values)
test-gen:
	$(PYTHON) test/gen_vectors.py --outdir $(TEST_OUT)

test-add: test-gen
	$(COMPILER) -g2012 -Wall $(MULT_DEFS) -Irtl -o $(TEST_OUT)/fpu_add_tb.vvp \
		test/tb/fpu_add_tb.v $(TB_SOURCES)
	vvp $(TEST_OUT)/fpu_add_tb.vvp

test-mul: test-gen
	$(COMPILER) -g2012 -Wall $(MULT_DEFS) -Irtl -o $(TEST_OUT)/fpu_mul_tb.vvp \
		test/tb/fpu_mul_tb.v $(TB_SOURCES)
	vvp $(TEST_OUT)/fpu_mul_tb.vvp

#------------------------------------------------------------------------------
# Fuzz cross-check (RTL vs the VPI behavioral functions, see test/README.md)
# Random vectors (FUZZ_N, seed FUZZ_SEED) are fed to the RTL and to
# $fadd/$fsub/$fmin/$fmax/$fmul; results are compared strict against the
# golden reference and relaxed (+0 == -0, NaN == NaN) against the VPI.
#------------------------------------------------------------------------------

fuzz: fuzz-add fuzz-mul

fuzz-add: vpi
	$(PYTHON) test/gen_fuzz.py --unit add --n $(FUZZ_N) --seed $(FUZZ_SEED) --outdir $(TEST_OUT)
	$(COMPILER) -g2012 -Wall $(MULT_DEFS) -Irtl -o $(TEST_OUT)/fuzz_add_tb.vvp \
		test/tb/fuzz_add_tb.v $(TB_SOURCES)
	vvp -Mvpi -mfloat32 $(TEST_OUT)/fuzz_add_tb.vvp

fuzz-mul: vpi
	$(PYTHON) test/gen_fuzz.py --unit mul --n $(FUZZ_N) --seed $(FUZZ_SEED) --outdir $(TEST_OUT)
	$(COMPILER) -g2012 -Wall $(MULT_DEFS) -Irtl -o $(TEST_OUT)/fuzz_mul_tb.vvp \
		test/tb/fuzz_mul_tb.v $(TB_SOURCES)
	vvp -Mvpi -mfloat32 $(TEST_OUT)/fuzz_mul_tb.vvp

# Wipe every build artifact: the VPI library, the generated vector files
# and the compiled .vvp testbenches (all in test/out/), and the Python
# bytecode caches the vector/fuzz scripts leave behind (rtl/, test/).
clean:
	$(MAKE) -C vpi clean
	rm -rf $(TEST_OUT)
	find . -type d -name __pycache__ -prune -exec rm -rf {} +
