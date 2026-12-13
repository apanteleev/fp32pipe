# SPDX-License-Identifier: MIT
# AI-assisted (OpenCode, 2026)

# VPI math library ($fadd, $fsub, $fmul, $fmin, $fmax)
#
# Built by direct compilation rather than the distro's `iverilog-vpi`
# script: the script is a wrapper around exactly this compile+link, and
# the copy shipped with Ubuntu 26.04's iverilog 12.0-3 package is broken
# (a stray "0-3" token in CFLAGS breaks every build). Direct compilation
# needs only the Icarus VPI header and libvpi.a, and is therefore immune
# to such packaging bugs.
#
# Icarus layout detection (Debian/Ubuntu multiarch + FHS custom builds);
# override IVL_INC / IVL_LIB on the command line if yours differs.
CC      ?= cc
IVL_INC ?= $(firstword $(wildcard /usr/include/iverilog /usr/local/include/iverilog))
IVL_LIB ?= $(patsubst %/libvpi.a,%,$(firstword \
	    $(wildcard /usr/lib/x86_64-linux-gnu/libvpi.a \
	             /usr/local/lib/libvpi.a \
	             /usr/lib/aarch64-linux-gnu/libvpi.a \
	             /usr/lib/libvpi.a)))

ifeq ($(IVL_INC),)
$(error Icarus VPI headers not found; looked in /usr/include/iverilog and /usr/local/include/iverilog. Set IVL_INC=/path/to/include/iverilog)
endif
ifeq ($(IVL_LIB),)
$(error libvpi.a not found in the usual locations. Set IVL_LIB=/path/to/dir/containing/libvpi.a)
endif

all: float32.vpi

float32.vpi: float32.c
	$(CC) -fPIC -shared -I$(IVL_INC) -L$(IVL_LIB) -o $@ $< -lvpi

test: test.vvp
	vvp -M. -mfloat32 test.vvp

test.vvp: float32.vpi test.v
	iverilog -o test.vvp test.v

clean:
	rm -f float32.vpi test.vvp
