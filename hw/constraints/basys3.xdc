#=============================================================================
# Basys 3 (xc7a35t) constraints - see README.md.
#
# Pin map verified against the official "Basys 3 FPGA Board Reference
# Manual" (Digilent; board part XC7A35T-1CPG236C) and Digilent's
# Basys3_Master.xdc.  NOTE: this is the "rev B" pin map (clk on W5) - it
# is NOT the old Arty-A7-style E3/E19/T9 map.  If the board on order turns
# out to be an early "rev A" Basys 3, the pin map is different; re-verify
# against the silkscreen / reference manual before flashing.
#=============================================================================

## Clock: 100 MHz oscillator (pin W5). The create_clock itself is generated
## by tcl/project.tcl into build/clock.xdc from CLK_MHZ (default 100;
## `make bit CLK_MHZ=75` lowers it) and stays in sync with hw_top's CLOCK_HZ
## generic.
set_property -dict { PACKAGE_PIN W5   IOSTANDARD LVCMOS33 } [get_ports clk]

## Reset button (active-HIGH: 0 at rest, 1 when pressed - reference manual p.15)
set_property -dict { PACKAGE_PIN U18  IOSTANDARD LVCMOS33 } [get_ports rst_btn]

## 7-segment display - 4-digit, time-multiplexed, common-anode; ALL lines
## are active-LOW (a segment is lit when its pin is LOW and its digit is
## enabled; a digit is enabled when its AN pin is LOW - the board
## transistors invert the common anode).  seg[0..6] = CA..CG = a..g;
## an[0] = the rightmost digit (so the counter reads as a hex number).
## Pins per the official Basys 3 (rev B) reference manual / Basys3_Master.xdc.
set_property -dict { PACKAGE_PIN W7   IOSTANDARD LVCMOS33 } [get_ports {seg[0]}]
set_property -dict { PACKAGE_PIN W6   IOSTANDARD LVCMOS33 } [get_ports {seg[1]}]
set_property -dict { PACKAGE_PIN U8   IOSTANDARD LVCMOS33 } [get_ports {seg[2]}]
set_property -dict { PACKAGE_PIN V8   IOSTANDARD LVCMOS33 } [get_ports {seg[3]}]
set_property -dict { PACKAGE_PIN U5   IOSTANDARD LVCMOS33 } [get_ports {seg[4]}]
set_property -dict { PACKAGE_PIN V5   IOSTANDARD LVCMOS33 } [get_ports {seg[5]}]
set_property -dict { PACKAGE_PIN U7   IOSTANDARD LVCMOS33 } [get_ports {seg[6]}]
set_property -dict { PACKAGE_PIN V7   IOSTANDARD LVCMOS33 } [get_ports dp]
set_property -dict { PACKAGE_PIN U2   IOSTANDARD LVCMOS33 } [get_ports {an[0]}]
set_property -dict { PACKAGE_PIN U4   IOSTANDARD LVCMOS33 } [get_ports {an[1]}]
set_property -dict { PACKAGE_PIN V4   IOSTANDARD LVCMOS33 } [get_ports {an[2]}]
set_property -dict { PACKAGE_PIN W4   IOSTANDARD LVCMOS33 } [get_ports {an[3]}]

## Configuration
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]

## UART - built-in FTDI FT2232HQ USB-UART, connector J4:
##   A18 = board "UART TXD" = FPGA transmit -> uart_tx_o
##   B18 = board "UART RXD" = FPGA receive  -> uart_rx_i
set_property -dict { PACKAGE_PIN A18  IOSTANDARD LVCMOS33 } [get_ports uart_tx_o]
set_property -dict { PACKAGE_PIN B18  IOSTANDARD LVCMOS33 } [get_ports uart_rx_i]
