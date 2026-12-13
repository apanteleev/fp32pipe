#=============================================================================
# Program the board over USB-JTAG (FT2232HQ, connector J4).
#
# Usage (from the hw/ directory; board must be connected over USB):
#   vivado -mode batch -source tcl/flash.tcl
#=============================================================================

set hw_dir  [file normalize [file dirname [file dirname [info script]]]]
set bitfile [file join $hw_dir build hw_top.bit]

if {![file exists $bitfile]} {
    error "bitstream not found: $bitfile (build it first: make bit)"
}

open_hw_manager
connect_hw_server
open_hw_target

set device [current_hw_device]
if {$device eq ""} {
    error "no hardware target found - is the Basys 3 connected over USB?"
}

set_property PROGRAM.FILE $bitfile $device
program_hw_devices $device

# Echo before close_hw_manager: the device handle is only valid while the
# hw manager is open (printing it after close shows "null").
puts "FLASH OK: $bitfile -> $device"
close_hw_manager
