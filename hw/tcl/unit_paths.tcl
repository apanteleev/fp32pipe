#=============================================================================
# One-shot path analysis for the standalone-unit builds: runs the same
# synth/PnR flow as unit.tcl (env UNIT / MULTIPLIER / CLK_MHZ, e.g. at the
# config's ceiling) and then reports the top setup paths (and hold paths)
# with per-stage detail. Output: build/unit/<cfg>/{top_max.rpt, top_min.rpt}
#
#   UNIT=fpu_add  vivado -mode batch -source tcl/unit_paths.tcl
#   UNIT=fpu_mul MULTIPLIER=dsp CLK_MHZ=158 vivado -mode batch -source tcl/unit_paths.tcl
#=============================================================================

set here   [file normalize [file dirname [info script]]]
set hw_dir [file dirname $here]
source [file join $here unit.tcl]

# Recompute the (unit, backend) build dir the way unit.tcl did.
set unit $::env(UNIT)
set multiplier netlist
if {[info exists ::env(MULTIPLIER)]} { set multiplier $::env(MULTIPLIER) }
if {$unit eq "fpu_add"} { set multiplier none }
set backend [expr {$multiplier eq "none" ? "plain" : $multiplier}]
set cfg_dir [file join $hw_dir build unit ${unit}_${backend}]

report_timing -delay_type max -max_paths 40 -file [file join $cfg_dir top_max.rpt]
report_timing -delay_type min -max_paths 15 -file [file join $cfg_dir top_min.rpt]
puts "PATH REPORTS OK -> [file join $cfg_dir top_max.rpt] / top_min.rpt"
