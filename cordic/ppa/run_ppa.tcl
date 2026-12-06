# -----------------------------------------------------------------------------
# run_ppa.tcl : out-of-context synth + place + route sweep of the CORDIC variants
#
#   cd <cordic dir>
#   vivado -mode batch -source ppa/run_ppa.tcl -tclargs [period_ns] [quick]
#
# Writes ppa/ppa_results.csv (one row per configuration, appended as each run
# finishes) and ppa/logs/<name>_{timing,util,power}.rpt.
#   period_ns : clock constraint for every run (default 4.0). The achievable Fmax is
#               1000/(period - WNS). Power is vectorless (default activity) at that clock,
#               so dyn power is comparable between runs (same clock, same activity).
#   quick     : only a 5-run subset (smoke test)
# Out-of-context: no I/O buffers/constraints, so the numbers are those of the core itself
# (register-to-register); the board-level I/O limit is a separate, constant effect.
# -----------------------------------------------------------------------------
set part   xc7a100tcsg324-1
set period 4.0
set quick  0
if {$argc > 0} { set period [lindex $argv 0] }
if {$argc > 1 && [lindex $argv 1] eq "quick"} { set quick 1 }
 
set root [file normalize [file join [file dirname [info script]] ..]]
set out  [file join $root ppa ppa_results.csv]
file mkdir [file join $root ppa logs]
 
# config list: {name top iterations pipe_step guard}
set cfgs {}
if {$quick} {
  lappend cfgs {pipe_n14_s1_g2  cordic_pipeline 14 1  2}
  lappend cfgs {pipe_n14_s14_g2 cordic_pipeline 14 14 2}
  lappend cfgs {pipe_n8_s1_g2   cordic_pipeline 8  1  2}
  lappend cfgs {fsm_n14_g2      cordic_baseline 14 1  2}
  lappend cfgs {fsm_n8_g2       cordic_baseline 8  1  2}
} else {
  foreach n {8 10 12 13 14 15 16} {
    lappend cfgs [list pipe_n${n}_s1_g2 cordic_pipeline $n 1 2]
  }
  foreach s {2 3 4 7 14} {
    lappend cfgs [list pipe_n14_s${s}_g2 cordic_pipeline 14 $s 2]
  }
  foreach g {0 1 3 4} {
    lappend cfgs [list pipe_n14_s1_g${g} cordic_pipeline 14 1 $g]
  }
  foreach n {8 10 12 14 16} {
    lappend cfgs [list fsm_n${n}_g2 cordic_baseline $n 1 2]
  }
}
 
set fh [open $out w]
puts $fh "name,top,iter,step,guard,stages,period_ns,wns_ns,lut,ff,dsp,bram,dyn_w,static_w"
close $fh
 
read_verilog -sv [list \
  [file join $root rtl common cordic_pkg.sv] \
  [file join $root rtl common cordic_rot_stage.sv] \
  [file join $root rtl common cordic_norm_sel.sv] \
  [file join $root rtl common cordic_angle_norm_pipe.sv] \
  [file join $root rtl pipeline cordic_core_pipe.sv] \
  [file join $root rtl baseline cordic_baseline.sv] \
  [file join $root rtl pipeline cordic_pipeline.sv] ]
 
proc grab {text pat} {
  if {[regexp $pat $text -> v]} { return $v }
  return -1
}
 
foreach cfg $cfgs {
  lassign $cfg name top n step g
  puts "=== $name ($top ITER=$n PIPE_STEP=$step GUARD=$g) ==="
  set gen [list -generic ITERATIONS=$n -generic GUARD=$g]
  if {$top eq "cordic_pipeline"} { lappend gen -generic PIPE_STEP=$step }
  set stages [expr {$top eq "cordic_pipeline" ? ($n + $step - 1) / $step : $n}]
  if {[catch {
    synth_design -top $top -part $part -mode out_of_context {*}$gen
    create_clock -name clk -period $period [get_ports clk]
    opt_design
    place_design
    phys_opt_design
    route_design
    set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
    report_timing_summary -file [file join $root ppa logs ${name}_timing.rpt]
    set util [report_utilization -return_string]
    set fu [open [file join $root ppa logs ${name}_util.rpt] w]; puts $fu $util; close $fu
    set pwr [report_power -return_string]
    set fp [open [file join $root ppa logs ${name}_power.rpt] w]; puts $fp $pwr; close $fp
    set lut  [grab $util {\|\s*Slice LUTs\*?\s*\|\s*(\d+)}]
    set ff   [grab $util {\|\s*Slice Registers\s*\|\s*(\d+)}]
    set dsp  [grab $util {\|\s*DSPs\s*\|\s*(\d+)}]
    set bram [grab $util {\|\s*Block RAM Tile\s*\|\s*(\d+)}]
    set dyn  [grab $pwr {Dynamic \(W\)\s*\|\s*([0-9.]+)}]
    set stat [grab $pwr {Device Static \(W\)\s*\|\s*([0-9.]+)}]
    set fh [open $out a]
    puts $fh "$name,$top,$n,$step,$g,$stages,$period,$wns,$lut,$ff,$dsp,$bram,$dyn,$stat"
    close $fh
  } err]} {
    puts "ERROR in $name: $err"
  }
  catch {close_design}
}
puts "PPA sweep done: $out"

