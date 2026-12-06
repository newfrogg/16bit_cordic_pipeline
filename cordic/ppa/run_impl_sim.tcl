# -----------------------------------------------------------------------------
# run_impl_sim.tcl : implement cordic_pipeline once (non-project, no incremental synthesis) and
# simulate the SAME tb_cordic_pipeline.sv on every netlist flavour, to find where the failure appears:
#
#   cd <cordic dir>
#   vivado -mode batch -source ppa/run_impl_sim.tcl -tclargs <ooc|io> [period_ns] [nosim]
#
#   ooc : out_of_context synthesis (no IBUF/OBUF/BUFG on the ports: removes the ~3 ns clock insertion and the
#         per-bit input skew of the I/O buffers from the timing sim; no NSTD-1 / UCIO-1 / CFGBVS DRC)
#   io  : normal synthesis with I/O buffers (what the project flow does); the I/O DRC checks are downgraded
#         to warnings and CFGBVS/CONFIG_VOLTAGE are set, so there are no critical warnings
#   nosim : only implement + write netlists/SDF/reports (no xsim runs)
#
# Output: impl_sim/<mode>/
#   impl_func.v                 post-implementation FUNCTIONAL netlist (no delays)
#   impl_slow.v/.sdf            post-implementation TIMING netlist, slow corner SDF
#   impl_fast.v/.sdf            post-implementation TIMING netlist, fast corner SDF
#   timing.rpt drc.rpt          reports   (drc.rpt: PDRC-138 listed with its cells)
#   sim_<name>.log              xsim logs (rtl, impl_func, impl_slow, impl_fast)
# Reading the result (see summary printed at the end):
#   rtl ok, impl_func ok,  impl_slow/fast FAIL -> timing-only effect in the back-annotated sim
#   impl_func FAIL                           -> the implemented netlist is not equivalent to the RTL
#   ooc ok but io FAIL                       -> I/O buffer / clock-insertion delays vs the TB drive timing
# -----------------------------------------------------------------------------
set part   xc7a100tcsg324-1
set mode   ooc
set period 10.0
set dosim  1
if {$argc > 0} { set mode [lindex $argv 0] }
if {$argc > 1 && [string is double -strict [lindex $argv 1]]} { set period [lindex $argv 1] }
if {[lsearch -exact $argv nosim] >= 0} { set dosim 0 }
set probe [expr {[lsearch -exact $argv probe] >= 0}]   ;# tclarg "probe": -d POST_IMPL_PROBE for the netlist sims
set inertial [expr {[lsearch -exact $argv inertial] >= 0}]
set sdf_mode embedded
if {[lsearch -exact $argv sdfmax] >= 0} { set sdf_mode xelab }
if {$mode ne "ooc" && $mode ne "io"} { error "mode must be ooc or io" }
 
set root [file normalize [file join [file dirname [info script]] ..]]
set eqcarry [expr {[lsearch -exact $argv eqcarry] >= 0}]   ;# tclarg "eqcarry": diagnostic, SDF with equal delay on all paths to one CARRY4 output (ppa/sdf_eq_carry4.tcl), results in impl_sim/<mode>_eq
set odir [file join $root impl_sim "$mode[expr {$eqcarry ? "_eq" : ""}]"]
file delete -force $odir
file mkdir $odir
set top  cordic_pipeline
set rtl  [list \
  [file join $root rtl common cordic_pkg.sv] \
  [file join $root rtl common cordic_rot_stage.sv] \
  [file join $root rtl common cordic_norm_sel.sv] \
  [file join $root rtl common cordic_angle_norm_pipe.sv] \
  [file join $root rtl pipeline cordic_core_pipe.sv] \
  [file join $root rtl pipeline cordic_pipeline.sv] ]
set tb [file join $root tb tb_cordic_pipeline.sv]
 
# ---- implement (fresh, no checkpoint reuse) --------------------------------------------------------------
read_verilog -sv $rtl
# tclarg "nolc": synth_design -no_lc (no LUT combining -> no LUT6_2 O5/O6 pairs, PDRC-138 cannot occur)
set sargs {}
if {[lsearch -exact $argv nolc] >= 0} { lappend sargs -no_lc }
if {$mode eq "ooc"} {
  synth_design -top $top -part $part -mode out_of_context {*}$sargs
} else {
  synth_design -top $top -part $part {*}$sargs
}
create_clock -name clk -period $period [get_ports clk]
if {$mode eq "io"} {
  set_property SEVERITY {Warning} [get_drc_checks {NSTD-1 UCIO-1}]
  set_property CFGBVS VCCO [current_design]
  set_property CONFIG_VOLTAGE 3.3 [current_design]
}
opt_design
place_design
phys_opt_design
route_design
report_timing_summary -file [file join $odir timing.rpt]
report_drc -file [file join $odir drc.rpt] -verbose
report_drc -checks PDRC-138 -verbose -file [file join $odir drc_pdrc138.rpt]
write_checkpoint -force [file join $odir routed.dcp]
 
# what sits in the PDRC-138 site(s): cell, type, INIT and what drives pin A6 of every LUT
set fh [open [file join $odir pdrc138_cells.txt] w]
set sites {}
set rpt [file join $odir drc_pdrc138.rpt]
if {[file exists $rpt]} {
  set f2 [open $rpt r]; set txt [read $f2]; close $f2
  foreach {m s} [regexp -all -inline {site (SLICE_X\d+Y\d+)} $txt] { lappend sites $s }
}
if {[llength $sites] == 0} { set sites {SLICE_X1Y74} }
foreach s [lsort -unique $sites] {
  puts $fh "=== $s"
  foreach c [get_cells -quiet -of_objects [get_sites $s]] {
    set line "[get_property REF_NAME $c]  $c"
    if {[string match LUT* [get_property REF_NAME $c]]} {
      append line "  INIT=[get_property INIT $c]  BEL=[get_property BEL $c]"
      foreach p [get_pins -quiet -of_objects $c -filter {DIRECTION == IN}] {
        append line "\n      [get_property REF_PIN_NAME $p] <- [get_nets -quiet -of_objects $p]"
      }
    }
    puts $fh $line
  }
}
close $fh
 
# ---- netlists -------------------------------------------------------------------------------------------
write_verilog -force -mode funcsim [file join $odir impl_func.v]
foreach c {slow fast} {
  # default = same as the GUI flow: $sdf_annotate inside the netlist, SDF found by relative name in the sim dir.
  # tclargs "sdfmax" = attach the SDF from the xelab command line instead (gave permanent X outputs in the 2024.2 test).
  if {$sdf_mode eq "xelab"} {
    write_verilog -force -mode timesim -nolib -sdf_anno false [file join $odir impl_$c.v]
  } else {
    write_verilog -force -mode timesim -nolib -sdf_anno true -sdf_file impl_$c.sdf [file join $odir impl_$c.v]
  }
  write_sdf -force -mode timesim -process_corner $c [file join $odir impl_$c.sdf]
  if {$eqcarry} {
    source [file join $root ppa sdf_eq_carry4.tcl]
    puts "eqcarry: $c, [sdf_eq_carry4 [file join $odir impl_$c.sdf] [file join $odir impl_$c.sdf]] CARRY4 cells equalized"
  }
}
puts "netlists written to $odir"
 
# ---- simulate the same TB on rtl + every netlist ---------------------------------------------------------
# sdf: "" for rtl / functional netlist; otherwise the SDF file, attached explicitly to the DUT instance of the TB
# (the SDF is copied next to the snapshot and given by relative name, so no absolute/Windows path ends up in a string)
proc sim_one {odir name srcs lib tb {sdf ""} {extra {}}} {
  set d [file join $odir sim_$name]
  file delete -force $d
  file mkdir $d
  set glbl [file join $::env(XILINX_VIVADO) data verilog src glbl.v]
  set log  [file join $odir sim_$name.log]
  # timing netlist: ONLY simprims_ver (cells with specify blocks). unisims_ver in the list makes the FDREs resolve
  # to the delay-less functional models (FDRE_default) and the SDF cannot be annotated (XSIM 43-3462).
  set sdfopt {}
  set libs [list -L $lib -L unisims_ver -L secureip]
  if {$sdf ne ""} {
    file copy -force $sdf [file join $d [file tail $sdf]]
    if {$::sdf_mode eq "xelab"} {
      set sdfopt [list -sdfmax /tb_cordic_pipeline/dut=[file tail $sdf]]
    }
    set libs [list -L $lib -L simprims_ver -L secureip]
  }
  set cwd [pwd]
  cd $d
  set rc [catch {
    set xdefs {}
    if {$name ne "rtl" && $::probe} { set xdefs [list -d POST_IMPL_PROBE] }
    exec xvlog --relax -sv -work work {*}$xdefs {*}$srcs $tb $glbl -log xvlog.log >@ stdout
    # flags copied from the GUI-generated elaborate.log: --maxdelay and -pulse_e/-pulse_int_e 0 are REQUIRED, without
    # them narrow glitches on the back-annotated paths turn into X (permanent X on cos_out/sin_out in the first tests)
    # default = the GUI's transport-style pulse flags; tclarg "inertial" = xelab default (inertial) delay semantics,
    # where a later input change always cancels earlier, longer-delayed pending output events
    set pflags [list -transport_int_delays -pulse_r 0 -pulse_int_r 0 -pulse_e 0 -pulse_int_e 0]
    if {$::inertial} { set pflags {} }
    exec xelab --incr --debug typical --relax --mt 2 --maxdelay {*}$libs \
      {*}$pflags {*}$sdfopt {*}$extra \
      work.tb_cordic_pipeline work.glbl -s snap_$name -log xelab.log >@ stdout
    exec xsim snap_$name -R -testplusarg TRACE_MAX=5 -log $log >@ stdout
  } err]
  cd $cwd
  if {$rc} { puts "sim $name: $err  (see [file join $d xelab.log])" }
  return $log
}
proc summary {log} {
  if {![file exists $log]} { return "no log" }
  set fh [open $log r]; set t [read $fh]; close $fh
  set res "?"
  regexp {TB_CORDIC_SIN_COS_PIPELINED: ([^\n]*)} $t -> res
  set g ""
  regexp {DBG-GOLD SUMMARY: (\d+ of \d+ samples differ)} $t -> g
  return "$res | $g"
}
if {$dosim} {
  set cwd [pwd]
  cd $odir
  set logs {}
  lappend logs rtl        [sim_one $odir rtl $rtl work $tb]
  lappend logs impl_func  [sim_one $odir impl_func [list [file join $odir impl_func.v]] work $tb]
  lappend logs impl_slow  [sim_one $odir impl_slow [list [file join $odir impl_slow.v]] work $tb [file join $odir impl_slow.sdf]]
  lappend logs impl_fast  [sim_one $odir impl_fast [list [file join $odir impl_fast.v]] work $tb [file join $odir impl_fast.sdf]]
  # same slow netlist/SDF but with the specify-block timing CHECKS (setup/hold notifiers -> X) switched off:
  # if this passes/changes while impl_slow gives X, the X comes from a timing-check violation, not from the logic.
  lappend logs slow_notc  [sim_one $odir slow_notc [list [file join $odir impl_slow.v]] work $tb [file join $odir impl_slow.sdf] [list --notimingchecks]]
  cd $cwd
  puts "================ SUMMARY ($mode, period $period ns) ================"
  foreach {n l} $logs { puts [format "%-10s %s" $n [summary $l]] }
}
puts "run_impl_sim done: $odir"

