# -----------------------------------------------------------------------------
# report_post_impl.tcl : Consolidated Post-Implementation Vivado Report Generator
#
# Supports 3 invocation modes:
#   1. Open Vivado project:
#        source report_post_impl.tcl
#      (If routed impl_1 is not already active, opens impl_1 via `open_run impl_1`;
#       optional argv[0] overrides out_dir.)
#   2. Standalone .xpr project (batch):
#        vivado -mode batch -source report_post_impl.tcl -tclargs <path/to/cordic_project.xpr> [out_dir]
#   3. Standalone .dcp checkpoint (batch):
#        vivado -mode batch -source report_post_impl.tcl -tclargs <path/to/cordic_top_nexys7_routed.dcp> [out_dir]
#
# Default out_dir: <project_dir>/reports (or <dcp_dir>/reports).
# Dynamically extracts all CORDIC parameters (no hardcoding) for cordic_baseline,
# cordic_pipeline, or cordic_top_nexys7,
# collects Timing (Setup/Hold/PW + Fmax + get_timing_paths + report_timing_summary
# + report_clocks), Resource Utilization (flat + hierarchical depth 4), and Power
# (summary + optional hierarchical depth 3), and writes:
#   <out_dir>/<top_mod>_W${WIDTH}_F${FRAC}_AF${ANG_FRAC}_PI${PHI_INT}_IT${ITERATIONS}[_PS${PIPE_STEP}]_G${GUARD}.rpt
# -----------------------------------------------------------------------------

namespace eval ::post_impl_rpt {
  variable script_dir [file normalize [file dirname [info script]]]
  variable param_order {WIDTH FRAC ANG_FRAC PHI_INT ITERATIONS PIPE_STEP GUARD}
}

proc ::post_impl_rpt::resolve_existing_path {p} {
  if {$p eq ""} { return "" }
  if {[file exists $p]} { return [file normalize $p] }
  if {$::tcl_platform(platform) eq "windows"} {
    if {[regexp {^/mnt/([a-zA-Z])/(.*)$} $p -> drv rest]} {
      set wp "[string toupper $drv]:/$rest"
      if {[file exists $wp]} { return [file normalize $wp] }
    } elseif {[regexp {^/[^/]} $p]} {
      set wp "Z:$p"
      if {[file exists $wp]} { return [file normalize $wp] }
    }
  }
  return [file normalize $p]
}

proc ::post_impl_rpt::resolve_output_path {p} {
  if {$p eq ""} { return "" }
  if {$::tcl_platform(platform) eq "windows"} {
    if {[regexp {^/mnt/([a-zA-Z])/(.*)$} $p -> drv rest]} {
      return [file normalize "[string toupper $drv]:/$rest"]
    } elseif {[regexp {^/[^/]} $p]} {
      return [file normalize "Z:$p"]
    }
  }
  return [file normalize $p]
}

proc ::post_impl_rpt::safe_prop {obj prop {default "NA"}} {
  if {$obj eq ""} { return $default }
  if {[catch {set val [get_property $prop $obj]}]} {
    return $default
  }
  if {$val eq ""} { return $default }
  return $val
}

proc ::post_impl_rpt::map_param_name {name} {
  switch -exact -- $name {
    WIDTH - Width - width             { return "WIDTH" }
    FRAC - Frac - frac                { return "FRAC" }
    ANG_FRAC - AngFrac - ang_frac     { return "ANG_FRAC" }
    PHI_INT - PhiInt - phi_int        { return "PHI_INT" }
    ITERATIONS - Iterations - iterations { return "ITERATIONS" }
    PIPE_STEP - PipeStep - pipe_step  { return "PIPE_STEP" }
    GUARD - Guard - guard             { return "GUARD" }
    default                           { return $name }
  }
}

# Decode SystemVerilog / Vivado parameter literal values:
# e.g., 32'sb0000...00010000, 32'b1110, 32'h10, 32'sd14, 16, -4, 0x10
proc ::post_impl_rpt::decode_sv_param {raw} {
  set s [string trim $raw]
  # Strip optional Vivado type annotation suffix such as " - type: integer"
  regsub {\s+-\s+type:.*$} $s "" s
  set s [string trim $s]
  if {[string length $s] >= 2 && [string index $s 0] eq "\"" && [string index $s end] eq "\""} {
    set s [string range $s 1 end-1]
  }
  set s_clean [string map {_ ""} $s]

  if {[regexp -nocase {^([+-]?)(\d*)'(s?)([bdho])([0-9a-f]+)$} $s_clean -> sign width_str s_flag base digits]} {
    set base [string tolower $base]
    set is_signed [expr {$s_flag ne ""}]
    set digits_l [string tolower $digits]
    set val 0

    if {$base eq "b"} {
      if {![regexp {^[01]+$} $digits_l]} { return $s }
      foreach ch [split $digits_l ""] {
        set val [expr {$val * 2 + $ch}]
      }
      set bw [expr {$width_str ne "" ? [scan $width_str "%d"] : [string length $digits_l]}]
      if {$is_signed && $bw > 0 && $bw <= 62} {
        if {[string length $digits_l] >= $bw} {
          set msb_pos [expr {[string length $digits_l] - $bw}]
          if {[string index $digits_l $msb_pos] eq "1"} {
            set val [expr {$val - (1 << $bw)}]
          }
        } elseif {$width_str eq "" && [string index $digits_l 0] eq "1"} {
          set val [expr {$val - (1 << [string length $digits_l])}]
        }
      }
    } elseif {$base eq "d"} {
      if {![regexp {^[0-9]+$} $digits_l]} { return $s }
      scan $digits_l "%lld" val
    } elseif {$base eq "h"} {
      if {![regexp {^[0-9a-f]+$} $digits_l]} { return $s }
      scan $digits_l "%llx" val
      set bw [expr {$width_str ne "" ? [scan $width_str "%d"] : ([string length $digits_l] * 4)}]
      if {$is_signed && $bw > 0 && $bw <= 62} {
        set msb_mask [expr {1 << ($bw - 1)}]
        if {$val & $msb_mask} {
          set val [expr {$val - (1 << $bw)}]
        }
      }
    } elseif {$base eq "o"} {
      if {![regexp {^[0-7]+$} $digits_l]} { return $s }
      scan $digits_l "%llo" val
      set bw [expr {$width_str ne "" ? [scan $width_str "%d"] : ([string length $digits_l] * 3)}]
      if {$is_signed && $bw > 0 && $bw <= 62} {
        set msb_mask [expr {1 << ($bw - 1)}]
        if {$val & $msb_mask} {
          set val [expr {$val - (1 << $bw)}]
        }
      }
    }

    if {$sign eq "-"} {
      set val [expr {-$val}]
    }
    return $val
  }

  # Plain decimal integer (use scan to avoid Tcl 8.5 octal interpretation of leading zeros)
  if {[regexp {^([+-]?)(\d+)$} $s_clean -> sign d]} {
    scan $d "%lld" val
    if {$sign eq "-"} {
      set val [expr {-$val}]
    }
    return $val
  }

  # C-style hex 0x...
  if {[regexp -nocase {^([+-]?)0x([0-9a-f]+)$} $s_clean -> sign hx]} {
    scan $hx "%llx" val
    if {$sign eq "-"} {
      set val [expr {-$val}]
    }
    return $val
  }

  return $s
}

proc ::post_impl_rpt::is_design_routed {} {
  if {[llength [current_design -quiet]] == 0} {
    return 0
  }
  if {[llength [get_cells -quiet]] == 0} {
    return 0
  }
  if {[catch {set rstat [report_route_status -return_string]}]} {
    return 0
  }
  set routable -1
  set routed -1
  set rerrs -1
  regexp {# of routable nets[^:]*:\s*(\d+)} $rstat -> routable
  regexp {# of fully routed nets[^:]*:\s*(\d+)} $rstat -> routed
  regexp {# of nets with routing errors[^:]*:\s*(\d+)} $rstat -> rerrs
  if {$routable >= 0 && $routed == $routable && $rerrs == 0} {
    return 1
  }
  return 0
}

proc ::post_impl_rpt::ensure_impl_1_routed {} {
  if {[llength [get_runs -quiet impl_1]] == 0} {
    error "Project '[current_project]' does not contain an 'impl_1' run."
  }
  set cur_des [current_design -quiet]
  set need_open 1
  if {[llength $cur_des] > 0 && [string equal $cur_des "impl_1"]} {
    set needs_ref 0
    catch {set needs_ref [get_property NEEDS_REFRESH [current_design]]}
    if {!$needs_ref && [::post_impl_rpt::is_design_routed]} {
      set need_open 0
    } else {
      catch {close_design}
    }
  }
  if {$need_open} {
    puts "\[POST-IMPL-RPT\] Opening routed implementation run: impl_1"
    open_run impl_1
  } else {
    puts "\[POST-IMPL-RPT\] Using already-open routed impl_1 design"
  }
  if {![::post_impl_rpt::is_design_routed]} {
    set st [::post_impl_rpt::safe_prop [get_runs -quiet impl_1] STATUS "unknown"]
    puts "\[POST-IMPL-RPT\] WARNING: Design may not be fully routed (impl_1 STATUS: $st)"
  }
}

proc ::post_impl_rpt::find_synth_logs {design_dir} {
  set dirs {}
  if {[llength [current_project -quiet]] > 0 && [llength [get_runs -quiet]] > 0} {
    set synth_run ""
    if {[llength [get_runs -quiet impl_1]] > 0} {
      set p [::post_impl_rpt::safe_prop [get_runs -quiet impl_1] PARENT ""]
      if {$p ne "" && [llength [get_runs -quiet $p]] > 0} {
        set synth_run $p
      }
    }
    if {$synth_run eq "" && [llength [get_runs -quiet synth_1]] > 0} {
      set synth_run "synth_1"
    }
    if {$synth_run ne ""} {
      set sd [::post_impl_rpt::safe_prop [get_runs -quiet $synth_run] DIRECTORY ""]
      if {$sd ne "" && [file isdirectory $sd]} {
        lappend dirs [file normalize $sd]
      }
    }
  }

  # Sibling ../synth_1 when invoked on a .dcp inside .../impl_1/
  if {$design_dir ne ""} {
    if {[file tail $design_dir] eq "impl_1"} {
      set sib [file normalize [file join [file dirname $design_dir] "synth_1"]]
      if {[file isdirectory $sib] && [lsearch -exact $dirs $sib] < 0} {
        lappend dirs $sib
      }
    }
    foreach rdir [glob -nocomplain -directory $design_dir -types d "*.runs"] {
      set sd [file normalize [file join $rdir "synth_1"]]
      if {[file isdirectory $sd] && [lsearch -exact $dirs $sd] < 0} {
        lappend dirs $sd
      }
    }
  }

  set top_name ""
  if {[llength [current_design -quiet]] > 0} {
    set top_name [::post_impl_rpt::safe_prop [current_design] TOP ""]
  }

  set logs {}
  foreach d $dirs {
    set vds_list [glob -nocomplain -directory $d "*.vds"]
    # Sort newest first; prioritize <top>.vds if present
    set sorted_vds {}
    foreach vf $vds_list {
      lappend sorted_vds [list [file mtime $vf] [file normalize $vf]]
    }
    set sorted_vds [lsort -decreasing -integer -index 0 $sorted_vds]
    if {$top_name ne ""} {
      set top_vds [file normalize [file join $d "${top_name}.vds"]]
      if {[file exists $top_vds]} {
        lappend logs $top_vds
      }
    }
    foreach item $sorted_vds {
      set vf [lindex $item 1]
      if {[lsearch -exact $logs $vf] < 0} {
        lappend logs $vf
      }
    }
    set rlog [file normalize [file join $d "runme.log"]]
    if {[file exists $rlog] && [lsearch -exact $logs $rlog] < 0} {
      lappend logs $rlog
    }
  }
  return $logs
}

# Primary extraction: parse `synthesizing module 'cordic_pipeline'` or `'cordic_baseline'`
# and each `Parameter <NAME> bound to: <val>` line.
proc ::post_impl_rpt::parse_synth_log_params {log_file out_arr_name} {
  upvar 1 $out_arr_name out
  array unset out
  if {![file exists $log_file]} { return 0 }

  set fh [open $log_file r]
  fconfigure $fh -encoding utf-8
  set in_mod 0
  set found_exact 0
  array set cur_block {}

  while {[gets $fh line] >= 0} {
    set line_clean [string trimright $line "\r"]
    if {[regexp {synthesizing module '(?:cordic_pipeline|cordic_baseline)(__parameterized\d+)?'} $line_clean -> param_sfx]} {
      if {$found_exact && $param_sfx ne ""} {
        set in_mod 0
        continue
      }
      array unset cur_block
      array set cur_block {}
      set in_mod 1
      if {$param_sfx eq ""} {
        set found_exact 1
      }
      continue
    }

    if {$in_mod} {
      if {[regexp {^\s*Parameter\s+([A-Za-z_][A-Za-z0-9_]*)\s+bound to:\s*(.+?)\s*$} $line_clean -> pname pval_raw]} {
        set canon [::post_impl_rpt::map_param_name $pname]
        set cur_block($canon) [::post_impl_rpt::decode_sv_param $pval_raw]
      } elseif {[string trim $line_clean] ne ""} {
        # End of the parameter block for this module
        if {[array size cur_block] > 0} {
          foreach {k v} [array get cur_block] {
            set out($k) $v
          }
        }
        set in_mod 0
      }
    }
  }
  if {$in_mod && [array size cur_block] > 0} {
    foreach {k v} [array get cur_block] {
      set out($k) $v
    }
  }
  close $fh
  return [array size out]
}

proc ::post_impl_rpt::parse_fileset_generics {out_arr_name} {
  upvar 1 $out_arr_name out
  array unset out
  if {[llength [current_project -quiet]] == 0} { return 0 }
  set fs [get_filesets -quiet sources_1]
  if {[llength $fs] == 0} { return 0 }
  set gen_list [::post_impl_rpt::safe_prop $fs GENERIC ""]
  if {$gen_list eq "" || $gen_list eq "NA"} { return 0 }
  foreach tok $gen_list {
    if {[regexp {^([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(.+)$} $tok -> k v]} {
      set canon [::post_impl_rpt::map_param_name $k]
      set out($canon) [::post_impl_rpt::decode_sv_param $v]
    }
  }
  return [array size out]
}

proc ::post_impl_rpt::parse_sv_default_params {sv_file target_mod out_arr_name} {
  upvar 1 $out_arr_name out
  array unset out
  if {$sv_file eq "" || ![file exists $sv_file]} { return 0 }

  set fh [open $sv_file r]
  fconfigure $fh -encoding utf-8
  set in_mod 0
  set in_params 0

  while {[gets $fh line] >= 0} {
    set ln [string trimright $line "\r"]
    # Strip // line comments before matching
    regsub {//.*$} $ln "" ln_nocmt
    if {!$in_mod} {
      if {[regexp "\\mmodule\\s+$target_mod\\M" $ln_nocmt]} {
        set in_mod 1
        if {[string first "#(" $ln_nocmt] >= 0} {
          set in_params 1
        }
      }
      continue
    }
    if {!$in_params} {
      if {[string first "#(" $ln_nocmt] >= 0} {
        set in_params 1
      } elseif {[regexp {^\s*\(} $ln_nocmt]} {
        # Port list started without parameter header
        break
      }
    }
    if {$in_params} {
      if {[regexp {^\s*parameter\s+(?:[A-Za-z_][A-Za-z0-9_]*\s+)*([A-Za-z_][A-Za-z0-9_]*)\s*=\s*([^,\)]+)} $ln_nocmt -> pname pval]} {
        set canon [::post_impl_rpt::map_param_name $pname]
        set out($canon) [::post_impl_rpt::decode_sv_param $pval]
      }
      if {[regexp {^\s*\)} $ln_nocmt] || [regexp {\)\s*\(} $ln_nocmt]} {
        break
      }
    }
  }
  close $fh
  return [array size out]
}

# Netlist inspection fallback (especially for standalone .dcp without synth_1 logs)
proc ::post_impl_rpt::inspect_netlist_params {out_arr_name} {
  upvar 1 $out_arr_name out
  array unset out
  if {[llength [current_design -quiet]] == 0} { return 0 }

  set core_cells [get_cells -quiet -hier *u_cordic_core*]
  set core_inst ""
  set core_prefix ""
  set is_top_cordic 0

  if {[llength $core_cells] > 0} {
    foreach c $core_cells {
      set cname [::post_impl_rpt::safe_prop $c NAME "$c"]
      if {[regexp {(?:^|/)u_cordic_core$} $cname]} {
        set core_inst $c
        set core_prefix "${cname}/"
        break
      }
    }
    if {$core_prefix eq ""} {
      # Flattened hierarchy still keeps u_cordic_core/ prefix on leaf cells
      set first_name [::post_impl_rpt::safe_prop [lindex $core_cells 0] NAME "[lindex $core_cells 0]"]
      if {[regexp {^(.*?u_cordic_core)/} $first_name -> pfx]} {
        set core_prefix "${pfx}/"
      }
    }
  } else {
    # Check if cordic_pipeline or cordic_baseline itself is top-level
    set top_mod [::post_impl_rpt::safe_prop [current_design] TOP ""]
    if {$top_mod eq "cordic_pipeline" || $top_mod eq "cordic_baseline" || [llength [get_cells -quiet u_core]] > 0} {
      set is_top_cordic 1
      set core_cells [get_cells -quiet -hier *]
      set core_prefix ""
    } else {
      return 0
    }
  }

  # 1. Infer WIDTH and IN_W from pins on u_cordic_core (or top-level ports)
  set width_val ""
  set inw_val ""
  if {$core_inst ne ""} {
    set cos_max -1
    set phi_max -1
    foreach p [get_pins -quiet -of_objects $core_inst] {
      set pname [::post_impl_rpt::safe_prop $p NAME "$p"]
      if {[regexp {(?:^|/)cos_out\[(\d+)\]$} $pname -> idx]} {
        if {$idx > $cos_max} { set cos_max $idx }
      } elseif {[regexp {(?:^|/)phi_in\[(\d+)\]$} $pname -> idx]} {
        if {$idx > $phi_max} { set phi_max $idx }
      }
    }
    if {$cos_max >= 0} { set width_val [expr {$cos_max + 1}] }
    if {$phi_max >= 0} { set inw_val [expr {$phi_max + 1}] }
  } elseif {$is_top_cordic} {
    set cos_max -1
    set phi_max -1
    foreach p [get_ports -quiet] {
      set pname [::post_impl_rpt::safe_prop $p NAME "$p"]
      if {[regexp {^cos_out\[(\d+)\]$} $pname -> idx]} {
        if {$idx > $cos_max} { set cos_max $idx }
      } elseif {[regexp {^phi_in\[(\d+)\]$} $pname -> idx]} {
        if {$idx > $phi_max} { set phi_max $idx }
      }
    }
    if {$cos_max >= 0} { set width_val [expr {$cos_max + 1}] }
    if {$phi_max >= 0} { set inw_val [expr {$phi_max + 1}] }
  }

  # 2. Scan primitive FFs under u_cordic_core (or top) for bit indices & stages
  set max_cos_bit -1
  set max_phi_bit -1
  set max_tq_bit  -1
  set max_xs_bit  -1
  set max_xs_stage -1
  set xs_stages_pos {}
  set min_ang_bit 999999
  set max_ang_bit -1

  foreach c $core_cells {
    set ref [::post_impl_rpt::safe_prop $c REF_NAME ""]
    if {![string match "FD*" $ref]} { continue }
    set cname [::post_impl_rpt::safe_prop $c NAME "$c"]
    if {$core_prefix ne "" && [string first $core_prefix $cname] != 0} { continue }
    set rel [string range $cname [string length $core_prefix] end]

    if {[regexp {^cos_out_reg\[(\d+)\]} $rel -> b]} {
      if {$b > $max_cos_bit} { set max_cos_bit $b }
    } elseif {[regexp {^phi_q_reg\[(\d+)\]} $rel -> b]} {
      if {$b > $max_phi_bit} { set max_phi_bit $b }
    } elseif {[regexp {^t_q_reg\[(\d+)\]} $rel -> b]} {
      if {$b > $max_tq_bit} { set max_tq_bit $b }
    } elseif {[regexp {[xy]_s_reg\[(\d+)\]\[(\d+)\]} $rel -> st b]} {
      if {$st > $max_xs_stage} { set max_xs_stage $st }
      if {$b > $max_xs_bit} { set max_xs_bit $b }
      if {$st > 0 && [lsearch -exact $xs_stages_pos $st] < 0} {
        lappend xs_stages_pos $st
      }
    } elseif {[regexp {ang_q_reg\[(\d+)\]} $rel -> b]} {
      if {$b < $min_ang_bit} { set min_ang_bit $b }
      if {$b > $max_ang_bit} { set max_ang_bit $b }
    }
  }

  if {$width_val eq "" && $max_cos_bit >= 0} {
    set width_val [expr {$max_cos_bit + 1}]
  }
  if {$inw_val eq "" && $max_phi_bit >= 0} {
    set inw_val [expr {$max_phi_bit + 1}]
  }

  if {$width_val ne ""} {
    set out(WIDTH) $width_val
  }
  if {$inw_val ne ""} {
    set out(_IN_W) $inw_val
  }

  set zw_val ""
  if {$max_tq_bit >= 0} {
    set zw_val [expr {$max_tq_bit + 1}]
  } elseif {$max_ang_bit >= 0} {
    set zw_val [expr {$max_ang_bit + 1}]
  }

  set xw_val ""
  set ucore_cell [get_cells -quiet "${core_prefix}u_core"]
  if {[llength $ucore_cell] > 0} {
    set xf_max -1
    foreach p [get_pins -quiet -of_objects [lindex $ucore_cell 0]] {
      set pname [::post_impl_rpt::safe_prop $p NAME "$p"]
      if {[regexp {/x_f\[(\d+)\]$} $pname -> idx]} {
        if {$idx > $xf_max} { set xf_max $idx }
      }
    }
    if {$xf_max >= 0} { set xw_val [expr {$xf_max + 1}] }
  }
  if {$xw_val eq "" && $max_xs_bit >= 0} {
    set xw_val [expr {$max_xs_bit + 1}]
  }

  if {$xw_val ne "" && $width_val ne "" && $xw_val >= $width_val} {
    set out(GUARD) [expr {$xw_val - $width_val}]
  }
  if {$zw_val ne "" && [info exists out(GUARD)] && $zw_val >= (4 + $out(GUARD))} {
    set out(FRAC) [expr {$zw_val - 4 - $out(GUARD)}]
  }
  if {$max_xs_stage > 0} {
    set out(ITERATIONS) $max_xs_stage
    set sorted_st [lsort -integer $xs_stages_pos]
    set first_pos [lindex $sorted_st 0]
    if {$first_pos > 0} {
      set out(PIPE_STEP) $first_pos
    }
  }
  if {$min_ang_bit < 999999 && [info exists out(FRAC)] && [info exists out(GUARD)] && $inw_val ne ""} {
    set zf [expr {$out(FRAC) + $out(GUARD)}]
    set af [expr {$zf - $min_ang_bit}]
    set pi [expr {$inw_val - 1 - $af}]
    if {$af > 0 && $pi >= 0} {
      set out(ANG_FRAC) $af
      set out(PHI_INT) $pi
    }
  }
  return [array size out]
}

proc ::post_impl_rpt::find_rtl_sv_files {} {
  set res {}
  if {[llength [current_project -quiet]] > 0} {
    foreach pat {*cordic_top_nexys7.sv *cordic_pipeline.sv *cordic_baseline.sv} {
      foreach f [get_files -quiet -of_objects [get_filesets -quiet sources_1] $pat] {
        set nf [file normalize $f]
        if {[file exists $nf] && [lsearch -exact $res $nf] < 0} {
          lappend res $nf
        }
      }
    }
  }
  foreach rel_parts [list {top cordic_top_nexys7.sv} {pipeline cordic_pipeline.sv} {baseline cordic_baseline.sv}] {
    set rf [file normalize [file join $::post_impl_rpt::script_dir ".." "rtl" {*}$rel_parts]]
    if {[file exists $rf] && [lsearch -exact $res $rf] < 0} {
      lappend res $rf
    }
  }
  return $res
}

proc ::post_impl_rpt::collect_cordic_params {design_dir out_params_name out_audit_name} {
  upvar 1 $out_params_name params
  upvar 1 $out_audit_name audit
  array unset params
  array unset audit

  array set vds_params {}
  array set gen_params {}
  array set net_params {}
  array set rtl_top_params {}
  array set rtl_core_params {}
  array set src_used {}

  # 1. Primary: synth_1/*.vds or synth_1/runme.log
  set synth_logs [::post_impl_rpt::find_synth_logs $design_dir]
  set matched_log ""
  foreach lf $synth_logs {
    if {[::post_impl_rpt::parse_synth_log_params $lf vds_params] > 0} {
      set has_all 1
      foreach k $::post_impl_rpt::param_order {
        if {![info exists vds_params($k)]} { set has_all 0; break }
      }
      set matched_log $lf
      if {$has_all} { break }
    }
  }

  # 2. Secondary check: sources_1 GENERIC property
  ::post_impl_rpt::parse_fileset_generics gen_params

  # 3. Netlist inspection: get_cells -hier *u_cordic_core*
  ::post_impl_rpt::inspect_netlist_params net_params

  # 4. RTL defaults parsed from cordic_top_nexys7.sv / cordic_pipeline.sv / cordic_baseline.sv
  set sv_files [::post_impl_rpt::find_rtl_sv_files]
  foreach sf $sv_files {
    set base [file tail $sf]
    if {$base eq "cordic_top_nexys7.sv"} {
      if {[array size rtl_top_params] == 0} {
        ::post_impl_rpt::parse_sv_default_params $sf "cordic_top_nexys7" rtl_top_params
      }
    } elseif {$base eq "cordic_pipeline.sv"} {
      if {[array size rtl_core_params] == 0} {
        ::post_impl_rpt::parse_sv_default_params $sf "cordic_pipeline" rtl_core_params
      }
    } elseif {$base eq "cordic_baseline.sv"} {
      if {[array size rtl_core_params] == 0} {
        ::post_impl_rpt::parse_sv_default_params $sf "cordic_baseline" rtl_core_params
      }
    }
  }

  set top_mod ""
  if {[llength [current_design -quiet]] > 0} {
    set top_mod [::post_impl_rpt::safe_prop [current_design] TOP ""]
  }
  set is_baseline [expr {$top_mod eq "cordic_baseline"}]
  set active_param_order [expr {$is_baseline ? {WIDTH FRAC ANG_FRAC PHI_INT ITERATIONS GUARD} : $::post_impl_rpt::param_order}]
  array set rtl_defaults {}
  foreach k $active_param_order {
    if {$top_mod eq "cordic_pipeline" || $top_mod eq "cordic_baseline"} {
      if {[info exists rtl_core_params($k)]} {
        set rtl_defaults($k) $rtl_core_params($k)
      } elseif {[info exists rtl_top_params($k)]} {
        set rtl_defaults($k) $rtl_top_params($k)
      }
    } else {
      if {[info exists rtl_top_params($k)]} {
        set rtl_defaults($k) $rtl_top_params($k)
      } elseif {[info exists rtl_core_params($k)]} {
        set rtl_defaults($k) $rtl_core_params($k)
      }
    }
  }

  # Combine with clear priority:
  #   vds/runme.log -> sources_1 GENERIC -> netlist inspection -> RTL defaults
  set warnings {}
  foreach k $active_param_order {
    if {[info exists vds_params($k)]} {
      set params($k) $vds_params($k)
      set src_used($k) "synth_log ([file tail $matched_log])"
      if {[info exists gen_params($k)] && $gen_params($k) ne $vds_params($k)} {
        lappend warnings "Parameter $k: sources_1 GENERIC=$gen_params($k) differs from synth_log=$vds_params($k) (synth_1 may be stale)"
      }
      if {[info exists net_params($k)] && $net_params($k) ne $vds_params($k)} {
        lappend warnings "Parameter $k: netlist=$net_params($k) differs from synth_log=$vds_params($k)"
      }
    } elseif {[info exists gen_params($k)]} {
      set params($k) $gen_params($k)
      set src_used($k) "sources_1 GENERIC"
    } elseif {[info exists net_params($k)]} {
      set params($k) $net_params($k)
      set src_used($k) "netlist inspection"
    } elseif {[info exists rtl_defaults($k)]} {
      set params($k) $rtl_defaults($k)
      set src_used($k) "RTL default (.sv)"
    } else {
      error "Failed to dynamically determine required parameter '$k' from synth logs, GENERIC, netlist, or RTL sources."
    }
  }

  # Validate integer values and derived consistency
  foreach k $active_param_order {
    if {![string is integer -strict $params($k)]} {
      error "Extracted parameter $k='$params($k)' is not a valid integer."
    }
  }

  set params(IN_W)    [expr {$params(PHI_INT) + $params(ANG_FRAC) + 1}]
  if {$is_baseline} {
    set params(STAGES)  $params(ITERATIONS)
    set params(LATENCY) [expr {$params(ITERATIONS) + 5}]
  } else {
    set params(STAGES)  [expr {($params(ITERATIONS) + $params(PIPE_STEP) - 1) / $params(PIPE_STEP)}]
    set params(LATENCY) [expr {$params(STAGES) + 5}]
  }
  set params(XW)      [expr {$params(WIDTH) + $params(GUARD)}]
  set params(ZF)      [expr {$params(FRAC) + $params(GUARD)}]
  set params(ZW)      [expr {$params(ZF) + 4}]
  set params(SHL)     [expr {$params(ZF) - $params(ANG_FRAC)}]

  if {[info exists net_params(_IN_W)] && $net_params(_IN_W) != $params(IN_W)} {
    lappend warnings "Derived IN_W=$params(IN_W) differs from netlist phi_in width=$net_params(_IN_W)"
  }

  set audit(matched_log)   $matched_log
  set audit(synth_logs)    $synth_logs
  set audit(generics)      [array get gen_params]
  set audit(netlist)       [array get net_params]
  set audit(rtl_files)     $sv_files
  set audit(sources)       [array get src_used]
  set audit(warnings)      $warnings
}

proc ::post_impl_rpt::parse_design_timing_summary {timing_rpt out_arr_name} {
  upvar 1 $out_arr_name out
  array unset out
  foreach k {wns tns tns_fail tns_tot whs ths ths_fail ths_tot wpws tpws tpws_fail tpws_tot} {
    set out($k) "NA"
  }
  set lines [split $timing_rpt "\n"]
  for {set i 0} {$i < [llength $lines]} {incr i} {
    set ln [string trimright [lindex $lines $i] "\r"]
    if {[string match "*WNS(ns)*TNS(ns)*WHS(ns)*WPWS(ns)*" $ln]} {
      for {set j [expr {$i + 1}]} {$j < [llength $lines] && $j <= $i + 4} {incr j} {
        set dln [string trim [string trimright [lindex $lines $j] "\r"]]
        if {$dln eq "" || [string match "---*" $dln]} { continue }
        regsub -all {\s+} $dln " " dln_norm
        set cols [split $dln_norm " "]
        if {[llength $cols] >= 12} {
          lassign $cols \
            out(wns) out(tns) out(tns_fail) out(tns_tot) \
            out(whs) out(ths) out(ths_fail) out(ths_tot) \
            out(wpws) out(tpws) out(tpws_fail) out(tpws_tot)
          break
        }
      }
      break
    }
  }
}

proc ::post_impl_rpt::regex_escape {str} {
  regsub -all {([.\\*+?()\[\]{}^$|])} $str {\\\1} escaped
  return $escaped
}

proc ::post_impl_rpt::extract_util_row {util_rpt site_label} {
  set lbl_esc [::post_impl_rpt::regex_escape $site_label]
  set pat [string map [list __LBL__ $lbl_esc] {(?m)^\|\s*__LBL__\*?\s*\|\s*(\d+)\s*\|\s*\d*\s*\|\s*\d*\s*\|\s*(\d*)\s*\|\s*([^\|\r\n]*)\s*\|}]
  if {[regexp $pat $util_rpt -> used avail pct]} {
    set avail [string trim $avail]
    set pct [string trim $pct]
    if {$avail eq ""} { set avail "---" }
    if {$pct eq ""}   { set pct "---" }
    return [list $used $avail $pct]
  }
  return [list "NA" "NA" "NA"]
}

proc ::post_impl_rpt::extract_prim_count {util_rpt ref_name} {
  set ref_esc [::post_impl_rpt::regex_escape $ref_name]
  set pat [string map [list __REF__ $ref_esc] {(?m)^\|\s*__REF__\s*\|\s*(\d+)\s*\|}]
  if {[regexp $pat $util_rpt -> cnt]} {
    return $cnt
  }
  return "0"
}

proc ::post_impl_rpt::extract_power_metric {power_rpt label} {
  set lbl_esc [::post_impl_rpt::regex_escape $label]
  set pat [string map [list __LBL__ $lbl_esc] {(?m)^\|\s*__LBL__\s*\|\s*([^\|\r\n]+?)\s*\|}]
  if {[regexp $pat $power_rpt -> val]} {
    return [string trim $val]
  }
  return "NA"
}

proc ::post_impl_rpt::format_timing_paths {paths label} {
  set lines {}
  if {[llength $paths] == 0} {
    lappend lines "  (No constrained $label paths found)"
    return [join $lines "\n"]
  }
  lappend lines [format "  %-4s  %10s  %8s  %8s  %6s  %6s  %-14s  %-42s  ->  %-42s" \
    "Idx" "Slack(ns)" "Req(ns)" "Data(ns)" "Levels" "Skew" "Clk(S->E)" "Startpoint" "Endpoint"]
  lappend lines "  [string repeat "-" 160]"
  set idx 0
  foreach p $paths {
    incr idx
    set slk  [::post_impl_rpt::safe_prop $p SLACK "NA"]
    set req  [::post_impl_rpt::safe_prop $p REQUIREMENT "NA"]
    set dat  [::post_impl_rpt::safe_prop $p DATAPATH_DELAY "NA"]
    set lvl  [::post_impl_rpt::safe_prop $p LOGIC_LEVELS "NA"]
    set skw  [::post_impl_rpt::safe_prop $p SKEW "NA"]
    set sclk [::post_impl_rpt::safe_prop $p STARTPOINT_CLOCK "-"]
    set eclk [::post_impl_rpt::safe_prop $p ENDPOINT_CLOCK "-"]
    set spin [::post_impl_rpt::safe_prop $p STARTPOINT_PIN "NA"]
    set epin [::post_impl_rpt::safe_prop $p ENDPOINT_PIN "NA"]
    if {[string is double -strict $slk]} { set slk [format "%.3f" $slk] }
    if {[string is double -strict $req]} { set req [format "%.3f" $req] }
    if {[string is double -strict $dat]} { set dat [format "%.3f" $dat] }
    if {[string is double -strict $skw]} { set skw [format "%.3f" $skw] }
    set clk_pair "${sclk}->${eclk}"
    if {$sclk eq $eclk} { set clk_pair $sclk }
    lappend lines [format "  %-4d  %10s  %8s  %8s  %6s  %6s  %-14s  %-42s  ->  %-42s" \
      $idx $slk $req $dat $lvl $skw $clk_pair $spin $epin]
  }
  return [join $lines "\n"]
}

proc ::post_impl_rpt::run {} {
  # ---- 1. Parse invocation mode & restore post-Implementation design ----
  set mode ""
  set target_path ""
  set out_dir ""
  set design_dir ""

  set arg0 ""
  set arg1 ""
  if {[info exists ::argv] && [llength $::argv] >= 1} { set arg0 [string trim [lindex $::argv 0]] }
  if {[info exists ::argv] && [llength $::argv] >= 2} { set arg1 [string trim [lindex $::argv 1]] }

  set ext0 [string tolower [file extension $arg0]]

  if {$arg0 ne "" && $ext0 eq ".dcp"} {
    set mode "dcp"
    set target_path [::post_impl_rpt::resolve_existing_path $arg0]
    if {![file exists $target_path]} {
      error "Checkpoint (.dcp) not found: $arg0 (resolved: $target_path)"
    }
    set design_dir [file dirname $target_path]
    if {$arg1 ne ""} {
      set out_dir [::post_impl_rpt::resolve_output_path $arg1]
    }
    catch {close_design}
    catch {close_project -quiet}
    puts "\[POST-IMPL-RPT\] Mode 3 (standalone .dcp): open_checkpoint $target_path"
    open_checkpoint $target_path
  } elseif {$arg0 ne "" && $ext0 eq ".xpr"} {
    set mode "xpr"
    set target_path [::post_impl_rpt::resolve_existing_path $arg0]
    if {![file exists $target_path]} {
      error "Project (.xpr) not found: $arg0 (resolved: $target_path)"
    }
    set design_dir [file dirname $target_path]
    if {$arg1 ne ""} {
      set out_dir [::post_impl_rpt::resolve_output_path $arg1]
    }
    set already_open 0
    if {[llength [current_project -quiet]] > 0} {
      set cur_proj_dir ""
      catch {set cur_proj_dir [file normalize [::post_impl_rpt::safe_prop [current_project] DIRECTORY ""]]}
      set cur_proj_name [current_project]
      set target_name [file rootname [file tail $target_path]]
      if {[string equal -nocase $cur_proj_dir $design_dir] && [string equal -nocase $cur_proj_name $target_name]} {
        set already_open 1
      } else {
        catch {close_design}
        catch {close_project -quiet}
      }
    }
    if {!$already_open} {
      puts "\[POST-IMPL-RPT\] Mode 2 (standalone .xpr): open_project $target_path"
      open_project $target_path
    } else {
      puts "\[POST-IMPL-RPT\] Mode 2 (.xpr already open): $target_path"
    }
    ::post_impl_rpt::ensure_impl_1_routed
  } elseif {[llength [current_project -quiet]] > 0} {
    set proj_dir ""
    catch {set proj_dir [file normalize [::post_impl_rpt::safe_prop [current_project] DIRECTORY ""]]}
    if {[llength [get_runs -quiet impl_1]] > 0} {
      set mode "open_project"
      set design_dir $proj_dir
      set target_path [file normalize [file join $proj_dir "[current_project].xpr"]]
      if {$arg0 ne ""} {
        set out_dir [::post_impl_rpt::resolve_output_path $arg0]
      }
      puts "\[POST-IMPL-RPT\] Mode 1 (open Vivado project): [current_project]"
      ::post_impl_rpt::ensure_impl_1_routed
    } elseif {[llength [current_design -quiet]] > 0} {
      set mode "open_design"
      set design_dir [file normalize [pwd]]
      set target_path [current_design]
      if {$arg0 ne ""} {
        set out_dir [::post_impl_rpt::resolve_output_path $arg0]
      }
      puts "\[POST-IMPL-RPT\] Mode (open in-memory design): [current_design]"
    } else {
      error "Open Vivado project '[current_project]' has no 'impl_1' run and no open design."
    }
  } elseif {[llength [current_design -quiet]] > 0} {
    set mode "open_design"
    set design_dir [file normalize [pwd]]
    set target_path [current_design]
    if {$arg0 ne ""} {
      set out_dir [::post_impl_rpt::resolve_output_path $arg0]
    }
    puts "\[POST-IMPL-RPT\] Mode (open design): [current_design]"
  } else {
    error "No open Vivado project/design and no .xpr/.dcp provided via -tclargs. Usage: vivado -mode batch -source report_post_impl.tcl -tclargs <project.xpr|routed.dcp> \[out_dir\]"
  }

  if {$out_dir eq ""} {
    set out_dir [file normalize [file join $design_dir "reports"]]
  }
  file mkdir $out_dir

  # ---- 2. Dynamically collect all 7 CORDIC parameters + clocks ----
  array set params {}
  array set audit {}
  ::post_impl_rpt::collect_cordic_params $design_dir params audit

  set top_mod [::post_impl_rpt::safe_prop [current_design] TOP ""]
  if {$top_mod eq "" || $top_mod eq "NA"} {
    catch {set top_mod [lindex [get_property TOP [get_filesets sources_1]] 0]}
  }
  set part_name [::post_impl_rpt::safe_prop [current_design] PART ""]
  if {($part_name eq "" || $part_name eq "NA") && [llength [current_project -quiet]] > 0} {
    set part_name [::post_impl_rpt::safe_prop [current_project] PART "NA"]
  }

  set clks [get_clocks -quiet]
  set clk_rows {}
  set primary_period ""
  set primary_clk_name "NA"
  foreach c $clks {
    set cname [::post_impl_rpt::safe_prop $c NAME "$c"]
    set cper  [::post_impl_rpt::safe_prop $c PERIOD "NA"]
    set cwav  [::post_impl_rpt::safe_prop $c WAVEFORM "NA"]
    set csrc  ""
    catch {set csrc [join [get_property SOURCES $c] " "]}
    if {$csrc eq ""} { set csrc "NA" }
    set cfreq "NA"
    if {[string is double -strict $cper] && $cper > 0.0} {
      set cfreq [format "%.3f" [expr {1000.0 / $cper}]]
      if {$primary_period eq ""} {
        set primary_period $cper
        set primary_clk_name $cname
      }
    }
    lappend clk_rows [list $cname $cper $cfreq $cwav $csrc]
  }

  # ---- 3. Collect post-Implementation Timing, Utilization, and Power ----
  set clocks_rpt      [report_clocks -return_string]
  set route_stat_rpt  ""
  catch {set route_stat_rpt [report_route_status -return_string]}

  set timing_rpt [report_timing_summary \
    -delay_type min_max \
    -report_unconstrained \
    -check_timing_verbose \
    -max_paths 10 \
    -input_pins \
    -routable_nets \
    -return_string]

  array set tsum {}
  ::post_impl_rpt::parse_design_timing_summary $timing_rpt tsum

  set setup_paths [get_timing_paths -max_paths 5 -setup -quiet]
  set hold_paths  [get_timing_paths -max_paths 5 -hold -quiet]

  set worst_setup_path [lindex $setup_paths 0]
  set worst_hold_path  [lindex $hold_paths 0]
  set wns_exact [::post_impl_rpt::safe_prop $worst_setup_path SLACK "NA"]
  set whs_exact [::post_impl_rpt::safe_prop $worst_hold_path SLACK "NA"]
  set worst_setup_clk [::post_impl_rpt::safe_prop $worst_setup_path ENDPOINT_CLOCK ""]
  set worst_setup_req [::post_impl_rpt::safe_prop $worst_setup_path REQUIREMENT ""]

  # Pick period matching worst setup path clock if multiple clocks exist
  set fmax_period $primary_period
  set fmax_clk $primary_clk_name
  if {$worst_setup_clk ne "" && $worst_setup_clk ne "NA"} {
    set cobj [get_clocks -quiet $worst_setup_clk]
    if {[llength $cobj] > 0} {
      set cp [::post_impl_rpt::safe_prop [lindex $cobj 0] PERIOD ""]
      if {[string is double -strict $cp] && $cp > 0.0} {
        set fmax_period $cp
        set fmax_clk $worst_setup_clk
      }
    }
  }
  if {$fmax_period eq "" && [string is double -strict $worst_setup_req] && $worst_setup_req > 0.0} {
    set fmax_period $worst_setup_req
  }

  set wns_for_fmax ""
  if {[string is double -strict $wns_exact]} {
    set wns_for_fmax $wns_exact
  } elseif {[string is double -strict $tsum(wns)]} {
    set wns_for_fmax $tsum(wns)
  }

  set fmax_mhz "NA"
  set min_period_ns "NA"
  if {[string is double -strict $fmax_period] && [string is double -strict $wns_for_fmax]} {
    set min_per [expr {$fmax_period - $wns_for_fmax}]
    if {$min_per > 0.0} {
      set min_period_ns [format "%.3f" $min_per]
      set fmax_mhz [format "%.3f" [expr {1000.0 / $min_per}]]
    }
  }

  set timing_met "UNKNOWN"
  if {[string is double -strict $tsum(wns)] && [string is double -strict $tsum(whs)] && [string is double -strict $tsum(wpws)]} {
    if {$tsum(wns) >= 0.0 && $tsum(whs) >= 0.0 && $tsum(wpws) >= 0.0 &&
        $tsum(tns_fail) == 0 && $tsum(ths_fail) == 0 && $tsum(tpws_fail) == 0} {
      set timing_met "MET (All constraints satisfied)"
    } else {
      set timing_met "VIOLATED"
    }
  }

  set util_rpt      [report_utilization -return_string]
  set util_hier_rpt [report_utilization -hierarchical -hierarchical_depth 4 -return_string]

  set power_rpt     [report_power -return_string]
  set power_hier_rpt ""
  if {[catch {set power_hier_rpt [report_power -hierarchical -hierarchical_depth 3 -return_string]} pwr_hier_err]} {
    set power_hier_rpt "Note: `report_power -hierarchical -hierarchical_depth 3` is unavailable in this Vivado configuration ($pwr_hier_err).\nSee Section '3.1 By Hierarchy' inside the main report_power output above."
  }

  # ---- 4. Build dynamic output filename & consolidated report ----
  set rpt_prefix [expr {$top_mod ne "" ? $top_mod : "cordic_pipeline"}]
  if {$top_mod eq "cordic_baseline"} {
    set rpt_name [format "%s_W%d_F%d_AF%d_PI%d_IT%d_G%d.rpt" \
      $rpt_prefix $params(WIDTH) $params(FRAC) $params(ANG_FRAC) $params(PHI_INT) \
      $params(ITERATIONS) $params(GUARD)]
  } else {
    set rpt_name [format "%s_W%d_F%d_AF%d_PI%d_IT%d_PS%d_G%d.rpt" \
      $rpt_prefix $params(WIDTH) $params(FRAC) $params(ANG_FRAC) $params(PHI_INT) \
      $params(ITERATIONS) $params(PIPE_STEP) $params(GUARD)]
  }
  set rpt_path [file normalize [file join $out_dir $rpt_name]]

  set now_str [clock format [clock seconds] -format "%Y-%m-%d %H:%M:%S"]
  set viv_ver [version -short]
  set sep_major [string repeat "=" 100]
  set sep_minor [string repeat "-" 100]

  set out_lines {}
  lappend out_lines $sep_major
  lappend out_lines "CONSOLIDATED POST-IMPLEMENTATION REPORT : $rpt_prefix"
  lappend out_lines $sep_major
  lappend out_lines [format "Generated        : %s" $now_str]
  lappend out_lines [format "Vivado Version   : %s (%s)" $viv_ver $::tcl_platform(os)]
  lappend out_lines [format "Invocation Mode  : %s" $mode]
  lappend out_lines [format "Source Design    : %s" $target_path]
  lappend out_lines [format "Active Design    : %s" [current_design]]
  lappend out_lines [format "Top Module       : %s" $top_mod]
  lappend out_lines [format "Target Part      : %s" $part_name]
  lappend out_lines [format "Report File      : %s" $rpt_path]
  lappend out_lines ""

  # -- Section 1: Parameters --
  lappend out_lines $sep_major
  lappend out_lines "1. CORDIC PIPELINED PARAMETERS & DERIVED ARCHITECTURE"
  lappend out_lines $sep_major
  array set src_map $audit(sources)
  lappend out_lines [format "  %-14s  %-10s  %s" "Parameter" "Value" "Extraction Source"]
  lappend out_lines "  [string repeat "-" 70]"
  foreach k $::post_impl_rpt::param_order {
    if {![info exists params($k)]} { continue }
    set sinfo [expr {[info exists src_map($k)] ? $src_map($k) : "unknown"}]
    lappend out_lines [format "  %-14s  %-10s  %s" $k $params($k) $sinfo]
  }
  lappend out_lines ""
  lappend out_lines "  Derived Parameters:"
  lappend out_lines [format "    IN_W         = %-6d  (PHI_INT + ANG_FRAC + 1 -> signed Q%d.%d input angle)" \
    $params(IN_W) [expr {$params(PHI_INT) + 1}] $params(ANG_FRAC)]
  if {$top_mod eq "cordic_baseline"} {
    lappend out_lines [format "    STAGES       = %-6d  (ITERATIONS iterative cycles)" $params(STAGES)]
    lappend out_lines [format "    LATENCY      = %-6d  (ITERATIONS + 5 cycles)" $params(LATENCY)]
  } else {
    lappend out_lines [format "    STAGES       = %-6d  (ceil(ITERATIONS / PIPE_STEP))" $params(STAGES)]
    lappend out_lines [format "    LATENCY      = %-6d  (STAGES + 5 cycles)" $params(LATENCY)]
  }
  lappend out_lines [format "    XW / ZF / ZW = %d / %d / %d  (SHL = %d)" $params(XW) $params(ZF) $params(ZW) $params(SHL)]
  lappend out_lines ""
  lappend out_lines "  Parameter Extraction Audit:"
  lappend out_lines [format "    Synth Log Matched : %s" [expr {$audit(matched_log) ne "" ? $audit(matched_log) : "(none found)"}]]
  lappend out_lines [format "    sources_1 GENERIC : %s" [expr {[llength $audit(generics)] > 0 ? $audit(generics) : "(none)"}]]
  lappend out_lines [format "    Netlist Inspect   : %s" [expr {[llength $audit(netlist)] > 0 ? $audit(netlist) : "(unavailable)"}]]
  lappend out_lines [format "    RTL Sources       : %s" [expr {[llength $audit(rtl_files)] > 0 ? [join $audit(rtl_files) ", "] : "(none)"}]]
  if {[llength $audit(warnings)] > 0} {
    foreach w $audit(warnings) {
      lappend out_lines "    WARNING: $w"
    }
  }
  lappend out_lines ""

  # -- Section 2: Clocks --
  lappend out_lines $sep_major
  lappend out_lines "2. CLOCK CONSTRAINTS & REPORT_CLOCKS"
  lappend out_lines $sep_major
  if {[llength $clk_rows] > 0} {
    lappend out_lines [format "  %-18s  %10s  %12s  %-18s  %s" "Clock" "Period(ns)" "Freq(MHz)" "Waveform" "Sources"]
    lappend out_lines "  [string repeat "-" 80]"
    foreach row $clk_rows {
      lassign $row cname cper cfreq cwav csrc
      lappend out_lines [format "  %-18s  %10s  %12s  %-18s  %s" $cname $cper $cfreq $cwav $csrc]
    }
  } else {
    lappend out_lines "  (No clocks found via get_clocks)"
  }
  lappend out_lines ""
  lappend out_lines $sep_minor
  lappend out_lines "report_clocks -return_string"
  lappend out_lines $sep_minor
  lappend out_lines [string trimright $clocks_rpt]
  lappend out_lines ""

  # -- Section 3: Timing Summary & Worst Paths --
  lappend out_lines $sep_major
  lappend out_lines "3. POST-IMPLEMENTATION TIMING SUMMARY"
  lappend out_lines $sep_major
  lappend out_lines [format "  Timing Status     : %s" $timing_met]
  lappend out_lines [format "  Setup  (WNS/TNS)  : WNS = %s ns (exact: %s ns) | TNS = %s ns | Failing = %s / %s endpoints" \
    $tsum(wns) [expr {[string is double -strict $wns_exact] ? [format "%.6f" $wns_exact] : $wns_exact}] \
    $tsum(tns) $tsum(tns_fail) $tsum(tns_tot)]
  lappend out_lines [format "  Hold   (WHS/THS)  : WHS = %s ns (exact: %s ns) | THS = %s ns | Failing = %s / %s endpoints" \
    $tsum(whs) [expr {[string is double -strict $whs_exact] ? [format "%.6f" $whs_exact] : $whs_exact}] \
    $tsum(ths) $tsum(ths_fail) $tsum(ths_tot)]
  lappend out_lines [format "  Pulse  (WPWS/TPWS): WPWS = %s ns | TPWS = %s ns | Failing = %s / %s endpoints" \
    $tsum(wpws) $tsum(tpws) $tsum(tpws_fail) $tsum(tpws_tot)]
  lappend out_lines [format "  Estimated Fmax    : %s MHz  (Tmin = %s ns = period(%s) - WNS(%s) on clock '%s')" \
    $fmax_mhz $min_period_ns \
    [expr {$fmax_period ne "" ? $fmax_period : "NA"}] \
    [expr {$wns_for_fmax ne "" ? [format "%.6f" $wns_for_fmax] : "NA"}] \
    $fmax_clk]
  lappend out_lines ""
  lappend out_lines "  Worst Setup Paths (get_timing_paths -max_paths 5 -setup):"
  lappend out_lines [::post_impl_rpt::format_timing_paths $setup_paths "setup"]
  lappend out_lines ""
  lappend out_lines "  Worst Hold Paths (get_timing_paths -max_paths 5 -hold):"
  lappend out_lines [::post_impl_rpt::format_timing_paths $hold_paths "hold"]
  lappend out_lines ""
  if {$route_stat_rpt ne ""} {
    lappend out_lines $sep_minor
    lappend out_lines "report_route_status -return_string"
    lappend out_lines $sep_minor
    lappend out_lines [string trimright $route_stat_rpt]
    lappend out_lines ""
  }
  lappend out_lines $sep_minor
  lappend out_lines "report_timing_summary -delay_type min_max -report_unconstrained -check_timing_verbose -max_paths 10 -input_pins -routable_nets -return_string"
  lappend out_lines $sep_minor
  lappend out_lines [string trimright $timing_rpt]
  lappend out_lines ""

  # -- Section 4: Resource Utilization --
  lappend out_lines $sep_major
  lappend out_lines "4. DETAILED RESOURCE UTILIZATION"
  lappend out_lines $sep_major
  lappend out_lines [format "  %-28s  %10s  %10s  %10s" "Resource" "Used" "Available" "Util(%)"]
  lappend out_lines "  [string repeat "-" 66]"
  foreach {lbl pat} {
    "Slice LUTs"              "Slice LUTs"
    "  LUT as Logic"          "LUT as Logic"
    "  LUT as Memory"         "LUT as Memory"
    "    LUT as Shift Reg"    "LUT as Shift Register"
    "Slice Registers"         "Slice Registers"
    "  Register as Flip Flop" "Register as Flip Flop"
    "  Register as Latch"     "Register as Latch"
    "Slice"                   "Slice"
    "F7 Muxes"                "F7 Muxes"
    "F8 Muxes"                "F8 Muxes"
    "Block RAM Tile"          "Block RAM Tile"
    "DSPs"                    "DSPs"
    "Bonded IOB"              "Bonded IOB"
    "BUFGCTRL"                "BUFGCTRL"
  } {
    lassign [::post_impl_rpt::extract_util_row $util_rpt $pat] u a pct
    lappend out_lines [format "  %-28s  %10s  %10s  %10s" $lbl $u $a $pct]
  }
  set carry4_cnt [::post_impl_rpt::extract_prim_count $util_rpt "CARRY4"]
  lappend out_lines [format "  %-28s  %10s  %10s  %10s" "CARRY4 (Primitive)" $carry4_cnt "---" "---"]
  lappend out_lines ""
  lappend out_lines $sep_minor
  lappend out_lines "report_utilization -return_string"
  lappend out_lines $sep_minor
  lappend out_lines [string trimright $util_rpt]
  lappend out_lines ""
  lappend out_lines $sep_minor
  lappend out_lines "report_utilization -hierarchical -hierarchical_depth 4 -return_string"
  lappend out_lines $sep_minor
  lappend out_lines [string trimright $util_hier_rpt]
  lappend out_lines ""

  # -- Section 5: Power Resources --
  lappend out_lines $sep_major
  lappend out_lines "5. DETAILED POWER RESOURCES"
  lappend out_lines $sep_major
  foreach {plbl pkey} {
    "Total On-Chip Power (W)"  "Total On-Chip Power (W)"
    "Dynamic (W)"              "Dynamic (W)"
    "Device Static (W)"        "Device Static (W)"
    "Effective TJA (C/W)"      "Effective TJA (C/W)"
    "Junction Temperature (C)" "Junction Temperature (C)"
    "Confidence Level"         "Confidence Level"
  } {
    set pval [::post_impl_rpt::extract_power_metric $power_rpt $pkey]
    lappend out_lines [format "  %-26s : %s" $plbl $pval]
  }
  lappend out_lines ""
  lappend out_lines $sep_minor
  lappend out_lines "report_power -return_string"
  lappend out_lines $sep_minor
  lappend out_lines [string trimright $power_rpt]
  lappend out_lines ""
  lappend out_lines $sep_minor
  lappend out_lines "report_power -hierarchical -hierarchical_depth 3 -return_string"
  lappend out_lines $sep_minor
  lappend out_lines [string trimright $power_hier_rpt]
  lappend out_lines ""
  lappend out_lines $sep_major
  lappend out_lines "END OF POST-IMPLEMENTATION REPORT"
  lappend out_lines $sep_major

  set fh [open $rpt_path w]
  fconfigure $fh -encoding utf-8 -translation lf
  puts $fh [join $out_lines "\n"]
  close $fh

  puts "\[POST-IMPL-RPT\] Wrote report: $rpt_path"
  return $rpt_path
}

set ::post_impl_rpt::last_report [::post_impl_rpt::run]
return $::post_impl_rpt::last_report
