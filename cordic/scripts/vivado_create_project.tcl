# ==============================================================================
# vivado_create_project.tcl
# Create a Vivado project for one of: baseline | pipeline | top_wrap
#
# Usage:
#   vivado -mode batch -source cordic/scripts/vivado_create_project.tcl -tclargs <target>
#   or in an interactive/MCP Vivado Tcl session:
#     set argv [list <target>]; set argc 1
#     source <repo_root>/cordic/scripts/vivado_create_project.tcl
# ==============================================================================

if {![info exists argc] || $argc < 1} {
    error "Usage: vivado_create_project.tcl <baseline|pipeline|top_wrap>"
}

set target [string trim [lindex $argv 0]]
if {$target ni {baseline pipeline top_wrap}} {
    error "Invalid target '$target'. Expected one of: baseline, pipeline, top_wrap"
}

set script_dir [file normalize [file dirname [info script]]]
set repo_root  [file normalize [file join $script_dir .. ..]]
set rtl_dir    [file join $repo_root cordic rtl]
set xdc_dir    [file join $repo_root cordic xdc]
set proj_dir   [file join $repo_root runtime vivado $target]
set proj_name  "cordic_project"
set part_name  "xc7a100tcsg324-1"

puts "INFO: Creating Vivado project '$proj_name' for target '$target'"
puts "INFO: repo_root = $repo_root"
puts "INFO: proj_dir  = $proj_dir"

file mkdir $proj_dir
create_project -force $proj_name $proj_dir -part $part_name

set_property target_language Verilog [current_project]
set_property simulator_language Mixed [current_project]

# Common SystemVerilog RTL
set common_sv [lsort [glob -nocomplain [file join $rtl_dir common *.sv]]]
if {[llength $common_sv] == 0} {
    error "No common SystemVerilog files found under [file join $rtl_dir common]"
}

switch -exact -- $target {
    "baseline" {
        set rtl_files [concat $common_sv [list \
            [file join $rtl_dir baseline cordic_baseline.sv] \
        ]]
        set xdc_files [list [file join $xdc_dir cordic_core_ooc.xdc]]
        set top_mod   "cordic_baseline"
        set is_ooc    1
    }
    "pipeline" {
        set rtl_files [concat $common_sv [list \
            [file join $rtl_dir pipeline cordic_core_pipe.sv] \
            [file join $rtl_dir pipeline cordic_pipeline.sv] \
        ]]
        set xdc_files [list [file join $xdc_dir cordic_core_ooc.xdc]]
        set top_mod   "cordic_pipeline"
        set is_ooc    1
    }
    "top_wrap" {
        set rtl_files [concat $common_sv [list \
            [file join $rtl_dir pipeline cordic_core_pipe.sv] \
            [file join $rtl_dir pipeline cordic_pipeline.sv] \
            [file join $rtl_dir top cordic_top_nexys7.sv] \
        ]]
        set xdc_files [list [file join $xdc_dir nexys_a7_cordic.xdc]]
        set top_mod   "cordic_top_nexys7"
        set is_ooc    0
    }
}

foreach f $rtl_files {
    if {![file exists $f]} {
        error "Missing RTL file: $f"
    }
}
foreach f $xdc_files {
    if {![file exists $f]} {
        error "Missing XDC file: $f"
    }
}

add_files -fileset sources_1 -norecurse $rtl_files
add_files -fileset constrs_1 -norecurse $xdc_files

if {$target eq "top_wrap"} {
    create_ip -name axi_uartlite -vendor xilinx.com -library ip -module_name axi_uartlite_0
    set_property -dict [list \
        CONFIG.C_BAUDRATE {115200} \
        CONFIG.C_DATA_BITS {8} \
        CONFIG.PARITY {No_Parity} \
        CONFIG.C_S_AXI_ACLK_FREQ_HZ {100000000} \
    ] [get_ips axi_uartlite_0]
    generate_target all [get_ips axi_uartlite_0]
}

set_property top $top_mod [current_fileset]
update_compile_order -fileset sources_1

if {$is_ooc} {
    set_property -name {STEPS.SYNTH_DESIGN.ARGS.MORE OPTIONS} -value {-mode out_of_context} -objects [get_runs synth_1]
}

puts "INFO: Successfully created Vivado project '$proj_name' (top=$top_mod, ooc=$is_ooc) at $proj_dir"
