# sdf_eq_carry4 <in.sdf> <out.sdf>
#
# Diagnostic / conservative SDF post-processing for CARRY4 cells.
# In the Vivado SDF every CARRY4 output O[i] / CO[3] has one IOPATH per input (S, DI, CI) with DIFFERENT delays
# (for example O[3]: 251..642 ps in the slow corner), CO[0..2] have none. When two inputs of one CARRY4 change
# a short time apart, the longer-delay path can deliver a stale value after the shorter-delay path delivered the
# final one. Real silicon only follows the final inputs, STA only looks at the worst path.
# This script replaces every IOPATH that ends on the same CARRY4 output by the per-output MAXIMUM of rise/fall
# min:typ:max triplets, i.e. exactly the STA worst-case arc, so all paths to one output have the same delay and
# a later input change can never be overtaken by an earlier one. No delay value gets smaller than STA assumes.
proc sdf_eq_carry4 {inf outf} {
  set fi [open $inf r]
  set fo [open $outf.tmp w]
  set incell 0
  set buf {}
  set ncell 0
  while {[gets $fi line] >= 0} {
    if {!$incell} {
      if {[string match {*(CELLTYPE "CARRY4")*} $line]} {
        set incell 1
        set buf [list $line]
      } else {
        puts $fo $line
      }
      continue
    }
    if {$line eq ")"} {
      incr ncell
      array unset mx
      foreach l $buf {
        if {[regexp {^\s*\(IOPATH\s+(\S+)\s+(\S+)\s+\(\s*([-0-9.]+)\s*:\s*([-0-9.]+)\s*:\s*([-0-9.]+)\s*\)\s+\(\s*([-0-9.]+)\s*:\s*([-0-9.]+)\s*:\s*([-0-9.]+)\s*\)\)} $l -> i o a1 a2 a3 b1 b2 b3]} {
          set v [list $a1 $a2 $a3 $b1 $b2 $b3]
          if {![info exists mx($o)]} {
            set mx($o) $v
          } else {
            set n {}
            foreach x $mx($o) y $v { lappend n [expr {max($x, $y)}] }
            set mx($o) $n
          }
        }
      }
      foreach l $buf {
        if {[regexp {^(\s*)\(IOPATH\s+(\S+)\s+(\S+)\s+\(} $l -> ind i o] && [info exists mx($o)]} {
          lassign $mx($o) a1 a2 a3 b1 b2 b3
          puts $fo [format "%s(IOPATH %s %s (%.1f:%.1f:%.1f) (%.1f:%.1f:%.1f))" $ind $i $o $a1 $a2 $a3 $b1 $b2 $b3]
        } else {
          puts $fo $l
        }
      }
      puts $fo $line
      set incell 0
      set buf {}
    } else {
      lappend buf $line
    }
  }
  close $fi
  close $fo
  file rename -force $outf.tmp $outf
  return $ncell
}

