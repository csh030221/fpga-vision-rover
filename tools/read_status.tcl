# Read the last auto-mode observation from RAM without writing any word.
# Park the machine before switching SW17 ON. Turning it OFF then reboots the CPU.
source [file join [file dirname [info script]] rv32_jtag.tcl]
if {[llength $quartus(args)] != 1} {error "Pass the exact firmware HEX loaded on the board"}
set words [read_image [lindex $quartus(args) 0]]
set marker [expr {0x41555431}]
set hits [lsearch -all -exact $words $marker]
if {[llength $words] != 4096 || [llength $hits] != 1} {error "Expected an integrated auto HEX with one diagnostic marker"}
set index [open_rv32]
set failure [catch {
    if {$rv32_address_bits != 12} {error "Expected the 16 KiB auto image"}
    set toggle [expr {([probe $index] >> 32) & 1}]
    set base [lindex $hits 0]
    if {[transfer $index 0 $base 0] != $marker} {error "HEX does not match board RAM"}
    set fields {}
    for {set offset 1} {$offset <= 11} {incr offset} {
        lappend fields [transfer $index 0 [expr {$base+$offset}] 0]
    }
    lassign $fields state fault id x y width height frame rx ry rw
    set stream [expr {[lindex $words [expr {$base+40}]] == 0x41564731 &&
                      [transfer $index 0 [expr {$base+40}] 0] == 0x41564731}]
    set states {idle search classify follow preview_done taught pickup patrol tag_registered route_return drop_turn_right restore_heading grip_creep drop_advance drop_back}
    set faults {none camera ambiguous class_vote target_lost too_close vertical_offset timeout frozen_frame unstable_teach model_not_ready insufficient_teach_votes route_limit teach_pickup_first}
    puts "Stage=[lindex $states $state] camera_fault=[lindex $faults $fault] tag_id=$id frame=$frame"
    puts "Tag box: X=$x Y=$y width=$width height=$height px"
    puts "Pickup reference: X=$rx Y=$ry width=$rw px (width=0: no reference displayed)"
    if {$state in {4 6 10 11 12 13 14} && [lindex $words [expr {$base+52}]] == 0x59504b31} {
        set py [transfer $index 0 [expr {$base+53}] 0]
        puts "Arrival median Y=$py px, grasp=[expr {$py > 120 ? {overhead} : {side}}]"
    }
    set batch_marker [expr {0x564f5445}]
    if {[lindex $words [expr {$base+12}]] == $batch_marker &&
        [transfer $index 0 [expr {$base+12}] 0] == $batch_marker} {
        set batch {}
        for {set offset 13} {$offset <= 17} {incr offset} {
            lappend batch [transfer $index 0 [expr {$base+$offset}] 0]
        }
        lassign $batch size samples left center right
        if {$state == 7 && $size && $stream} {
            set detected [transfer $index 0 [expr {$base+43}] 0]
            puts "Patrol: frames=$samples/$size detected=$detected"
        } elseif {$size} {
            puts "Tag votes: frames=$samples/$size left=$left center=$center right=$right"
        }
    }
    set turn_marker [expr {0x5455524e}]
    if {[lindex $words [expr {$base+18}]] == $turn_marker &&
        [transfer $index 0 [expr {$base+18}] 0] == $turn_marker} {
        set dx [transfer $index 0 [expr {$base+19}] 0]
        if {$dx >= 0x80000000} {set dx [expr {$dx - 0x100000000}]}
        set ms [transfer $index 0 [expr {$base+20}] 0]
        if {$stream} {
            puts "Tracking turn: mean_dx=$dx px, reference duration=$ms ms"
        } elseif {$ms} {puts "Last pivot command: median_dx=$dx px duration=$ms ms"}
    }
    set teach_marker [expr {0x54434831}]
    if {[lindex $words [expr {$base+21}]] == $teach_marker &&
        [transfer $index 0 [expr {$base+21}] 0] == $teach_marker} {
        set teach {}
        for {set offset 22} {$offset <= 25} {incr offset} {
            lappend teach [transfer $index 0 [expr {$base+$offset}] 0]
        }
        lassign $teach size samples valid required
        if {$size} {puts "Teach votes: frames=$samples/$size valid=$valid invalid=[expr {$samples-$valid}] required=$required"}
    }
    if {[lindex $words [expr {$base+26}]] == 0x43545232 &&
        [transfer $index 0 [expr {$base+26}] 0] == 0x43545232} {
        set control {}
        for {set offset 27} {$offset <= 30} {incr offset} {
            lappend control [transfer $index 0 [expr {$base+$offset}] 0]
        }
        lassign $control teach_attempt class_attempt angle reverse_starts
        set attempts 2
        if {[lindex $words [expr {$base+31}]] == 0x4e444731 &&
            [transfer $index 0 [expr {$base+31}] 0] == 0x4e444731} {
            set history {}
            for {set offset 32} {$offset <= 39} {incr offset} {
                lappend history [transfer $index 0 [expr {$base+$offset}] 0]
            }
            lassign $history replay seen_ms seen_frame seen_x seen_width nudges attempts last_nudge
            set motions {none left right forward reverse}
            puts "Last unique target: frame=$seen_frame time=$seen_ms ms X=$seen_x width=$seen_width px"
            if {$stream} {
                set stats {}
                for {set offset 41} {$offset <= 47} {incr offset} {
                    lappend stats [transfer $index 0 [expr {$base+$offset}] 0]
                }
                lassign $stats mean_x mean_w valid moving turn_power recover_ms recover_power
                puts "Last completed window mean: X=$mean_x width=$mean_w px"
                puts "Current window: valid=$valid, sampled while moving=$moving"
                puts "Recovery pulses: $nudges; last=[lindex $motions $last_nudge] requested=${recover_ms}ms output=$recover_power, reference turn output=$turn_power"
                if {[lindex $words [expr {$base+48}]] == 0x53434832 &&
                    [transfer $index 0 [expr {$base+48}] 0] == 0x53434832} {
                    set phases {none opposite forward_pending forward_issued original}
                    set phase [transfer $index 0 [expr {$base+49}] 0]
                    set misses [transfer $index 0 [expr {$base+50}] 0]
                    set stops [transfer $index 0 [expr {$base+51}] 0]
                    puts "Recovery phase: [lindex $phases $phase], empty opposite windows=$misses; in-motion goal stops=$stops"
                }
            } else {puts "Recovery pulses: $nudges; last=[lindex $motions $last_nudge] pending=[lindex $motions $replay]"}
        }
        if {$angle >= 0x80000000} {set angle [expr {$angle-0x100000000}]}
        if {$teach_attempt} {puts "Teach set: $teach_attempt/$attempts"}
        if {$class_attempt} {puts "Classification set: $class_attempt/$attempts"}
        if {$stream} {
            puts [format "Last tracking turn bearing error: %.2f deg; reverse starts=%d" [expr {$angle/100.0}] $reverse_starts]
        } else {puts [format "Last requested pivot: %.2f deg; reverse starts=%d" [expr {$angle/100.0}] $reverse_starts]}
    }
} detail]
end_insystem_source_probe
if {$failure} {error $detail}
