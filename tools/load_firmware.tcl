source [file join [file dirname [info script]] rv32_jtag.tcl]

proc program {index words} {
    global toggle rv32_address_bits
    if {[llength $words] > (1 << $rv32_address_bits)} {error "Install the matching 16 KiB SOF or POF before loading this HEX"}
    set toggle [expr {([probe $index] >> 32) & 1}]
    foreach write {1 0} {
        set address 0
        foreach word $words {
            set actual [transfer $index $write $address $word]
            if {$actual != $word} {error [format "Word %03X: expected %08X, read %08X" $address $word $actual]}
            incr address
        }
    }
}

if {[llength $quartus(args)] != 1} {error "Usage: quartus_stp -t tools/load_firmware.tcl build/firmware.hex"}
set words [read_image [lindex $quartus(args) 0]]
set idx [open_rv32]
set failed [catch {program $idx $words} detail]
end_insystem_source_probe
if {$failed} {error "$detail; keep SW17 ON and retry the complete image"}
puts "Verified all [llength $words] words. Set SW17 OFF to boot from address 0."
