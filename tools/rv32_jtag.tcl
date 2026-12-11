load_package insystem_source_probe
proc read_image {path} {
    set f [open $path r]
    set text [read $f]
    close $f
    set words {}
    foreach line [split $text "\n"] {
        regsub {//.*$} $line {} line
        set line [string trim $line]
        if {$line eq ""} continue
        if {![regexp {^[[:xdigit:]]{8}$} $line]} {error "Expected one 8-digit word: $line"}
        scan $line %llx word
        lappend words $word
    }
    set n [llength $words]
    if {$n != 4096} {error "Expected 4096 words for the 16 KiB SoC"}
    return $words
}

proc probe {index} {
    set bits [read_probe_data -instance_index $index -value_in_hex]
    if {[scan $bits %llx value] != 1} {error "Invalid probe value: $bits"}
    if {!(($value >> 33) & 1)} {error "Set DE2 SW17 to ON and keep it ON through verification"}
    return $value
}

proc transfer {index write address word} {
    global toggle rv32_address_bits
    if {$address >= (1 << $rv32_address_bits)} {error "Image exceeds board RAM"}
    set toggle [expr {!$toggle}]
    set command [expr {(wide($toggle)<<($rv32_address_bits+33)) | (wide($write)<<($rv32_address_bits+32)) | (wide($address)<<32) | $word}]
    write_source_data -instance_index $index -value_in_hex -value [format %012llX $command]
    set deadline [expr {[clock milliseconds]+3000}]
    while {[clock milliseconds] < $deadline} {
        set value [probe $index]
        if {(($value >> 32) & 1) == $toggle} {return [expr {$value & 0xffffffff}]}
    }
    error "JTAG acknowledgement timeout at word $address"
}

proc open_rv32 {} {
    global rv32_address_bits
    set matches {}
    foreach hw [get_hardware_names] {
        foreach dev [get_device_names -hardware_name $hw] {
            if {[catch {get_insystem_source_probe_instance_info -hardware_name $hw -device_name $dev} instances]} continue
            foreach item $instances {
                lassign $item idx source_width probe_width name
                if {$name eq "RV32" && $source_width == 46 && $probe_width == 34} {lappend matches [list $hw $dev $idx $source_width]}
            }
        }
    }
    if {[llength $matches] != 1} {error "Expected one configured RV32 JTAG instance; found [llength $matches]"}
    lassign [lindex $matches 0] hw dev idx width
    set rv32_address_bits [expr {$width-34}]
    start_insystem_source_probe -hardware_name $hw -device_name $dev
    return $idx
}
