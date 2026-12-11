create_clock -name clk50 -period 20.000 [get_ports {CLOCK_50}]
derive_clock_uncertainty
set_false_path -from [get_ports {KEY[0]}] -to [get_registers {*key_meta}]
set_false_path -from [get_ports {CAM_RX DXL_RX ZIG_RX}] -to [get_registers {*rx_meta}]
set_false_path -to [get_ports {DXL_TX DXL_TX_EN CAM_TX ZIG_TX LEDR[*]}]
set_false_path -from [get_ports {SW[17]}] -to [get_registers {*prog_meta}]
