set_property -dict { PACKAGE_PIN F4 IOSTANDARD LVCMOS33 PULLUP true } [get_ports PS2_CLK]
set_property -dict { PACKAGE_PIN B2 IOSTANDARD LVCMOS33 PULLUP true } [get_ports PS2_DATA]
set_false_path -from [get_ports {PS2_CLK PS2_DATA}]
