## Colour build (build_scan.tcl ... color): what the live build needs on top of
## nexys_a7_scan.xdc, live_keyboard.xdc, live_display.xdc and mock_vga.xdc.
## Camera pins as in nexys_a7_camera.xdc / nexys_a7_ring.xdc (JA data, JB control).
## CHECK THE MODULE'S I/O VOLTAGE AND PULL-UPS FIRST (docs/ov7670-plan.md section 3).

## SW14: show photo colours, SW15: take photos in the next scan
set_property -dict { PACKAGE_PIN U11 IOSTANDARD LVCMOS33 } [get_ports { SW[14] }]
set_property -dict { PACKAGE_PIN V10 IOSTANDARD LVCMOS33 } [get_ports { SW[15] }]

## OV7670 pixel bus on Pmod JA (JA1-4, JA7-10 = D0..D7)
set_property -dict { PACKAGE_PIN C17 IOSTANDARD LVCMOS33 } [get_ports { CAM_D[0] }]
set_property -dict { PACKAGE_PIN D18 IOSTANDARD LVCMOS33 } [get_ports { CAM_D[1] }]
set_property -dict { PACKAGE_PIN E18 IOSTANDARD LVCMOS33 } [get_ports { CAM_D[2] }]
set_property -dict { PACKAGE_PIN G17 IOSTANDARD LVCMOS33 } [get_ports { CAM_D[3] }]
set_property -dict { PACKAGE_PIN D17 IOSTANDARD LVCMOS33 } [get_ports { CAM_D[4] }]
set_property -dict { PACKAGE_PIN E17 IOSTANDARD LVCMOS33 } [get_ports { CAM_D[5] }]
set_property -dict { PACKAGE_PIN F18 IOSTANDARD LVCMOS33 } [get_ports { CAM_D[6] }]
set_property -dict { PACKAGE_PIN G18 IOSTANDARD LVCMOS33 } [get_ports { CAM_D[7] }]

## OV7670 control on Pmod JB
set_property -dict { PACKAGE_PIN D14 IOSTANDARD LVCMOS33 } [get_ports { CAM_HREF }]
set_property -dict { PACKAGE_PIN F16 IOSTANDARD LVCMOS33 PULLUP true } [get_ports { CAM_SIOC }]
set_property -dict { PACKAGE_PIN G16 IOSTANDARD LVCMOS33 PULLUP true } [get_ports { CAM_SIOD }]
set_property -dict { PACKAGE_PIN H14 IOSTANDARD LVCMOS33 } [get_ports { CAM_VSYNC }]
set_property -dict { PACKAGE_PIN E16 IOSTANDARD LVCMOS33 } [get_ports { CAM_RESET }]
set_property -dict { PACKAGE_PIN F13 IOSTANDARD LVCMOS33 } [get_ports { CAM_XCLK }]
set_property -dict { PACKAGE_PIN G13 IOSTANDARD LVCMOS33 } [get_ports { CAM_PWDN }]
set_property -dict { PACKAGE_PIN H16 IOSTANDARD LVCMOS33 } [get_ports { CAM_PCLK }]

## PCLK (JB10, MRCC pin). 24 MHz upper bound; with the init table it is ~12.5 MHz.
create_clock -name cam_pclk -period 41.667 [get_ports { CAM_PCLK }]
## Placeholder delays, as in nexys_a7_camera.xdc.
set_input_delay -clock cam_pclk -max 15.0 [get_ports { CAM_D[*] CAM_HREF CAM_VSYNC }]
set_input_delay -clock cam_pclk -min 0.0  [get_ports { CAM_D[*] CAM_HREF CAM_VSYNC }]
## PCLK is unrelated to every other clock: photo_store crosses with toggles and a
## Gray-coded FIFO.
set_clock_groups -asynchronous -group [get_clocks cam_pclk]

set_false_path -from [get_ports { SW[14] SW[15] CAM_SIOD }]
set_false_path -to   [get_ports { CAM_XCLK CAM_RESET CAM_PWDN CAM_SIOC CAM_SIOD }]
