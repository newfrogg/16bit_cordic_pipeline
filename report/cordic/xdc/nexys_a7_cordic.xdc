## =============================================================================
## File Name     : nexys_a7_cordic.xdc
## Target Board  : Digilent Nexys A7-100T (Artix-7 XC7A100T-1CSG324C)
## Description   : Pin and 10ns clock constraints for Pure-UART CORDIC Top
## =============================================================================

## 1. System Clock Constraint (100 MHz, Period = 10.000 ns)
set_property -dict { PACKAGE_PIN E3    IOSTANDARD LVCMOS33 } [get_ports { clk_i }];
create_clock -add -name sys_clk_pin -period 10.000 -waveform {0.000 5.000} [get_ports { clk_i }];

## 2. Reset Button Constraint (Active-Low CPU_RESETN)
set_property -dict { PACKAGE_PIN C12   IOSTANDARD LVCMOS33 } [get_ports { rst_ni }];

## 3. USB-UART Interface (FTDI USB Bridge)
set_property -dict { PACKAGE_PIN C4    IOSTANDARD LVCMOS33 } [get_ports { uart_rx_i }];
set_property -dict { PACKAGE_PIN D4    IOSTANDARD LVCMOS33 } [get_ports { uart_tx_o }];

## 4. Onboard Status LEDs (3-bit Status Only: LD0, LD1, LD2)
set_property -dict { PACKAGE_PIN H17   IOSTANDARD LVCMOS33 } [get_ports { led_o[0] }];
set_property -dict { PACKAGE_PIN K15   IOSTANDARD LVCMOS33 } [get_ports { led_o[1] }];
set_property -dict { PACKAGE_PIN J13   IOSTANDARD LVCMOS33 } [get_ports { led_o[2] }];

## 5. Configuration Voltage Settings
set_property CFGBVS VCCO        [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]