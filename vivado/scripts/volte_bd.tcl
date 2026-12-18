# VOLTE block design for PYNQ-Z2:
#   PS7 (ARM + Jupyter) --GP0--> AXI-Lite: virtual motor, engine, latency GPIO, clear GPIO
#   virtual motor --m_axi--> HP0 (DDR waveform log / replay vectors)
#   virtual motor --AXIS state--> [Verilog latency monitor] --> engine
#   engine --AXIS decision--> [latency monitor] --> virtual motor   (direct wires, no ARM in the fast path)
create_bd_design "volte"

set ps [create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7 ps7]
set_property -dict [list \
  CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {100} \
  CONFIG.PCW_FPGA_FCLK0_ENABLE {1} \
  CONFIG.PCW_USE_S_AXI_HP0 {1} \
  CONFIG.PCW_USE_M_AXI_GP0 {1} \
  CONFIG.PCW_USE_FABRIC_INTERRUPT {1} \
  CONFIG.PCW_IRQ_F2P_INTR {1} \
] $ps
make_bd_intf_pins_external [get_bd_intf_pins ps7/DDR]
make_bd_intf_pins_external [get_bd_intf_pins ps7/FIXED_IO]
set_property name DDR [get_bd_intf_ports DDR_0]
set_property name FIXED_IO [get_bd_intf_ports FIXED_IO_0]

set rst [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset rst_100]
set vm  [create_bd_cell -type ip -vlnv xilinx.com:hls:volte_vmotor:1.0 volte_vmotor_0]
set eng [create_bd_cell -type ip -vlnv xilinx.com:hls:volte_engine_axis:1.0 volte_engine_0]
set mon [create_bd_cell -type module -reference volte_latmon latmon_0]

set glat [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio gpio_latency]
set_property -dict [list CONFIG.C_IS_DUAL {1} CONFIG.C_ALL_INPUTS {1} CONFIG.C_GPIO_WIDTH {32} \
                         CONFIG.C_ALL_INPUTS_2 {1} CONFIG.C_GPIO2_WIDTH {32}] $glat
set gclr [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio gpio_clear]
set_property -dict [list CONFIG.C_ALL_OUTPUTS {1} CONFIG.C_GPIO_WIDTH {1}] $gclr

set sc_ctl [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect sc_ctrl]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {4}] $sc_ctl
# fully registered AXI-Lite slices in front of the two HLS cores: the old worst path was
# SmartConnect -> engine control register (93 % routing), this cuts it in two
foreach rs {rs_vmotor rs_engine} {
  create_bd_cell -type ip -vlnv xilinx.com:ip:axi_register_slice $rs
}
set sc_mem [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect sc_mem]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] $sc_mem

# clocks / resets
set clk [get_bd_pins ps7/FCLK_CLK0]
connect_bd_net $clk [get_bd_pins ps7/M_AXI_GP0_ACLK] [get_bd_pins ps7/S_AXI_HP0_ACLK] \
  [get_bd_pins rst_100/slowest_sync_clk] [get_bd_pins volte_vmotor_0/ap_clk] [get_bd_pins volte_engine_0/ap_clk] \
  [get_bd_pins latmon_0/aclk] [get_bd_pins gpio_latency/s_axi_aclk] [get_bd_pins gpio_clear/s_axi_aclk] \
  [get_bd_pins sc_ctrl/aclk] [get_bd_pins sc_mem/aclk] [get_bd_pins rs_vmotor/aclk] [get_bd_pins rs_engine/aclk]
connect_bd_net [get_bd_pins ps7/FCLK_RESET0_N] [get_bd_pins rst_100/ext_reset_in]
connect_bd_net [get_bd_pins rst_100/peripheral_aresetn] [get_bd_pins volte_vmotor_0/ap_rst_n] \
  [get_bd_pins volte_engine_0/ap_rst_n] [get_bd_pins latmon_0/aresetn] [get_bd_pins gpio_latency/s_axi_aresetn] \
  [get_bd_pins gpio_clear/s_axi_aresetn] [get_bd_pins sc_ctrl/aresetn] [get_bd_pins sc_mem/aresetn] \
  [get_bd_pins rs_vmotor/aresetn] [get_bd_pins rs_engine/aresetn]

# control path (AXI-Lite)
connect_bd_intf_net [get_bd_intf_pins ps7/M_AXI_GP0] [get_bd_intf_pins sc_ctrl/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins sc_ctrl/M00_AXI] [get_bd_intf_pins rs_vmotor/S_AXI]
connect_bd_intf_net [get_bd_intf_pins rs_vmotor/M_AXI] [get_bd_intf_pins volte_vmotor_0/s_axi_ctrl]
connect_bd_intf_net [get_bd_intf_pins sc_ctrl/M01_AXI] [get_bd_intf_pins rs_engine/S_AXI]
connect_bd_intf_net [get_bd_intf_pins rs_engine/M_AXI] [get_bd_intf_pins volte_engine_0/s_axi_ctrl]
# AXI-Lite slices (set after connecting, so the values are not re-propagated)
foreach rs {rs_vmotor rs_engine} {
  set_property -dict [list CONFIG.PROTOCOL {AXI4LITE} CONFIG.MAX_BURST_LENGTH {1}] [get_bd_cells $rs]
}
connect_bd_intf_net [get_bd_intf_pins sc_ctrl/M02_AXI] [get_bd_intf_pins gpio_latency/S_AXI]
connect_bd_intf_net [get_bd_intf_pins sc_ctrl/M03_AXI] [get_bd_intf_pins gpio_clear/S_AXI]
# memory path
connect_bd_intf_net [get_bd_intf_pins volte_vmotor_0/m_axi_gmem] [get_bd_intf_pins sc_mem/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins sc_mem/M00_AXI] [get_bd_intf_pins ps7/S_AXI_HP0]
# fast path (direct wires through the Verilog latency monitor)
connect_bd_intf_net [get_bd_intf_pins volte_vmotor_0/st_out]  [get_bd_intf_pins latmon_0/s_axis_st]
connect_bd_intf_net [get_bd_intf_pins latmon_0/m_axis_st]     [get_bd_intf_pins volte_engine_0/st_in]
connect_bd_intf_net [get_bd_intf_pins volte_engine_0/dec_out] [get_bd_intf_pins latmon_0/s_axis_dec]
connect_bd_intf_net [get_bd_intf_pins latmon_0/m_axis_dec]    [get_bd_intf_pins volte_vmotor_0/dec_in]
# latency readout / clear
connect_bd_net [get_bd_pins latmon_0/lat_out]   [get_bd_pins gpio_latency/gpio_io_i]
connect_bd_net [get_bd_pins latmon_0/count_out] [get_bd_pins gpio_latency/gpio2_io_i]
connect_bd_net [get_bd_pins gpio_clear/gpio_io_o] [get_bd_pins latmon_0/clear]
# interrupt
connect_bd_net [get_bd_pins volte_vmotor_0/interrupt] [get_bd_pins ps7/IRQ_F2P]

# addresses
assign_bd_address -offset 0x40000000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps7/Data] [get_bd_addr_segs volte_vmotor_0/s_axi_ctrl/Reg] -force
assign_bd_address -offset 0x40010000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps7/Data] [get_bd_addr_segs volte_engine_0/s_axi_ctrl/Reg] -force
assign_bd_address -offset 0x41200000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps7/Data] [get_bd_addr_segs gpio_latency/S_AXI/Reg] -force
assign_bd_address -offset 0x41210000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps7/Data] [get_bd_addr_segs gpio_clear/S_AXI/Reg] -force
assign_bd_address -offset 0x00000000 -range 0x20000000 -target_address_space [get_bd_addr_spaces volte_vmotor_0/Data_m_axi_gmem] [get_bd_addr_segs ps7/S_AXI_HP0/HP0_DDR_LOWOCM] -force

validate_bd_design
save_bd_design
