#==============================================================================
# add_tb_spi_signals.tcl — GTKWave signal loading script for SPI testbench
#
# Usage:
#   gtkwave tb_spi.vcd -S add_tb_spi_signals.tcl
#
# Hierarchy (as dumped in tb_spi.vcd):
#   tb_spi                          — testbench module
#   tb_spi.u_spi_master             — DUT: spi_top (regfile + master + slave)
#   tb_spi.u_spi_master.u_regfile   — spi_regfile (host register map)
#   tb_spi.u_spi_master.u_master    — spi_master FSM
#   tb_spi.u_spi_master.u_slave     — spi_slave FSM
#   tb_spi.u_ext_slave              — standalone slave (external-master tests)
#   tb_spi.u_chain_slv1 / u_chain_slv2 — daisy-chain slaves
#==============================================================================

# ---------------------------------------------------------------------------
# Testbench top: clock, reset, host bus
# ---------------------------------------------------------------------------
gtkwave::addSignalsFromList "tb_spi.clk"
gtkwave::addSignalsFromList "tb_spi.rst_n"
gtkwave::addSignalsFromList "tb_spi.irq"
gtkwave::addSignalsFromList "tb_spi.reg_cs"
gtkwave::addSignalsFromList "tb_spi.reg_we"
gtkwave::addSignalsFromList "tb_spi.reg_addr"
gtkwave::addSignalsFromList "tb_spi.reg_wdata"
gtkwave::addSignalsFromList "tb_spi.reg_rdata"
gtkwave::addSignalsFromList "tb_spi.reg_ack"

# ---------------------------------------------------------------------------
# SPI bus pins
# ---------------------------------------------------------------------------
gtkwave::addSignalsFromList "tb_spi.ss_n"
gtkwave::addSignalsFromList "tb_spi.sclk"
gtkwave::addSignalsFromList "tb_spi.mosi"
gtkwave::addSignalsFromList "tb_spi.miso"

# ---------------------------------------------------------------------------
# DUT top (spi_top): mode select + active configuration
# ---------------------------------------------------------------------------
gtkwave::addSignalsFromList "tb_spi.u_spi_master.mst_en"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.cfg_mode_act"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.cfg_cpol_act"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.cfg_cpha_act"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.cfg_bit_order_act"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.cfg_clk_div_act"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.cfg_data_bits_act"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.cfg_ss_sel_act"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.cfg_chain_act"

# ---------------------------------------------------------------------------
# Master internals (u_master)
# ---------------------------------------------------------------------------
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.state"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.sclk"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.mosi"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.miso"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.ss_n"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.clk_div_cnt"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.sclk_toggle"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.bit_cnt"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.sr_tx"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.sr_rx"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.spi_busy"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_master.spi_done"

# ---------------------------------------------------------------------------
# Slave internals (u_slave)
# ---------------------------------------------------------------------------
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.state"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.ss_n_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.sclk_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.mosi_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.bit_cnt"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.sr_tx"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.sr_rx"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.miso_reg"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.tx_ready"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.rx_valid"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_slave.rx_data"

# ---------------------------------------------------------------------------
# Register file (u_regfile)
# ---------------------------------------------------------------------------
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.cr_start_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.cfg_mode_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.cfg_cpol_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.cfg_cpha_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.cfg_bit_order_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.cfg_data_bits_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.cfg_ss_sel_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.cfg_chain_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.ckdiv_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.isr_done_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.isr_rx_valid_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.er_timeout_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.er_mode_fault_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.er_rx_overrun_q"
gtkwave::addSignalsFromList "tb_spi.u_spi_master.u_regfile.watchdog_cnt"

# ---------------------------------------------------------------------------
# Standalone external slave (u_ext_slave) — slave-mode / daisy-chain tests
# ---------------------------------------------------------------------------
gtkwave::addSignalsFromList "tb_spi.u_ext_slave.state"
gtkwave::addSignalsFromList "tb_spi.u_ext_slave.ss_n_q"
gtkwave::addSignalsFromList "tb_spi.u_ext_slave.sclk_q"
gtkwave::addSignalsFromList "tb_spi.u_ext_slave.sr_tx"
gtkwave::addSignalsFromList "tb_spi.u_ext_slave.sr_rx"
gtkwave::addSignalsFromList "tb_spi.u_chain_slv1.state"
gtkwave::addSignalsFromList "tb_spi.u_chain_slv1.miso_reg"
gtkwave::addSignalsFromList "tb_spi.u_chain_slv2.state"
gtkwave::addSignalsFromList "tb_spi.u_chain_slv2.miso_reg"

# ---------------------------------------------------------------------------
# External master / chain stimulus (testbench-generated SPI activity)
# ---------------------------------------------------------------------------
gtkwave::addSignalsFromList "tb_spi.ext_ss_n"
gtkwave::addSignalsFromList "tb_spi.ext_sclk"
gtkwave::addSignalsFromList "tb_spi.ext_mosi"
gtkwave::addSignalsFromList "tb_spi.ext_miso"
gtkwave::addSignalsFromList "tb_spi.chain_ss_n"
gtkwave::addSignalsFromList "tb_spi.chain_sclk"
gtkwave::addSignalsFromList "tb_spi.chain_mosi"
gtkwave::addSignalsFromList "tb_spi.chain_slv1_miso"
gtkwave::addSignalsFromList "tb_spi.chain_slv2_miso"

# Zoom to fit (command name differs across GTKWave versions:
# classic builds expose ::gtkwave::zoomFull, newer builds only the menu-path form)
if {[llength [info commands ::gtkwave::zoomFull]] > 0} {
    ::gtkwave::zoomFull
} elseif {[llength [info commands ::gtkwave::/Time/Zoom/Zoom_Full]] > 0} {
    ::gtkwave::/Time/Zoom/Zoom_Full
}
