//==============================================================================
// spi_top.sv
// Top-Level SPI Controller — Configurable as Master or Slave
//
// Features:
//   - Memory-mapped register file for host CPU access (interrupt-driven)
//   - Configurable as master or slave
//   - All 4 SPI modes (CPOL/CPHA), MSB/LSB first, variable data width
//   - Multi-drop bus: multiple chip-select outputs (NUM_SS), selected by
//     cfg_ss_sel field in SPI_CFG register
//   - Daisy chain: cfg_chain bit in SPI_CFG makes slave forward received
//     data (sr_rx) on MISO instead of own TX data (sr_tx)
//   - Configuration shadow registers with deferred activation
//   - Interrupt output (done, rx_valid, error)
//
// Register interface:
//   reg_cs/reg_we/reg_addr/reg_wdata/reg_rdata/reg_ack — synchronous
//   Single-cycle bus protocol (see spi_regfile.sv for register map)
//==============================================================================

`timescale 1ns / 1ps

import spi_pkg::*;

module spi_top #(
  parameter int CLK_FREQ   = 50_000_000,
  parameter int DATA_WIDTH = 8,
  parameter int NUM_SS     = 1      // Number of chip-select outputs (multi-drop)
) (
  input  logic        clk,
  input  logic        rst_n,

  // Register bus interface (host CPU access)
  input  logic        reg_cs,
  input  logic        reg_we,
  input  logic [4:0]  reg_addr,
  input  logic [31:0] reg_wdata,
  output logic [31:0] reg_rdata,
  output logic        reg_ack,
  output logic        irq,

  // SPI bus
  output logic [NUM_SS-1:0] ss_n,  // Multi-drop chip-select outputs
  output logic        sclk,
  inout  wire         mosi,
  inout  wire         miso
);

  // ===========================================================================
  // Internal signals from register file to core
  // ===========================================================================
  logic [DATA_WIDTH-1:0] rf_tx_data;
  logic        rf_tx_valid, rf_tx_ready;
  logic [DATA_WIDTH-1:0] rf_rx_data;
  logic        rf_rx_valid;
  logic        rf_spi_busy, rf_spi_done;
  logic        rf_cfg_wr;
  logic        rf_cfg_mode, rf_cfg_cpol, rf_cfg_cpha, rf_cfg_bit_order;
  logic [15:0] rf_cfg_clk_div;
  logic [3:0]  rf_cfg_data_bits;
  logic [2:0]  rf_cfg_ss_sel;
  logic        rf_cfg_chain;
  logic        rf_soft_reset;

  // ===========================================================================
  // Register file instantiation
  // ===========================================================================
  spi_regfile #(.DATA_WIDTH(DATA_WIDTH), .NUM_SS(NUM_SS)) u_regfile (
    .clk, .rst_n,
    .reg_cs, .reg_we, .reg_addr, .reg_wdata, .reg_rdata, .reg_ack, .irq,
    .tx_data        (rf_tx_data),
    .tx_valid       (rf_tx_valid),
    .tx_ready       (rf_tx_ready),
    .rx_data        (rf_rx_data),
    .rx_valid       (rf_rx_valid),
    .spi_busy       (rf_spi_busy),
    .spi_done       (rf_spi_done),
    .rx_ready       (),
    .cfg_wr         (rf_cfg_wr),
    .cfg_mode       (rf_cfg_mode),
    .cfg_cpol       (rf_cfg_cpol),
    .cfg_cpha       (rf_cfg_cpha),
    .cfg_bit_order  (rf_cfg_bit_order),
    .cfg_clk_div    (rf_cfg_clk_div),
    .cfg_data_bits  (rf_cfg_data_bits),
    .cfg_ss_sel     (rf_cfg_ss_sel),
    .cfg_chain      (rf_cfg_chain),
    .soft_reset     (rf_soft_reset)
  );

  // ===========================================================================
  // Configuration shadow registers — loaded on cfg_wr strobe from regfile
  // ===========================================================================
  logic        cfg_mode_shd, cfg_cpol_shd, cfg_cpha_shd, cfg_bit_order_shd;
  logic [15:0] cfg_clk_div_shd;
  logic [3:0]  cfg_data_bits_shd;
  logic [2:0]  cfg_ss_sel_shd;
  logic        cfg_chain_shd;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cfg_mode_shd      <= 1'b0;  // master
      cfg_cpol_shd      <= 1'b0;
      cfg_cpha_shd      <= 1'b0;
      cfg_bit_order_shd <= 1'b0;  // MSB-first
      cfg_clk_div_shd   <= 16'd0;
      cfg_data_bits_shd <= 4'd7;  // 8-bit transfers
      cfg_ss_sel_shd    <= 3'd0;  // SS0
      cfg_chain_shd     <= 1'b0;  // normal mode
    end else if (rf_cfg_wr) begin
      cfg_mode_shd      <= rf_cfg_mode;
      cfg_cpol_shd      <= rf_cfg_cpol;
      cfg_cpha_shd      <= rf_cfg_cpha;
      cfg_bit_order_shd <= rf_cfg_bit_order;
      cfg_clk_div_shd   <= rf_cfg_clk_div;
      cfg_data_bits_shd <= rf_cfg_data_bits;
      cfg_ss_sel_shd    <= rf_cfg_ss_sel;
      cfg_chain_shd     <= rf_cfg_chain;
    end
  end

  // ===========================================================================
  // Configuration active registers — update only when SPI bus is idle
  // ===========================================================================
  logic        cfg_mode_act, cfg_cpol_act, cfg_cpha_act, cfg_bit_order_act;
  logic [15:0] cfg_clk_div_act;
  logic [3:0]  cfg_data_bits_act;
  logic [2:0]  cfg_ss_sel_act;
  logic        cfg_chain_act;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cfg_mode_act      <= 1'b0;
      cfg_cpol_act      <= 1'b0;
      cfg_cpha_act      <= 1'b0;
      cfg_bit_order_act <= 1'b0;
      cfg_clk_div_act   <= 16'd0;
      cfg_data_bits_act <= 4'd7;
      cfg_ss_sel_act    <= 3'd0;
      cfg_chain_act     <= 1'b0;
    end else if (!rf_spi_busy) begin
      cfg_mode_act      <= cfg_mode_shd;
      cfg_cpol_act      <= cfg_cpol_shd;
      cfg_cpha_act      <= cfg_cpha_shd;
      cfg_bit_order_act <= cfg_bit_order_shd;
      cfg_clk_div_act   <= cfg_clk_div_shd;
      cfg_data_bits_act <= cfg_data_bits_shd;
      cfg_ss_sel_act    <= cfg_ss_sel_shd;
      cfg_chain_act     <= cfg_chain_shd;
    end
  end

  // ===========================================================================
  // Internal signals
  // ===========================================================================
  logic mosi_o_mst;
  logic sclk_mst;
  logic [NUM_SS-1:0] ss_n_mst;
  logic [DATA_WIDTH-1:0] mst_rx_data;
  logic mst_busy, mst_done;

  logic miso_o_slv;
  logic [DATA_WIDTH-1:0] slv_rx_data;
  logic slv_rx_valid, slv_tx_ready, slv_busy;
  logic ss_n_i_slv, sclk_i_slv, mosi_i_slv;
  logic mst_en;

  assign mst_en = (cfg_mode_act == 1'b0);

  // ===========================================================================
  // Bus connections — using active register values for glitch-free muxing
  // ===========================================================================
  wire mosi_bus, miso_bus;
  assign mosi_bus = mosi;
  assign miso_bus = miso;

  // MOSI: master drives in master mode, high-Z otherwise
  assign mosi = mst_en ? (mosi_o_mst) : 1'bz;

  // MISO: slave drives when slave mode and SS asserted, otherwise high-Z.
  // In master mode the master reads from the physical MISO pin (miso_bus).
  assign miso = (~mst_en) ? (miso_o_slv) : 1'bz;

  // SCLK: master drives output in master mode
  assign sclk      = mst_en ? sclk_mst : 1'bz;
  assign sclk_i_slv = mst_en ? sclk_mst : sclk;

  // SS_N: master drives output in master mode (multi-drop vector)
  // In slave mode, all bits are high-Z; slave uses ss_n[0] for its SS input.
  genvar g_ss;
  generate
    for (g_ss = 0; g_ss < NUM_SS; g_ss++) begin : gen_ss_out
      assign ss_n[g_ss] = mst_en ? ss_n_mst[g_ss] : 1'bz;
    end
  endgenerate

  // Internal slave SS input: in master mode, use the selected SS line;
  // in slave mode, use the external SS pin (ss_n[0]).
  assign ss_n_i_slv = mst_en ? ss_n_mst[cfg_ss_sel_act] : ss_n[0];

  // MOSI to slave (always from the physical bus)
  assign mosi_i_slv = mosi_bus;

  // MISO to master: always from the physical pin (no internal loopback)
  wire miso_to_mst;
  assign miso_to_mst = miso_bus;

  // ===========================================================================
  // SPI Master
  // ===========================================================================
  spi_master #(
    .DATA_WIDTH(DATA_WIDTH),
    .NUM_SS    (NUM_SS)
  ) u_master (
    .clk, .rst_n,
    .cfg_cpol        (cfg_cpol_act),
    .cfg_cpha        (cfg_cpha_act),
    .cfg_bit_order   (cfg_bit_order_act),
    .cfg_clk_div     (cfg_clk_div_act),
    .cfg_data_bits   (cfg_data_bits_act),
    .cfg_ss_sel      (cfg_ss_sel_act),
    .soft_reset      (rf_soft_reset),
    .spi_start       (rf_tx_valid & mst_en),  // start on TX data write
    .tx_data         (rf_tx_data),
    .rx_data         (mst_rx_data),
    .spi_busy        (mst_busy),
    .spi_done        (mst_done),
    .ss_n            (ss_n_mst),
    .sclk            (sclk_mst),
    .mosi            (mosi_o_mst),
    .miso            (miso_to_mst)
  );

  // ===========================================================================
  // SPI Slave
  // ===========================================================================
  spi_slave #(.DATA_WIDTH(DATA_WIDTH)) u_slave (
    .clk, .rst_n,
    .cfg_cpol        (cfg_cpol_act),
    .cfg_cpha        (cfg_cpha_act),
    .cfg_bit_order   (cfg_bit_order_act),
    .cfg_chain       (cfg_chain_act),
    .cfg_data_bits   (cfg_data_bits_act),
    .soft_reset      (rf_soft_reset),
    .tx_data         (rf_tx_data),
    .tx_valid        (rf_tx_valid),
    .tx_ready        (slv_tx_ready),
    .rx_data         (slv_rx_data),
    .rx_valid        (slv_rx_valid),
    .rx_ready        (1'b1),           // auto-acknowledge
    .spi_busy        (slv_busy),
    .ss_n            (ss_n_i_slv),
    .sclk            (sclk_i_slv),
    .mosi            (mosi_i_slv),
    .miso            (miso_o_slv)
  );

  // ===========================================================================
  // Output routing to register file
  // ===========================================================================
  assign rf_tx_ready = slv_tx_ready;
  assign rf_spi_busy = mst_en ? mst_busy : slv_busy;
  assign rf_spi_done = mst_en ? mst_done : slv_rx_valid;
  assign rf_rx_data  = mst_en ? mst_rx_data : slv_rx_data;
  assign rf_rx_valid = mst_en ? mst_done : slv_rx_valid;

endmodule : spi_top
