//==============================================================================
// spi_regfile.sv
// Memory-Mapped Register File for SPI Controller — Host CPU Interface
//
// Register Map (word-aligned, 32-bit wide):
//   Address  Name    Access  Reset          Description
//   0x00     SPI_CR  R/W     0x00000000     Control (bit0=reserved, bit1=soft_reset)
//   0x01     SPI_SR  R       (status)       Status (bits: 0=busy,1=done,2=tx_ready,
//                                            3=rx_valid,4=reserved,5=irq)
//   0x02     SPI_DR  R/W     0x00000000     Data (write=TX, read=RX) [DATA_WIDTH-1:0]
//   0x03     SPI_CKDIV R/W   0x00000018     Clock divider [15:0] (reset=24 → ~1 MHz @ 50 MHz)
//   0x04     SPI_CFG R/W     0x00000070     Config: bit0=mode,1=cpol,2=cpha,
//                                            3=bit_order, [7:4]=data_bits (N-1),
//                                            [10:8]=ss_sel, 11=chain_en, 12=loopback_en
//   0x05     SPI_IER R/W     0x00000000     Interrupt enable: bit0=done,1=rx_valid,
//                                            2=error
//   0x06     SPI_ISR R/WC    0x00000000     Interrupt status: bit0=done,1=rx_valid,
//                                            2=error (OR of all ER bits)
//   0x07     SPI_ER  R/WC    0x00000000     Error status: bit0=timeout,1=mode_fault,
//                                            2=rx_overrun (W1C)
//   0x08     SPI_TO  R/W     0x0000FFFF     Timeout threshold [15:0];
//                                            0 disables the timeout
//
// Error detection features:
//   - Timeout watchdog: 16-bit counter runs while spi_busy is high and sets
//     TIMEOUT_ERR when it reaches SPI_TO (default 0xFFFF ≈ 1.3 ms at 50 MHz;
//     0 disables). It flags the error but does not abort the FSM; software must
//     reset/recover explicitly. Raise SPI_TO for slow dividers/long frames.
//   - Mode fault: writing SPI_CFG while spi_busy is high sets MODE_FAULT.
//     (The shadow registers still defer the actual config change until idle,
//     but the CPU is warned about the attempted mid-transfer write.)
//   - RX overrun: a new rx_valid event fires while the ISR rx_valid bit is
//     still pending (not yet cleared via W1C), setting RX_OVERRUN.
//
// Bus Protocol (synchronous, single-cycle):
//   1. Cycle 0: Assert reg_cs + reg_we/reg_addr/reg_wdata
//   2. Cycle 1: reg_ack = 1; for reads, reg_rdata is valid
//   3. Cycle 2: Deassert reg_cs
//
// IRQ: combinational OR of (ISR & IER) = (done & done_ie) | (rx_valid & rx_valid_ie)
//      | (error & err_ie)
//==============================================================================

`timescale 1ns / 1ps

import spi_pkg::REG_ADDR_CR;
import spi_pkg::REG_ADDR_SR;
import spi_pkg::REG_ADDR_DR;
import spi_pkg::REG_ADDR_CKDIV;
import spi_pkg::REG_ADDR_CFG;
import spi_pkg::REG_ADDR_IER;
import spi_pkg::REG_ADDR_ISR;
import spi_pkg::REG_ADDR_ER;
import spi_pkg::REG_ADDR_TO;

module spi_regfile #(
  parameter int DATA_WIDTH = 8,
  parameter int NUM_SS    = 1
) (
  input  logic        clk,
  input  logic        rst_n,

  // Host CPU bus interface
  input  logic        reg_cs,
  input  logic        reg_we,
  input  logic [4:0]  reg_addr,
  input  logic [31:0] reg_wdata,
  output logic [31:0] reg_rdata,
  output logic        reg_ack,
  output logic        irq,

  // SPI core interface — TX
  output logic [DATA_WIDTH-1:0] tx_data,
  output logic        tx_valid,
  input  logic        tx_ready,

  // SPI core interface — RX
  input  logic [DATA_WIDTH-1:0] rx_data,
  input  logic        rx_valid,

  // SPI core status
  input  logic        spi_busy,
  input  logic        spi_done,

  // Configuration outputs (drive spi_top shadow register inputs)
  output logic        cfg_wr,
  output logic        cfg_mode,
  output logic        cfg_cpol,
  output logic        cfg_cpha,
  output logic        cfg_bit_order,
  output logic [15:0] cfg_clk_div,
  output logic [3:0]  cfg_data_bits,
  output logic [2:0]  cfg_ss_sel,
  output logic        cfg_chain,
  output logic        cfg_loopback,

  // Soft reset pulse (for future use)
  output logic        soft_reset
);

  // ===========================================================================
  // Register address constants
  // ===========================================================================
  localparam logic [4:0] ADDR_CR    = REG_ADDR_CR;
  localparam logic [4:0] ADDR_SR    = REG_ADDR_SR;
  localparam logic [4:0] ADDR_DR    = REG_ADDR_DR;
  localparam logic [4:0] ADDR_CKDIV = REG_ADDR_CKDIV;
  localparam logic [4:0] ADDR_CFG   = REG_ADDR_CFG;
  localparam logic [4:0] ADDR_IER   = REG_ADDR_IER;
  localparam logic [4:0] ADDR_ISR   = REG_ADDR_ISR;
  localparam logic [4:0] ADDR_ER    = REG_ADDR_ER;
  localparam logic [4:0] ADDR_TO    = REG_ADDR_TO;

  // ===========================================================================
  // cfg_data_bits range limit
  //
  // The SPI core's 4-bit bit_cnt counter means cfg_data_bits must be < DATA_WIDTH
  // (otherwise last_bit detection fails and behavior is undefined). This is the
  // synthesizable clamp — the simulation-only assertion in spi_master/slave is a
  // secondary check.
  // ===========================================================================
  localparam logic [3:0] CFG_DATA_BITS_MAX = (DATA_WIDTH <= 16) ? DATA_WIDTH[3:0] - 4'd1 : 4'd15;

  // ===========================================================================
  // cfg_ss_sel range limit
  //
  // cfg_ss_sel selects which SS line to assert in master mode. Values
  // >= NUM_SS index past the generated ss_n array, causing no CS to fire.
  // Clamp to max valid index (NUM_SS-1, capped at 7 since field is 3 bits).
  // ===========================================================================
  localparam logic [2:0] CFG_SS_SEL_MAX = (NUM_SS >= 8) ? 3'd7 : NUM_SS[2:0] - 3'd1;

  // ===========================================================================
  // Writable register storage
  // ===========================================================================

  // SPI_CR (bits)
  logic        cr_soft_reset_q;

  // SPI_DR — stored TX data
  logic [DATA_WIDTH-1:0] dr_tx_data_q;

  // SPI_CKDIV
  logic [15:0] ckdiv_q;

  // SPI_TO — timeout threshold (0 disables)
  logic [15:0] to_q;

  // SPI_CFG (bits)
  logic        cfg_mode_q;
  logic        cfg_cpol_q;
  logic        cfg_cpha_q;
  logic        cfg_bit_order_q;
  logic [3:0]  cfg_data_bits_q;
  logic [2:0]  cfg_ss_sel_q;
  logic        cfg_chain_q;
  logic        cfg_loopback_q;

  // SPI_IER
  logic        ier_done_q;
  logic        ier_rx_valid_q;
  logic        ier_err_q;

  // SPI_ISR — interrupt status (sticky, write-1-to-clear)
  logic        isr_done_q;
  logic        isr_rx_valid_q;

  // SPI_ER — error status (sticky, write-1-to-clear)
  logic        er_timeout_q;
  logic        er_mode_fault_q;
  logic        er_rx_overrun_q;

  // ===========================================================================
  // Edge detection for interrupt/error events
  // ===========================================================================
  logic spi_done_prev, rx_valid_prev;
  logic done_evt, rx_valid_evt;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      spi_done_prev <= 1'b0;
      rx_valid_prev <= 1'b0;
    end else begin
      spi_done_prev <= spi_done;
      rx_valid_prev <= rx_valid;
    end
  end

  assign done_evt     =  spi_done & ~spi_done_prev;
  assign rx_valid_evt =  rx_valid & ~rx_valid_prev;

  // Combinational wires for error detection
  wire rx_overrun_evt;
  wire isr_err_q;

  // ===========================================================================
  // Error detection: Transfer timeout watchdog
  //
  // A 16-bit counter runs while spi_busy is high and fires timeout_ovf when
  // it reaches SPI_TO[15:0]. SPI_TO=0 disables the watchdog. The default
  // 0xFFFF gives the original ~1.3 ms timeout at 50 MHz; software can raise it
  // for slow dividers/long frames or lower it for fast fault detection.
  // ===========================================================================
  logic [15:0] watchdog_cnt;
  logic        timeout_ovf;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      watchdog_cnt <= '0;
      timeout_ovf  <= 1'b0;
    end else begin
      timeout_ovf <= 1'b0;
      if (!spi_busy || (to_q == 16'd0)) begin
        watchdog_cnt <= '0;
      end else if (watchdog_cnt >= to_q) begin
        watchdog_cnt <= '0;
        timeout_ovf  <= 1'b1;
      end else begin
        watchdog_cnt <= watchdog_cnt + 1'b1;
      end
    end
  end

  // ===========================================================================
  // Error detection: Mode fault
  //
  // The CPU wrote to SPI_CFG while a transfer was in progress. The shadow
  // register mechanism safely defers the config change, but the CPU should
  // be warned about the attempted mid-transfer write.
  // ===========================================================================
  logic mode_fault_evt;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      mode_fault_evt <= 1'b0;
    else
      mode_fault_evt <= (reg_cs && reg_we && reg_addr == ADDR_CFG && spi_busy);
  end

  // ===========================================================================
  // Error detection: RX overrun
  //
  // A new rx_valid event arrived while the previous rx_valid_is bit was still
  // pending (CPU hasn't read DR yet). The old RX data was silently overwritten.
  // ===========================================================================
  assign rx_overrun_evt = rx_valid_evt & isr_rx_valid_q;

  // ===========================================================================
  // Register writes
  // ===========================================================================
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cr_soft_reset_q    <= 1'b0;
      dr_tx_data_q       <= '0;
      ckdiv_q            <= 16'd24;  // ~1 MHz at 50 MHz system clock
      to_q               <= 16'hFFFF;// default watchdog threshold
      cfg_mode_q         <= 1'b0;    // master
      cfg_cpol_q         <= 1'b0;
      cfg_cpha_q         <= 1'b0;
      cfg_bit_order_q    <= 1'b0;    // MSB-first
      cfg_data_bits_q    <= CFG_DATA_BITS_MAX;  // clamps to max valid for DATA_WIDTH
      cfg_ss_sel_q       <= 3'd0;    // SS0 (first slave)
      cfg_chain_q        <= 1'b0;    // normal mode
      cfg_loopback_q     <= 1'b0;    // external MISO by default
      ier_done_q         <= 1'b0;
      ier_rx_valid_q     <= 1'b0;
      ier_err_q          <= 1'b0;
      isr_done_q         <= 1'b0;
      isr_rx_valid_q     <= 1'b0;
      er_timeout_q       <= 1'b0;
      er_mode_fault_q    <= 1'b0;
      er_rx_overrun_q    <= 1'b0;
    end else begin
      // Default: auto-clear the soft_reset bit after one cycle
      cr_soft_reset_q    <= 1'b0;

      // Interrupt status: set on events, W1C on writes
      if (done_evt)         isr_done_q     <= 1'b1;
      if (rx_valid_evt)     isr_rx_valid_q <= 1'b1;

      // Error status: set on error events, W1C on writes
      if (timeout_ovf)      er_timeout_q    <= 1'b1;
      if (mode_fault_evt)   er_mode_fault_q <= 1'b1;
      if (rx_overrun_evt)   er_rx_overrun_q <= 1'b1;

      // ISR err bit: OR of all error status bits (derived combinational below)

      // Register writes
      if (reg_cs && reg_we) begin
        unique case (reg_addr)
          ADDR_CR: begin
            // bit0 is reserved; a DR write starts a master transfer.
            cr_soft_reset_q    <= reg_wdata[1];
          end
          ADDR_DR: begin
            dr_tx_data_q <= reg_wdata[DATA_WIDTH-1:0];
          end
          ADDR_CKDIV: begin
            ckdiv_q <= reg_wdata[15:0];
          end
          ADDR_TO: begin
            to_q <= reg_wdata[15:0];
          end
          ADDR_CFG: begin
            cfg_mode_q      <= reg_wdata[0];
            cfg_cpol_q      <= reg_wdata[1];
            cfg_cpha_q      <= reg_wdata[2];
            cfg_bit_order_q <= reg_wdata[3];
            // Synthesizable range clamp: cfg_data_bits must be < DATA_WIDTH
            cfg_data_bits_q <= (reg_wdata[7:4] <= CFG_DATA_BITS_MAX) ? reg_wdata[7:4] : CFG_DATA_BITS_MAX;
            // Synthesizable range clamp: cfg_ss_sel must be < NUM_SS
            cfg_ss_sel_q    <= (reg_wdata[10:8] <= CFG_SS_SEL_MAX) ? reg_wdata[10:8] : CFG_SS_SEL_MAX;
            cfg_chain_q     <= reg_wdata[11];
            cfg_loopback_q  <= reg_wdata[12];
          end
          ADDR_IER: begin
            ier_done_q     <= reg_wdata[0];
            ier_rx_valid_q <= reg_wdata[1];
            ier_err_q      <= reg_wdata[2];
          end
          ADDR_ISR: begin
            if (reg_wdata[0]) isr_done_q     <= 1'b0;
            if (reg_wdata[1]) isr_rx_valid_q <= 1'b0;
            if (reg_wdata[2]) begin
              er_timeout_q    <= 1'b0;
              er_mode_fault_q <= 1'b0;
              er_rx_overrun_q <= 1'b0;
            end
          end
          ADDR_ER: begin
            if (reg_wdata[0]) er_timeout_q    <= 1'b0;
            if (reg_wdata[1]) er_mode_fault_q <= 1'b0;
            if (reg_wdata[2]) er_rx_overrun_q <= 1'b0;
          end
          default: ;
        endcase
      end
    end
  end

  // ---------------------------------------------------------------------------
  // ISR err bit: combinational OR of all active error flags
  // ---------------------------------------------------------------------------
  assign isr_err_q = er_timeout_q | er_mode_fault_q | er_rx_overrun_q;

  // ===========================================================================
  // Register reads
  // ===========================================================================
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      reg_ack   <= 1'b0;
      reg_rdata <= '0;
    end else begin
      reg_ack <= reg_cs;
      if (reg_cs && !reg_we) begin
        unique case (reg_addr)
          ADDR_CR:    reg_rdata <= {30'd0, cr_soft_reset_q, 1'b0};
          ADDR_SR:    reg_rdata <= {26'd0, irq, 1'b0, rx_valid, tx_ready, spi_done, spi_busy};
          ADDR_DR:    reg_rdata <= {{32-DATA_WIDTH{1'b0}}, rx_data};
          ADDR_CKDIV: reg_rdata <= {16'd0, ckdiv_q};
          ADDR_TO:    reg_rdata <= {16'd0, to_q};
          ADDR_CFG:   reg_rdata <= {19'd0, cfg_loopback_q, cfg_chain_q, cfg_ss_sel_q, cfg_data_bits_q, cfg_bit_order_q, cfg_cpha_q, cfg_cpol_q, cfg_mode_q};
          ADDR_IER:   reg_rdata <= {29'd0, ier_err_q, ier_rx_valid_q, ier_done_q};
          ADDR_ISR:   reg_rdata <= {29'd0, isr_err_q, isr_rx_valid_q, isr_done_q};
          ADDR_ER:    reg_rdata <= {29'd0, er_rx_overrun_q, er_mode_fault_q, er_timeout_q};
          default:    reg_rdata <= '0;
        endcase
      end else begin
        reg_rdata <= '0;
      end
    end
  end

  // ===========================================================================
  // Pulse generation: cfg_wr (1-cycle pulse when CFG or CKDIV is written)
  //
  // CKDIV is part of the shadowed configuration: without this strobe, writing
  // SPI_CKDIV would not update cfg_clk_div_shd in spi_top, and the active clock
  // divider would lag one configuration write behind.
  // ===========================================================================
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      cfg_wr <= 1'b0;
    else
      cfg_wr <= (reg_cs && reg_we &&
                 (reg_addr == ADDR_CFG || reg_addr == ADDR_CKDIV));
  end

  // ===========================================================================
  // Pulse generation: soft_reset (1-cycle pulse when CR bit 1 is set)
  // ===========================================================================
  assign soft_reset = cr_soft_reset_q;

  // ===========================================================================
  // TX data path: drive from internal storage, pulse tx_valid
  // ===========================================================================
  assign tx_data = dr_tx_data_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      tx_valid <= 1'b0;
    else if (reg_cs && reg_we && reg_addr == ADDR_DR)
      tx_valid <= 1'b1;
    else if (tx_valid && tx_ready)
      tx_valid <= 1'b0;
    else
      tx_valid <= 1'b0;  // self-clearing
  end

  // ===========================================================================
  // RX ready: always 1 (auto-acknowledge). Sticky ISR/ER bits capture events
  // for CPU polling so there's no need to hold rx_valid manually.
  // ===========================================================================

  // ===========================================================================
  // Configuration outputs: drive from stored register values
  // ===========================================================================
  assign cfg_mode      = cfg_mode_q;
  assign cfg_cpol      = cfg_cpol_q;
  assign cfg_cpha      = cfg_cpha_q;
  assign cfg_bit_order = cfg_bit_order_q;
  assign cfg_clk_div   = ckdiv_q;
  assign cfg_data_bits = cfg_data_bits_q;
  assign cfg_ss_sel    = cfg_ss_sel_q;
  assign cfg_chain     = cfg_chain_q;
  assign cfg_loopback  = cfg_loopback_q;

  // ===========================================================================
  // Interrupt output: OR of masked interrupt status bits
  // ===========================================================================
  assign irq = (isr_done_q    & ier_done_q)
             | (isr_rx_valid_q & ier_rx_valid_q)
             | (isr_err_q      & ier_err_q);

endmodule : spi_regfile
