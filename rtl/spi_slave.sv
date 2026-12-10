//==============================================================================
// spi_slave.sv
// SPI Bus Slave Controller — Simplified robust implementation
//
// Monitors SS_N and SCLK, shifts MOSI, drives MISO.
// Supports all 4 SPI modes (CPOL/CPHA) and configurable bit order.
//==============================================================================

`timescale 1ns / 1ps

import spi_pkg::SYNC_STAGES;

module spi_slave #(
  parameter int DATA_WIDTH = 8
) (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        cfg_cpol,
  input  logic        cfg_cpha,
  input  logic        cfg_bit_order,
  input  logic        cfg_chain,     // Daisy chain mode: forward rx data on MISO
  input  logic [3:0]  cfg_data_bits,
  input  logic        soft_reset,
  input  logic [DATA_WIDTH-1:0] tx_data,
  input  logic        tx_valid,
  output logic        tx_ready,
  output logic [DATA_WIDTH-1:0] rx_data,
  output logic        rx_valid,
  input  logic        rx_ready,
  output logic        spi_busy,
  input  logic        ss_n,
  input  logic        sclk,
  input  logic        mosi,
  output logic        miso,
  output logic        miso_oe
);

  // ---------------------------------------------------------------------------
  // Assertion: cfg_data_bits must be less than DATA_WIDTH
  // Values >= DATA_WIDTH cause last_bit to never trigger (4-bit bit_cnt
  // wraps at 16, giving undefined behavior).
  // ---------------------------------------------------------------------------
  `ifndef SYNTHESIS
    // Defer assertion until after NBAs settle (two clock edges)
    initial begin
      repeat (2) @(posedge clk);
      assert (int'(cfg_data_bits) < DATA_WIDTH) else
        $error("cfg_data_bits (%0d) must be < DATA_WIDTH (%0d)", cfg_data_bits, DATA_WIDTH);
    end
  `endif

  // ---------------------------------------------------------------------------
  // Synchronized inputs
  // ---------------------------------------------------------------------------
  logic [SYNC_STAGES:0] ss_n_sync, sclk_sync, mosi_sync;
  logic ss_n_q, sclk_q, mosi_q, sclk_prev;
  logic [3:0] bit_cnt;
  logic last_bit;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ss_n_sync  <= '1;
      sclk_sync  <= '0;
      mosi_sync  <= '0;
      sclk_prev  <= 1'b0;
    end else if (soft_reset) begin
      ss_n_sync  <= '1;
      sclk_sync  <= '0;
      mosi_sync  <= '0;
      sclk_prev  <= 1'b0;
    end else begin
      ss_n_sync  <= {ss_n_sync[SYNC_STAGES-1:0],  ss_n};
      sclk_sync  <= {sclk_sync[SYNC_STAGES-1:0],  sclk};
      mosi_sync  <= {mosi_sync[SYNC_STAGES-1:0],  mosi};
      sclk_prev  <= sclk_q;
    end
  end
  assign ss_n_q  = ss_n_sync[SYNC_STAGES];
  assign sclk_q  = sclk_sync[SYNC_STAGES];
  assign mosi_q  = mosi_sync[SYNC_STAGES];

  // ---------------------------------------------------------------------------
  // Edge detection
  // ---------------------------------------------------------------------------
  // sclk transitions are detected on the synchronized clock.
  // CPOL=0: rising=leading, falling=trailing
  // CPOL=1: falling=leading, rising=trailing
  logic leading_edge, trailing_edge;
  always_comb begin
    if (cfg_cpol) begin
      leading_edge  =  sclk_prev & ~sclk_q;  // falling
      trailing_edge = ~sclk_prev &  sclk_q;  // rising
    end else begin
      leading_edge  = ~sclk_prev &  sclk_q;  // rising
      trailing_edge =  sclk_prev & ~sclk_q;  // falling
    end
  end

  // ---------------------------------------------------------------------------
  // FSM
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] { ST_IDLE, ST_DATA, ST_DONE } state_t;
  state_t state, next;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)           state <= ST_IDLE;
    else if (soft_reset)  state <= ST_IDLE;
    else                  state <= next;
  end

  always_comb begin
    next = state;
    case (state)
      ST_IDLE: begin
        if (!ss_n_q && tx_ready) next = ST_DATA;
      end
      ST_DATA: begin
        if (ss_n_q) begin
          next = ST_IDLE;
        end else if (last_bit) begin
          // Determine which edge completes the transfer
          if (cfg_cpha) begin
            if (trailing_edge) next = ST_DONE;
          end else begin
            if (leading_edge)  next = ST_DONE;
          end
        end
      end
      ST_DONE: begin
        if (ss_n_q) next = ST_IDLE;
      end
      default: next = ST_IDLE;
    endcase
  end

  // ---------------------------------------------------------------------------
  // Bit counter
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bit_cnt <= '0;
    end else if (soft_reset) begin
      bit_cnt <= '0;
    end else begin
      if (state == ST_IDLE && !ss_n_q && tx_ready) begin
        bit_cnt <= '0;
      end else if (state == ST_DATA) begin
        if (cfg_cpha) begin
          if (trailing_edge) bit_cnt <= bit_cnt + 1'b1;
        end else begin
          if (leading_edge)  bit_cnt <= bit_cnt + 1'b1;
        end
      end
    end
  end

  assign last_bit = (bit_cnt >= cfg_data_bits);

  // ---------------------------------------------------------------------------
  // TX/RX shift registers
  // ---------------------------------------------------------------------------
  logic [DATA_WIDTH-1:0] sr_tx;
  logic [DATA_WIDTH-1:0] sr_rx;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sr_tx <= '0;
    end else if (soft_reset) begin
      sr_tx <= '0;
    end else begin
      if (tx_valid && tx_ready) begin
        sr_tx <= tx_data;
      end else if (state == ST_DATA) begin
        // CPHA=0: shift on trailing edge
        // CPHA=1: shift on leading edge
        if ((cfg_cpha && leading_edge) || (!cfg_cpha && trailing_edge)) begin
          if (cfg_bit_order) begin
            sr_tx <= {1'b0, sr_tx[DATA_WIDTH-1:1]}; // right shift (LSB first)
          end else begin
            sr_tx <= {sr_tx[DATA_WIDTH-2:0], 1'b0}; // left shift (MSB first)
          end
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // MISO registered output (for clean timing, especially CPHA=1)
  // In chain mode, forwards received data (sr_rx) instead of TX data (sr_tx).
  //
  // Note on bit positions: sr_rx shifts opposite from sr_tx:
  //   sr_tx (MSB-first): left shift {sr_tx[DATA_WIDTH-2:0], 1'b0}
  //     → output sr_tx[DATA_WIDTH-1] (MSB first)
  //   sr_rx (MSB-first): left shift {sr_rx[DATA_WIDTH-2:0], mosi_q}
  //     → newly captured bit at sr_rx[0]!
  //   So chain mode uses the REVERSED bit position.
  // ---------------------------------------------------------------------------
  logic miso_reg;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      miso_reg <= 1'b0;
    end else if (soft_reset) begin
      miso_reg <= 1'b0;
    end else if (state == ST_DATA) begin
      // Update MISO output on the edge BEFORE we shift
      // CPHA=0: data driven immediately on SS, then update on trailing edge
      // CPHA=1: data driven on leading edge (capture before shift)
      if (cfg_cpha) begin
        if (leading_edge) begin
          if (cfg_chain) begin
            // Chain: sr_rx left/right shift puts newest bit at opposite end
            miso_reg <= cfg_bit_order ? sr_rx[DATA_WIDTH-1] : sr_rx[0];
          end else begin
            miso_reg <= cfg_bit_order ? sr_tx[0] : sr_tx[DATA_WIDTH-1];
          end
        end
      end else begin
        if (trailing_edge) begin
          if (cfg_chain) begin
            miso_reg <= cfg_bit_order ? sr_rx[DATA_WIDTH-1] : sr_rx[0];
          end else begin
            miso_reg <= cfg_bit_order ? sr_tx[0] : sr_tx[DATA_WIDTH-1];
          end
        end
      end
    end
  end

  // MISO output: combinational mux
  // In chain mode, always use registered output for clean forwarding timing
  always_comb begin
    if (!ss_n_q) begin
      if (cfg_chain) begin
        // Daisy chain: forward received data via registered output
        // sr_rx captures MOSI on sample edges; miso_reg updates with
        // the captured bit on the subsequent shift edge for the next slave.
        miso = miso_reg;
      end else if (cfg_cpha) begin
        // CPHA=1: use registered output
        // Before first leading edge: miso_reg=0 (driven during first half-cycle)
        // After first leading edge: miso_reg=MSB
        miso = miso_reg;
      end else begin
        // CPHA=0: drive first bit immediately from shift register
        // (sr_tx was loaded with tx_data, so sr_tx[MSB/LSB] has first bit)
        miso = cfg_bit_order ? sr_tx[0] : sr_tx[DATA_WIDTH-1];
      end
    end else begin
      // Split-port design: output data is gated externally by miso_oe.
      miso = 1'b0;
    end
  end

  // ---------------------------------------------------------------------------
  // RX shift register (sr_rx is declared with sr_tx above)
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sr_rx <= '0;
    end else if (soft_reset) begin
      sr_rx <= '0;
    end else if (state == ST_IDLE && !ss_n_q && tx_ready) begin
      // Clear RX shift register at the start of each transfer
      // This prevents stale bits from accumulating across partial-width transfers
      sr_rx <= '0;
    end else if (state == ST_DATA) begin
      // CPHA=0: sample on leading edge
      // CPHA=1: sample on trailing edge
      if ((!cfg_cpha && leading_edge) || (cfg_cpha && trailing_edge)) begin
        if (cfg_bit_order) begin
          sr_rx <= {mosi_q, sr_rx[DATA_WIDTH-1:1]};  // LSB first: right shift
        end else begin
          sr_rx <= {sr_rx[DATA_WIDTH-2:0], mosi_q};  // MSB first: left shift
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // TX/RX handshake
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_ready <= 1'b0;
      rx_data  <= '0;
      rx_valid <= 1'b0;
    end else if (soft_reset) begin
      tx_ready <= 1'b0;
      rx_data  <= '0;
      rx_valid <= 1'b0;
    end else begin
      // tx_ready: can accept TX data when idle
      tx_ready <= (state == ST_IDLE);

      // rx_data/rx_valid: latch at end of transfer
      if (state == ST_DONE) begin
        rx_data  <= sr_rx;
        rx_valid <= 1'b1;
      end else if (rx_ready) begin
        rx_valid <= 1'b0;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Busy
  // ---------------------------------------------------------------------------
  assign spi_busy = (state == ST_DATA);

  // Split-port MISO output enable: drive only while selected (synchronized SS low).
  assign miso_oe = ~ss_n_q;

endmodule : spi_slave
