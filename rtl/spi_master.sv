//==============================================================================
// spi_master.sv
// SPI Bus Master Controller — Corrected implementation
//
// Architecture:
//   - Separate TX and RX shift registers (full-duplex)
//   - CPOL-independent edge detection (first toggle = leading edge)
//   - FSM: IDLE → SETUP/SCLK_LOW → SCLK_HIGH → ... → DONE
//==============================================================================

`timescale 1ns / 1ps

module spi_master #(
  parameter int DATA_WIDTH = 8,
  parameter int NUM_SS    = 1     // Number of chip-select outputs (multi-drop)
) (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        cfg_cpol,
  input  logic        cfg_cpha,
  input  logic        cfg_bit_order,
  input  logic [15:0] cfg_clk_div,
  input  logic [3:0]  cfg_data_bits,
  input  logic [2:0]  cfg_ss_sel,     // Selected slave for multi-drop
  input  logic        soft_reset,
  input  logic        spi_start,
  input  logic [DATA_WIDTH-1:0] tx_data,
  output logic [DATA_WIDTH-1:0] rx_data,
  output logic        spi_busy,
  output logic        spi_done,
  output logic [NUM_SS-1:0] ss_n,    // Multi-drop chip-select outputs
  output logic        sclk,
  output logic        mosi,
  input  logic        miso
);

  // ---------------------------------------------------------------------------
  // Assertion: cfg_data_bits must be less than DATA_WIDTH
  // Values >= DATA_WIDTH cause bit_cnt >= cfg_data_bits to never trigger
  // (4-bit bit_cnt wraps at 16, giving undefined behavior).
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
  // FSM
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {
    ST_IDLE, ST_SETUP, ST_SCLK_LOW, ST_SCLK_HIGH, ST_DONE
  } state_t;
  state_t state, next;

  // ---------------------------------------------------------------------------
  // Counters
  // ---------------------------------------------------------------------------
  logic [15:0] clk_div_cnt;
  logic [3:0]  bit_cnt;
  logic        sclk_toggle;

  // ---------------------------------------------------------------------------
  // Separate TX and RX shift registers
  // ---------------------------------------------------------------------------
  logic [DATA_WIDTH-1:0] sr_tx, sr_rx;

  // ---------------------------------------------------------------------------
  // FSM
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)           state <= ST_IDLE;
    else if (soft_reset)  state <= ST_IDLE;
    else                  state <= next;
  end

  always_comb begin
    next = state;
    case (state)
      ST_IDLE: begin
        if (spi_start) begin
          if (cfg_cpha) next = ST_SCLK_LOW;
          else          next = ST_SETUP;
        end
      end
      ST_SETUP:    next = ST_SCLK_LOW;
      ST_SCLK_LOW:  if (sclk_toggle) next = ST_SCLK_HIGH;
      ST_SCLK_HIGH: if (sclk_toggle) begin
            if (bit_cnt >= cfg_data_bits) next = ST_DONE;
            else                           next = ST_SCLK_LOW;
          end
      ST_DONE:     next = ST_IDLE;
      default:     next = ST_IDLE;
    endcase
  end

  // ---------------------------------------------------------------------------
  // SCLK generation
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sclk        <= 1'b0;
      clk_div_cnt <= '0;
      sclk_toggle <= 1'b0;
    end else if (soft_reset) begin
      sclk        <= 1'b0;
      clk_div_cnt <= '0;
      sclk_toggle <= 1'b0;
    end else begin
      sclk_toggle <= 1'b0;
      case (state)
        ST_IDLE, ST_SETUP: begin
          sclk        <= cfg_cpol;
          clk_div_cnt <= '0;
        end
        ST_SCLK_LOW, ST_SCLK_HIGH: begin
          if (clk_div_cnt >= cfg_clk_div) begin
            sclk        <= ~sclk;
            clk_div_cnt <= '0;
            sclk_toggle <= 1'b1;
          end else begin
            clk_div_cnt <= clk_div_cnt + 1'b1;
          end
        end
        ST_DONE: begin
          sclk        <= cfg_cpol;
          clk_div_cnt <= '0;
        end
        default: begin
          sclk        <= cfg_cpol;
          clk_div_cnt <= '0;
        end
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Bit counter: counts completed sclk cycles
  //   Increments on each trailing edge (ST_SCLK_HIGH → ST_SCLK_LOW transition)
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bit_cnt <= '0;
    end else if (soft_reset) begin
      bit_cnt <= '0;
    end else begin
      case (state)
        ST_IDLE:   bit_cnt <= '0;
        ST_SCLK_HIGH: if (sclk_toggle) bit_cnt <= bit_cnt + 1'b1;
        default:;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Edge detection: independent of CPOL
  //   First toggle (ST_SCLK_LOW→ST_SCLK_HIGH) = leading edge
  //   Second toggle (ST_SCLK_HIGH→ST_SCLK_LOW) = trailing edge
  // ---------------------------------------------------------------------------
  logic do_shift, do_sample;
  always_comb begin
    if (cfg_cpha) begin
      // CPHA=1: shift on leading edge, sample on trailing edge
      do_shift  = (state == ST_SCLK_LOW  && sclk_toggle);
      do_sample = (state == ST_SCLK_HIGH && sclk_toggle);
    end else begin
      // CPHA=0: sample on leading edge, shift on trailing edge
      do_sample = (state == ST_SCLK_LOW  && sclk_toggle);
      do_shift  = (state == ST_SCLK_HIGH && sclk_toggle);
    end
  end

  // ---------------------------------------------------------------------------
  // TX shift register: shifts data out to MOSI
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sr_tx <= '0;
    end else if (soft_reset) begin
      sr_tx <= '0;
    end else begin
      case (state)
        ST_IDLE: begin
          if (spi_start) sr_tx <= tx_data;
        end
        ST_SETUP: begin
          // Hold first bit for CPHA=0
        end
        ST_SCLK_LOW, ST_SCLK_HIGH: begin
          if (do_shift && !(cfg_cpha && bit_cnt == 0)) begin
            // Shift TX data out
            // For CPHA=1: skip shift on first leading edge so D7 is valid
            // for the entire first sclk cycle (sampled on trailing edge)
            if (cfg_bit_order) begin
              sr_tx <= {1'b0, sr_tx[DATA_WIDTH-1:1]};  // right shift (LSB first)
            end else begin
              sr_tx <= {sr_tx[DATA_WIDTH-2:0], 1'b0};  // left shift (MSB first)
            end
          end
        end
        default:;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // RX shift register: samples MISO
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sr_rx <= '0;
    end else if (soft_reset) begin
      sr_rx <= '0;
    end else if (state == ST_IDLE && spi_start) begin
      // Clear RX shift register at the start of each transfer
      // This prevents stale bits from accumulating across partial-width transfers
      sr_rx <= '0;
    end else if (do_sample) begin
      if (cfg_bit_order) begin
        // LSB-first: capture into MSB, shift right
        sr_rx <= {miso, sr_rx[DATA_WIDTH-1:1]};
      end else begin
        // MSB-first: capture into LSB, shift left
        sr_rx <= {sr_rx[DATA_WIDTH-2:0], miso};
      end
    end
  end

  // ---------------------------------------------------------------------------
  // MOSI output: drives from TX shift register
  // ---------------------------------------------------------------------------
  always_comb begin
    if (state == ST_IDLE) begin
      mosi = 1'b0;
    end else begin
      // Drive the bit being shifted out
      if (cfg_bit_order) mosi = sr_tx[0];
      else               mosi = sr_tx[DATA_WIDTH-1];
    end
  end

  // ---------------------------------------------------------------------------
  // SS_n: asserted during transfer (multi-drop: only selected slave goes low)
  // ---------------------------------------------------------------------------
  logic [NUM_SS-1:0] ss_n_int;
  genvar i;
  generate
    for (i = 0; i < NUM_SS; i++) begin : gen_ss
      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          ss_n_int[i] <= 1'b1;
        end else if (soft_reset) begin
          ss_n_int[i] <= 1'b1;
        end else begin
          case (state)
            ST_IDLE: ss_n_int[i] <= spi_start ? (cfg_ss_sel == i ? 1'b0 : 1'b1) : 1'b1;
            ST_SETUP, ST_SCLK_LOW, ST_SCLK_HIGH: ss_n_int[i] <= (cfg_ss_sel == i) ? 1'b0 : 1'b1;
            ST_DONE:  ss_n_int[i] <= 1'b1;
            default:  ss_n_int[i] <= 1'b1;
          endcase
        end
      end
    end
  endgenerate
  assign ss_n = ss_n_int;

  // ---------------------------------------------------------------------------
  // RX data output
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_data <= '0;
    end else if (soft_reset) begin
      rx_data <= '0;
    end else if (state == ST_DONE) begin
      rx_data <= sr_rx;
    end
  end

  // ---------------------------------------------------------------------------
  // Busy and Done
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      spi_busy <= 1'b0;
      spi_done <= 1'b0;
    end else if (soft_reset) begin
      spi_busy <= 1'b0;
      spi_done <= 1'b0;
    end else begin
      spi_done <= 1'b0;
      case (state)
        ST_IDLE: spi_busy <= spi_start;
        ST_DONE: begin spi_busy <= 1'b0; spi_done <= 1'b1; end
        default:; // busy stays asserted
      endcase
    end
  end

endmodule : spi_master
