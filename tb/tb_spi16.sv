//==============================================================================
// tb_spi16.sv
// Focused 16-bit regression for the SPI controller.
//
// Instantiates spi_top with DATA_WIDTH=16 and exercises all four SPI modes,
// both bit orders, and widths 1/2/4/8/16 through the register interface. The
// internal loopback path (SPI_CFG[12]) is used, so no external slave is needed.
//==============================================================================

`timescale 1ns / 1ps

import spi_pkg::*;

module tb_spi16();

  parameter CLK_PERIOD = 20;
  localparam int DATA_WIDTH = 16;
  localparam int NUM_SS     = 8;

  // ===========================================================================
  // Host register bus
  // ===========================================================================
  logic        clk;
  logic        rst_n;
  logic        reg_cs;
  logic        reg_we;
  logic [4:0]  reg_addr;
  logic [31:0] reg_wdata;
  logic [31:0] reg_rdata;
  logic        reg_ack;
  logic        irq;

  // ===========================================================================
  // SPI pads and split-port model
  // ===========================================================================
  tri1 [NUM_SS-1:0] ss_n;
  tri               sclk;
  wire              mosi;
  wire              miso;

  pullup(mosi);
  pullup(miso);

  logic [NUM_SS-1:0] ss_n_i, ss_n_o, ss_n_oe;
  logic              sclk_i, sclk_o, sclk_oe;
  logic              mosi_i, mosi_o, mosi_oe;
  logic              miso_i, miso_o, miso_oe;

  assign ss_n   = ss_n_oe ? ss_n_o : 'z;
  assign ss_n_i = ss_n;
  assign sclk   = sclk_oe ? sclk_o : 1'bz;
  assign sclk_i = sclk;
  assign mosi   = mosi_oe ? mosi_o : 1'bz;
  assign mosi_i = mosi;
  assign miso   = miso_oe ? miso_o : 1'bz;
  assign miso_i = miso;

  // ===========================================================================
  // DUT
  // ===========================================================================
  spi_top #(
    .DATA_WIDTH (DATA_WIDTH),
    .NUM_SS     (NUM_SS)
  ) dut (
    .clk, .rst_n,
    .reg_cs, .reg_we, .reg_addr, .reg_wdata, .reg_rdata, .reg_ack, .irq,
    .ss_n_i  (ss_n_i),
    .ss_n_o  (ss_n_o),
    .ss_n_oe (ss_n_oe),
    .sclk_i  (sclk_i),
    .sclk_o  (sclk_o),
    .sclk_oe (sclk_oe),
    .mosi_i  (mosi_i),
    .mosi_o  (mosi_o),
    .mosi_oe (mosi_oe),
    .miso_i  (miso_i),
    .miso_o  (miso_o),
    .miso_oe (miso_oe)
  );

  // ===========================================================================
  // Clock and timeout
  // ===========================================================================
  initial begin
    clk = 1'b0;
    forever #(CLK_PERIOD/2) clk = ~clk;
  end

  initial begin
    repeat (30_000) #1_000_000;
    $display("TIMEOUT: 16-bit testbench exceeded 30 ms");
    $finish;
  end

  // ===========================================================================
  // Helpers
  // ===========================================================================
  function automatic logic [15:0] exp_rx_val(
    input logic [15:0] tx,
    input logic [3:0]  data_bits,
    input logic        bit_order
  );
    logic [4:0] n;
    n = data_bits + 1'b1;
    if (bit_order) return tx << (16 - n);
    else           return tx >> (16 - n);
  endfunction

  function automatic logic [15:0] lfsr_next(input logic [15:0] s);
    logic [15:0] tmp;
    tmp = s;
    for (int i = 0; i < 16; i++)
      tmp = {tmp[14:0], tmp[15] ^ tmp[13] ^ tmp[12] ^ tmp[10]};
    return tmp;
  endfunction

  task wait_clks(input int n);
    repeat (n) @(posedge clk);
  endtask

  task cpu_write(input [4:0] addr, input [31:0] data);
    reg_cs    = 1'b1;
    reg_we    = 1'b1;
    reg_addr  = addr;
    reg_wdata = data;
    @(posedge clk);
    while (!reg_ack) @(posedge clk);
    reg_cs = 1'b0;
    reg_we = 1'b0;
    @(posedge clk);
  endtask

  task cpu_read(input [4:0] addr, output [31:0] data);
    reg_cs   = 1'b1;
    reg_we   = 1'b0;
    reg_addr = addr;
    @(posedge clk);
    while (!reg_ack) @(posedge clk);
    data = reg_rdata;
    reg_cs = 1'b0;
    @(posedge clk);
  endtask

  // ===========================================================================
  // Single loopback transfer
  // ===========================================================================
  task single_transfer(
    input  logic [15:0] tx,
    input  logic [3:0]  data_bits,
    input  logic        bit_order,
    output logic        ok
  );
    logic [31:0] rd;
    logic [15:0] exp;
    int timeout;

    ok = 1'b0;
    exp = exp_rx_val(tx, data_bits, bit_order);

    timeout = 100;
    cpu_read(REG_ADDR_SR, rd);
    while (!rd[2] && timeout > 0) begin
      @(posedge clk);
      cpu_read(REG_ADDR_SR, rd);
      timeout = timeout - 1;
    end
    if (timeout == 0) begin
      $display("  TIMEOUT waiting for tx_ready");
      return;
    end

    cpu_write(REG_ADDR_DR, {16'd0, tx});

    timeout = 200000;
    cpu_read(REG_ADDR_ISR, rd);
    while (!rd[0] && timeout > 0) begin
      @(posedge clk);
      cpu_read(REG_ADDR_ISR, rd);
      timeout = timeout - 1;
    end
    if (timeout == 0) begin
      $display("  TIMEOUT waiting for ISR done");
      return;
    end

    cpu_read(REG_ADDR_DR, rd);
    cpu_write(REG_ADDR_ISR, 32'h0000_0003);

    if (rd[15:0] == exp) begin
      ok = 1'b1;
    end else begin
      $display("  MISMATCH: rx=0x%04x exp=0x%04x N=%0d order=%b",
               rd[15:0], exp, data_bits + 1'b1, bit_order);
    end
  endtask

  // ===========================================================================
  // Run one configuration
  // ===========================================================================
  task run_config(
    input logic       cpol,
    input logic       cpha,
    input logic       bit_order,
    input logic [3:0] data_bits,
    input string      name,
    inout int         errors
  );
    logic [31:0] rd;
    logic [15:0] tx;
    logic        ok;
    int          k;
    logic [15:0] lfsr;

    $display("  [%s]", name);

    // mode=0, loopback=1, ss_sel=0, data_bits, bit_order, cpha, cpol
    cpu_write(REG_ADDR_CFG,
      {19'd0, 1'b1, 1'b0, 3'd0, data_bits, bit_order, cpha, cpol, 1'b0});
    cpu_write(REG_ADDR_CKDIV, 32'd24);
    wait_clks(5);

    // All-0s
    for (k = 0; k < 2; k++) begin
      single_transfer(16'h0000, data_bits, bit_order, ok);
      if (!ok) errors = errors + 1;
    end

    // All-1s
    for (k = 0; k < 2; k++) begin
      single_transfer(16'hFFFF, data_bits, bit_order, ok);
      if (!ok) errors = errors + 1;
    end

    // Random
    lfsr = 16'hACE1;
    for (k = 0; k < 2; k++) begin
      tx = lfsr_next(lfsr);
      lfsr = lfsr_next(lfsr);
      single_transfer(tx, data_bits, bit_order, ok);
      if (!ok) errors = errors + 1;
    end

    // Ensure the next config change is not missed
    wait_clks(5);
    cpu_read(REG_ADDR_CFG, rd);
    if (rd[12] != 1'b1) begin
      $display("  FAIL: loopback bit not set (CFG=0x%08x)", rd);
      errors = errors + 1;
    end
  endtask

  // ===========================================================================
  // Main
  // ===========================================================================
  initial begin
    int errors;
    logic [3:0] widths [5];

    widths[0] = 4'd0;   // 1 bit
    widths[1] = 4'd1;   // 2 bits
    widths[2] = 4'd3;   // 4 bits
    widths[3] = 4'd7;   // 8 bits
    widths[4] = 4'd15;  // 16 bits

    errors = 0;

    rst_n = 1'b0;
    reg_cs = 1'b0;
    reg_we = 1'b0;
    reg_addr = 5'h0;
    reg_wdata = 32'h0;
    wait_clks(10);
    rst_n = 1'b1;
    wait_clks(5);

    $display("==================================================================");
    $display("  SPI 16-bit Regression");
    $display("  4 modes x 2 bit orders x 5 widths x 6 transfers");
    $display("==================================================================");

    for (int m = 0; m < 4; m++) begin
      for (int o = 0; o < 2; o++) begin
        for (int w = 0; w < 5; w++) begin
          run_config(m[1], m[0], o[0], widths[w],
            $sformatf("Mode%0d_%s_%0db",
              m, o ? "LSB" : "MSB", widths[w] + 1),
            errors);
        end
      end
    end

    $display("\n==================================================================");
    if (errors == 0)
      $display("  16-BIT VERIFICATION PASSED -- 0 errors");
    else
      $display("  16-BIT VERIFICATION FAILED -- %0d errors", errors);
    $display("==================================================================");

    #5000;
    $finish;
  end

endmodule
