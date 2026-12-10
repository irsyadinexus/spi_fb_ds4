//==============================================================================
// spi_pkg.sv
// SPI Controller Package - Parameters, typedefs, and constants
//
// This package defines the parameters and types used by the SPI master and
// slave controllers for a fully synthesizable 4-wire SPI controller.
//==============================================================================

package spi_pkg;

  // ---------------------------------------------------------------------------
  // SPI Mode Encodings (CPOL, CPHA)
  // ---------------------------------------------------------------------------
  // Mode 0: CPOL=0, CPHA=0 — Clock idle low, sample on leading (rising) edge
  // Mode 1: CPOL=0, CPHA=1 — Clock idle low, sample on trailing (falling) edge
  // Mode 2: CPOL=1, CPHA=0 — Clock idle high, sample on leading (falling) edge
  // Mode 3: CPOL=1, CPHA=1 — Clock idle high, sample on trailing (rising) edge
  // ---------------------------------------------------------------------------

  // SPI mode configuration
  typedef struct packed {
    logic       cpol;         // Clock polarity: 0=idle low, 1=idle high
    logic       cpha;         // Clock phase: 0=leading edge sample, 1=trailing edge sample
    logic       bit_order;    // Bit order: 0=MSB first, 1=LSB first
    logic       mode;         // Mode: 0=master, 1=slave
    logic [15:0] clk_div;    // Clock divider for master mode
    logic [3:0] data_bits;   // Number of bits per transfer (1-16)
  } spi_config_t;

  // ---------------------------------------------------------------------------
  // Master FSM States
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {
    MST_IDLE      = 3'b000,
    MST_SETUP     = 3'b001,   // Assert SS, drive first data bit (CPHA=0)
    MST_CLK_LOW   = 3'b010,   // SCLK low phase
    MST_CLK_HIGH  = 3'b011,   // SCLK high phase
    MST_DONE      = 3'b100    // Transfer complete, deassert SS
  } master_state_t;

  // ---------------------------------------------------------------------------
  // Slave FSM States
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    SLV_IDLE      = 2'b00,
    SLV_TRANSFER  = 2'b01,
    SLV_DONE      = 2'b10
  } slave_state_t;

  // ---------------------------------------------------------------------------
  // SPI Protocol Constants
  // ---------------------------------------------------------------------------

  // Default data width
  parameter int DATA_WIDTH    = 8;

  // Maximum data width supported
  parameter int MAX_DATA_BITS = 16;

  // Default system clock frequency (50 MHz)
  parameter int DEFAULT_CLK_FREQ = 50_000_000;

  // Number of metastability synchronizer stages
  parameter int SYNC_STAGES = 2;

  // ---------------------------------------------------------------------------
  // Memory-Mapped Register File — Word-Aligned Addresses
  // ---------------------------------------------------------------------------
  // These constants define the register map for the host CPU interface.
  // Each register is 32 bits wide. Address is word-aligned (addr = byte_addr / 4).
  parameter int REG_ADDR_CR    = 0;  // Control:      bit0=start,     bit1=soft_reset
  parameter int REG_ADDR_SR    = 1;  // Status:       bit0=busy,      bit1=done,
                                     //               bit2=tx_ready,  bit3=rx_valid,
                                     //               bit4=rx_busy,   bit5=irq
  parameter int REG_ADDR_DR    = 2;  // Data:         write=TX,      read=RX
  parameter int REG_ADDR_CKDIV = 3;  // Clock Divider: lower 16 bits used
  parameter int REG_ADDR_CFG   = 4;  // Config:       bit0=mode,     bit1=cpol,
                                     //               bit2=cpha,     bit3=bit_order,
                                     //               [7:4]=data_bits,
                                     //               [10:8]=ss_sel, [11]=chain_en,
                                     //               [12]=loopback_en
  parameter int REG_ADDR_IER   = 5;  // Interrupt Enable: bit0=done_ie, bit1=rx_valid_ie
  parameter int REG_ADDR_ISR   = 6;  // Interrupt Status (W1C):  bit0=done_is,
                                     //               bit1=rx_valid_is
                                     //               bit2=err_is
  parameter int REG_ADDR_ER    = 7;  // Error Status (W1C):     bit0=timeout,
                                     //               bit1=mode_fault,
                                     //               bit2=rx_overrun

endpackage : spi_pkg
