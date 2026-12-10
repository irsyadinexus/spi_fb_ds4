# SPI Controller — Fully Synthesizable 4-Wire Master/Slave

A fully synthesizable **4-wire SPI controller** implemented in SystemVerilog, configurable as
master or slave with runtime-programmable parameters and a memory-mapped register file for
host-CPU access.

## Features

- **Master / Slave mode** — runtime-selectable (`SPI_CFG.mode`); a single `spi_top` wrapper
  hosts the register file, the master core, and an internal slave core.
- **All 4 SPI modes** — CPOL/CPHA combinations (`SPI_CFG.cpol`, `SPI_CFG.cpha`)
- **Bit order** — MSB-first or LSB-first (`SPI_CFG.bit_order`)
- **Programmable SCLK frequency** — `sclk = clk / (2 × (clk_div + 1))`, master mode only
  (`SPI_CKDIV`)
- **Variable data width** — 1–16 bits per transfer when `DATA_WIDTH=16` (1–8 bits with the
  default `DATA_WIDTH=8`). `SPI_CFG.data_bits` stores **N−1**; the register file clamps it to
  `DATA_WIDTH-1` because the core's 4-bit bit counter wraps at 16.
- **4-wire interface** — `ss_n`, `sclk`, `mosi`, `miso`; full-duplex simultaneous TX/RX
- **Multi-drop support** — up to 8 chip-select outputs, selected by `SPI_CFG.ss_sel`
- **Daisy-chain mode** — `SPI_CFG.chain` makes a slave forward received data (its RX shift
  register) on MISO instead of its own TX data
- **Config shadowing** — configuration writes are staged in shadow registers and only become
  active while the SPI bus is idle (no mid-transfer glitches)
- **Interrupts & error flags** — done / rx-valid / error interrupts; timeout watchdog,
  mode-fault, and RX-overrun error status (W1C)
- **Metastability synchronizers** — 2-stage FF synchronizers on slave `ss_n`/`sclk`/`mosi` inputs

## Architecture

```
spi_top
├── u_regfile   — spi_regfile — memory-mapped host interface (registers, IRQ, error flags)
├── u_master    — spi_master  — SPI master (SCLK gen, SS control, TX/RX shift)
└── u_slave     — spi_slave   — internal SPI slave (external clk/SS, echo/loopback path)
```

- **spi_master** — generates SCLK with a programmable divider, asserts the selected `ss_n`
  during the transfer, drives `mosi` and samples `miso`. FSM:
  `IDLE → SETUP/SCLK_LOW → SCLK_HIGH → … → DONE`. Separate TX and RX shift registers with
  CPOL-independent edge handling.
- **spi_slave** — synchronizes external `ss_n`, `sclk`, `mosi`, drives `miso` only while
  selected (high-Z otherwise), registered MISO output for clean CPHA=1/chain timing. FSM:
  `IDLE → DATA → DONE`.
- **spi_top** — instantiates both cores and the register file, exposes split pad-facing ports
  (`*_i`, `*_o`, `*_oe`) for ASIC I/O, and implements shadow/active config registers. In master
  mode the internal slave is also selected (via `ss_n[cfg_ss_sel]`); setting `SPI_CFG[12]`
  (`loopback_en`) routes its MISO directly to the master for on-chip self-test.

### SPI Modes Reference

| Mode | CPOL | CPHA | SCLK Idle | Data Sample (Master) | Data Shift (Master) |
|------|------|------|-----------|---------------------|---------------------|
| 0    | 0    | 0    | Low       | Rising edge         | Falling edge        |
| 1    | 0    | 1    | Low       | Falling edge        | Rising edge         |
| 2    | 1    | 0    | High      | Falling edge        | Rising edge         |
| 3    | 1    | 1    | High      | Rising edge         | Falling edge        |

## Register Map

Word-aligned 32-bit registers, accessed over a synchronous single-cycle bus
(`reg_cs` + `reg_we`/`reg_addr`/`reg_wdata`; `reg_ack` + `reg_rdata`).

| Addr | Name    | Access   | Reset      | Description |
|------|---------|----------|------------|-------------|
| 0x00 | `SPI_CR` | R/W    | 0x00000000 | Control: bit0 = reserved, bit1 = soft_reset |
| 0x01 | `SPI_SR` | R      | (status)   | Status: bit0 = busy, bit1 = done, bit2 = tx_ready, bit3 = rx_valid, bit4 = reserved, bit5 = irq |
| 0x02 | `SPI_DR` | R/W    | 0x00000000 | Data: write = TX, read = RX (`[DATA_WIDTH-1:0]`) |
| 0x03 | `SPI_CKDIV` | R/W | 0x00000018 | Clock divider `[15:0]` (24 → ~1 MHz @ 50 MHz) |
| 0x04 | `SPI_CFG` | R/W    | 0x00000070 | Config: bit0 = mode (0=master,1=slave), bit1 = cpol, bit2 = cpha, bit3 = bit_order, [7:4] = data_bits (N−1), [10:8] = ss_sel, bit11 = chain_en, bit12 = loopback_en |
| 0x05 | `SPI_IER` | R/W    | 0x00000000 | Interrupt enable: bit0 = done, bit1 = rx_valid, bit2 = error |
| 0x06 | `SPI_ISR` | W1C    | 0x00000000 | Interrupt status: bit0 = done, bit1 = rx_valid, bit2 = error (write 1 to clear; bit2 is the OR of all `SPI_ER` bits) |
| 0x07 | `SPI_ER`  | W1C    | 0x00000000 | Error status: bit0 = timeout, bit1 = mode_fault, bit2 = rx_overrun |
| 0x08 | `SPI_TO`  | R/W    | 0x0000FFFF | Timeout threshold `[15:0]`; `0` disables the watchdog |

A master transfer starts when `SPI_DR` is written; `SPI_CR[0]` is reserved.

Error-detection behavior:

- **Timeout watchdog** — a 16-bit counter runs while `spi_busy` is high and reaches
  `SPI_TO` (default 65,535 cycles ≈ 1.3 ms @ 50 MHz). Writing `SPI_TO=0` disables it;
  software can raise it for slow dividers/long frames or lower it for faster fault
  detection. It flags the error but does **not** abort the transfer; software must
  recover explicitly.
- **Mode fault** — writing `SPI_CFG` while a transfer is in progress sets `mode_fault`
  (the shadow mechanism still defers the actual change until idle).
- **RX overrun** — a new rx-valid event arriving while the ISR `rx_valid` bit is still
  pending (not yet cleared with W1C) sets `rx_overrun`.

`cfg_data_bits` stores **N−1** and is clamped to `< DATA_WIDTH`; `cfg_ss_sel` is clamped to
`< NUM_SS` in hardware.

### Clock Divider Examples (50 MHz system clock, 8-bit transfers)

| SCLK Frequency | Divider (`SPI_CKDIV`) | Formula |
|----------------|----------------------|---------|
| 8.33 MHz       | 2                    | 50 MHz / (2 × 3) = 8.33 MHz |
| 5 MHz          | 4                    | 50 MHz / (2 × 5) = 5 MHz |
| 1 MHz          | 24                   | 50 MHz / (2 × 25) = 1 MHz |
| 100 kHz        | 249                  | 50 MHz / (2 × 250) = 100 kHz |

## Host Interface (Register Programming Flow)

### Master-mode transfer

1. Write `SPI_CFG` (mode=0 plus cpol/cpha/bit_order/data_bits) and `SPI_CKDIV`.
2. Poll `SPI_SR` until `tx_ready` (bit 2) is set.
3. Write `SPI_DR` with the byte to transmit — the write pulses `tx_valid`, which starts the
   master FSM (asserts `ss_n`, generates SCLK, shifts out TX / samples RX). In the
   verification environment the internal slave echoes the data back, so the received byte is
   available on the next `SPI_DR` read.
4. Poll `SPI_ISR` until the `done` bit (bit 0) is set, read `SPI_DR` for the RX byte, then
   clear `SPI_ISR` (W1C) and clear `SPI_ER` if error bits were set.

### Slave-mode operation

1. Write `SPI_CFG` with mode=1. The internal slave pre-loads TX data when `SPI_DR` is
   written (while `tx_ready` is high).
2. An external master drives the bus; on completion `rx_valid`/`done` events fire, `SPI_ISR`
   is updated, and `SPI_DR` returns the received byte.

### Interrupts

`irq` is the combinational OR of masked interrupt status: `(done & done_ie) |
(rx_valid & rx_valid_ie) | (error & err_ie)`. Clear the source `SPI_ISR`/`SPI_ER` bits
(W1C) to deassert `irq`.

## Simulation

### Requirements

- **Icarus Verilog 12+** (`iverilog`, `vvp`) — full test suite
- **Verilator 5+** — SV `--binary --timing` testbench run (`make veri-sim-sv`)
- **GTKWave** (optional) — waveform viewing

### Quick Start

```bash
# Run the full iverilog simulation
make sim

# Run the focused 16-bit regression (DATA_WIDTH=16)
make sim16

# Run the simulation with the gated timeout test enabled
make sim-timeout

# Run the Verilator SV binary-mode simulation
make veri-sim-sv        # (make veri-sim delegates here)

# Run the standard regression gate (sim + sim16 + veri-sim-sv + lint)
make check

# View iverilog waveforms with GTKWave
make waves

# Run lint check (Verilator --lint-only)
make lint

# Run a Yosys synthesis check
make synth

# Clean build artifacts
make clean
```

### Test Coverage

The SystemVerilog testbench (`tb/tb_spi.sv`) drives `spi_top` strictly through its register
file and validates against the loopback RX. Because the full sweep uses behavioral external
masters and `force`/`release`, some sections are gated per simulator:

| Test section                              | Iverilog | Verilator |
|-------------------------------------------|----------|-----------|
| Register file smoke / integrity           | ✔        | ✔         |
| IRQ generation + clearing                 | ✔        | ✔         |
| Error handling (mode fault, soft reset; timeout via `make sim-timeout`) | ✔ | ✔ |
| Multi-drop `ss_sel` + daisy-chain config fields | ✔   | ✔         |
| DUT internal slave mode (all 8 mode × bit-order combos × 1/2/4/8-bit widths, all-0s/all-1s/random patterns) | ✔ | ✔ |
| 16-bit focused regression (`tb/tb_spi16.sv`, widths 1/2/4/8/16, all modes/orders) | ✔ | — |
| Master protocol checker (samples MOSI on external-slave edges) | ✔ | — |
| Slave-mode DONE/ISR/IRQ path              | ✔        | ✔         |
| 8-bit master sweep @ 1 MHz and @ 100 kHz (4 modes × 2 orders) | ✔ | — |
| Variable-width master sweep (1/2/4-bit @ 1 MHz; mode0 @ 100 kHz) | ✔ | — |
| Standalone external-slave config tests    | ✔        | —         |
| Daisy-chain pin-level tests (two chained slaves) | ✔  | —         |

Every test reports `PASS`/`FAIL` counts; the run ends with a summary line
(`VERIFICATION PASSED -- 0 errors` or the error total) and a global watchdog aborts at
30 ms of simulated time.

### Waveform Inspection

After running `make sim`, inspect `tb_spi.vcd` with GTKWave:

```bash
gtkwave tb_spi.vcd -S add_tb_spi_signals.tcl
```

Hierarchy and key signals (preset already matches):

- `tb_spi.clk / rst_n / irq / reg_*` — testbench top: clock, reset, host bus
- `tb_spi.ss_n / sclk / mosi / miso` — SPI bus pins
- `tb_spi.u_spi_master.*` — DUT top: `mst_en`, active configuration, muxed signals
- `tb_spi.u_spi_master.u_master.state / bit_cnt / sr_tx / sr_rx / sclk` — master FSM
- `tb_spi.u_spi_master.u_slave.state / ss_n_q / sclk_q / sr_tx / sr_rx` — internal slave
- `tb_spi.u_spi_master.u_regfile.*_q` — register storage, `watchdog_cnt`
- `tb_spi.u_ext_slave.*`, `tb_spi.u_chain_slv1/2.*` — external/chain test slaves

## File Structure

```
├── Makefile                      # Build & simulation targets
├── README.md                     # This file
├── add_tb_spi_signals.tcl        # GTKWave signal preset (matches current hierarchy)
├── verification_report.html      # Self-contained HTML verification summary
├── rtl/
│   ├── spi_pkg.sv                # Parameters, typedefs, register-address constants
│   ├── spi_regfile.sv            # Memory-mapped register file (host CPU interface)
│   ├── spi_master.sv             # SPI master controller
│   ├── spi_slave.sv              # SPI slave controller
│   └── spi_top.sv                # Top-level integration (master + slave + regfile)
├── tb/
│   ├── tb_spi.sv                 # Comprehensive verification testbench
│   └── tb_spi16.sv               # Focused DATA_WIDTH=16 regression
├── verilator/
│   └── testbench.cpp             # Deprecated C++ TB stub (points to veri-sim-sv)
├── build/                        # iverilog artifacts (created by make)
├── obj_dir_sv/                   # Verilator SV binary artifacts (created by make)
└── tb_spi.vcd                    # iverilog waveform dump (created by make sim)
```

## Synthesis

All RTL uses standard synthesizable SystemVerilog:

- `always_ff @(posedge clk or negedge rst_n)` — synchronous registers with async reset
- `always_comb` — combinational logic
- No `initial` blocks, `force`/`release`, or hierarchical references in synthesizable code
- Range clamping for `cfg_data_bits` / `cfg_ss_sel` is synthesizable; simulation-only
  assertions guard the same condition in the cores
- Pullups on `mosi`/`miso` and `force`/`release` in the testbench are verification-only


## Deep Technical Analysis & Design Assessment

### Top-Level Architecture & Interconnect

```mermaid
graph TD
    subgraph Host_CPU [Host CPU Interface]
        REG_BUS["reg_cs, reg_we, reg_addr[4:0], reg_wdata[31:0]<br>reg_rdata[31:0], reg_ack, irq"]
    end

    subgraph spi_top ["spi_top (Top-Level Controller)"]
        RF["spi_regfile<br>(Register File & Error Logic)"]
        SHD["Shadow Config Registers<br>(Latching on cfg_wr)"]
        ACT["Active Config Registers<br>(Updated when idle)"]
        MST["spi_master<br>(SCLK Gen, FSM, TX/RX Shift)"]
        SLV["spi_slave<br>(2-FF Sync, Chain Support)"]
        MUX["Pin Multiplexer / Tri-State<br>(mst_en steered)"]
    end

    subgraph SPI_Bus [Physical 4-Wire SPI Bus]
        SS["ss_n[NUM_SS-1:0]"]
        SCLK["sclk"]
        MOSI["mosi"]
        MISO["miso"]
    end

    REG_BUS <--> RF
    RF --> SHD --> ACT
    ACT --> MST
    ACT --> SLV
    RF <--> MST
    RF <--> SLV
    MST <--> MUX
    SLV <--> MUX
    MUX <--> SPI_Bus
```

### Key Design Highlights & Strengths

1. **Glitch-Free Configuration Shadowing**:
   - The separation between shadow (`cfg_*_shd`) and active (`cfg_*_act`) registers prevents mid-transfer glitches.
   - If software modifies `SPI_CFG` while the SPI core is busy (`rf_spi_busy == 1`), the active parameters remain untouched, ensuring ongoing frame integrity.
   - Concurrently, the controller flags an error via `er_mode_fault_q` in `SPI_ER` (and triggers an interrupt if `ier_err_q` is enabled).

2. **Unified Core with Optional Self-Test Loopback**:
   - In master mode, `spi_top` routes the internal chip select (`ss_n_mst[cfg_ss_sel_act]`) and serial clock to the internal `spi_slave` instance.
   - Setting `SPI_CFG[12]` (`loopback_en`) routes the internal slave's MISO directly to the master. This provides on-chip self-test without external loopback wiring; when clear, the master reads the external MISO pad.

3. **Production-Grade Error Trapping & Safety**:
   - **Timeout Watchdog**: A 16-bit counter increments during active bus transfers (`spi_busy`) and raises `timeout` when it reaches `SPI_TO` (default 65,535 cycles $\approx$ 1.31 ms at 50 MHz; `0` disables). It flags but does not abort the transfer; software should reset or recover explicitly.
   - **Mode Fault Protection**: Traps conflicting configuration writes during transmission.
   - **RX Overrun**: Detects data corruption when a new frame is received before the host CPU reads previous contents from `SPI_DR`.
   - **W1C & Aggregated Interrupt**: Conforms to standard peripheral interrupt semantics with single-cycle Write-1-to-Clear.

4. **Robust Clocking & Metastability Immunity**:
   - Slave inputs (`ss_n`, `sclk`, `mosi`) pass through dual flip-flop synchronizers (`SYNC_STAGES = 2`), preventing metastability from asynchronous clock domains.
   - CPOL/CPHA transitions are evaluated relative to sampled synchronizer edges, ensuring clean operation across all four modes.
   - Slave MISO output is registered (`miso_reg`), providing setup/hold timing margin under high-speed operation.

5. **Multi-Drop & Daisy-Chain Cascading**:
   - Multi-drop supports up to 8 chip-select outputs (`NUM_SS = 8`) with hardware range clamping (`CFG_SS_SEL_MAX`).
   - Daisy-chain mode (`cfg_chain`) dynamically shifts out captured receive data (`sr_rx`) to MISO, enabling cascaded shift-register topologies across multiple peripheral devices.

### Verification Matrix & Benchmark Summary

| Test Domain | Simulators | Configurations & Transfers | Error Count | Coverage |
|:---|:---:|:---|:---:|:---:|
| **Register & Error Suite** | Icarus / Verilator | Smoke, W1C integrity, Mode Fault, Soft Reset, IRQ masking | **0** | 100% |
| **DUT Internal Slave Mode** | Icarus / Verilator | 768 transfers (4 modes × 2 bit orders × 4 widths × 3 patterns × 8 iter) | **0** | 100% |
| **Master Sweep (1 MHz & 100 kHz)** | Icarus Verilog | 46 configs × 24 bytes = 1,104 transfers | **0** | 100% |
| **16-bit Focused Regression** | Icarus Verilog | 240 transfers (4 modes × 2 orders × 5 widths × 6) | **0** | 100% |
| **Daisy Chain Pin Cascade** | Icarus Verilog | Serial dual-slave chain across all modes & 1/2/4/8-bit widths | **0** | 100% |
