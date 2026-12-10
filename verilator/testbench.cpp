//==============================================================================
// NOTE: The C++ testbench approach has been deprecated in favor of the
// SystemVerilog testbench run through Verilator's --binary --timing mode.
//
// The SV testbench (tb/tb_spi.sv) runs on both iverilog and Verilator.
// Verilator runs the common functional subset; master sweeps and pin-level
// chain tests are iverilog-only. The 16-bit regression is tb/tb_spi16.sv.
//
// To run the Verilator test:
//   make veri-sim-sv
//
// The Makefile's 'veri-sim' target now delegates to 'veri-sim-sv'.
//==============================================================================

#include <cstdio>

int main() {
  printf("╔════════════════════════════════════════╗\n");
  printf("║  Use 'make veri-sim-sv' instead        ║\n");
  printf("║  The C++ testbench has been replaced    ║\n");
  printf("║  by the SV binary-mode testbench        ║\n");
  printf("║  and the focused 16-bit regression.    ║\n");
  printf("╚════════════════════════════════════════╝\n");
  return 0;
}
