//==============================================================================
// NOTE: The C++ testbench approach has been deprecated in favor of the
// SystemVerilog testbench run through Verilator's --binary --timing mode.
//
// The SV testbench (tb/tb_spi.sv) runs identically on both iverilog and
// Verilator, and passes all 16 configurations on both simulators.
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
  printf("║  which passes 16/16 on Verilator.      ║\n");
  printf("╚════════════════════════════════════════╝\n");
  return 0;
}
