# Vortex v3.9 (Checkpoint 04)

Four-hart 2-wide in-order superscalar RV32IMAFDB_Zicsr_Zifencei_Zbc_Zicond SoC on Xilinx XC7A200T (`xc7a200tsbg484-1`).

- **Clock**: **88.889 MHz** CPU (`+0.054 ns` setup slack, `+0.049 ns` hold slack, `+3.000 ns` pulse-width slack, 0 failing endpoints, 0 unconstrained paths; Vivado `default explore`).
- **Utilization**: 85,576 LUTs (63.6%), 29,377 FFs (10.9%), 162 BRAM36 (44.4%), 52 DSP48E1 (7.0%).
- **Key improvements over Checkpoint 03 (82.474 MHz)**:
  - Memory-only `FENCE` executes in 1 cycle on our in-order blocking coherent MESI LSU (`cilksort` +44.0%, `nw` +48.8%; I/O fences and `FENCE.I` still flush dirty D-cache lines).
  - Pure-FF `fq_iss` issue shadow with pre-computed head+0..3 candidates (`eff_pop` 1-LUT select), pre-muxed `use_pc`/`use_imm` in D, and removed `!e2_stall`/`dc_req_ready` cross-loops.
  - Removed dead IDLE `arbitration_beat` preload in `atomic_snoop_bus.sv`.
  - Direct parallel left/right shifters in `vortex_alu`, 1-cycle staged speculative RAS push in `vortex_bpred`, pre-combined FF lookup qualifiers in `vortex_dcache`, and parallel 26+27-bit split incrementer in `vortex_fpu` `RND2`.
  - Added `-fipa-pta` to `flags.txt`.
- **Verification**: `make sim configs/vortex.toml` PASS (0 skipped), `random_test.py` 264/264 PASS across all 4 harts, standalone FPU 31,792/31,792 PASS, `bench.py sim` 8/8 exact CRC match vs Spike.
