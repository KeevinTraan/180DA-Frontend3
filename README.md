# 2-Wide Out-of-Order RISC-V Processor Frontend

**UCLA ECE 180DA/DW - Fall 2026**  
**Subsystem:** Frontend (RV32I + Zicsr, 2-Wide Superscalar)  
**Team Members:** Kevin Tran, Eric Luong  

This repository contains the SystemVerilog RTL, self-checking Verilator testbench, and build scripts for a 4-stage, 2-wide out-of-order (OoO) RISC-V processor frontend. The subsystem bridges a 1-cycle synchronous instruction memory (`imem_if`) and an out-of-order backend execution engine (`be_if`) with continuous 64-physical-register conservation and single-cycle misprediction recovery.

---

## Architecture Overview

The frontend is organized into four pipeline stages decoupled by two-entry elastic skid buffers and backed by a dual-lane branch prediction unit:

| Module | Role | Key Features |
| :--- | :--- | :--- |
| `frontend_top` | Top Wrapper | Connects all stages, broadcasts global `flush_c`, exposes `NUM_CHECKPOINTS = 4`, binds `imem_if` and `be_if`. |
| `frontend_bpu` | Branch Predictor | 2-port lookup, 32-entry direct-mapped BTB, 64-entry 2-bit GShare PHT (`pc[7:2] ^ ghr`), 6-bit speculative GHR with Lane 1 lookahead. |
| `frontend_fetch` | Stage 1 (Fetch) | 64-bit aligned 2-wide fetch, 1-cycle synchronous ROM alignment (`rom_*_q` / `issue_fetch_c`), Lane 1 fall-through masking on taken predictions. |
| `elastic_buffer` | Skid Buffers (x2) | 2-entry valid/ready decoupling queues between Fetch-Decode and Decode-Rename; synchronous 1-cycle clear on `flush_c`. |
| `frontend_decode` | Stage 2 (Decode) | Dual parallel combinational RV32I + Zicsr decoder, `x0` write protection, `fetch_error` precedence over `illegal`. |
| `frontend_rename` | Stage 3 (Rename) | 32-to-64 Register Alias Table (RAT), circular Free List, intra-bundle RAW/WAW bypass, 4-entry branch checkpoint table (`ckpt_valid_q[3:0]`). |
| `frontend_rob` | Stage 4 (ROB) | 16-entry circular Reorder Buffer, variable 0-2 wide partial dispatch, out-of-order completion, in-order retirement with `old_pdst` reclamation. |

---

## Dependencies & Tool Versions

- **Simulator:** Verilator (v5.x recommended)
- **Compiler:** C++17 (`g++`)
- **Build System:** GNU Make
- **Waveform Viewer (optional):** GTKWave

---

## How to Build & Run

Clone the repository and navigate into the project directory:

```bash
git clone [https://github.com/KeevinTraan/180DA-Frontend3.git](https://github.com/KeevinTraan/180DA-Frontend3.git)
cd 180DA-Frontend3
```

Compile and run the full self-checking verification suite in Verilator (WSL/Linux):

```bash
verilator --binary --timescale 1ns/1ps -j 0 --top-module tb_frontend \
  <path-to>/rv32_ooo_pkg.sv \
  <path-to>/instruction_memory_pkg.sv \
  <path-to>/frontend_internal_pkg.sv \
  <path-to>/instruction_memory_if.sv \
  <path-to>/frontend_backend_if.sv \
  <path-to>/elastic_buffer.sv \
  <path-to>/frontend_bpu.sv \
  <path-to>/frontend_fetch.sv \
  <path-to>/frontend_decode.sv \
  <path-to>/frontend_rename.sv \
  <path-to>/frontend_rob.sv \
  <path-to>/frontend_top.sv \
  <path-to>/tb_frontend.sv

./obj_dir/Vtb_frontend
```

### Generating and Viewing Waveforms (GTKWave)
To generate `tb_frontend.vcd`, add `--trace -DTRACE` to the build command above, re-run `./obj_dir/Vtb_frontend`, and open the trace in GTKWave:

```bash
gtkwave tb_frontend.vcd
```

To inspect the `IT-05` misprediction-recovery waveform shown in the report, zoom to **685 ns – 765 ns** and view:
- `pc_q[31:0]`
- `ckpt_valid_q[3:0]`
- `branch_resolve_valid`
- `branch_mispredict`
- `retire_valid`

### Expected Output

The regression runs all directed unit tests, integration corner cases, and the 5,000-cycle randomized stress suite while checking the continuous 64-physical-register conservation invariant (`INV-01`) on every clock edge. A passing run terminates with:

```text
FRONTEND PASS (0 errors)
```

---

## Verification Suite Summary

| Test ID | Description |
| :--- | :--- |
| `INV-01` | Continuous 64-physical-register conservation across RAT, Free List, and uncommitted ROB `old_pdst` entries. |
| `UT-01 / UT-04` | Dispatch stalls, partial dispatch shifting, circular ROB wrap-around (40 instructions), and out-of-order completion. |
| `UT-02` | GShare + BTB loop convergence and Lane 1 masking on predicted-taken Lane 0 branches. |
| `UT-03a / UT-03b` | Intra-bundle same-cycle RAW and WAW dependency forwarding and partial dispatch. |
| `UT-05` | Full RV32I + Zicsr decode sweep (48 valid encodings), `x0` protection, illegal sub-encodings, and `fetch_error` precedence. |
| `IT-05` | Out-of-order branch resolution with simultaneous ROB head retirement and misprediction recovery. |
| `IT-06` | 4-branch checkpoint saturation, stalling on a 5th branch, and full checkpoint wipe on oldest-branch mispredict. |
| `ST-01` | 5,000-cycle constrained-random stress test with mixed ops, stalls, OOO completions, and flushes. |

---

## Known Limitations & Future Work

- **Cross-Team Integration Pending:** `imem_if` and `be_if` have been verified standalone using behavioral stubs in `tb_frontend.sv`. Live end-to-end integration with the Backend, Memory, and Accelerator subsystems is scheduled for Winter Quarter Week 2, followed by FPGA synthesis and demonstration in Week 3.
- **Instruction Memory Latency:** Stage 1 (`frontend_fetch`) currently assumes a fixed 1-cycle synchronous ROM read latency (`rom_*_q` / `issue_fetch_c`). Integrating a variable-latency instruction cache will require a valid/stall response handshake.
- **ISA & Ordering Scope:** `FENCE` (`7'b0001111`, `funct3 == 3'b000`) is decoded as an ALU NOP; `ECALL`, `EBREAK`, `MRET`, `RV32M`, and `RVC` are currently unsupported and trap as `illegal`.
- **Future Enhancements:** Adding a Return Address Stack (RAS) for `JALR` returns, enlarging or making the BTB set-associative, widening ROB retirement to 2-wide, and evaluating FPGA LUT/FF utilization and $F_{\max}$ (tuning `NUM_CHECKPOINTS` if needed).

---

## Team Member Contributions

- **Kevin Tran:** `frontend_fetch` (Stage 1), `frontend_decode` (Stage 2), `frontend_bpu` (GShare, BTB, global flush logic), Verilator/WSL workflow, `UT-02`/`UT-05`/`IT-05` verification and GTKWave analysis.
- **Eric Luong:** `frontend_rename` (Stage 3), `frontend_rob` (Stage 4), `frontend_top` wrapper, `UT-01`/`UT-03a`/`UT-03b`/`UT-04`/`IT-06`/`ST-01` verification, and 64-PR conservation checking.
