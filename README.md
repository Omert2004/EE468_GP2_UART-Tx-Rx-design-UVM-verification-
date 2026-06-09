# EE468_GP2_UART-Tx-Rx-design-UVM-verification-
# Custom 17-Bit UART with Real-Time 2D Parity Error Correction

## Overview

This repository contains the complete RTL implementation and Universal Verification Methodology (UVM) verification suite for an FSM-driven 17-Bit UART Core featuring an integrated 2D Parity Matrix Error Correction (SEC) engine.

The system calculates, tracks, isolates, and repairs single-bit transmission glitches dynamically within hardware gates. It is fully implemented in Verilog-2001, adhering strictly to decentralized sequential-combinational logic block separations and synchronous register delay assignments.

---

## Protocol Structure & Frame Layer

Operating at a fixed **921,600 Baud Rate** derived from a **10 MHz** master hardware clock, the peripheral relies on a customized 17-bit transmission packet format:

- **1 Start Bit (B):** Driven actively low (`1'b0`) to break line-idle status and wake the receiver.
- **9 Data Bits (D[8:0]):** Derived by zero-padding the standard 8-bit input byte (`dataFrame[7:0]`) at the most significant bit index (`D8 = 1'b0`) to fit a structured `3 × 3` information matrix.
- **6 Odd Parity Bits (P[5:0]):** Dedicated verification elements computed across rows and columns.
- **1 Stop Bit (E):** Driven actively high (`1'b1`) to flag packet completion and return the serial wire to a clean line-idle baseline.

### 17-Bit Custom Serial Packet Format

```text
 ├──────┬─────────────────────────────────────────┬───────────────────────────┬──────┤
 │  B   │ D0  D1  D2  D3  D4  D5  D6  D7  D8 (0)  │ P0  P1  P2  P3  P4  P5    │  E   │
 └──────┴─────────────────────────────────────────┴───────────────────────────┴──────┘

 Start Bit                 9 Data Bits                   6 Odd Parity Bits       Stop Bit
```

---

## 2D Matrix Parity Mathematics

To perform Single-Bit Error Correction (SEC) in single-cycle combinational paths without incurring the hardware area, routing congestion, and logic depth overhead of a traditional Hamming decoder block, data payload elements are arranged within a logical coordinate array:

```text
 D0  D1  D2  ->  P0 (Row 0 Parity Check)
 D3  D4  D5  ->  P1 (Row 1 Parity Check)
 D6  D7  D8  ->  P2 (Row 2 Parity Check)

  |   |   |
  v   v   v

 P3  P4  P5
```

The six tracking parameters are generated and cross-referenced using strict Odd-Parity reductions mapped across structural XNOR logic.

### Row Parity Equations

```text
P0 = ~(D0 ^ D1 ^ D2)
P1 = ~(D3 ^ D4 ^ D5)
P2 = ~(D6 ^ D7 ^ D8)
```

### Column Parity Equations

```text
P3 = ~(D0 ^ D3 ^ D6)
P4 = ~(D1 ^ D4 ^ D7)
P5 = ~(D2 ^ D5 ^ D8)
```

---

## RTL Microarchitecture Strategy

Both core entities strictly adhere to a **Two-Always-Block Design Pattern**, separating sequential logic from combinational logic to ensure deterministic synthesis behavior and avoid feedback loops.

---

### 1. Transmitter (`UARTwECtx`)

The transmitter uses a fractional baud-rate generator with a phase accumulator. A fixed increment of `17'd6040` produces a **921,600 baud** rate from a **10 MHz clock**.

```verilog
baud_accNxt = baud_acc + BAUD_INC - 17'h10000;
```

FSM flow:

```text
STATE_IDLE → STATE_START → STATE_DATA → STATE_PARITY → STATE_STOP
```

---

### 2. Receiver (`UARTwECrx`)

The receiver includes double-register synchronization for metastability protection and mid-bit sampling alignment.

Key behavior:

- Falling edge detection triggers sampling alignment (`17'h8000`)
- Data and parity sampled at baud center
- Error signals are **one-cycle pulses**
- Flags assert only in `STATE_STOP`

---

### 3. Design Compliance

All state transitions use synchronous non-blocking assignments with controlled simulation delay:

```verilog
always @(posedge clk) begin
    if (rst)
        state <= #1 STATE_IDLE;
    else
        state <= #1 stateNxt;
end
```

---

## Synthesis & Implementation Results

The modules were compiled independently in Vivado targeting a **Xilinx Kintex-7 xc7k70tfbv676-1** device.

```text
+------------------------------+-----------+-----------+-----------------+
| Metric                       | UARTwECtx | UARTwECrx | Combined System |
+------------------------------+-----------+-----------+-----------------+
| Slice LUTs                   | 51        | 88        | 139             |
| Flip-Flops                   | 38        | 48        | 86              |
| Worst Negative Slack (WNS)   | 96.167 ns | 96.279 ns | 96.167 ns       |
| Maximum Frequency (Fmax)     | 260.89 MHz| 268.74 MHz| 260.89 MHz      |
+------------------------------+-----------+-----------+-----------------+
```

### Synthesis Diagnostics

The transmitter FSM state machine was automatically optimized into a One-Hot encoded implementation:

```text
00001
00010
00100
01000
10000
```

No combinational loops or latch structures were inferred during synthesis or implementation.

---

# UVM Verification Environment

The verification environment is built using object-oriented UVM methodology with a closed-loop transmitter–receiver configuration. A controlled XOR-based noise injector introduces single-bit errors for validation.

---

## 1. Chronological Simulation Transcript Log

The test suite validates:

- Clean transmission
- Data-bit corruption recovery
- Parity-bit corruption detection

```text
UVM_INFO @ 0: reporter [RNTST] Running test uart_test...
UVM_INFO ... UARTwEC_tb.sv @ 2450000: reporter [WRITER]
Starting 8-Packet Data vs Parity Bit Corruption Profiling

====================================================
Packet Number      : 1
Injection Type     : CLEAN TRANSMISSION
Expected Data      : 10101010
Raw Received Data  : 10101010
Final Decoded Data : 10101010
Error Detected     : 0
Error Corrected    : 0
====================================================

Packet Number      : 3
Injection Type     : DATA BIT CORRUPTION INJECTED
Expected Data      : 11111111
Raw Received Data  : 11101111
Final Decoded Data : 11111111
Error Detected     : 1
Error Corrected    : 1
====================================================

Packet Number      : 8
Injection Type     : PARITY BIT CORRUPTION INJECTED
Expected Data      : 00010010
Raw Received Data  : 00010010
Final Decoded Data : 00010010
Error Detected     : 1
Error Corrected    : 0
====================================================

UVM_INFO ... uvm_test_top [FINAL]
Simulation Complete!
Packets Sent: 8 | Correctly Decoded: 8

----------------------------------------------------
UVM Report Summary
----------------------------------------------------

UVM_INFO    : 34
UVM_WARNING : 0
UVM_ERROR   : 0
UVM_FATAL   : 0
```

---

## 2. Granular Test Vector Verification Directory

### Packets 1, 2, 4, and 7 — Clean Channel Validation

- No injected error
- ED = 0, EC = 0
- Output matches input exactly

---

### Packets 3, 5, and 6 — Single-Bit Error Correction

- Injected `inject_rx_error = 1`
- Single data-bit flip detected
- Row/column parity intersection locates error
- Corrected in hardware:

```verilog
D_corrected[i] = ~d_reg[i];
```

- ED = 1, EC = 1

---

### Packet 8 — Parity Bit Corruption Detection

- Parity-only corruption
- No valid correction intersection
- Data preserved
- ED = 1, EC = 0

---

## Workspace Directory Structure

```text
EE468_GP2_S034085/
│
├── EE468_GP2_S034085.xpr
├── README.md
│
├── src/
│   ├── sources_1/
│   │   └── new/
│   │       ├── UARTwECtx.v
│   │       └── UARTwECrx.v
│   │
│   └── sim_1/
│       └── new/
│           └── UARTwEC_tb.sv
```

---

## Compilation & Execution Guide

### UVM Simulation

```tcl
launch_simulation -mode behavioral -simset sim_1
restart
run all
```

### Synthesis & Implementation

```tcl
set_property top UARTwECtx [current_fileset]
launch_runs synth_1 -jobs 8
wait_on_run synth_1

set_property top UARTwECrx [current_fileset]
launch_runs synth_1 -jobs 8
wait_on_run synth_1

launch_runs impl_1 -jobs 8
wait_on_run impl_1
open_run impl_1
```

### Timing Report

```tcl
report_timing_summary
```

---

## Project Summary

This project implements a custom 17-bit UART protocol with integrated 2D parity-based Single Error Correction (SEC). The system:

- Detects single-bit errors
- Corrects data-bit corruption in hardware
- Detects parity-bit corruption without altering payload
- Achieves full functional UVM verification
- Completes simulation with:

```text
UVM_INFO    : 34
UVM_WARNING : 0
UVM_ERROR   : 0
UVM_FATAL   : 0
```

The design demonstrates a lightweight SEC alternative to Hamming-based correction with deterministic timing and low FPGA resource usage.