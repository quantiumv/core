# QuantiumV

An open-source 64-bit RISC-V processor and SoC, written from scratch in SystemVerilog.

The core is **out-of-order and three instructions wide**, and implements RV64GC with
virtual memory. It runs in simulation today; an FPGA port is planned.

Want to take part? Join the [Discord](https://discord.gg/sQjhBvWXjF).

## Quick start

You need Linux or WSL with Icarus Verilog and `riscv64-unknown-elf-gcc`.

```sh
git clone https://github.com/quantiumv/core.git
cd core
make run PROG=verification/run/examples/hello.c
```

This compiles the program, runs it on the simulated SoC and prints its UART output in
your terminal. To run your own C or assembly code, see the
[guide](verification/run/README.md).

## Features

**Core**
- RV64GC: integer, multiply/divide, atomics, single and double floating point, compressed
- Out-of-order execution with a 32-entry reorder buffer and in-order commit
- Up to three instructions dispatched and committed per cycle
- Branch prediction, with fast recovery from mispredictions
- Machine, supervisor and user modes, Sv39 virtual memory, and PMP

**SoC**
- L1 instruction and data caches, 2 KB each
- 64 MB of RAM (simulated)
- UART, timer and interrupt controller with standard register layouts
- JTAG debugging with OpenOCD

| Address | Device |
|---|---|
| `0x0000_0000` | RAM (the core starts here) |
| `0x0400_8000` | UART (NS16550A) |
| `0x0401_0000` | CLINT (timer) |
| `0x0440_0000` | PLIC (external interrupts) |

## How it works

```mermaid
flowchart LR
    F[Fetch and<br/>branch prediction] --> D[Decode]
    D --> R[Rename and<br/>dispatch]
    R --> S[Reservation<br/>station]
    R --> Q[Load/store<br/>queue]
    S --> X[3 ALUs, branch,<br/>divide, FPU]
    Q --> M[2 memory engines<br/>and data cache]
    X --> C[Reorder buffer<br/>and commit]
    M --> C
```

Instructions enter in program order, execute as soon as their inputs are ready, and
commit in program order. Loads and stores start in program order among themselves.

## Testing

| Command | What it does |
|---|---|
| `make regress` | Runs all testbenches |
| `make lint` | Lints the SoC (needs Verilator) |
| `make lockstep` | Compares every instruction against a simple reference core |
| `make act` | Runs the official RISC-V architecture tests |
| `make openocd-smoke` | Tests debugging over JTAG (needs Verilator and OpenOCD) |

Lint and the formal proofs of the individual units also run on GitHub every night.

Detailed results: [verification](verification/pipe/README.md),
[performance](verification/perf/README.md),
[formal](verification/riscv-formal/quantiumv_pipe/README.md).

## Project layout

| Path | Contents |
|---|---|
| `design/` | The SoC, peripherals and shared modules |
| `design/pipe/` | The core; start at `core.sv` |
| `testbench/` | Core and SoC testbenches |
| `firmware/` | Test programs |
| `verification/` | Test tools, benchmarks and the reference core |

## Current limits

- **Linux doesn't boot yet.** The core has everything Linux needs from it, including the
  supervisor timer interrupt OpenSBI forwards. The software (OpenSBI build, device tree) is
  in [`quantiumv/sdk`](https://github.com/quantiumv/sdk), and the FPGA board still needs a
  real UART.
- Misaligned loads and stores trap instead of being handled in hardware.
- One core only (no multicore).

## Contributing

Discuss changes on Discord first. Every RTL change comes with tests, and `make regress`
and `make lint` must stay clean.

## License

[MIT](LICENSE)
