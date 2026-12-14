# CPI kernels

Ten small C kernels, each timed with `mcycle`/`minstret` around its main
loop (the eighth, `trap`, since P10.0: see "S mode under Sv39, and the trap path"; `fmatmul` and `fpmix` since F/D:
see "F/D kernels").
They run on two configurations:

- **sram:** the core alone on flat SRAM (`core_wb4_sram_harness`).
- **cache:** the full SoC with its L1 caches (`soc.sv`).

```sh
verification/perf/run_perf.sh --core pipe    # the core; writes baseline_pipe.csv (the default)
verification/perf/run_perf.sh --core ref     # the frozen multi-cycle reference; writes baseline_ref.csv
```

The kernels are built with `-mno-div`, and division goes through libgcc. The core
has had a divider since P5, but the kernels keep the flag so the numbers stay
comparable with the first baseline. Only setup loops divide; the timed regions
never do.

`run_perf.sh` reuses a built testbench and kernel images unless `--force` is given
(and `make clean` in this directory for the kernels): re-run from clean after any
RTL change.

## Results (the three-wide core, 2026-12, branch `o4`)

CPI, M mode, at the defaults since W3h: three instructions dispatched, issued to three ALU ports and committed a cycle
(W3e to W3g), two memory engines (W3c), a store-buffer drain beat a cycle (W3a) and, in the SoC, 16-byte fetch (W3b):

| Kernel | reference, sram | core, sram | reference, cache | core, cache | core before W3h, cache |
|---|---|---|---|---|---|
| memcpy | 3.78 | 1.32 | 3.90 | 0.57 | 0.73 |
| crc32 | 3.03 | 0.60 | 3.04 | 0.60 | 0.60 |
| qsort | 3.56 | 1.06 | 3.59 | 0.93 | 1.06 |
| matmul | 3.63 | 0.65 | 3.66 | 0.48 | 0.62 |
| sieve | 3.97 | 1.32 | 3.98 | 0.53 | 0.77 |
| listchase | 3.80 | 0.52 | 3.91 | 0.49 | 0.68 |
| mixedint | 4.00 | 1.05 | 4.01 | 0.44 | 0.63 |
| trap (P10.0) | 4.00 | 1.36 | 4.00 | 1.36 | 1.43 |
| fmatmul (F/D) | 4.61 | 0.65 | 4.68 | 0.62 | 0.64 |
| fpmix (F/D) | 15.25 | 9.78 | 15.49 | 9.79 | 9.79 |

On the SoC the core is 3.9 to 9.2 times faster than the reference (`trap` 2.9 times, `fpmix`, bound by its one
divider, 1.6 times). Eight kernels run at under one cycle per instruction, and matmul, listchase and mixedint under 0.5.
Cycles against the two-wide core (the complete core, the defaults before W3h):

| kernel | M SoC | S SoC | M flat SRAM | S flat SRAM |
|---|---|---|---|---|
| memcpy | 484 -> 377 (-22.1 %) | 486 -> 376 (-22.6 %) | -0.7 % | -1.8 % |
| crc32 | 5334 -> 5320 (-0.3 %) | 5348 -> 5329 (-0.4 %) | -0.1 % | -0.1 % |
| qsort | 4895 -> 4303 (-12.1 %) | 5083 -> 4539 (-10.7 %) | -8.7 % | -7.3 % |
| matmul | 2657 -> 2039 (-23.3 %) | 2666 -> 2101 (-21.2 %) | -4.8 % | -14.4 % |
| sieve | 4547 -> 3112 (-31.6 %) | 3173 -> 3139 (-1.1 %) | -5.8 % | +0.1 % |
| listchase | 1747 -> 1248 (-28.6 %) | 1805 -> 1803 (-0.1 %) | -25.6 % | -0.3 % |
| mixedint | 2746 -> 1914 (-30.3 %) | 2747 -> 1971 (-28.2 %) | -1.4 % | -1.3 % |
| trap | 8036 -> 7631 (-5.0 %) | 8644 -> 8239 (-4.7 %) | -5.0 % | -4.7 % |
| fmatmul | 2419 -> 2331 (-3.6 %) | 2462 -> 2421 (-1.7 %) | -3.3 % | -1.9 % |
| fpmix | 3937 -> 3936 (-0.0 %) | 3938 -> 3937 (-0.0 %) | -0.0 % | -0.0 % |
| geomean | -16.57 % | -9.70 % | -5.85 % | -3.27 % |

- No SoC kernel is slower in either mode. The one loss is S sieve on the flat SRAM, +0.1 % (5 cycles; not gated: fetch
  and data share one bus there).
- The new CSVs are the W3g gate's runs with every W3 knob on, byte for byte.
- With every W3 knob at its two-wide value (`QV_PIPE_COMMIT_W=2 QV_PIPE_DISPATCH_W=2 QV_PIPE_ALU_PORTS=2
  QV_PIPE_SB_PIPE=0 QV_PIPE_FETCH16=0 QV_PIPE_MEM_ENGINES=1`), the eight CSVs are the two-wide core's byte for byte
  (checked in the exit gate).
- The `_ox` pair is regenerated. The committed pair still had the 27 columns from before W3e (`23d70fe` added the
  `s2_*` stack): the slice gates compared only the eight CSVs. At the two-wide values today's 36-column `_ox` is the
  W3g gate's own two-wide run, byte for byte.
- **D8 for the built core.** W3.0 predicted -17.3 % M and -13.9 % S for the whole track (mean -15.6); the build gives
  -16.57 and -9.70 (mean -13.1).
  - M holds (0.7 points).
  - S misses by 4.2 points, all on listchase (W3.0 -25.3 %, measured -0.1 %): as at W3f, its dependent loads are
    translated at the head, which the model does not see.
  - The model of exactly what was built ("W3g built", the dword BTB) said -17.0 / -13.5: M within 0.4 points.

### The three-wide fit (W3h)

`ilp.py --fit w3h` fits the model on the shipping core's own traces (`run_perf.sh --ilptrace` at the new defaults).
The fit's knobs are the built core's widths and rungs: three dispatches, commits and ALU ports, two memory ops a group
on two engines with two D$ lookups, and a drain beat a cycle. The frontend is traced.

It is validated downward against measured runs, on the built core's modelled frontend (the "W3g built" row, as W.0's
fits were):

| replayed as | M: model / measured | S: model / measured |
|---|---|---|
| without the third ALU port (W3f's core) | +0.3 % / +0.3 % | +0.2 % / +0.2 % |
| the two-wide core (every W3 knob off, 8-byte fetch modelled) | +19.7 % / +19.9 % | +18.6 % / +10.7 % |

- **M is the model** to 0.2 points on the geomean. The kernels furthest off are listchase (+33.9 against +40.0) and
  qsort (+16.8 against +13.8).
- **S misses the two-wide core by 7.9 points, all on memory under translation:**
  - listchase +63.4 against +0.1;
  - matmul +37.6 against +26.9;
  - fmatmul +6.7 against +1.7.

  In S the core's one translator is the bottleneck. A load's time in its engine includes its wait for the translator,
  and the model charges that wait to the engine. Replayed with one engine, it queues those waits, while the core
  pre-translates the next op behind the engine's access. W.0 and W3c found the same blind spot. A model of the shared
  translator is what an S decision would need first (D8).

Each rung taken off the shipping core (`ilp.py --fit w3h --set w3h`; cycles against the fit replayed on the same
modelled frontend; geomean on the SoC):

| taken off | M | S | what it is |
|---|---|---|---|
| the third ALU port | +0.4 % | +0.2 % | W3g |
| the third dispatch (and the port) | +13.8 % | +9.6 % | W3f, W3g |
| the third commit as well | +14.7 % | +10.4 % | W3e to W3g |
| the second memory engine | +0.4 % | (+14.5 %) | W3c; S as in the validation, not to be trusted |
| the drain beat a cycle | +0.1 % | +0.0 % | W3a |
| 16-byte fetch | +11.9 % | +6.4 % | W3b; sieve M +45 %, memcpy +24 % |
| every W3 knob | +15.2 % | +18.2 % | the two-wide core |

- On the shipping core, 16-byte fetch and the third dispatch are each worth more than at the step where they came in:
  W3b gave -3.9 % M at two-wide, and here it is +11.9 % to lose it. The rungs pay together, as W.0 said they would.
- The third ALU port and the drain beat are worth under half a point each here, as at their steps.

## Results (the complete core, 2026-11, branch `OOO`)

CPI, M mode, at the defaults since O7c: recovery at execute (O3), the window aligner, the BTB's direction counters and
gshare (O8), the D$ inside the core with an 8-entry queue (O5a), a 32-entry ROB and an 8-entry station (O7):

| Kernel | reference, sram | core, sram | reference, cache | core, cache | core after O4, cache |
|---|---|---|---|---|---|
| memcpy | 3.78 | 1.33 | 3.90 | 0.73 | 1.15 |
| crc32 | 3.03 | 0.60 | 3.04 | 0.60 | 0.79 |
| qsort | 3.56 | 1.17 | 3.59 | 1.06 | 1.34 |
| matmul | 3.63 | 0.68 | 3.66 | 0.62 | 1.00 |
| sieve | 3.97 | 1.40 | 3.98 | 0.77 | 1.03 |
| listchase | 3.80 | 0.70 | 3.91 | 0.68 | 0.91 |
| mixedint | 4.00 | 1.06 | 4.01 | 0.63 | 1.06 |
| trap (P10.0) | 4.00 | 1.43 | 4.00 | 1.43 | 1.75 |
| fmatmul (F/D) | 4.61 | 0.68 | 4.68 | 0.64 | 1.10 |
| fpmix (F/D) | 15.25 | 9.78 | 15.49 | 9.79 | 10.25 |

On the SoC the core is 3.4 to 7.3 times faster than the reference (`trap` 2.8 times, `fpmix`, bound by its one
divider, 1.6 times), and seven kernels run at under one cycle per instruction. Cycles against O4 (the four flips, in
order, gave -3.2 / -3.6, -11.2 / -10.4, -14.2 / -16.9 and -2.6 / -3.8 % geomean on the SoC, M / S; each matched its
own gate's numbers):

| kernel | M SoC | S SoC | M flat SRAM | S flat SRAM |
|---|---|---|---|---|
| memcpy | 760 -> 484 (-36.3 %) | 770 -> 486 (-36.9 %) | -19.4 % | -26.6 % |
| crc32 | 6955 -> 5334 (-23.3 %) | 8100 -> 5348 (-34.0 %) | -23.2 % | -34.9 % |
| qsort | 6172 -> 4895 (-20.7 %) | 6514 -> 5083 (-22.0 %) | -24.2 % | -26.5 % |
| matmul | 4293 -> 2657 (-38.1 %) | 4033 -> 2666 (-33.9 %) | -50.9 % | -49.6 % |
| sieve | 6053 -> 4547 (-24.9 %) | 4696 -> 3173 (-32.4 %) | -6.9 % | -12.1 % |
| listchase | 2323 -> 1747 (-24.8 %) | 2834 -> 1805 (-36.3 %) | -45.5 % | -49.5 % |
| mixedint | 4654 -> 2746 (-41.0 %) | 4691 -> 2747 (-41.4 %) | -33.8 % | -36.0 % |
| trap | 9834 -> 8036 (-18.3 %) | 10446 -> 8644 (-17.3 %) | -18.2 % | -17.0 % |
| fmatmul | 4134 -> 2419 (-41.5 %) | 4277 -> 2462 (-42.4 %) | -51.7 % | -50.3 % |
| fpmix | 4122 -> 3937 (-4.5 %) | 4131 -> 3938 (-4.7 %) | -3.2 % | -3.2 % |
| geomean | -28.2 % | -31.0 % | -29.7 % | -32.3 % |

With every knob of the track off (`QV_PIPE_EXEC_REDIRECT=0 QV_PIPE_XR_EARLY=0 QV_PIPE_ALIGN_WIN=0 QV_PIPE_BTB_CTR=0
QV_PIPE_GSHARE_H=0 QV_PIPE_DCACHE=0 QV_PIPE_LSQ_DEPTH=4 QV_ROB_MAX=8 QV_PIPE_RS_DEPTH=4`) the six CSVs are O4's byte for
byte (checked in the exit gate).

## Results (after O4, two-wide, 2026-11, branch `OOO`)

CPI (cycles per retired instruction), M mode:

| Kernel | reference, sram | core, sram | reference, cache | core, cache | core after O1, cache | core before O1, cache | core after O2, cache | core at P10, cache | core before P9, cache |
|---|---|---|---|---|---|---|---|---|---|
| memcpy | 3.77 | 1.65 | 3.90 | 1.15 | 1.17 | 1.17 | 1.53 | 1.74 | 2.36 |
| crc32 | 3.03 | 0.78 | 3.03 | 0.79 | 1.11 | 1.11 | 1.11 | 1.12 | 1.25 |
| qsort | 3.55 | 1.54 | 3.59 | 1.34 | 1.56 | 1.56 | 1.62 | 1.86 | 2.46 |
| matmul | 3.62 | 1.38 | 3.66 | 1.00 | 1.16 | 1.16 | 1.16 | 1.63 | 1.78 |
| sieve | 3.97 | 1.51 | 3.98 | 1.03 | 1.04 | 1.04 | 1.04 | 1.28 | 2.00 |
| listchase | 3.80 | 1.28 | 3.90 | 0.91 | 1.09 | 1.09 | 1.09 | 1.90 | 1.91 |
| mixedint | 3.99 | 1.60 | 4.01 | 1.06 | 1.10 | 1.10 | 1.37 | 1.58 | 2.14 |
| trap (P10.0) | 4.00 | 1.75 | 4.00 | 1.76 | 1.79 | 1.83 | 2.25 | 2.40 | |

The core is 2.3 to 4.3 times faster than the reference on every kernel, and 2.3 times on `trap` (an OS trap path).
It dispatches and commits two instructions a cycle (O4), so CPI can go below 1: `crc32` and `listchase` do on the SoC
(and `crc32`, `matmul` and `sieve` in S mode). The load/store queue (O2) is the step from the "at P10" column to the
"after O2" one, the D$ store pass-through the step from there to "before O1" (the reference runs behind the same D$, so
its cache column moved too), the reservation station (O1) the step to "after O1", and two-wide (O4) the step to the
core's (see "Two-wide").

## F/D kernels

`fmatmul` is an 8x8 double matrix multiply (its inner loop an FMADD.D, `-ffp-contract` contracting the multiply and
add); `fpmix` runs divide, square root and conversions in both precisions over 32 values. They are built with F and D
(`-march=rv64imafdc`, the lp64 ABI of crt0 and libgcc) and turn `mstatus.FS` on before the window (`perf_fp_on()` in
`perf.h`); the other eight kernels keep their flags and code. With F/D built in (`QV_FPU_EN`, the default) the eight
older kernels' rows are byte-for-byte what they were before, in all three CSVs.

| Kernel | reference, sram | core, sram | reference, cache | core, cache | core, S mode, cache |
|---|---|---|---|---|---|
| fmatmul | 4.61 | 2.02 | 4.72 | 2.05 | 2.19 |
| fpmix | 15.25 | 10.91 | 15.51 | 11.01 | 11.01 |

Where the core's cycles go (the CPI stack, sram): `fmatmul` retires in half of its 7,612 cycles; the head waits for a
load 29 % of the time (two loads per FMA, at the head of the ROB) and for the FPU 15 % (each FMADD.D needs the sum of
the one before, four cycles in the FPU's pipeline). `fpmix` waits for the FPU 88 % of its 4,386 cycles: 64 divides
and square roots, one at a time beside the pipeline, about 60 cycles each. The reference runs every FP operation one
at a time; the divide and square root cost the two cores the same, so `fpmix` gains least.

The link scripts place `.srodata` in `.rodata`: GCC keeps double constants there (`.srodata.cst8`), and the hex holds
`.text`, `.rodata` and `.data` only. (The first F/D numbers ran without the constants: every value 0, the divide and
square root on their fast path for zero.) No integer kernel has a `.srodata` section, so their images are unchanged.
The geometric means below are of the seven older kernels. P9 took the geometric mean of the
cycles down by 20 % on the SoC (21 % on the flat SRAM); P10 changes the M-mode kernels by under 1 % (their CSR
window markers) and is about S mode, below. Single issue puts the floor at CPI 1.0; crc32 is within 12 % of it.

What each P9 step bought, in cycles of each kernel's timed region (each row on top of the one above; the
change is against that row; `check_cpi.py` compares two CSVs):

**cache (the SoC)**

| step | memcpy | crc32 | qsort | matmul | sieve | listchase | mixedint |
|---|---|---|---|---|---|---|---|
| before P9 | 1555 | 11091 | 11385 | 7661 | 11823 | 4909 | 9415 |
| + store buffer | 1174 (-24.5%) | 11088 (-0.0%) | 10659 (-6.4%) | 7464 (-2.6%) | 11779 (-0.4%) | 4909 (+0.0%) | 7253 (-23.0%) |
| + streaming fetch | 1160 (-1.2%) | 9933 (-10.4%) | 10058 (-5.6%) | 6996 (-6.3%) | 8928 (-24.2%) | 4901 (-0.2%) | 7068 (-2.6%) |
| + branch target buffer | 1160 (+0.0%) | 9933 (+0.0%) | 9585 (-4.7%) | 6990 (-0.1%) | 7551 (-15.4%) | 4901 (+0.0%) | 6952 (-1.6%) |
| + return-address stack | 1160 (+0.0%) | 9933 (+0.0%) | 9293 (-3.0%) | 6990 (+0.0%) | 7551 (+0.0%) | 4901 (+0.0%) | 6952 (+0.0%) |
| + branch history table | 1160 (+0.0%) | 9933 (+0.0%) | 8583 (-7.6%) | 6990 (+0.0%) | 7554 (+0.0%) | 4901 (+0.0%) | 6952 (+0.0%) |

**sram** (core on flat SRAM, fetch and data sharing one bus)

| step | memcpy | crc32 | qsort | matmul | sieve | listchase | mixedint |
|---|---|---|---|---|---|---|---|
| before P9 | 1593 | 11170 | 11540 | 8359 | 14627 | 5148 | 9877 |
| + store buffer | 1593 (+0.0%) | 11169 (-0.0%) | 11384 (-1.4%) | 8303 (-0.7%) | 14627 (+0.0%) | 5148 (+0.0%) | 9874 (-0.0%) |
| + streaming fetch | 1346 (-15.5%) | 10013 (-10.4%) | 10393 (-8.7%) | 7886 (-5.0%) | 12422 (-15.1%) | 5656 (+9.9%) | 8371 (-15.2%) |
| + branch target buffer | 1222 (-9.2%) | 10013 (+0.0%) | 9828 (-5.4%) | 7114 (-9.8%) | 8952 (-27.9%) | 4639 (-18.0%) | 7835 (-6.4%) |
| + return-address stack | 1222 (+0.0%) | 10013 (+0.0%) | 9542 (-2.9%) | 7114 (+0.0%) | 8952 (+0.0%) | 4639 (+0.0%) | 7835 (+0.0%) |
| + branch history table | 1222 (+0.0%) | 10013 (+0.0%) | 8812 (-7.7%) | 7114 (+0.0%) | 8952 (+0.0%) | 4639 (+0.0%) | 7835 (+0.0%) |

- The store buffer: stores to RAM retire at once and drain behind the loads (the drain gives way to a load
  near the head of the ROB). It beats the ideal-store bound below on memcpy because the drain also leaves
  the D$ free for the next load. On the flat SRAM it gains little: the bus beats are the same.
- Streaming fetch: back-to-back requests, a four-entry fetch buffer, an eight-entry instruction queue.
  On the flat SRAM it makes fetch and the memory port fight harder for the one bus: `listchase` loses
  10 % there until the BTB gives the cycles back. (With the SoC's caches fetch has the I$ to itself.)
- The branch target buffer follows a taken branch with the next fetch request, no bubble; sieve's loop
  closes with a 32-bit branch that straddles two dwords, which the buffer files under the second one.
- The return-address stack and the history table only matter to `qsort` (116 returns, a few hundred
  data-dependent branches). The table costs `sieve` 3 cycles of 7551 on the SoC (aliasing).
- The geometric mean of the SoC cycles is 0.804 of before, of the flat SRAM 0.792. With every knob off
  (`QV_PIPE_SB_DEPTH=0 QV_PIPE_FETCH_STREAM=0 QV_PIPE_BP=0`, passed as `run_perf.sh --defines "..."`) the CSV is
  the previous baseline, byte for byte.
- `listchase` (dependent loads) does not move: its time is the load-to-use latency of a load that starts at the
  head of the ROB, which only an early-load queue (the O2 load/store queue) shortens. That, and the
  execute-time redirect of a mispredicted branch (saves the cycles one waits behind older instructions:
  6 % of qsort, under 2 % of anything else), were not built in P9; see the P9 plan.

The core's numbers were unchanged through P5, P6, P7 and the P8 switchover; P9 is the only step that moved
them (`baseline_ref.csv` is the old `baseline_fsm.csv`). With satp Bare, translation costs nothing, and a
redirect that changes the translation context waits one fetch cycle only while satp is on or being written.

What Sv39 costs (`testbench/core_sv39_cpi_tb.sv`, run by the regression): the
same loop of 300 iterations (8 instructions: ALU, a load, a store, a branch)
in M-mode and in S-mode under an identity 1 GiB leaf, in cycles, on the
shared-SRAM harness (fetch and data on one bus):

| core | M-mode | S-mode, Sv39 | ratio |
|---|---|---|---|
| reference (`ref_core.sv`) | 8400 | 11400 | 1.35 |
| core before P9 (all knobs off) | 4805 | 5113 | 1.06 |
| core after P9 | 3908 | 5106 | 1.30 |
| core after P10 | 3908 | 3915 | 1.00 |
| core after O1 (every O4 knob at 1) | 3304 | 3311 | 1.00 |
| core (after O4, two-wide) | 3198 | 3262 | 1.02 |

(The regression row runs it at one retirement a cycle, `QV_PIPE_COMMIT_W=1`: 3206 and 3307, 1.03.)

A translated fetch dword and a translated access each take one more cycle
(the answer is registered before it is used); the pipeline hides most of it. P9 made the M-mode loop 19 %
faster and the translated loop as fast as before (0.1 % faster); the ratio went up because the M-mode loop did.
P10 took the translated loop to the M-mode figure: fetch reuses its translated page (P10a: 5106 to 4216) and the
data side looks its translation up before the head (P10b: to 3915); the rest of this section is the P9 history.

A translated fetch uses the shared port in two of every three cycles (its translation phase is the gap), so
on this harness a loop in S-mode is bound by the port, and who wins a tie matters. With the store buffer a store
retires at once, which lets the load behind it reach the ROB head a cycle earlier, and its access could start in
the very cycle fetch's request begins its bus beat. The memory port wins that tie, and fetch waited out the whole
access (two cycles; before P9 the access started in fetch's response cycle and cost it one): that was +6 %
(5404 cycles) in the first P9 results. The LSU now gives way for that one cycle (`fetch_start_q` in `core.sv`; only on a
shared bus, `FETCH_YIELD`, and only with the store buffer, so the knobs-off timing is P8's). Per knob
(`run_regress.sh --defines`), with the rule:

| knobs on | M-mode | S-mode, Sv39 |
|---|---|---|
| none | 4805 | 5113 |
| streaming | 4356 | 5113 |
| predictors | 4209 | 5113 |
| streaming + predictors | 3909 | 5113 |
| store buffer | 4805 | 5410 |
| store buffer + streaming | 3908 | 5404 |
| all (default) | 3908 | 5106 |

Streaming and the predictors leave the translated fetch alone (every dword keeps its translation phase), so
they do nothing here. The two rows with the store buffer but without the predictors keep most of the loss (the drain
beat meets fetch's next request in the same way; giving the drain the same rule did not help the default
configuration and is not built). The same loop in other shapes (S-mode cycles; M-mode in brackets for the default):

| loop body | before P9 | first P9 results | after P9 | after P10 |
|---|---|---|---|---|
| load, store (the table above) | 5113 | 5404 | 5106 (3908) | 3915 |
| ALU only | 4803 | 4506 | 4506 (2406) | 2406 |
| two loads | 5113 | 5113 | 5117 (3909) | 3916 |
| two stores | 5703 | 5403 | 5403 (3305) | 3314 |
| load, then store of the loaded value | 5113 | 5404 | 5106 (3908) | 3915 |
| store, then load of another dword | 5703 | 5703 | 5703 (3460) | 3914 |

No shape is slower than before P9 (the two-load loop by 4 cycles in 5113). The SoC has a private fetch path
(`FETCH_YIELD` 0), where none of this applies, and none of the seven kernels runs translated. After P10 every shape
is within 0.3 % of its M-mode cycles (in brackets), except the last (3914 against 3460): its load reaches the head
right behind the store, with no cycle to look its translation up before. One knob combination that is not the
default runs slower than after P9: the lookup before the head without fetch's page reuse (`QV_PIPE_FETCH_PAGE_REUSE=0`)
gives 5409 cycles for the first shape (not analysed: a diagnostic combination; likely the P9 tie between a load
and a translated fetch beat on the shared bus, which page reuse removes by taking most fetch requests out of their
translation phase).

## S mode under Sv39, and the trap path (P10.0)

`run_perf.sh --mode s` builds the same kernels for S mode (`<kernel>_s.*`, `crt0_s.s`, `link_s.ld`) and writes
`baseline_pipe_s.csv`. `crt0_s.s` maps the 64 KB image 1:1 with 4 KiB leaves, writes satp, and `mret`s to `main` in
S. S cannot read `mcycle` or `minstret`, so under `PERF_SMODE` `perf.h` reads `sscratch` and `instret` (which reads
0) instead. Those reads mark the window, and the result is the window the monitor counts, cycles and retirements
(`perf_tb.sv` `SMODE`). Every kernel retires exactly what it retires in M (`check_cpi.py --same-instret`). There is
no reference row: the monitor is not part of the reference build.

The eighth kernel, `trap`, is an OS trap path: 200 `ecall`s, each taken by an M-mode handler shaped like Linux's
entry and exit (swap `sp` with `mscratch`, save six registers, read `mcause`, `mepc`, `mtval` and `mstatus`, write
`mepc + 4`, restore, swap back, `mret`). In the S build the `ecall`s come from S.

Cycles, M mode against S mode under Sv39 (P9 RTL):

| kernel | M, cache | S, cache | S/M | M, sram | S, sram | S/M |
|---|---|---|---|---|---|---|
| memcpy | 1160 | 1806 | 1.56 | 1222 | 1626 | 1.33 |
| crc32 | 9933 | 14519 | 1.46 | 10013 | 14627 | 1.46 |
| qsort | 8583 | 10734 | 1.25 | 8812 | 11241 | 1.28 |
| matmul | 6990 | 8332 | 1.19 | 7114 | 8684 | 1.22 |
| sieve | 7554 | 9158 | 1.21 | 8952 | 11258 | 1.26 |
| listchase | 4901 | 5925 | 1.21 | 4639 | 6177 | 1.33 |
| mixedint | 6952 | 10893 | 1.57 | 7835 | 10436 | 1.33 |
| trap | 20041 | 22061 | 1.10 | 21825 | 23629 | 1.08 |

The trap kernel's CPI is 3.6 on the SoC: 100 cycles per trap, 36 % of them refilling after its seven serializing
CSR ops.

What the P10 steps can save at most, from the monitor's counters (cache configuration; `baseline_pipe_s_stack.csv`
and `baseline_pipe_stack.csv`):

| kernel | translated fetch requests | in the last translated page | translation-phase cycles | translated accesses that hit after waiting (P10b) | serializing CSR refill cycles (P10c, M) |
|---|---|---|---|---|---|
| memcpy | 443 | 441 | 443 (25 %) | 256 (14 %) | 10 |
| crc32 | 5007 | 5005 | 5007 (34 %) | 1 (0 %) | 10 |
| qsort | 3791 | 3789 | 3791 (35 %) | 485 (5 %) | 10 |
| matmul | 2507 | 2505 | 2507 (30 %) | 576 (7 %) | 10 |
| sieve | 3055 | 3053 | 3055 (33 %) | 1389 (15 %) | 10 |
| listchase | 1042 | 1040 | 1042 (18 %) | 1024 (17 %) | 10 |
| mixedint | 3200 | 3198 | 3200 (29 %) | 1440 (13 %) | 10 |
| trap | 1211 | 1009 | 1211 (5 %) | 0 | 7210 (36 %) |

- Fetch (P10a): every translated request but the first in each page is in the page the last translation found,
  under the same context: the small kernels never leave their page. Every such request pays a translation-phase
  cycle (an ITLB hit) and never streams. The phase cycles overlap other work, so they bound the gain from above,
  but they are a quarter to a third of every kernel.
- Data (P10b): a translated access asks for its translation only at the head, a cycle before it can start. The
  count is the accesses whose head lookup hit after the op had waited before the head, the cycles a lookup made
  while waiting would save: at least 3 % on five kernels, so P10b is built.
- CSRs (P10c): the seven kernels have only their two window markers. The trap kernel has 4 read-only CSR ops and
  3 trap-CSR writes per trap, and the refill after them is 36 % of its cycles.
- A full ROB stops issue in at most 39 cycles of any S-mode window (mixedint): growing the ROB is not worth it.

### P10a: translated fetch reuses its page

Fetch keeps the physical page of its last successful translation, and a request in the same virtual page skips
its translation phase and may stream (`QV_PIPE_FETCH_PAGE_REUSE`, on by default). Cycles in S mode, against
P10.0, and against the same kernel in M mode:

| kernel | S, cache | with reuse | S/M | S, sram | with reuse | S/M |
|---|---|---|---|---|---|---|
| memcpy | 1806 | 1793 (-0.7 %) | 1.55 | 1626 | 1485 (-8.7 %) | 1.22 |
| crc32 | 14519 | 10059 (-30.7 %) | 1.01 | 14627 | 10147 (-30.6 %) | 1.01 |
| qsort | 10734 | 9505 (-11.4 %) | 1.11 | 11241 | 9936 (-11.6 %) | 1.13 |
| matmul | 8332 | 8090 (-2.9 %) | 1.16 | 8684 | 8157 (-6.1 %) | 1.15 |
| sieve | 9158 | 8995 (-1.8 %) | 1.19 | 11258 | 8998 (-20.1 %) | 1.01 |
| listchase | 5925 | 5928 (+0.1 %) | 1.21 | 6177 | 5662 (-8.3 %) | 1.22 |
| mixedint | 10893 | 10415 (-4.4 %) | 1.50 | 10436 | 9236 (-11.5 %) | 1.18 |
| trap | 22061 | 21260 (-3.6 %) | 1.06 | 23629 | 22831 (-3.4 %) | 1.05 |

The geometric mean of the seven older kernels in S mode falls by 8 % on the SoC and 14 % on the flat SRAM;
the M-mode CSV is unchanged. crc32, a fetch-bound loop, now runs translated as fast as in M mode. The
translation-phase cycles of the counters above all but disappear (listchase: 1042 to 2). On the SoC listchase is
3 cycles slower: fetch now runs ahead translated as it does in M mode, so the refill after the window's first
CSR marker (a serializing redirect) waits for a fetch already under way (20 cycles of refill instead of 14).
What is left of the S-mode cost is mostly the data side: a translated access still asks for its translation at
the head (P10b). On the shared-SRAM harness the Sv39 loop of `core_sv39_cpi_tb` goes from 5106 to 4216 cycles
(M mode 3908), and every one of its six shapes is faster (the ALU-only one now as fast as in M mode, 2406).

### P10b, P10c, and the round as a whole

P10b: the data side looks its translation up in the TLB while the op waits for the head (a lookup only, never a
walk; `QV_PIPE_DTLB_PROBE`), so a hit lets the access start in its first head cycle. P10c: CSR ops that cannot
change what a younger instruction does, the read-only forms and the writes of m/s scratch, epc, cause and tval,
no longer flush and refetch (`QV_PIPE_CSR_NOSER`); a dependent waits for the op's commit, where its value is
made. P10d (PTE reads outside RAM wait for the real path) changes no kernel's cycles. Each step on top of the one
above, S mode:

**cache (the SoC)**

| step | memcpy | crc32 | qsort | matmul | sieve | listchase | mixedint | trap |
|---|---|---|---|---|---|---|---|---|
| P10.0 | 1806 | 14519 | 10734 | 8332 | 9158 | 5925 | 10893 | 22061 |
| + fetch page reuse (P10a) | 1793 (-0.7%) | 10059 (-30.7%) | 9505 (-11.4%) | 8090 (-2.9%) | 8995 (-1.8%) | 5928 (+0.1%) | 10415 (-4.4%) | 21260 (-3.6%) |
| + TLB lookup before the head (P10b) | 1661 (-7.4%) | 10057 (-0.0%) | 8925 (-6.1%) | 7514 (-7.1%) | 7558 (-16.0%) | 4904 (-17.3%) | 9635 (-7.5%) | 21260 (+0.0%) |
| + CSR ops without a flush (P10c) | 1645 (-1.0%) | 10041 (-0.2%) | 8908 (-0.2%) | 7492 (-0.3%) | 7541 (-0.2%) | 4882 (-0.4%) | 9619 (-0.2%) | 13846 (-34.9%) |
| M mode, P10 | 1148 | 9913 | 8566 | 6972 | 7540 | 4883 | 6939 | 13432 |
| S/M, P10 | 1.43 | 1.01 | 1.04 | 1.07 | 1.00 | 1.00 | 1.39 | 1.03 |

**sram** (core on flat SRAM)

| step | memcpy | crc32 | qsort | matmul | sieve | listchase | mixedint | trap |
|---|---|---|---|---|---|---|---|---|
| P10.0 | 1626 | 14627 | 11241 | 8684 | 11258 | 6177 | 10436 | 23629 |
| + fetch page reuse (P10a) | 1485 (-8.7%) | 10147 (-30.6%) | 9936 (-11.6%) | 8157 (-6.1%) | 8998 (-20.1%) | 5662 (-8.3%) | 9236 (-11.5%) | 22831 (-3.4%) |
| + TLB lookup before the head (P10b) | 1357 (-8.6%) | 10145 (-0.0%) | 9369 (-5.7%) | 7629 (-6.5%) | 7584 (-15.7%) | 4638 (-18.1%) | 8456 (-8.4%) | 22831 (+0.0%) |
| + CSR ops without a flush (P10c) | 1340 (-1.3%) | 10129 (-0.2%) | 9353 (-0.2%) | 7613 (-0.2%) | 7567 (-0.2%) | 4622 (-0.3%) | 8440 (-0.2%) | 13015 (-43.0%) |
| M mode, P10 | 1210 | 10001 | 8799 | 7102 | 8940 | 4626 | 7823 | 12813 |
| S/M, P10 | 1.11 | 1.01 | 1.06 | 1.07 | 0.85 | 1.00 | 1.08 | 1.02 |

- In S mode the geometric mean of the seven older kernels falls to 0.834 of P10.0 on the SoC and 0.776 on the flat
  SRAM; five of them now run translated within 7 % of M mode on the SoC. In M mode P10 changes only the CSR
  markers' refill (0.997 of P10.0) and the trap kernel.
- What is left in S mode is memcpy and mixedint on the SoC (1.43 and 1.39 of M): their loads and stores come
  back to back, and the second op of a pair enters the LSU only as the first one retires, at the head at once,
  with no cycle to look its translation up before. Looking it up in the dispatch cycle itself is the follow-up.
- The trap kernel's seven CSR ops per trap no longer refill the pipeline: 33 % fewer cycles on the SoC in M mode,
  41 % on the flat SRAM, 35 to 43 % in S mode. A trap still costs its own redirects (the ecall's trap and the mret).
- S/M compares two builds as well as two modes: `crt0_s.s` is longer, so every kernel sits at other addresses.
  sieve's inner loop (`sb` and the closing `bge`, both 32-bit) straddles two dword boundaries in the M build
  (0x7e-0x89) and none in the S build (0x13c-0x147), which is why on the flat SRAM, where fetch shares the bus, it
  runs faster in S mode than in M mode (0.85).

## The load/store queue (O2, branch `OOO`)

`qv_lsq` queues up to four memory ops in program order in front of the LSU, which still performs them one at a time
and in order, but now as soon as they reach it rather than at the ROB head: a plain load from RAM starts, and a plain
store to RAM is posted (it goes to the store buffer at its commit, as before), once nothing older that could change
the outcome is still unretired (a FENCE, a serializing or system op, a faulting or triggered one). Everything else
(atomics, LR/SC, MMIO, faults, Program Buffer accesses) stays at the head. Four more pieces ride on it: the LSU takes
its next op in the cycle the last one completes (O2b), the queue looks the next op's translation up while the LSU is
on the bus (O2c), a load's value goes straight to issue (O2d), and a FENCE that orders writes before reads drains the
store buffer (O2.1). Knobs: `QV_PIPE_LSQ_DEPTH` (0 is the core before O2, and gives byte-identical CSVs),
`QV_PIPE_LSQ_EARLY`, `_EARLY_ST`, `_HANDOFF`, `_PRE_XL`, `_BYPASS`. Cycles against the core before O2, both modes:

| kernel | M SoC | O2 | change | CPI | M SRAM | S SoC | S SRAM | early loads | early stores | handoffs |
|---|---|---|---|---|---|---|---|---|---|---|
| memcpy | 1148 | 1007 | -12.3 % | 1.528 | -7.4 % | -38.4 % | -13.3 % | 9 | 128 | 121 |
| crc32 | 9913 | 9785 | -1.3 % | 1.107 | -1.3 % | 0.0 % | 0.0 % | 127 | 1 | 0 |
| qsort | 8566 | 7461 | -12.9 % | 1.618 | -11.7 % | -12.0 % | -11.7 % | 582 | 361 | 400 |
| matmul | 6972 | 4988 | -28.5 % | 1.164 | -16.6 % | -26.4 % | -22.6 % | 1088 | 64 | 576 |
| sieve | 7540 | 6118 | -18.9 % | 1.038 | -0.2 % | -18.6 % | -0.2 % | 28 | 1391 | 0 |
| listchase | 4883 | 2806 | -42.5 % | 1.094 | -11.2 % | -32.0 % | -22.2 % | 1025 | 0 | 544 |
| mixedint | 6939 | 6035 | -13.0 % | 1.374 | -9.2 % | -36.2 % | -15.7 % | 124 | 720 | 600 |
| trap | 13432 | 12632 | -6.0 % | 2.254 | -18.7 % | -5.8 % | -15.4 % | 800 | 1000 | 2000 |
| fmatmul | 7740 | 4664 | -39.7 % | 1.236 | -27.2 % | -37.8 % | -28.7 % | 1152 | 61 | 576 |
| fpmix | 4427 | 4356 | -1.6 % | 10.836 | -2.4 % | -0.9 % | -0.9 % | 34 | 3 | 2 |

The last three columns are the M-mode SoC counts of `baseline_pipe_lsq.csv` (`PERF_LSQ`, one per event) at O2; the
D$ store pass-through (below) changed them.

- Geometric mean of the ten: 0.810 (M SoC), 0.890 (M SRAM), 0.779 (S SoC), 0.864 (S SRAM). No kernel is slower in
  any of the four, and instret is unchanged on every row.
- listchase and matmul beat the early-load oracle's figures (-31.4 % and -13.8 %): the oracle kept a lost cycle
  between ops and stores at the head, which the handoff and early posting remove.
- In S mode on the SoC memcpy and mixedint now run within 2 % of M mode (they were 1.43 and 1.39): the queue looks
  the next op's translation up while the LSU is still on the bus. listchase (1.18) and matmul (1.11) gained more in
  M mode than in S mode.
- What is left: the flat SRAM gains less because fetch and data share one bus, and an early access only moves a
  beat; sieve's stores are bound by the store buffer's drain; trap's restores read the dwords its saves just wrote
  and wait for them (1,000 match-wait cycles, 8 % of its window), which forwarding would remove (not built). (The
  D$ store pass-through took memcpy, mixedint and trap off the drain, and trap's match waits to 0: below.)

## The D$ store pass-through (branch `OOO`)

`dcache.sv` used to take a store into a state of its own a cycle after it arrived, send it to memory from there and
acknowledge it a cycle after memory did: four cycles a store, and with the store buffer's registered beat in front a
drain beat held the LSU off for five. Now a store goes to memory in the cycle it arrives and is acknowledged in
memory's response cycle (three cycles a beat); a hit is merged into its line from copies latched while the request was
presented. A store is still in memory when it is acknowledged, so FENCE.I, the tests that read memory after an EBREAK
and lockstep's end-of-test memory compare see what they saw before. Only the cache configuration has a D$; the flat
SRAM rows are unchanged. Cycles, SoC:

| kernel | M before | M after | change | S change | reference change |
|---|---|---|---|---|---|
| memcpy | 1007 | 770 | -23.5 % | -23.4 % | -9.1 % |
| crc32 | 9785 | 9785 | 0.0 % | 0.0 % | -0.0 % |
| qsort | 7461 | 7195 | -3.6 % | -3.1 % | -3.8 % |
| matmul | 4988 | 4988 | 0.0 % | 0.0 % | -0.8 % |
| sieve | 6118 | 6117 | -0.0 % | 0.0 % | -10.7 % |
| listchase | 2806 | 2806 | 0.0 % | 0.0 % | 0.0 % |
| mixedint | 6035 | 4839 | -19.8 % | -19.6 % | -7.6 % |
| trap | 12632 | 10232 | -19.0 % | -18.4 % | -9.7 % |
| fmatmul | 4664 | 4663 | -0.0 % | 0.0 % | -0.7 % |
| fpmix | 4356 | 4356 | 0.0 % | 0.0 % | -0.1 % |
| geomean | | | -7.1 % | -6.9 % | -4.3 % |

- The O1.0 model below predicted exactly this before the RTL was written (its "D$ write 3 cycles" column: memcpy
  -23.5 %, qsort -3.6 %, mixedint -19.8 %, trap -19.0 %, the geometric mean -7.1 %), to the tenth of a point on
  every kernel. instret is unchanged on every row.
- memcpy's loop was a 2-cycle load and a 5-cycle drain beat; mixedint and trap were bound the same way. The early
  loads go up where a beat used to hold the LSU (`baseline_pipe_lsq.csv`, M SoC: memcpy 9 to 132, mixedint 124 to
  780, trap 800 to 1,200), and trap's 1,000 match-wait cycles are gone: its restores no longer find the dwords they
  read still in the buffer.
- The reference runs behind the same D$, so its SoC rows gain too (sieve's stores each waited out the D$ there).

## The reservation station (O1, branch `OOO`)

A uop whose operands are not ready waits in a small station (`qv_rs`, 4 entries; `QV_PIPE_RS_DEPTH=0` is the core
before O1, and its six CSVs are byte-for-byte those from before the switch) instead of stopping everything behind it,
and a memory op waits for its operands in the load/store queue (`QV_PIPE_LSQ_WAIT`). Dispatch and commit stay one a
cycle, in order. Cycles, SoC, then the change in the other builds:

| kernel | M before | M after | change | S change | M, sram | S, sram |
|---|---|---|---|---|---|---|
| memcpy | 770 | 770 | 0.0 % | 0.0 % | +3.0 % | 0.0 % |
| crc32 | 9785 | 9785 | 0.0 % | 0.0 % | 0.0 % | 0.0 % |
| qsort | 7195 | 7188 | -0.1 % | -0.2 % | 0.0 % | -0.0 % |
| matmul | 4988 | 4959 | -0.6 % | -8.6 % | +0.1 % | -5.1 % |
| sieve | 6117 | 6117 | 0.0 % | -0.1 % | -0.1 % | -0.2 % |
| listchase | 2806 | 2786 | -0.7 % | -14.6 % | 0.0 % | 0.0 % |
| mixedint | 4839 | 4835 | -0.1 % | 0.0 % | +1.7 % | +4.1 % |
| trap | 10232 | 10032 | -2.0 % | -1.9 % | -3.8 % | -5.4 % |
| fmatmul | 4663 | 4624 | -0.8 % | -9.3 % | +0.1 % | +1.4 % |
| fpmix | 4356 | 4131 | -5.2 % | -5.7 % | -5.1 % | -5.7 % |
| geomean | | | -1.0 % | -4.2 % | -0.4 % | -1.2 % |

No kernel gets slower on the SoC, in M or S mode, and instret is unchanged on every row.

- It passes the rule a step stays on by (P9's decision 4: at least 3 % on some kernel, no SoC kernel slower): `fpmix`
  in M mode, and `listchase`, `fmatmul`, `matmul`, `fpmix` in S mode. The O1.0 model below predicted the M column (its
  "OOO, RS 8": -0.4 % against -0.6 % on matmul, -0.7, -2.0 and -0.8 % on listchase, trap and fmatmul, -5.5 % on fpmix
  at the size it modelled) and S matmul and fmatmul (-8.4, -9.0 against -8.6, -9.3). It did not predict S `listchase`.
- S `listchase`: both loads of an iteration (`p->value`, `p->next`) wait in the queue for `p`, so the queue
  pre-translates the second while the first is on the bus. The DTLB lookups at the head go from 996 to 513 and the
  waits for an operand at issue from 747 cycles to none. It now takes 2836 cycles against 2786 in M mode.
- `fpmix`: the divides overlap the work behind them, and the ROB starts to fill behind a divide (`is_rob` 0 to 98
  cycles, `is_rs` 3613: what is left waits on the one divide unit).
- The flat SRAM harness, where fetch and data share one bus, loses a little on `memcpy` and `mixedint` (and on S
  `fmatmul`). The memory ops no longer stop issue, so the data side takes the bus earlier and more often and fetch
  gets less of it: the head's wait for the LSU goes down (`memcpy` 353 to 265 cycles, `mixedint` 2041 to 1801) and the
  empty frontend goes up by more (32 to 76, 181 to 541). The SoC has separate paths. Accepted, since the SoC decides.

The size: 4 entries against 2 and 8 change only these rows; every other row is the same at all three.

| | RS 2 | RS 4 | RS 8 |
|---|---|---|---|
| fpmix, M, cache | -3.6 % | -5.2 % | -5.5 % |
| fpmix, M, sram | -3.6 % | -5.1 % | -5.1 % |
| fpmix, S, cache | -3.5 % | -5.7 % | -6.0 % |
| fpmix, S, sram | -3.6 % | -5.7 % | -6.4 % |
| matmul, S, sram | -2.0 % | -5.1 % | -5.1 % |

A ROB of 16 is not built. The model gives `fpmix` -10.7 % and the geometric mean -1.6 % against -1.0 %, and nothing else
moves much: issue stops on a full ROB in 1.2 % of the window cycles on the SoC (`is_rob`, M mode; 16 cycles in all before the station).

## Two-wide (O4, branch `OOO`)

The core dispatches two uops a cycle, issues to two ALU ports and commits two a cycle (`QV_PIPE_DISPATCH_W`,
`QV_PIPE_ALU_PORTS`, `QV_PIPE_COMMIT_W`, all 2 by default). A pair follows the rules of O4.0 (one memory op, one uop
touching FP state, CSR/SYS/FENCE/divide/FP divide/atomic/trapping uops alone, branches and multiplies on port 0; the
second retirement never traps and a pair writes FP state once). With every O4 knob at 1 (and
`QV_PIPE_SB_YIELD_READY=1`) the six CSVs are byte-for-byte O1's. Cycles, SoC, then the change in the other builds,
against O1:

| kernel | M, O1 | M, O4 | change | S change | M, sram | S, sram |
|---|---|---|---|---|---|---|
| memcpy | 770 | 760 | -1.3 % | -0.8 % | -5.7 % | +2.6 % |
| crc32 | 9785 | 6955 | -28.9 % | -19.3 % | -29.8 % | -19.0 % |
| qsort | 7188 | 6172 | -14.1 % | -14.1 % | -8.6 % | -7.2 % |
| matmul | 4959 | 4293 | -13.4 % | -20.0 % | -0.3 % | -1.8 % |
| sieve | 6117 | 6053 | -1.0 % | -23.5 % | -0.4 % | -0.5 % |
| listchase | 2786 | 2323 | -16.6 % | -0.1 % | -20.0 % | -0.1 % |
| mixedint | 4835 | 4654 | -3.7 % | -4.9 % | -2.5 % | -1.7 % |
| trap | 10032 | 9834 | -2.0 % | 0.0 % | -2.0 % | -0.0 % |
| fmatmul | 4624 | 4134 | -10.6 % | -8.3 % | -4.6 % | -11.6 % |
| fpmix | 4131 | 4122 | -0.2 % | -0.2 % | +0.0 % | -0.8 % |
| geomean | | | -9.7 % | -9.6 % | -7.9 % | -4.2 % |

No kernel gets slower on the SoC, and instret is unchanged on every row. The flat SRAM harness, where fetch and data
share one bus, loses 2.6 % on S `memcpy` (not gated: the SoC decides, as for the station).

- The O4.0 model said -10.6 % (M) and -14.5 % (S) against the core before the station, which is -9.8 % and -12.2 %
  against O1: the M figure lands within 0.1 point. S mode falls short by 2.6 points, nearly all of it `sieve` (the
  model -44.6 %, measured -23.5 %) and `matmul`, whose fetch the model copied from a one-wide trace (its frontend
  residuals) rather than modelled. OX.0 refits the model on traces of the two-wide core.
- `sieve` M and `listchase` S barely move: two retirements a cycle need two instructions a cycle from the frontend
  and work the one memory engine does not hold up (sieve M's loop straddles two dwords, see O4.0).
- O4f (`QV_PIPE_SB_YIELD_READY`, default 0): the store buffer's drain yields only to a load near the head, no longer to
  any memory op that is ready (P9d's rule, `=1`). At two-wide the trap handler's restores reached the LSU while one of
  its saves was still in the buffer; the drain kept yielding to the five restores that did not match it, and the sixth,
  which did, then waited a beat. `trap` M 10034 to 9834 cycles (-2.0 %), S back to O1's; every other row identical; at
  one-wide the cycles are identical either way (the side counters move, so it is the fourth knob of "every O4 knob at
  1").
- The Sv39 loop of `core_sv39_cpi_tb`: 3198 cycles in M mode and 3262 in S mode under Sv39 (O1: 3304 and 3311).

## What each milestone of the complete core would buy (OX.0, branch `OOO`)

Measured on the two-wide core before O3 was built, and again on the core with O3 (the table below), to order O8,
O5/6 and O7 (O3 came first by plan: every later structure kills speculative work with its network):
- The monitor (`5dced9c`, `8b14608`) traces both commit channels and both dispatch slots (`+ILPTRACE`: issue cycle,
  slot, channel, the cycle the first dword reached the fetch buffer, a D$ refill), keeps a slot stack (two commit
  slots a cycle in exclusive classes) and the milestones' upper bounds (branches in flight, how long a resolved
  mispredict waited for commit, D$ and I$ misses) in `_ox.csv`; the six CSVs keep their schema. `run_perf.sh --memlat
  L` (`05fd38f`) swaps in a memory with latency on the cache configuration (at L=1 it reproduces the cache rows
  exactly). `ilp.py --fit o4 --set ox` (`e9cceac`, `7a857e7`, `fd73467`) fits the model on traces of the two-wide core
  (a unit's latency from its issue, the pair rules in the fit too), and `--fit o3 --set o8` (`f3dc834`) on traces of
  the core with O3, with the frontend modelled per branch from `brpred.py`'s replay of the BTB, the aligner and the
  predictors (`99ab21c`).
- Validation, runs of the two-wide core with one knob changed (one-wide, the station off, the store buffer at 2,
  streaming fetch off): the model is within 1.3 points of the measured geomean in every row and mode; the worst
  kernels are one-wide `crc32` (2.8 / 3.6 points), `qsort` with streaming off (5.2 / 7.5) and S `memcpy` with a
  2-entry buffer (6.7: an early load meeting a drain beat, whose early start the model takes from the trace).

Rule D1 (geomean cycle change on the SoC, mean of M and S, at L=1, the memory as built; and at L=20, a memory 20
cycles away), each milestone on top of O3:

| milestone | L=1 M | L=1 S | L=20 M | L=20 S |
|---|---|---|---|---|
| O8: the window aligner, the BTB's counter, gshare | -11.4 % | -10.8 % | -3.3 % | -4.1 % |
| ... and 16-byte fetch | -14.5 % | -10.7 % | -3.3 % | -4.0 % |
| O5/6: out-of-order memory with a non-blocking D$ (as modelled then) | -7.4 % | -8.7 % | -7.3 % | -8.1 % |
| O7: ROB 16, RS 8 | -1.4 % | -2.3 % | -3.1 % | -3.1 % |
| no mispredicts at all (the predictors' bound) | -19.5 % | -15.9 % | -4.5 % | -5.5 % |

- O8 first, then O5/6, then O7. At L=20 O5/6 leads O8 by 4.0 points, under the 5 at which the platform question would
  have been asked. O7 last: on the core before O3 the model gave it 1.8 points alone and 9.2 on top of the others,
  and a milestone worth under half its share on top waits.
- D5: gshare (12 bits of history, 4,096 counters). A TAGE-lite cut mispredicts by about 15 % more than gshare, under
  the 25 % that would have chosen it. D7: restarting fetch in the mispredict's writeback cycle is worth 1.4 points,
  so it ships (`QV_PIPE_XR_EARLY`).
- Measured afterwards (D8): O3 -3.2 / -3.6 % against -3.2 / -3.8; O8 -11.2 / -10.4 % against -11.4 / -10.8. O5/6's
  figure was mostly the model's two engines sharing one blocking D$, which O5.0 fixed: the D$ inside the core with the
  8-entry queue measured -14.2 / -16.9 % on top of O8, and the rest of O5/6 was worth 0.0 at ROB 8 (see O5a). O7 measured -2.6 / -3.8 % on top of all
  of it (see "The big window").

## Recovery at execute (O3, branch `OOO`)

A mispredicted branch recovers when it writes back instead of when it retires (`QV_PIPE_EXEC_REDIRECT`), and fetch
restarts in that very cycle, straight from the branch unit (`QV_PIPE_XR_EARLY`); the kill of everything younger is the
next cycle. Both default to 1 since O3i, whose six CSVs are this table's new column; with them at 0 the CSVs are O4's
byte for byte. Cycles against O4:

| kernel | M SoC | S SoC | M flat SRAM | S flat SRAM |
|---|---|---|---|---|
| memcpy | 760 -> 739 (-2.8 %) | 770 -> 749 (-2.7 %) | -0.1 % | -0.6 % |
| crc32 | 6955 -> 6826 (-1.9 %) | 8100 -> 7971 (-1.6 %) | -1.9 % | -1.6 % |
| qsort | 6172 -> 5609 (-9.1 %) | 6514 -> 5857 (-10.1 %) | -5.8 % | -6.9 % |
| matmul | 4293 -> 4199 (-2.2 %) | 4033 -> 3809 (-5.6 %) | -0.2 % | -4.0 % |
| sieve | 6053 -> 6029 (-0.4 %) | 4696 -> 4672 (-0.5 %) | -0.2 % | -0.2 % |
| listchase | 2323 -> 2318 (-0.2 %) | 2834 -> 2828 (-0.2 %) | -0.0 % | -0.0 % |
| mixedint | 4654 -> 4353 (-6.5 %) | 4691 -> 4390 (-6.4 %) | -0.9 % | -0.0 % |
| trap | 9834 -> 9833 (-0.0 %) | 10446 -> 10445 (-0.0 %) | -0.0 % | -0.0 % |
| fmatmul | 4134 -> 3799 (-8.1 %) | 4277 -> 3922 (-8.3 %) | -1.4 % | -5.1 % |
| fpmix | 4122 -> 4113 (-0.2 %) | 4131 -> 4122 (-0.2 %) | -0.3 % | -0.3 % |
| geomean | -3.2 % | -3.6 % | -1.1 % | -1.9 % |

instret is unchanged on every row. The recovery at execute alone (the restart registered, a cycle later) was -1.8 %
(M, SoC); the early restart adds 1.4 points (M) and 1.3 (S), what the OX.0 model said (rule D7). What it saves is the
wait of a mispredicted branch behind older work, so the gain is on the kernels that mispredict (`qsort`, `fmatmul`,
`mixedint`); `trap`, `listchase` and `fpmix` hardly do.

## The window aligner (O8b, branch `OOO`)

`qv_align2` (`QV_PIPE_ALIGN_WIN=1`, the default since O8 closed) aligns over two fetch-buffer entries: the head dword and
the one behind it when that one is its sequential successor. The two slots take any two instructions that start and
end in that 16-byte window, so a 32-bit instruction crossing a dword goes out with the one before it instead of costing
a cycle of its own, and an instruction from the next dword can pair with one from the head. Fetch pops one or two
entries a cycle, and, with the window, sends a request from an idle bus in the cycle it issues it (`IDLE_GO`): a
redirect that found the bus idle otherwise started its fetch a cycle later than one that found a stale answer
streaming (trap S was +1.9 % before it). With the knob off the six CSVs are byte-for-byte O3's. Cycles, SoC, then the
change in the other builds, against O3 (`QV_PIPE_EXEC_REDIRECT=1 QV_PIPE_XR_EARLY=1`):

| kernel | M, O3 | M, O8b | change | S change | M, sram | S, sram |
|---|---|---|---|---|---|---|
| memcpy | 739 | 733 | -0.8 % | -1.3 % | -1.0 % | -2.6 % |
| crc32 | 6826 | 6586 | -3.5 % | -11.1 % | -1.9 % | -9.5 % |
| qsort | 5609 | 5395 | -3.8 % | -2.2 % | -1.5 % | -1.9 % |
| matmul | 4199 | 3431 | -18.3 % | -5.4 % | -11.5 % | -4.0 % |
| sieve | 6029 | 4610 | -23.5 % | -30.1 % | -5.7 % | -2.7 % |
| listchase | 2318 | 2318 | +0.0 % | +0.0 % | +24.9 % | +0.0 % |
| mixedint | 4353 | 4241 | -2.6 % | -4.1 % | -3.5 % | -8.1 % |
| trap | 9833 | 9833 | +0.0 % | -0.0 % | +0.0 % | -0.0 % |
| fmatmul | 3799 | 3569 | -6.1 % | -1.9 % | -4.8 % | +9.4 % |
| fpmix | 4113 | 4114 | +0.0 % | +0.0 % | +0.1 % | +0.0 % |
| geomean | | | -6.2 % | -6.1 % | -0.9 % | -2.1 % |

instret is unchanged on every row.

- The O8.0 model said -6.5 % (M) and -5.9 % (S) for the window on the O3 core; measured -6.2 % and -6.1 % (D8: within
  2 points).
- `fpmix` M on the SoC is one cycle slower (4113 to 4114), the only SoC row that loses: its window has one I$ miss, and
  that refill takes a cycle more (the stack's `ic_cyc` 29 to 30; the ROB runs empty 4 cycles instead of 2). The rest of
  the kernel is the FP divider's (`blk_fpu` 3758 of 4114 cycles), which the frontend cannot touch.
- The flat SRAM harness, where fetch and data share one single-ported SRAM through `wb_arbiter2`, loses 24.9 % on M
  `listchase` and 9.4 % on S `fmatmul` (not gated: the SoC decides). Neither is fetch doing more: the same dwords are
  fetched (1030 against 1031 buffer pushes on `listchase`), but the LSU waits for fetch's beat far more often (the
  stack's `bus_wait`: 204 to 1022 cycles on `listchase`, 240 to 750 on `fmatmul`). `listchase`'s loop is two dwords
  and two dependent loads; with the old aligner fetch ran two iterations ahead in a burst (streaming) while the loads
  waited for their data, and the loads then went back to back. The window aligner delivers the first load to the LSU a
  cycle sooner, it is ready at fetch's next answer, fetch yields (`FETCH_YIELD`) instead of streaming, and the loop
  locks into fetch and load beats taking turns: 8 cycles an iteration against 6.4. The S build of the same loop, laid
  out one halfword differently, is unchanged (3591 cycles either way), and the SoC, where fetch has its own path to the
  I$, is unchanged too. A yield that also holds back a new fetch request while the LSU waits would undo it on this
  harness only; not done (no SoC effect).

## The BTB's direction counter (O8c, branch `OOO`)

`QV_PIPE_BTB_CTR=1` (the default since O8 closed): a BTB entry keeps whether its branch is conditional and a 2-bit
direction counter. A taken branch that is not the entry's own replaces it at 2, a taken one that is counts up, a
conditional that falls through counts down (and keeps its entry: before, it removed it), and a conditional entry steers
fetch only while its counter says taken. A loop that exits keeps its entry for the next time it runs; a branch that
mostly falls through stops steering fetch past code it runs. The BTB learns which branches are conditional from
commit's history-table strobe, so commit is unchanged. Return entries in the BTB were left out: the model gives them
0.1 (M) and 0.2 (S) points. Cycles, SoC, then the change in the other builds, against O8b:

| kernel | M, O8b | M, O8c | change | S change | M, sram | S, sram |
|---|---|---|---|---|---|---|
| memcpy | 733 | 727 | -0.8 % | +0.0 % | -1.5 % | -2.4 % |
| crc32 | 6586 | 6463 | -1.9 % | -3.5 % | -1.9 % | -5.2 % |
| qsort | 5395 | 5307 | -1.6 % | -1.3 % | -2.8 % | -2.9 % |
| matmul | 3431 | 3388 | -1.3 % | -2.3 % | +3.4 % | -5.4 % |
| sieve | 4610 | 4554 | -1.2 % | -2.4 % | +1.9 % | -3.1 % |
| listchase | 2318 | 2318 | +0.0 % | +0.0 % | +0.0 % | +0.0 % |
| mixedint | 4241 | 3997 | -5.8 % | +0.0 % | -2.6 % | -6.2 % |
| trap | 9833 | 9833 | +0.0 % | +0.0 % | +0.0 % | +0.0 % |
| fmatmul | 3569 | 3561 | -0.2 % | -0.4 % | -5.2 % | -15.4 % |
| fpmix | 4114 | 4114 | +0.0 % | +0.0 % | +0.0 % | +0.0 % |
| geomean | | | -1.3 % | -1.0 % | -0.9 % | -4.2 % |

instret is unchanged on every row, and no SoC row is slower. Against O3 the window and the counter together are
-7.4 % (M) and -7.0 % (S); the O8.0 model said -7.8 % and -7.3 %. The flat SRAM harness loses on M `matmul` (+3.4 %)
and `sieve` (+1.9 %): the same mispredicts, but their refills wait behind loads on the shared bus (`matmul`'s empty ROB
after a mispredict, `ear_mispred`, 228 to 414 cycles).

## Global history (O8a, gshare, branch `OOO`)

`QV_PIPE_GSHARE_H=12` (the default since O8 closed): a 4096-entry table of 2-bit counters indexed by the branch's pc
XOR the last 12 conditional outcomes, read in the aligner beside the per-pc history table. Only a counter that is
strong (00 or 11) overrides the history table; a weak one leaves the old prediction. The speculative history is
shifted in the aligner (at most one conditional branch an aligner cycle, `ONE_COND`); each instruction carries the
history before it, so a recovery at execute puts back the branch's own history plus its resolved direction, and a
commit flush copies the committed history. A branch predicted taken to its own fall-through counts as not taken. At
every training commit the core checks (simulation and formal) that the instruction's snapshot equals the committed
history, so every lockstep and regression run checks the history too. Cycles, SoC, then the change in the other
builds, against O8c:

| kernel | M, O8c | M, O8a | change | S change | M, sram | S, sram |
|---|---|---|---|---|---|---|
| memcpy | 727 | 727 | +0.0 % | +0.0 % | +0.0 % | +0.0 % |
| crc32 | 6463 | 5465 | -15.4 % | -16.4 % | -15.3 % | -16.2 % |
| qsort | 5307 | 5263 | -0.8 % | -0.5 % | -0.3 % | -0.3 % |
| matmul | 3388 | 2967 | -12.4 % | -8.4 % | -6.7 % | -4.9 % |
| sieve | 4554 | 4563 | +0.2 % | +0.3 % | +0.1 % | +0.3 % |
| listchase | 2318 | 2318 | +0.0 % | +0.0 % | +0.0 % | +0.0 % |
| mixedint | 3997 | 3764 | -5.8 % | -5.4 % | -2.7 % | -0.9 % |
| trap | 9833 | 9833 | +0.0 % | +0.0 % | +0.0 % | +0.0 % |
| fmatmul | 3561 | 3402 | -4.5 % | -4.3 % | -3.9 % | -0.1 % |
| fpmix | 4114 | 4114 | +0.0 % | +0.0 % | +0.0 % | +0.0 % |
| geomean | | | -4.0 % | -3.6 % | -3.0 % | -2.3 % |

instret is unchanged on every row. Against O3 the window, the counter and gshare together are -11.2 % (M) and -10.4 %
(S) on the SoC; the O8.0 model said -11.4 % and -10.8 %. `sieve` is 9 cycles slower (+0.2 % M, +0.3 % S): a few
warm-up branches that the history table had right are taken over by strong gshare counters trained on another path.
Every gshare variant left one kernel a few cycles slower while the geometric mean gained about 4 %; such a step may
lose up to 0.3 % on one SoC kernel (a rule decided 2026-11-15; `fpmix` M's one cycle under O8b is the other case).
Letting weak counters override too made `trap` S 10 cycles slower and was not kept.

16-byte fetch (O8d) was not built: the model's M gain is `sieve` alone, `qsort` gets 1.3 % (M) and 2 % (S) slower,
and the S geometric mean does not move.

## The D$ inside the core and an 8-entry queue (O5a, branch `OOO`)

`QV_PIPE_DCACHE=1` (the default since O5/6 closed, with `QV_PIPE_LSQ_DEPTH=8`): a 2 KiB direct-mapped, write-through, no-allocate D$ (`qv_dc`, 64
lines of 32 bytes) beside the LSU instead of on the bus. A plain load from RAM that could start its access (at the
head, or early: translated, aligned, allowed, no store-buffer match) is answered in that very cycle when the D$ holds
its dword, and the LSU takes the next op in the same cycle, so the engine does one load a cycle; a miss refills its line
over the memory port (4 beats, the other masters wait) and the load completes with the refill's dword. The store
buffer's beats update a held line in their response cycle; the LSU's own writes that do not go through the buffer (an
SC, an AMO's write, a Program Buffer store) and the Debug Module's writes (a snoop from `soc.sv`) empty their line. In
the SoC the D$ on the bus (`cache_complex`'s `dcache0`) is then left out (`DC_EN 0`). With the D$ inside, the queue's
early lookup of the next op's translation is handed to the engine in the very cycle the engine takes it (`XL_FWD`):
without it a translated load paid its own lookup cycle in S mode. The queue grows to 8 (`QV_PIPE_LSQ_DEPTH=8`): it is
what `trap` gains from out-of-order memory at this window (4 points). With the knobs off the six CSVs are byte-for-byte
the committed ones. Cycles against the shipping core (O3 + O8), the D$ and the 8-entry queue on:

| kernel | M SoC | S SoC | M flat SRAM | S flat SRAM |
|---|---|---|---|---|
| memcpy | 727 -> 499 (-31.4 %) | 739 -> 508 (-31.3 %) | -17.3 % | -22.3 % |
| crc32 | 5465 -> 5458 (-0.1 %) | 5716 -> 5589 (-2.2 %) | -1.7 % | -3.8 % |
| qsort | 5263 -> 4981 (-5.4 %) | 5625 -> 5221 (-7.2 %) | -14.9 % | -15.6 % |
| matmul | 2967 -> 2699 (-9.0 %) | 3228 -> 2714 (-15.9 %) | -42.4 % | -39.1 % |
| sieve | 4563 -> 4549 (-0.3 %) | 3195 -> 3176 (-0.6 %) | -3.1 % | -6.9 % |
| listchase | 2318 -> 1754 (-24.3 %) | 2828 -> 1807 (-36.1 %) | -56.3 % | -49.4 % |
| mixedint | 3764 -> 2746 (-27.0 %) | 3982 -> 2760 (-30.7 %) | -27.0 % | -25.0 % |
| trap | 9833 -> 8036 (-18.3 %) | 10441 -> 8644 (-17.2 %) | -18.1 % | -17.0 % |
| fmatmul | 3402 -> 2767 (-18.7 %) | 3666 -> 3025 (-17.5 %) | -37.5 % | -32.2 % |
| fpmix | 4114 -> 4103 (-0.3 %) | 4122 -> 4111 (-0.3 %) | +1.0 % | +1.3 % |
| geomean | -14.2 % | -16.9 % | -24.1 % | -22.6 % |

instret is unchanged on every row. The O5.0 model said -14.7 % (M) and -16.9 % (S) on the SoC (D8 holds). The flat
SRAM's fpmix is 40 and 51 cycles slower, all of them the head waiting on the FP unit (`blk_fpu` 3719 -> 3760): with
its loads answered sooner, pipelined FP ops reach the FP unit's one writeback port in the cycles a finished divide wants
it, and the pipeline wins that port. The flat SRAM is reported, not gated.

### What the rest of O5/6 would buy (O5.0)

`ilp.py --fit o8 --set o5` on traces of the shipping core, the frontend modelled (`fe8`: the window aligner replays
the traces within 0.1 %), validated against runs of the core with one memory knob changed and against `run_perf.sh
--oracle dc` (the D$ arm with a D$ that never misses). In M mode every validation row is within 1 point of its
measurement on the geomean (HANDOFF 0 +9.5 / +9.7 %, LSQ 2 +1.8 / +1.2 %, EARLY_ST 0 +0.4 / +0.9 %, SB 8 -0.1 /
+0.0 %, the oracle -18.1 / -17.1 %); the worst kernels are `matmul` at LSQ 2 (5 points) and `mixedint` in the oracle
(4.8). In S mode the rows miss by 3 to 4 points (HANDOFF 0 +13.8 / +9.8 %, EARLY_ST 0 +7.5 / +4.3 %, LSQ 2 +1.4 /
+5.1 %: `sieve` and `listchase`, whose translated accesses the model times from the trace); the oracle is within 0.5
(-20.5 / -20.0 %) when it runs with the D$ knob on, so that the queue hands its lookup to the engine as the D$ that
ships does (`XL_FWD`; without it every translated hit paid a lookup cycle and the oracle measured -13.3 %). The D$ that
ships measures what the model said (-16.9 % against -16.9 %). The decisions below rest on M mode and on those
measurements. The oracle's cycles are `oracle_dc_pipe[_s].csv`. Three of the model's earlier assumptions were wrong and are fixed: two engines could both use one
blocking D$ (the OX.0 figure for O5/6, -7.4 %, came mostly from `listchase` doing that), forwarding never took a store
from the buffer, and a hit held the D$ two cycles. Geometric mean against the shipping core, SoC, M / S:

| configuration | L=1 M | L=1 S | L=20 M | L=20 S |
|---|---|---|---|---|
| the D$ inside the core (`dc`) | -14.3 % | -16.6 % | -10.1 % | -11.9 % |
| ... never missing (the oracle's bound) | -18.1 % | -20.5 % | -30.6 % | -32.3 % |
| ... and the queue at 8 (what ships) | -14.7 % | -16.9 % | -10.1 % | -11.9 % |
| a pipelined engine on the bus instead | -7.5 % | -8.1 % | -1.6 % | -2.8 % |
| `dc` + forwarding from the queue and the buffer | -14.3 % | -16.6 % | -12.7 % | -14.7 % |
| `dc` + critical word first | -14.9 % | -17.2 % | -11.5 % | -13.2 % |
| `dc` + misses that do not block (4 MSHRs) | -14.4 % | -16.8 % | -10.2 % | -12.1 % |
| `dc` + out-of-order memory issue (O6a, queue 8) | -14.7 % | -16.9 % | -10.1 % | -11.9 % |
| ... + forwarding and speculative loads (O6b) | -14.7 % | -16.9 % | -12.7 % | -14.7 % |
| O6a + forwarding + a second D$ port and engine | -14.8 % | -18.0 % | -13.2 % | -15.7 % |
| everything (O6a + O6b, forwarding, CWF, 2 MSHRs) | -16.1 % | -18.4 % | -15.9 % | -17.4 % |

- The D$ inside the core is the lever (rule D4: well past 2 points); it ships, with the queue at 8.
- Out-of-order memory issue (loads in program order among themselves, past stores) buys 0.0 over the in-order engine
  with an 8-entry queue on every kernel: the whole gain of `dc ooo` over `dc` is the queue's size (`trap`, 4 points).
  Loads passing loads, speculative loads, forwarding and a memory-dependence predictor buy 0.0 as well at L=1 (rules
  M1, M2, M3 fail).
- Critical word first (0.6 points) and misses that do not block (0.1-0.2) fail M4 and M5 at L=1; at L=20 forwarding
  is worth 2.6-2.8 points and critical word first with two MSHRs about 3, which the platform (a 1-cycle SRAM behind
  the SoC) does not have.
- A second D$ port: 0.1 (M) and 1.1 (S) points (M6: under 2).
- Sizes (D2): the queue at 8 (`trap` gains 4 points from 4 to 8), the D$ at 2 KiB (1 KiB loses 4 points on
  `listchase`, 4 KiB gains nothing: the kernels' misses are all compulsory).
- The user's decision (2026-11-15): ship the D$ and the 8-entry queue, record the rest as measured not worth it at
  this window, and go on to O7. Out-of-order memory issue and speculative loads are modelled again at the big window
  (see "The big window").

## The big window (O7, branch `OOO`)

The ROB's package depth and tag width come from `QV_ROB_MAX` (32 since O7c, 8 before), the ROB itself from
`QV_PIPE_ROB_DEPTH` (default: the package depth), the station from `QV_PIPE_RS_DEPTH` (8 since O7c) and the queue from
`QV_PIPE_LSQ_DEPTH`. Only the sizes change: the station is still one collapsing queue, a recovery still rebuilds the
producer tables from the surviving ROB entries. With `QV_ROB_MAX=8 QV_PIPE_RS_DEPTH=4` the six CSVs are O5/6z's byte
for byte. Seven points on the
shipping core with the D$ (O3 + O8 + O5a: ROB 8, RS 4, LSQ 8), geomean cycles against it:

| window | M SoC | S SoC | M flat SRAM | S flat SRAM |
|---|---|---|---|---|
| ROB 16, RS 8, LSQ 8 | -2.2 % | -3.4 % | -1.6 % | -2.6 % |
| ROB 32, RS 4, LSQ 16 | -2.3 % | -3.3 % | -1.2 % | -2.0 % |
| **ROB 32, RS 8, LSQ 8** | **-2.6 %** | **-3.8 %** | **-1.7 %** | **-2.8 %** |
| ROB 32, RS 8, LSQ 16 | -3.0 % | -4.1 % | -1.7 % | -2.8 % |
| ROB 64, RS 8, LSQ 16 | -3.1 % | -4.3 % | -1.7 % | -2.8 % |
| ROB 64, RS 16, LSQ 32 | -3.5 % | -4.6 % | -1.8 % | -2.9 % |

Rule D2 (the smallest power of two where doubling gains under 0.5 points on the geomean and under 2 on every kernel,
SoC, M and S):
- ROB 32: 16 to 32 gains 0.4 points (M and S) but 2.7 / 2.6 on `fmatmul`; 32 to 64 gains 0.1 / 0.2, at most 1.2
  (`memcpy`).
- RS 8: 4 to 8 gains 0.7 / 0.8 (`fpmix` 3.4 and 3.6, `crc32` 2.3 and 4.3). 8 to 16 was measured only together with
  the queue from 16 to 32, at ROB 64: 0.4 / 0.3, and 2.6 / 2.5 on `memcpy`, which never holds a station entry (the
  queue's share); the model gives the station's own 0.1 / 0.0 (`crc32` 0.5).
- LSQ 8: 8 to 16 gains 0.4 / 0.3, at most 1.8 (`memcpy`).

What ships at O7c, against O5a:

| kernel | M SoC | S SoC | M flat SRAM | S flat SRAM |
|---|---|---|---|---|
| memcpy | 499 -> 484 (-3.0 %) | 508 -> 486 (-4.3 %) | +0.0 % | +0.0 % |
| crc32 | 5458 -> 5334 (-2.3 %) | 5589 -> 5348 (-4.3 %) | -2.3 % | -4.4 % |
| qsort | 4981 -> 4895 (-1.7 %) | 5221 -> 5083 (-2.6 %) | -1.0 % | -1.5 % |
| matmul | 2699 -> 2657 (-1.6 %) | 2714 -> 2666 (-1.8 %) | +0.0 % | -0.1 % |
| sieve | 4549 -> 4547 (-0.0 %) | 3176 -> 3173 (-0.1 %) | +0.0 % | +0.0 % |
| listchase | 1754 -> 1747 (-0.4 %) | 1807 -> 1805 (-0.1 %) | +0.0 % | -0.2 % |
| mixedint | 2746 -> 2746 (+0.0 %) | 2760 -> 2747 (-0.5 %) | +0.0 % | -0.1 % |
| trap | 8036 -> 8036 (+0.0 %) | 8644 -> 8644 (+0.0 %) | +0.0 % | +0.0 % |
| fmatmul | 2767 -> 2419 (-12.6 %) | 3025 -> 2462 (-18.6 %) | -9.8 % | -16.4 % |
| fpmix | 4103 -> 3937 (-4.0 %) | 4111 -> 3938 (-4.2 %) | -4.0 % | -4.1 % |
| geomean | -2.6 % | -3.8 % | -1.7 % | -2.8 % |

instret is unchanged on every row, and no kernel is slower in any configuration. The model (`ilp.py` on O5.0's
traces with the window knobs, on top of the D$) said -3.3 % (M) and -4.0 % (S) for this point (D8 holds). Fitted the
other way, on traces of this point (`ilp.py --fit o7`), it reproduces the five other points with a ROB of 16 or more
within about 0.1 points of geomean in both modes, once the error of its own frontend model is set aside (`fe8` replays the
traces 1.4 / 1.1 % fast, `mixedint` by 6.8 points); at ROB 8 it misses `crc32` (+52 % against +2.3 %).

How full the window gets (`_ox.csv`, SoC, M mode; mean and largest occupancy of the ROB and the station, and the share
of cycles dispatch is held by a full ROB (`is_rob`), a full station (`is_rs`), room for only one of a pair (`rob_one`)
or a full queue (`is_lsq`)):

| kernel | ROB 8, RS 4: ROB | RS | is_rob | rob_one | ROB 32, RS 8, LSQ 8: ROB | RS | is_rob | is_lsq |
|---|---|---|---|---|---|---|---|---|
| memcpy | 4.2 / 8 | 0.0 / 1 | 14.2 % | 0.0 % | 8.1 / 21 | 0.0 / 1 | 0.0 % | 11.2 % |
| crc32 | 5.8 / 7 | 2.2 / 4 | 0.0 % | 4.7 % | 11.1 / 13 | 6.4 / 8 | 0.0 % | 0.0 % |
| qsort | 3.0 / 8 | 0.3 / 3 | 1.6 % | 5.8 % | 3.4 / 23 | 0.4 / 4 | 0.0 % | 0.2 % |
| matmul | 5.1 / 8 | 0.9 / 2 | 3.3 % | 1.0 % | 6.4 / 32 | 1.1 / 8 | 0.3 % | 0.8 % |
| sieve | 3.0 / 8 | 0.3 / 2 | 0.1 % | 0.0 % | 3.0 / 15 | 0.3 / 2 | 0.0 % | 0.0 % |
| listchase | 4.2 / 8 | 0.2 / 1 | 12.8 % | 0.6 % | 6.8 / 20 | 0.7 / 4 | 0.0 % | 12.2 % |
| mixedint | 4.0 / 8 | 0.2 / 2 | 0.4 % | 2.2 % | 4.0 / 10 | 0.2 / 2 | 0.0 % | 0.0 % |
| trap | 3.3 / 8 | 0.4 / 4 | 0.2 % | 5.1 % | 3.3 / 25 | 0.4 / 4 | 0.0 % | 0.0 % |
| fmatmul | 6.2 / 8 | 0.1 / 2 | 9.8 % | 21.3 % | 23.4 / 32 | 2.3 / 5 | 0.7 % | 8.9 % |
| fpmix | 5.6 / 8 | 3.7 / 4 | 3.0 % | 3.9 % | 14.1 / 32 | 7.9 / 8 | 1.4 % | 0.0 % |

- `fmatmul` is the kernel the window is for: at ROB 8 dispatch waits on a full ROB in 10 % of its cycles and the ROB
  has room for only one of a pair in 21 % more; at 32 it holds 23 entries on average.
- `memcpy` and `listchase` trade a full ROB for a full queue: at LSQ 8 dispatch waits on the queue in 11-12 % of their
  cycles, and a 16-entry queue removes that for 1.8 and 0.4 points (under D2's bar).
- `fpmix` keeps a full station in 89 % of its cycles at RS 4 and at RS 8: its divides wait for the one FP
  divide/square-root unit and the entries behind them are what the extra four buy (4 points). That is the only kernel
  where `is_rs` reaches 2 %, so the station stays one unified queue (O7 Decision 1).
- `sieve`, `mixedint` and `trap` hold 3 to 4 entries on average at either size: the window is not what limits them.

### O5/6 at the big window (O7 Decision 5)

O5.0 measured the rest of O5/6 at ROB 8, where nothing but the queue's size paid. On the traces of ROB 32, RS 8, LSQ 8
(`ilp.py --fit o7 --set o7`, each configuration against the replayed frontend, `fe8`), points of geomean, M / S, and
the kernel that gains most:

| configuration | M | S | most |
|---|---|---|---|
| out-of-order memory issue, loads in program order (O6a) | 0.2 | 0.2 | `fmatmul` 2.3 / 2.2 |
| ... loads passing loads | 0.2 | 0.2 | `fmatmul` 2.3 / 2.2 |
| forwarding from the queue and the buffer | 0.0 | 0.0 | `qsort` 0.2 / 0.3 |
| O6a + forwarding + a store's address before its data (O6a's split) | 1.0 | 1.0 | `fmatmul` 9.7 / 9.3 |
| O6a + forwarding + speculative loads (O6b, any predictor or none) | 1.0 | 1.0 | `fmatmul` 9.7 / 9.3 |
| ... with the queue at 16 | 1.4 | 1.4 | `fmatmul` 11.2 / 11.3 |
| critical word first | 0.5 | 0.5 | `memcpy` 2.1 / 2.1 |
| misses that do not block (2 or 4) | 0.3 | 0.3 | `listchase` 1.3 / 1.3 |
| O6a + a second D$ port and engine | 0.8 | 1.0 | `fmatmul` 4.9 / 4.5 |

- M1 fails (out-of-order issue 0.2 points, at most 2.3 on a kernel, against 1 and 3), and so does M3 (speculative
  loads 0.7 / 0.7 over O6a with forwarding, against 1); M2, M4, M5 and M6 fail as at ROB 8. O7 Decision 5 asks again
  only if one of M1 and M3 passes, so O6 stays unbuilt, as recorded after O5.0.
- What the big window changes is `fmatmul`: in the model its loads wait behind older stores that wait for their data,
  and a store's address known before its data (M3a: within 0.5 points of speculation, here the same) lets them go;
  together with out-of-order issue that is 9-10 points there and 1 point on the geomean.

## Three and four wide (W.0, branch `OOO`)

What would a core wider than two buy? Measured with the model only, no RTL (asked 2026-11-25), on traces of the
shipping core (`c4b4fe8`; its run reproduced the committed `baseline_pipe*.csv`, all eight, byte for byte) and on four
runs of the core with its width knobs at 1 (`QV_PIPE_COMMIT_W`, `QV_PIPE_DISPATCH_W`, `QV_PIPE_ALU_PORTS`, and all three
at 1). The tools: `ilp.py` at any width (`b4f037a`: the pair rules as counts on dispatch and commit groups, ports by
capability, several in-order engines; every older `--fit`/`--set` pair prints byte-identical output, checked again
after each later commit), its W.0 rows (`3902c98`), two fixes the validation found (`377e29b`, `780725f`), `brpred.py`'s
two branches per BTB block and 32-byte blocks (`eca53d6`), and `ilp_width.py` (`421c4be`) for the numbers below.

- **A width** n is n dispatches, n commits, n ALU ports and n pushes into the instruction queue a cycle. Branches and
  multiplies stay on port 0, and every other rule stays the two-wide core's, unless a **rung** lifts it:
  - fetch: `fe16`, `fe32` (16 or 32 bytes a cycle), `bslots2` (two branches per BTB block), `cond2`, `iq16`;
  - memory: `mem2` (two memory ops a group, two engines, two D$ lookups a cycle), `db1` (a drain beat a cycle), `st2`,
    `sb8`;
  - the rest: `br2`, `mul2`, `fp2`, `fpu2`, `rob64`, `rs16`, `lsq16`.
- **Every row runs on the modelled frontend** (FE8 with gshare modelled at the row's block size). The reference is the
  two-wide core so modelled, which replays the traces 1.0 % fast, so the frontend model's error is common to a row and
  its reference.
- **Width gain** is the difference between two widths at the same rungs. A two-wide core can take most rungs too, so
  that difference is what width itself buys.
- Figures are the geomean cycle change on the SoC, the mean of M and S mode.

**Validation.** Downward, the shipping core's fit predicts the four width-1 runs; upward, each width-1 run's fit
predicts the shipping core. Upward is the direction W.0 extrapolates in. Model / measured, each against its own
reference:

| run | down, M | down, S | up, M | up, S |
|---|---|---|---|---|
| one commit a cycle | +37.6 / +35.6 % | +41.4 / +39.5 % | -27.8 / -26.3 % | -26.3 / -28.3 % |
| one dispatch a cycle | +41.8 / +39.3 % | +45.6 / +43.2 % | -29.0 / -28.2 % | -27.0 / -30.2 % |
| one ALU port | +11.5 / +10.5 % | +15.1 / +14.1 % | -10.4 / -9.5 % | -13.2 / -12.4 % |
| all three at 1 | +43.2 / +40.8 % | +47.1 / +44.3 % | -29.7 / -29.0 % | -27.7 / -30.7 % |

- **Two model bugs, found and fixed** (`377e29b`). Before them the one-port fit predicted 2.5 % for a second ALU port
  against 9.5 % measured (crc32 -0.7 % against -39.2 %). Both bugs put a full station's wait into dispatch residuals,
  which a replay with more ports then added back:
  - the station's entries were held to the constraint's issue cycle, not the traced one;
  - a second push in the same cycle did not count against room (`qv_rs` needs `o_room2`, two free).

  The W.0 fits now book ports and entries in the traced issue cycle (`book_iss`); older fits are unchanged.
- **Upward in M, every row is within 1.5 points.**
- **Upward in S, dispatch 1 and width 1 fall 3.2 and 3.0 points short.** memcpy and listchase are the cause (-19 % and
  -17 % predicted, -29 % and -34 % measured): in S their translation is in the residuals, which keep the width-1
  schedule's overlap. This makes S pessimistic on those two kernels.
- **Downward, the rows miss by up to 2.8 points.** crc32 at dispatch 1 is the worst (+81 % against +66 %): dispatch
  residuals that were slack at two-wide become critical at one dispatch a cycle. A wider core gets more slack, not less.
- **Rule W5** therefore decides on M and reports S.

**What it buys** (points against the two-wide reference; negative saves cycles):

| rungs | two-wide | three-wide | four-wide | width gain 2 to 3 | 3 to 4 |
|---|---|---|---|---|---|
| none | 0.0 | -4.5 | -4.9 | -4.5 | -0.4 |
| `fe16` | -1.3 | -10.1 | -11.3 | -8.8 | -1.2 |
| `mem2` | -0.7 | -6.8 | -7.2 | -6.1 | -0.4 |
| `fe16 mem2 db1` | -2.8 | -14.9 | -17.3 | -12.1 | -2.4 |
| `fe16 bslots2 mem2 db1 st2 sb8 lsq16` | -5.0 | -16.6 | -18.8 | -11.6 | -2.3 |
| `fe32 bslots2 mem2 db1 st2 sb8 lsq16 rob64` (three-wide's chosen row) | -5.7 | -17.4 | -20.5 | -11.7 | -3.1 |
| every rung | -5.9 | -17.8 | -21.6 | -11.9 | -3.8 |
| every rung, no group rule, a unit behind every port | -6.2 | -18.8 | -23.2 | -12.6 | -4.4 |

- **The chosen row** (`ilp_width.py chosen`) is the smallest set of rungs within 0.5 points of the width's best row: a
  greedy forward selection, from 16- and from 32-byte fetch, which exclude each other.
- **Leaving each rung out of three-wide's chosen row costs:**
  - fetch back to 8 bytes: 8.6 points (sieve M 31);
  - `mem2`: 5.5 (listchase S 28);
  - `bslots2`: 4.6 (mixedint 32 / 35). At 32 bytes most loops hold two taken branches in a block, and one BTB entry per
    block evicts one of them every iteration;
  - `db1`: 1.3 (trap 7.5);
  - `st2` 0.7 and `sb8` 0.5 (trap 7 and 5), `lsq16` 0.4 (memcpy 2.1), `rob64` 0.2;
  - 16 bytes in place of 32 bytes: 0.7. At 16 bytes, `bslots2` is worth 0.7 (qsort 4.4) and `lsq16` 0.2 (memcpy 1.2-1.5).
- **The other rungs:** `br2`, `cond2`, `iq16`, `rs16`, `mul2`, `fp2` and `fpu2` are each worth 0.2 or less at two-
  and three-wide. At four-wide's chosen row, a second branch unit is worth 0.4 and two predictions a cycle 0.3.
- **Per kernel, three-wide at `fe16 mem2 db1`** (against the reference, M / S; then its width gain):

  | kernel | memcpy | crc32 | qsort | matmul | sieve | listchase | mixedint | trap | fmatmul | fpmix |
  |---|---|---|---|---|---|---|---|---|---|---|
  | three-wide | -25.6 / -25.9 | -0.2 / -0.3 | -11.2 / -6.3 | -22.1 / -22.0 | -31.1 / -1.5 | -27.4 / -28.4 | -30.6 / -30.1 | -5.1 / -4.7 | -3.9 / -4.2 | -0.0 / -0.1 |
  | width gain | -19.8 / -20.2 | -0.3 / -7.1 | -11.9 / -7.7 | -21.5 / -21.4 | -0.5 / -0.9 | -26.2 / -25.3 | -30.6 / -30.1 | -2.5 / -2.3 | -1.0 / -1.0 | -0.0 / -0.0 |

  Width pays on memcpy, matmul, listchase, mixedint and qsort. crc32 (one dependence chain), trap (redirects and
  serialising CSRs), fmatmul and fpmix (the FP divider) gain little or nothing. sieve's M gain comes from fetch, at
  any width: its loop straddles two dwords.
- **At L=20** (`miss_add=20` on these traces: load misses only, as D1 and O5.0 did) width gains 11.3 points at
  `fe16 mem2 db1`, and 10.8 at the chosen row.

**The rules** (W.0 plan, 2026-11-26):
- **W1 passes:** three-wide's width gain is 12.1 points (M 11.8) at `fe16 mem2 db1`, and 11.7 at the chosen row,
  against a bar of 5.
- **W2 fails:** four-wide adds 2.4 points at 16-byte fetch, and 3.1 to 3.8 at the 32-byte rows. That is at the bar of
  3, two widths beyond anything measured, and within a step's validation error.
- **W3** keeps three rungs: wider fetch, `mem2`, and `db1`. Each of the others costs under 1 point.
  - 16 bytes is enough: 32 bytes buys 0.7 more and needs two branches per block.
  - At 16 bytes, two branches per block are worth only 0.7 on the geomean. But without them the two-wide core loses on
    two kernels: crc32 in S by 6.8 % (its loop's two taken branches share a 16-byte block) and qsort by 1 %. That is
    past the 0.3 % a step may lose on one kernel, so the build pairs 16-byte fetch with them ("The track as built",
    below).
  - D2 keeps the window: ROB 32, RS 8, LSQ 8 (at 16-byte fetch the 16-entry queue is 0.2 points and at most 1.5 on a
    kernel).
- **W4 does not fire:** these rungs buy 2.8 points at two-wide, and width buys another 12.1 on top.
- **W6:** results stay in the ROB, which was decided for two-wide, so that question goes back to the user. The counts
  below are what each choice scales with.

| per cycle | two-wide (built) | three-wide, `fe16 mem2 db1` | the same with a merged PRF |
|---|---|---|---|
| decoders, IQ pops / pushes | 2 / 2 | 3 / 3 | 3 / 3 |
| operand reads | RF 4 (+3 FP), ROB lookups 5 | RF 6 (+3 FP), ROB lookups 7 | PRF 15 (two per issue port, three for the FPU), no ROB values |
| result writes | ROB 5 ports, RF 2 at commit | ROB 7 ports, RF 3 at commit | PRF 7 ports, nothing at commit |
| station capture (8 entries) | 6 buses x 3 operands, each a 64-bit capture | 8 buses x 3 operands, 64-bit captures | the same tag compares, no data |
| producer table / rename | 2 claims, 2 clears | 3 claims, 3 clears | map table 7 reads, 3 writes; free list 3 a cycle |
| same-group dependence compares | 3 | 9 | 9 |
| fetch | one 8-byte block, BTB and gshare once | one 16-byte block (a 128-bit I$ and fetch port) | the same |
| memory | 1 queue push, 1 engine, 1 D$ and DTLB lookup, a drain beat per 2 cycles | 2 pushes, 2 engines, 2 D$ and DTLB lookups, a beat a cycle | the same |

**Caveats:**
- Nothing above two-wide can be measured, so these are model predictions. The one-step upward rows are the evidence
  that the generic width code transfers.
- The frontend model has no I$, so the 16- and 32-byte rows are upper bounds. The SoC's I$ and the core's fetch port are
  64 bits wide today.
- mixedint's three-wide gain is probably high by a few points: upward in M the model predicts its width gain 4 points
  high, and the frontend model replays it 6.8 points fast.
- Nothing here measures clock rate or area. A wider dispatch, a 64-bit capture from 8 buses and two D$ lookups are
  timing questions for the RTL plan.

Reproduce: run `run_perf.sh --mode m|s --ilptrace DIR --label w0`, then:
- `ilp.py --traces DIR --base <its CSV> --fit w0 --set w --csv F` gives every row;
- `--fit w0 --set v --validate DIR` gives the downward check;
- `--fit v_w1 ...` gives the upward one, on the width-1 runs' traces and CSVs;
- `ilp_width.py --traces DIR --base-m .. --base-s .. chosen` or `rows fe16,mem2,db1` gives the chosen rows and their
  rungs.

### The track as built (W3.0)

The W3 plan builds the rungs at two-wide first, then the width, in this order:
- **W3a:** a drain beat a cycle.
- **W3b:** 16-byte fetch, with a 32-entry two-way BTB whose 16-byte block may hold two branches (`brpred.py`'s
  `gshare 16B w2 b2`), and a 32-byte fetch buffer.
- **W3c:** the second memory engine.
- **W3e:** three commits at two dispatches.
- **W3f:** three dispatches at two ALU ports.
- **W3g:** the third ALU port.

Each step against the one before it, then cumulative against the two-wide core (`ilp_width.py ... steps`, the model,
SoC, points):

| step | the step, M / S | cumulative, M / S (mean) | cumulative at L=20 |
|---|---|---|---|
| W3a | -0.5 / -0.5 | -0.5 / -0.5 (-0.5) | -0.5 |
| W3b | -4.1 / -0.5 | -4.6 / -1.1 (-2.8) | -3.0 |
| W3c | -0.8 / -1.1 | -5.5 / -2.1 (-3.8) | -4.0 |
| W3e | -0.3 / -0.3 | -5.7 / -2.4 (-4.1) | -4.3 |
| W3f | -11.3 / -11.2 | -17.1 / -13.7 (-15.4) | -14.6 |
| W3g | -0.3 / -0.2 | -17.3 / -13.9 (-15.6) | -14.9 |

| kernel | W3a | W3b | W3c | W3e | W3f | W3g |
|---|---|---|---|---|---|---|
| memcpy | -2.5 / -2.5 | -2.1 / -2.1 | -3.3 / -3.3 | +0.0 / +0.0 | -20.2 / -20.0 | -0.2 / -0.2 |
| crc32 | +0.0 / +0.0 | +0.0 / -0.1 | +0.0 / +0.0 | +0.0 / +0.0 | -0.1 / -0.1 | -0.1 / -0.1 |
| qsort | -0.1 / -0.3 | -2.7 / -2.1 | -0.9 / -0.9 | -0.0 / -0.0 | -9.9 / -6.4 | -1.9 / -1.4 |
| matmul | +0.0 / +0.0 | -0.3 / -0.3 | -0.3 / -0.3 | -0.0 / -0.0 | -21.0 / -21.0 | -0.4 / -0.3 |
| sieve | +0.0 / +0.0 | -30.6 / -0.6 | +0.0 / +0.0 | +0.0 / +0.0 | -0.4 / -0.6 | -0.1 / -0.3 |
| listchase | +0.0 / +0.0 | +0.0 / +0.0 | -1.3 / -3.0 | +0.0 / +0.0 | -26.2 / -25.3 | +0.0 / +0.0 |
| mixedint | +0.0 / +0.0 | +0.0 / +0.0 | +0.0 / +0.0 | +0.0 / -0.0 | -30.6 / -30.1 | +0.0 / +0.0 |
| trap | -2.5 / -2.3 | +0.0 / +0.0 | -0.0 / -0.0 | -2.5 / -2.3 | +0.0 / +0.0 | +0.0 / +0.0 |
| fmatmul | -0.0 / -0.1 | -0.3 / -0.2 | -2.6 / -2.8 | -0.4 / -0.4 | -0.6 / -0.6 | +0.0 / -0.0 |
| fpmix | +0.0 / +0.0 | +0.0 / +0.0 | +0.0 / -0.0 | -0.0 / -0.0 | +0.0 / +0.0 | +0.0 / +0.0 |

These are the predictions each slice's gate checks (D8), per kernel where the step moves one. No step makes a kernel
slower.
- **W3a** is memcpy and trap: their stores no longer wait two cycles a beat.
- **W3b** is sieve M (its loop straddles two dwords), qsort and memcpy.
- **W3c** is memcpy, listchase and fmatmul.
- **W3f** is the width.
- **W3e** alone is worth 0.3 (trap), but three dispatches need three commits.
- **The third ALU port (W3g) is worth 0.25 points** (qsort 1.9 / 1.4), under the 1 point a rung needs (W3). It costs
  the station an eighth bus and the ROB a seventh write port. The user chose on 2026-11-26 to keep it in the plan.

### W3a: a drain beat a cycle (measured)

With `QV_PIPE_SB_PIPE=1` the store buffer presents its next beat in the previous one's response cycle
(`qv_sb.sv`). The SoC's arbiter forwards it then (`wb_arbiter2`'s `PIPE_M0`), and drops a request in a response cycle
only for the Debug Module's SBA, which holds its request. The knob is off until the flip (W3h).

With the knob off, all eight CSVs are byte-identical to the committed ones. Knob on, against them (`_w3.csv`:
`sb_beats` are the buffer's beats in the window, `sb_b2b` those presented in a response cycle, SoC, M mode):

| kernel | M SoC | S SoC | M flat SRAM | S flat SRAM | sb_b2b / sb_beats |
|---|---|---|---|---|---|
| memcpy | 484 -> 478 (-1.2 %) | 486 -> 480 (-1.2 %) | -0.8 % | -1.1 % | 19 / 128 |
| crc32 | +0.0 % | +0.0 % | +0.0 % | +0.1 % | 0 / 0 |
| qsort | -0.0 % | -0.1 % | -3.2 % | -3.3 % | 192 / 330 |
| matmul | +0.0 % | +0.0 % | +0.0 % | +0.0 % | 0 / 64 |
| sieve | +0.0 % | -0.0 % | -5.6 % | +4.6 % | 0 / 1409 |
| listchase | +0.0 % | +0.0 % | +0.0 % | -0.1 % | 0 / 0 |
| mixedint | +0.0 % | +0.0 % | +1.3 % | -2.4 % | 60 / 720 |
| trap | 8036 -> 7833 (-2.5 %) | 8644 -> 8441 (-2.3 %) | -2.5 % | -2.4 % | 1000 / 1200 |
| fmatmul | +0.0 % | +0.0 % | +0.0 % | +0.0 % | 0 / 64 |
| fpmix | +0.0 % | +0.0 % | +0.0 % | +0.0 % | 1 / 2 |
| geomean | -0.38 % | -0.38 % | -1.11 % | -0.48 % | |

- **D8 holds.** The model said -0.5 / -0.5 (W3.0), and no SoC kernel is slower.
- **trap is the prediction exactly** (-2.5 / -2.3): its handler's saves leave in back-to-back beats.
- **memcpy gets half** (-1.2 against -2.5): only 19 of its 128 beats find the next store already in the buffer in
  the response cycle.
- **On the flat SRAM, fetch shares the one memory, and back-to-back beats hold it longer:** sieve S +4.6 %, mixedint
  M +1.3 %. That harness is not gated; the SoC decides, as for the station and O4.

**The gate:**
- Regress: 240 / 240, knob off and on.
- Lint clean.
- `sb_props`: prove, bmc and cover, also at `PIPE` (a beat in a response cycle is the next entry, and is decided in
  it).
- `qv_sb_tb` at `PIPE` (no gap between back-to-back beats; `o_resp_*` name the answered entry).
- Mutants:
  - `run.sh`'s store-buffer mutants re-anchored, and two new ones at `PIPE`, all caught. A third, a next beat that
    ignores the drain's holds, is equivalent at the proof's depth of 2, so it is in `w3a_unit_sb.json` instead,
    which kills 5 of 5.
  - `p9d_unit_sb` 24 / 24 and `o4f_unit_sb` 3 / 3.
- Lockstep, knob on:
  - 200 programs each at delay 0 and 8 in the new `--memcfg-b soc` configuration (the cache topology with the bus D$
    off, as `soc.sv`);
  - 100 each in the flat configuration (its arbiter's `PIPE_M1`), all passing;
  - back-to-back stores at every delay, counted by `lockstep_mem` (883,768 / 1,432,238 and 487,041 / 543,734);
  - with the knob off, 60 each in `soc` at delay 0 and `cache` at delay 8 pass, with none.

### W3b: 16-byte fetch (measured)

With `QV_PIPE_FETCH16=1` the SoC builds the core with `FETCH16`. Fetch asks for the 16-byte block of its pc, and the
I$ answers both of its dwords from one line (`icache.sv`'s `PAIR`, the upper one on `dat_hi_o`). The knob is off until
the flip (W3h). `FETCH16` is a core parameter that the harness sets, not a define: a harness whose memory does not
answer the upper dword keeps 8-byte fetch. Today that is every testbench but `soc.sv` and lockstep's cache
configurations.

- **The fetch buffer still holds dwords.** An answer pushes the block's dwords from the start pc's on, so the
  aligners see what they see today, up to two entries a cycle. A request needs room for two entries. A fault or error
  answer is two fault entries alike, so the buffer always holds what fetch followed.
- **The BTB is not the one W3.0 priced.** It stays dword-indexed, with a second read port for the block's upper dword
  (`qv_btb`'s `i_lk2_pc`), so a block's two branches are two neighbouring entries.
  - A taken branch in the lower dword ends the block there; otherwise the upper dword's hint, or the next block,
    follows.
  - `ilp.py --fit w0 --set w3` prices it (`W3b built`, `W3g built`, against the reference, M / S and their mean). At
    W3b it gives -4.4 / -0.7 (-2.5), against W3.0's -4.6 / -1.0 (-2.8) for the two-way block BTB holding two branches.
    For the whole track (W3g) it gives -17.0 / -13.5 (-15.3), against -17.3 / -13.8 (-15.6). That is 0.3 points, for
    no new structure.
  - Its own step over W3a is -3.9 / -0.2, against W3.0's -4.1 / -0.5.
- **The buffer grows from 4 to 5 entries under `FETCH16`.**
  - At 4, the room a request needs for two entries means sieve M's inner loop is never whole in the buffer. The loop
    is three dwords, and its first instruction crosses into the second. Fetch stalls a cycle each turn, and the
    aligner's stash of that crossing instruction is never hidden, so the loop stays at three cycles (sieve M -0.04 %).
  - At 5 it runs at two (-30.7 %); 6 entries gain 0.2 % more.
  - A 6-entry buffer without `FETCH16` gains nothing: it takes the two together. W3.0's 32-byte buffer is two blocks;
    in dword entries the same reach takes 5.

With the knob off, all eight CSVs are byte-identical to the committed ones, and so are the `_w3.csv` pair's columns.
That pair gains two: `fb_resp` (fetch's answers into the buffer in the window) and `fb_pairs` (those that filled two
entries). Knob on, against the committed CSVs (SoC unless named; W3.0's W3b step is the prediction):

| kernel | M SoC | S SoC | W3.0, M / S | M flat SRAM | S flat SRAM | M `fb_pairs` / `fb_resp` |
|---|---|---|---|---|---|---|
| memcpy | 484 -> 481 (-0.6 %) | 486 -> 483 (-0.6 %) | -2.1 / -2.1 | +0.0 % | +0.0 % | 143 / 287 (410) |
| crc32 | 5334 -> 5325 (-0.2 %) | 5348 -> 5335 (-0.2 %) | +0.0 / -0.1 | +0.0 % | +0.0 % | 1170 / 2459 (3623) |
| qsort | 4895 -> 4794 (-2.1 %) | 5083 -> 4928 (-3.0 %) | -2.7 / -2.1 | +0.0 % | +0.0 % | 1406 / 2467 (3472) |
| matmul | +0.0 % | +0.0 % | -0.3 / -0.3 | +0.0 % | +0.0 % | 619 / 1855 (2398) |
| sieve | 4547 -> 3149 (-30.7 %) | 3173 -> 3171 (-0.1 %) | -30.6 / -0.6 | +0.0 % | +0.0 % | 1535 / 2989 (4454) |
| listchase | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 520 / 521 (1034) |
| mixedint | 2746 -> 2748 (+0.1 %) | 2747 -> 2751 (+0.1 %) | +0.0 / +0.0 | +0.0 % | +0.0 % | 910 / 1753 (2594) |
| trap | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 2210 / 3012 (5013) |
| fmatmul | +0.0 % | 2462 -> 2468 (+0.2 %) | -0.3 / -0.2 | +0.0 % | +0.0 % | 628 / 1346 (1953) |
| fpmix | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 113 / 122 (229) |
| geomean | -3.88 % | -0.36 % | -4.1 / -0.5 | +0.00 % | +0.00 % | |

(`fb_resp` in brackets: with the knob off.)

- **D8 holds.** W3.0 said -4.1 / -0.5, and the build gives -3.88 / -0.36. The model of what was built says -3.9 / -0.2.
- **sieve M is the prediction** (-30.7 against -30.6), and qsort is near it (-2.1 / -3.0 against -2.7 / -2.1). sieve S
  gains nothing, as predicted: its loop does not cross a dword in the S build, and only 53 of its answers fill two
  entries.
- **memcpy gets a third of its prediction** (-0.6 against -2.1). Its front end was rarely what it waited for
  (`iq_empty` 40 -> 37).
- **Fetch answers fall by a quarter to a half on every kernel.** In S, translations fall by about a third, one a block
  instead of one a dword (`xl_req`).
- **Three losses of a few cycles, each under 0.3 %** (the tolerance, perf README above): mixedint +2 (M) and +4 (S),
  fmatmul S +6. These are scheduling, not fetch. fmatmul's window is full more often with fetch further ahead
  (`is_rob` 18 -> 23), and mixedint S has 8 more empty-front-end cycles after redirects. The knob is off until W3h
  either way.
- **The flat SRAM does not change**: its harness keeps 8-byte fetch.

**The gate:**
- Regress: 244 / 244, knob off and on.
- Lint clean, off and on (and with `QV_PIPE_SB_PIPE=1` too).
- `fetch_props` with FETCH16 (`-D F16`):
  - prove at the core's 5 entries and at the formal small 3, a 12-deep bmc, and cover (a block answer with two
    entries, the upper one hinted, a start in the upper dword, an error answer);
  - every earlier fetch task still passes on the changed fetch.
- Unit tests:
  - `qv_fetch_tb` and `qv_fetch_stream_tb` at FETCH16 (the stream with and without page reuse);
  - `icache_random_tb` at `PAIR`;
  - `qv_btb_tb`, whose every lookup now also checks the second port.
- Mutants:
  - `run.sh`'s 12 FETCH16 mutants are all caught, and the two it re-anchored as well;
  - `w3b_unit_fetch` kills 14 / 14 (the upper entry's fault fields too, which no core-level check sees, since the
    lower entry always traps first), `w3b_unit_btb` 7 / 7 and `w3b_unit_icache` 4 / 4;
  - the re-anchored `p9a_unit_fetch` (10 / 10) and `p10a_unit_fetch_stream` (4 / 4), and the other fetch and BTB specs,
    are unchanged.
- Lockstep, knob on, with the new `qvgen --win16` (checked REF against REF first, 20 / 20):
  - 200 programs each in `soc` at delay 0, and at delay 8 with `QV_PIPE_SB_PIPE=1` as well;
  - 100 each in `cache` at delays 0 and 8; all pass;
  - two-entry answers in every run, counted by `lockstep_side` (`LOCKSTEP_FB2`: 6.9 M, 7.6 M, 3.3 M and 3.5 M);
  - with the knob off, 60 each in `soc` at delay 0 and `cache` at delay 8 pass.

### W3r-1: the bus array (no change, measured)

W3r is split (user, 2026-11-28). Its first part, before W3c, puts the buses a waiting operand listens to into one array
in `qv_pkg` (`qv_buses_t`: the ALU ports, the LSU's writeback, the divider, the FPU and commit, each a valid, a tag and
a value). Issue's resolvers, the station, the load/store queue and the ROB's write ports all read it, so W3c's second
LSU writeback and W3g's third ALU port each become a count in `qv_pkg` and a port. The per-slot loops for dispatch and
for commit come just before W3f and W3e.

- **Nothing moves.**
  - With every knob at its default, all ten CSVs (M and S) are byte-identical to the committed ones.
  - At the O4 identity point (`COMMIT_W`, `DISPATCH_W` and `ALU_PORTS` at 1) and with W3a and W3b on, all ten are
    identical to the same runs on `o4` before the change (`7721564`).
- **The rules rely on one bus a tag:** a tag has one producer, which writes back once, before it commits. `core.sv`
  now asserts this over the whole array; before, it checked only the two ALU ports.
- **Simulation cost.** Written as loops, the array's two helpers made whole-core Icarus runs about twice as slow, so
  they are written out bus by bus for the six buses (`core.sv` checks the count). Icarus now runs the core 5-10 %
  slower than before; Verilator is not affected.

**The gate:**
- Regress: 244 / 244 at the defaults, at the O4 identity point, and with W3a and W3b on.
- Lint clean.
- RVFI diff: 150 / 150 (50 seeds in each of the three configurations).
- Module proofs: all 55 tasks pass and all 145 mutants are caught. One of them, `fetch_epoch_aba`, takes its file from
  git; in the gate's snapshot that failed, so it was run on its own.
- Mutants:
  - 44 spec patterns re-anchored onto the array, and 6 of `run.sh`'s sed mutants. Three now name the faults the array
    can have: the same-cycle value not taken off ALU port 0 (in two specs), and the station not hearing port 1.
  - `check_patterns.py` now also checks that each of `run.sh`'s sed mutants changes its file; one did not, before it
    was re-anchored.
  - The 27 unit specs on the five files: every mutant killed or (annotated) equivalent. `f5_lockstep` [6] is killed.
- Lockstep, all passing:
  - the main profile (`--pair --ooo --xr --win`, interrupts, debug), 500 programs in each of the four configurations;
  - the late modes, 300 x 4; the M-mode body, 200 x 4; `COMMIT_W`, `DISPATCH_W` and `ALU_PORTS` at 1, 100 x 4;
  - W3a and W3b on in `soc`, 100 each at delays 0 and 8 (with `--win16`): 2.3 M and 2.4 M two-entry fetch answers,
    281 k and 431 k back-to-back drain beats;
  - the corpora x 4: ACT (426), ACT with firmware and 100 random programs (307), smc, irq, and dbg (200).
- riscv-formal `pipe-w2`: `causal`, `pc_fwd` and `pc_bwd` of channel 0, and `causal` and `pc_bwd` of channel 1, PASS.
  `pc_fwd_ch1` and `unique` (both channels) reached their last step (15, and 22) and stopped there at the sweep's 4 h
  cap, with every earlier step passing: bounded one step short, not proven.

### W3c: the second memory engine (measured)

With `QV_PIPE_MEM_ENGINES=2` the core has two `qv_lsu` engines behind `qv_lsq2`, and issue may dispatch two memory ops
in one group. The knob is off until the flip (W3h); 2 needs the load/store queue (`LSQ_DEPTH >= 2`).

- **The queue.** `qv_lsq2` takes ops in program order over two slots: engine 0 takes the oldest when it can, engine 1
  the oldest engine 0 cannot take, else the next. Each entry has a done bit, and each engine a copy path, its own
  `early` and an age-filtered match: an engine sees only stores older than its own op. Without the age filter, an
  older load waits for ever on a younger store the other engine posted early.
- **Ordering across the engines.** A load goes early only if the other engine's older op is plain RAM on another
  dword. An atomic, an SC, an AMO or a write that bypasses the buffer is a barrier to the other engine until it
  completes. MMIO stays at the head.
- **One port, one translator.** An engine starts a bus access only while the other is not in one. The translation
  grant goes to the walking request first, then the older engine's lookup, then the younger's, then the queue's
  pre-translation. The D$ and the store buffer each have a second lookup for engine 1; refills stay one at a time.
- **Issue.** A group may hold two memory ops when the queue has room for two (R2 is lifted only at two engines).
- With the knob off, all ten CSVs are byte-identical to the committed ones. The `_w3.csv` pair gains three columns,
  zero with one engine: `mem_pairs` (groups dispatching two memory ops), `e1_ops` (ops engine 1 took) and `e_both`
  (cycles both engines held an op).

Knob on, over W3a and W3b on (the order the track takes them; SoC unless named; the model is `ilp.py --fit w0 --set w3`,
row `W3c built` over `W3b built`):

| kernel | M SoC | S SoC | model, M / S | M flat SRAM | S flat SRAM | M `mem_pairs` / `e1_ops` / `e_both` |
|---|---|---|---|---|---|---|
| memcpy | 475 -> 458 (-3.6 %) | +0.0 % | -3.4 / -3.4 | +0.0 % | +0.0 % | 0 / 33 / 33 |
| crc32 | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 0 / 0 / 0 |
| qsort | 4792 -> 4762 (-0.6 %) | 4921 -> 4888 (-0.7 %) | -0.8 / -0.9 | -0.4 % | -0.1 % | 130 / 170 / 276 |
| matmul | 2657 -> 2650 (-0.3 %) | 2667 -> 2660 (-0.3 %) | -0.3 / -0.4 | +0.0 % | +0.0 % | 450 / 463 / 548 |
| sieve | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 0 / 1 / 3 |
| listchase | 1747 -> 1704 (-2.5 %) | +0.0 % | -1.3 / -3.0 | +0.0 % | +0.0 % | 0 / 56 / 283 |
| mixedint | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 0 / 0 / 0 |
| trap | 7834 -> 7831 (-0.0 %) | 8442 -> 8439 (-0.0 %) | -0.1 / -0.1 | -0.0 % | -0.0 % | 1200 / 1199 / 1218 |
| fmatmul | 2420 -> 2354 (-2.7 %) | 2468 -> 2450 (-0.7 %) | -2.6 / -2.9 | 2553 -> 2554 (+0.0 %) | +0.0 % | 1 / 255 / 477 |
| fpmix | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 0 / 2 / 9 |
| geomean | -0.98 % | -0.17 % | -0.86 / -1.08 | -0.04 % | -0.02 % | |

- **D8 holds.** W3.0 priced the step at -1.0. The build gives -0.98 (M) and -0.17 (S); the model of what was built
  says -0.86 / -1.08.
- **M is the model, kernel by kernel**: memcpy, qsort, matmul and fmatmul are within 0.2 points of it, and listchase
  gains more (-2.5 against -1.3).
- **S misses on memcpy, listchase and fmatmul.** Engine 1 is busy there (listchase S: `e1_ops` 513, `e_both` 1258),
  but nothing is faster. W.0 found the model's S figures for memcpy and listchase high already (translation it does not
  see); the second engine's lookups share the one translator.
- **trap pairs every memory op it has** (1200 groups with two) for 3 cycles: its stores drain one a cycle (W3a) and its
  loads read what it just stored.
- **One loss, of one cycle:** fmatmul M on the flat SRAM (+1, under the 0.3 % tolerance).
- Without W3a and W3b (two engines on the defaults otherwise) the step is -0.67 % M and -0.20 % S: fmatmul -2.8,
  listchase -2.5, qsort -1.1, matmul -0.3 in M.

**The gate:**
- Regress: 256 / 256 at two engines (six new `_m2` rows among them). At the defaults 255 / 256 in the gate:
  `sv39_random` timed out under the gate's load and passes on its own (1163 s).
- Lint clean at both.
- RVFI diff: 150 / 150 at two engines (50 seeds in each of the three configurations), 50 / 50 at the defaults.
- Lockstep, all passing:
  - two engines, the main profile (`--pair --ooo --xr --win`, interrupts, debug): 300 programs in each of the four
    configurations;
  - two engines with `--mem-dense`: 200 x 4; the defaults: 100 x 4;
  - W3a, W3b and W3c on in `soc` with the new `qvgen --mem2` (`--win16 --mem2 --mem-dense`): 100 each at delays 0 and
    8.
- Module proofs:
  - `lsq2_props` (`qv_lsq2` with two model engines and a model ROB: program-order takes, the early and cross rules, the
    age-filtered match, the retiring results): bmc at depth 12 and cover, and at the 4-entry queue bmc at depth 10 and
    cover, all PASS;
  - `dc_props` reads both D$ lookups;
  - `run.sh`'s 12 `qv_lsq2` and 3 D$ mutants are all caught;
  - `kill`, `rs` and `rs2` pass on the changed issue.
- Mutants: `w3c_unit_lsq2` 29 / 29, `w3c_unit_issue` 12 / 12 (the memory pairs), the second D$ lookup and buffer match
  7 / 7 (`o5a_unit_dc` re-anchored, 18 / 18), and the nine issue specs. All 1517 patterns match: the gate's own check
  ran on a snapshot whose files had CRLF line ends, and so failed on the multi-line patterns.
- riscv-formal `pipe-dc` at two engines (`QV_FORMAL_DEFS=QV_PIPE_MEM_ENGINES=2`): `causal`, `cover`, `pc_fwd` and
  `pc_bwd` PASS; `unique` reached its last step (20) and stopped there at the sweep's 8 h cap, every earlier step
  passing: bounded one step short, not proven.

### W3e: three commits (measured)

With `QV_PIPE_COMMIT_W=3` a third instruction retires in the head's cycle. The knob is 2 until the flip (W3h); it takes
1 to 3, dispatch stays two-wide.

- **The commit group, per slot (W3r-2).** Before W3e, `qv_commit`'s pair rule became one set of rules for every member
  behind the head, written for three slots. Every member but the last may be followed (the head: it retires cleanly,
  no CSR, system, serializing, FENCE, atomic or mispredicted op, outside a Program Buffer run and a single step; a
  younger member: not mispredicted). Each younger member is complete, has no fault or trigger mark, none of those
  classes and its memory result at hand. A group holds at most one posted store, one branch or jump and one write of
  FP state. The refactor was proved equivalent to the old module at `COMMIT_W` 1 and 2 (yosys `equiv_make` /
  `equiv_induct`, 3034 of 3034 points).
- **The third slot.** The ROB and both load/store queues get a third head view and pop, issue a third producer-table
  clear, `regfile0` a third write port (the youngest wins a register), `csr_file` a third minstret pulse (the reference
  never drives it), and RVFI a channel 2. The store a group posts, its FP write and its branch training come from
  whichever member has them; the architectural pc, the order counter and a redirect from the group's last member.
- With `COMMIT_W` 1 or 2 nothing moves: all eight CSVs (M and S) are byte-identical to the committed ones. The `_ox`
  pair gains a slot-2 breakdown (`s2_*`, after the `s1_*` keys, defined against slot 1 as those are against slot 0).

Knob on, over W3a, W3b and W3c on (SoC unless named; the model is W3.0's W3e step, three commits at two dispatches):

| kernel | M SoC | S SoC | model, M / S | M flat SRAM | S flat SRAM | M `s2_retire` / `s2_rule_pair` |
|---|---|---|---|---|---|---|
| memcpy | 458 -> 464 (+1.3 %) | 477 -> 471 (-1.3 %) | +0.0 / +0.0 | 870 -> 875 (+0.6 %) | -0.2 % | 56 / 0 |
| crc32 | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | -0.1 % | 242 / 0 |
| qsort | 4762 -> 4754 (-0.2 %) | 4888 -> 4882 (-0.1 %) | -0.1 / +0.0 | 5184 -> 5188 (+0.1 %) | 5440 -> 5449 (+0.2 %) | 534 / 33 |
| matmul | +0.0 % | 2660 -> 2662 (+0.1 %) | +0.0 / +0.0 | +0.0 % | +0.0 % | 631 / 0 |
| sieve | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 1425 / 0 |
| listchase | +0.0 % | -0.1 % | +0.0 / +0.0 | +0.0 % | -0.2 % | 85 / 0 |
| mixedint | +0.0 % | -0.1 % | +0.0 / +0.0 | +0.0 % | -0.0 % | 182 / 0 |
| trap | 7831 -> 7632 (-2.5 %) | 8439 -> 8240 (-2.4 %) | -2.5 / -2.4 | -2.5 % | -2.4 % | 399 / 200 |
| fmatmul | 2354 -> 2352 (-0.1 %) | 2450 -> 2442 (-0.3 %) | -0.4 / -0.3 | -0.1 % | -0.0 % | 777 / 449 |
| fpmix | -0.0 % | -0.0 % | +0.0 / +0.0 | -0.0 % | -0.0 % | 34 / 1 |
| geomean | -0.15 % | -0.42 % | -0.30 / -0.27 | -0.20 % | -0.28 % | |

- **D8 holds**: W3.0 said -0.30 / -0.27, the build gives -0.15 / -0.42. trap is the model to the cycle (its handler's
  restores retire in threes); fmatmul and qsort are within 0.3 points of it.
- **memcpy M loses 6 cycles (+1.3 %), over the 0.3 % tolerance**, while S gains 6. The head waits on memory longer
  (`blk_lsu` 59 -> 86) and the store buffer drains fewer beats back to back (`sb_b2b` 25 -> 20): with stores retiring
  sooner the buffer fills sooner, and its drain gives way less to the load behind. The knob stays off until W3h, where
  this is weighed again: W3f's third dispatch changes the loop's timing once more.
- **Where slot 2 waits.** Mostly on slot 1 not retiring, then on an ALU op not yet complete behind it (crc32's 3076
  cycles): dispatch, two a cycle, is what holds the third commit back now. That is W3f.
- **Three commits on their own** (the rungs off, M): -0.38 % on the SoC (trap -2.48, memcpy -1.24; qsort +4 cycles,
  under the tolerance). On the flat SRAM mixedint loses 59 cycles (+1.27 %): the cycles the front end is starved and
  those the head waits on memory each grow by about 60 (fetch and the data side share the one bus there).

**The gate:**
- Regress: 259 / 260 at the defaults and at three commits; the one row out of each (`pipe_rebuild_tb_p64_d64`, and
  `sv39_random`, which pins `COMMIT_W` 1) timed out under the gate's load and passes on its own (127 s and 1299 s).
- Lint clean at `COMMIT_W` 1, 2 and 3, and at 3 with two engines.
- RVFI diff: 150 / 150 at three commits (50 seeds in each of the three configurations), 50 / 50 with two engines too.
- Lockstep, all passing. The harness's mode B now carries a third channel: with `COMMIT_W` 2 its verdicts are
  byte-identical to before; at three commits groups of three occur in every program.
  - three commits, the main profile (`--pair --ooo --xr --win`, interrupts, debug): 300 programs in each of the four
    configurations;
  - with two engines and `--mem-dense`: 150 x 4; the late modes: 100 x 4;
  - every W3 knob on in `soc` (`--win16 --mem2 --mem-dense`): 100 each at delays 0 and 8;
  - REF vs REF 20 x 4; the corruption self-test at three commits catches every field class at the targeted record,
    channel-2 records included.
- Module proof `commit_props` (new, the first proof of the commit rules): `qv_commit` at three commits with every input
  free, beside a `COMMIT_W` 2 and a 1 instance on the same inputs (the third slot changes nothing about the first two).
  prove, bmc and cover PASS; `run.sh`'s 18 new mutants are all caught.
- Unit tests: `qv_rob_tb` (the third view and pop), `qv_lsq_tb` and `qv_lsq2_tb` (a third retirement, and retirements
  that are no memory op but carry the tag left at the queue's head: both count guards), `qv_dispatch2_tb` at three
  commits (four rows, 36 to 57 groups of three in each but the ROB-2 one, where none can form).
- Mutants: `w3e_unit_rob` 4 / 4, `w3e_unit_lsq` 5 / 5, `w3e_unit_lsq2` 4 / 4, `w3e_unit_issue` 2 / 2,
  `w3e_unit_regfile` 2 / 2; the 57 commit patterns the refactor moved re-anchored, all still killed; all 1534 patterns
  and 177 sed mutants match.
- riscv-formal `pipe-w3` (new: `nret 3`, a RAM window, the triggers at 14; the tree of `0deeaab`, bitwuzla, 4 h cap
  per check, run 2026-11-29): `causal_ch2` (0:38:06 CPU), `pc_bwd_ch2` (0:38:04) and `cover` (one instruction on
  channel 2, 1:32:26) PASS. `pc_fwd_ch2`, `reg_ch2` and `insn_add_ch2`, `insn_beq_ch2`, `insn_lw_ch2`, `insn_sw_ch2`
  reached their last step (15) and `unique_ch2` its last (24), each stopped there by the cap with no answer: none
  failed, and channel 2 is otherwise carried by lockstep and `commit_props`.

### W3f: three dispatches (measured)

With `QV_PIPE_DISPATCH_W=3` a group of up to three instructions goes from the aligner to the ROB in one cycle. The
knob takes 1 to 3 and stays 2 until the flip (W3h); the third dispatch is meant to run with three commits.

- **The aligner's third slot** (`qv_align2` `THREE`). A third instruction follows the second as the second follows the
  first: one conditional branch a cycle (one global history), a predicted-taken one ends the group, a call in either
  older slot is the target of a return in the third. Three instructions can use up both window entries without
  confirming the second one's BTB hint (two never do): fetch is then sent back to that entry's successor, base + 16.
- **Behind it.** The IQ pushes, shows and pops a third entry; decode holds and builds three (moved down by the number
  issued); issue's slot 2 follows the pair rules against both older slots (the younger writer of a source wins, never
  ready in its own cycle; the ports and station room the older two leave; at most one FP-touching uop and the memory
  limits of the group; the alone classes in any slot). The ROB allocates a third entry with two more lookups, the
  register file gets two read ports, the RAS and gshare a third op and history. The formal small configuration's IQ
  holds 4 at three dispatches (at 2 no group of three can form).
- With `DISPATCH_W` 1 or 2 nothing moves: all eight CSVs (M and S) are byte-identical to the committed ones. The W3
  CSVs gain `disp3` (groups of three dispatched), `push3` (aligner pushes of three) and `held3_rob` / `held3_rule` (a
  third uop held for the ROB's room or by a group rule), 0 at the defaults.

Knob on, over W3a, W3b, W3c and three commits (SoC unless named; the model is W3.0's W3f step):

| kernel | M SoC | S SoC | model, M / S | M flat SRAM | S flat SRAM | M `disp3` / `held3_rule` |
|---|---|---|---|---|---|---|
| memcpy | 464 -> 375 (-19.2 %) | 471 -> 377 (-20.0 %) | -20.2 / -20.0 | -1.3 % | -0.5 % | 149 / 1 |
| crc32 | -0.0 % | -0.0 % | -0.1 / -0.1 | -0.0 % | +0.0 % (+1 cycle) | 266 / 3066 |
| qsort | 4754 -> 4419 (-7.0 %) | 4882 -> 4596 (-5.9 %) | -9.9 / -6.4 | -4.3 % | -2.7 % | 1641 / 67 |
| matmul | 2650 -> 2040 (-23.0 %) | 2662 -> 2101 (-21.1 %) | -21.0 / -21.0 | -4.8 % | -13.6 % | 1266 / 3 |
| sieve | -0.8 % | -0.7 % | -0.4 / -0.6 | -0.0 % | -4.1 % | 1509 / 0 |
| listchase | 1704 -> 1248 (-26.8 %) | +0.0 % | -26.2 / -25.3 | -25.6 % | -0.1 % | 535 / 10 |
| mixedint | 2748 -> 1915 (-30.3 %) | 2749 -> 1973 (-28.2 %) | -30.6 / -30.1 | -2.6 % | -1.5 % | 1022 / 0 |
| trap | -0.0 % | -0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 801 / 1800 |
| fmatmul | -0.6 % | -0.8 % | -0.6 / -0.6 | -3.1 % | -1.6 % | 732 / 476 |
| fpmix | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 37 / 8 |
| geomean | -11.61 % | -8.30 % | -11.3 / -11.2 | -4.49 % | -2.49 % | |

- **D8 holds in M**: W3.0 said -11.3, the build gives -11.6, and memcpy, matmul, listchase and mixedint are within 2
  points of the model each (qsort 2.9).
- **S misses by 2.9 points, all of it listchase**, which gains nothing in S (the model said -25.3; without listchase
  S is -9.2 against the model's -9.3). Its head waits on memory for 776 cycles at two dispatches and at three:
  listchase is a chain of dependent loads, and in S each one is translated at the head because its address does not
  exist before (P10b's early probe needs it), which W3.0 does not model. Width cannot help it; a lookup in the
  dispatch cycle (P10's follow-up) would.
- On the flat SRAM fetch and data share one bus, so the third dispatch has less to feed (-4.5 / -2.5).
- `held3_rule` is where a group rule keeps the third uop back: crc32's loop is one dependence chain (as the model
  says, width does not move it), trap's handler is CSR ops, which dispatch alone.
- **Three dispatches without the rungs** (`DISPATCH_W` 3 and `COMMIT_W` 3 over the defaults): -5.26 % M / -3.60 % S on
  the SoC, -4.72 / -2.84 on the flat SRAM; one kernel loses one cycle (fpmix S SoC, +0.03 %), under the tolerance.
- **W3a to W3f together** over the defaults: -16.32 % M / -9.52 % S on the SoC (W3.0 cumulative: -17.1 / -13.7).

**The gate** (on `fb4e76d`; the proofs and the formal model on `cd168c3`):
- Regress: 281 / 281 at the defaults and at W3f (every rung and three dispatches and commits).
- Lint clean at W3f.
- RVFI diff: 150 / 150 at W3f (50 seeds in each of the three configurations), 50 / 50 at three dispatches alone.
- Lockstep, all passing: W3f with the main profile and `--triple` (new: groups shaped for three dispatches) 200 programs
  in each of the four configurations; every W3 knob in `soc` (`--win16 --mem2 --mem-dense`) 100 each at delays 0 and
  8; REF vs REF on the new stimulus 50 x 4.
- Unit tests at three slots: `qv_fifo_tb`, `qv_rob_tb`, `qv_rs_tb`, `qv_ras_tb`, `qv_decode2_tb`, `qv_dispatch2_tb`
  (rows at `DISPATCH_W` 3), `qv_align_hint_tb` (`THREE`, also with `ONE_COND`: a consumer that pops up to three a
  cycle; 9,600 groups of three, 40 sends back for the second entry's hint).
- Mutants: the leaves' third slot 19 / 19, `w3f_unit_issue` 18 / 18, `w3f_unit_align2` 15 / 16 with one equivalent
  (slot 1 is never left out while slot 2 could go); `o4c_unit_decode2` and `o8b_unit_align2` re-anchored, all killed;
  all 1587 patterns and 190 sed mutants match.
- Module proofs: `align3` (the aligner's third slot against the program-order decode, the second entry's hint sent
  back), `rs3` (the station's third push, depth 3) and `kill3` (the producer tables at three dispatches and three
  retirements): prove, bmc and cover PASS; 13 new mutants caught.
- riscv-formal `pipe-w3f` (new: `pipe-w3` at three dispatches): `causal_ch2` (1:45:35 CPU), `pc_bwd_ch2` (1:52:43) and
  `cover` (1:52:18) PASS.

### W3g: the third ALU port (measured)

With `QV_PIPE_ALU_PORTS=3` a third ALU takes a plain ALU uop (no branch, no multiply), as the second does. The knob
takes 1 to 3 and stays 2 until the flip (W3h).

- **The bus array** grows to eight (`QV_NB_ALU` 3): the third port's writeback is a producer bus and a same-cycle
  source for issue, the station, both queues and the ROB, tied off below three ports.
- **The station** picks a third entry: the oldest ready plain ALU entry neither port 0 nor port 1 takes.
- **Issue** gives port 2 to any slot the first two ports and the station leave (slot 0 when the station holds ports
  0 and 1, slot 1 and slot 2 after the older slots' ports). The unit is a `qv_exu_alu` without a multiplier.
- With `ALU_PORTS` 1 or 2 nothing moves: all eight CSVs (M and S) are byte-identical to the committed ones. The W3
  CSVs gain `p2_ops` (ops port 2 took), 0 at the defaults.

Knob on, over W3a to W3f (SoC unless named; the model is W3.0's W3g step):

| kernel | M SoC | S SoC | model, M / S | M flat SRAM | S flat SRAM | M `p2_ops` |
|---|---|---|---|---|---|---|
| memcpy | 375 -> 377 (+0.5 %) | 377 -> 376 (-0.3 %) | -0.2 / -0.2 | +0.8 % | +0.0 % | 6 |
| crc32 | -0.1 % | -0.1 % | -0.1 / -0.1 | -0.1 % | -0.1 % | 1140 |
| qsort | 4419 -> 4303 (-2.6 %) | 4596 -> 4539 (-1.2 %) | -1.9 / -1.4 | -1.2 % | -1.5 % | 509 |
| matmul | -0.0 % | +0.0 % | -0.4 / -0.3 | +0.0 % | -0.9 % | 106 |
| sieve | -0.4 % | -0.3 % | -0.1 / -0.3 | -0.1 % | -0.2 % | 41 |
| listchase | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.1 % | +0.0 % | 2 |
| mixedint | -0.1 % | -0.1 % | +0.0 / +0.0 | +0.0 % | 4483 -> 4601 (+2.6 %) | 239 |
| trap | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 600 |
| fmatmul | -0.3 % | -0.1 % | +0.0 / -0.0 | -0.2 % | -0.2 % | 84 |
| fpmix | +0.0 % | +0.0 % | +0.0 / +0.0 | +0.0 % | +0.0 % | 1 |
| geomean | -0.30 % | -0.20 % | -0.3 / -0.2 | -0.07 % | -0.03 % | |

- **D8 holds**: W3.0 said -0.3 / -0.2, the build gives -0.30 / -0.20, and qsort (the kernel the model named) gains
  -2.6 / -1.2.
- **memcpy M loses 2 cycles (+0.5 %), over the 0.3 % tolerance**, as at W3e: its head waits on memory 2 cycles longer
  (`blk_lsu` 89 -> 91), with one back-to-back drain beat and one second-engine op fewer, from a shifted schedule
  (port 2 took 6 of its ops). The knob stays off until W3h, where the whole flip is weighed against the old defaults.
- On the flat SRAM, S mixedint loses 118 cycles (+2.6 %): fetch and data share one bus there, and the schedule that
  starts ops earlier makes them meet more. The SoC does not see it (-0.1 %).
- **Three ALU ports without the rest** (over the defaults): -0.01 % M / -0.07 % S on the SoC: the third port needs
  the third dispatch to have anything to take.
- **W3a to W3g together** over the defaults: -16.57 % M / -9.70 % S on the SoC (W3.0 cumulative: -17.3 / -13.9; the S
  gap is listchase, as at W3f).

**The gate** (on `92d5e1c`; the proofs and the later tests on `7b5a6fa`):
- Regress: 288 / 288 at W3g; 287 / 288 at the defaults (`tb_core_sv39_random_tb` timed out under the gate's load, as
  at W3f, and passes on its own).
- Lint clean at every port count, with every rung on at three.
- RVFI diff: 150 / 150 at W3g (50 seeds in each of the three configurations), 50 / 50 at three ports alone.
- Lockstep, all passing: W3g with the main profile and `--triple` 200 programs in each of the four configurations;
  every W3 knob in `soc` 100 each at delays 0 and 8.
- Unit tests: `qv_rs_tb` at three ports (a seventh producer bus, the third pick in its model, a flush with a port-2
  candidate), `qv_dispatch2_tb` at three ports (port 2's rules, the random run must use it, and T6: three ops on
  three ports in one cycle, then a group of three taking port 2's result in the next cycle).
- Mutants: `w3g_unit_rs` 10 / 10, `w3g_unit_issue` 10 / 10 with one equivalent (slot 0 on port 2 also driving port 0:
  the station's port-0 request overwrites it, as for port 1); eight patterns re-anchored, all still killed.
- Module proof: `rs3` builds the station at three ports (port 2's obligations as port 1's, and oldest-first across
  the three): prove, bmc and cover PASS; five new mutants caught.

## CPI stack

`perf_stack.sv` (instantiated by `perf_tb.sv`, not part of the reference build) splits every cycle of a
kernel's window into one class, and `run_perf.sh` writes the counts to `baseline_pipe_stack.csv`. The
window is the kernel's own: the cycles after the commit of its first `csrr mcycle` up to and including
the commit of its second, so the classes add up to the `mcycle` delta and the retirements in it to the
kernel's `instret` (the monitor prints a warning when either fails; none does).

- **retire**: an instruction commits.
- **LSU**: the ROB head is a load or store still being performed (or a divide).
- **ALU/BRU/SYS**: the head is still being executed, or is complete and commit holds it.
- **after align redirect**, **after commit redirect**: the ROB is empty in the refill shadow of a
  redirect (until the first issue after it): the aligner's static prediction, or commit's redirect for
  a mispredict, a serializing instruction, a trap or an interrupt.
- **frontend**: the ROB is empty and no redirect explains it.

Share of the window, in percent (the CSV also holds the side counters, among them `bus_wait`, the cycles
the LSU's request waits while fetch holds the shared SRAM, meaningful in the `sram` configuration only).

After P9 (`baseline_pipe_stack.csv`):

| kernel | cycles | retire | LSU | ALU/BRU/SYS | after align | after commit | frontend | mispredicts cond/jal/jalr |
|---|---|---|---|---|---|---|---|---|
| **cache** (the SoC) | | | | | | | | |
| memcpy | 1160 | 56.8 | 39.3 | 0.9 | 0.7 | 2.3 | 0.0 | 5/0/0 |
| crc32 | 9933 | 89.0 | 3.0 | 1.3 | 0.0 | 6.7 | 0.0 | 129/0/0 |
| qsort | 8583 | 53.7 | 22.4 | 3.2 | 1.4 | 18.7 | 0.6 | 333/0/2 |
| matmul | 6990 | 61.3 | 32.2 | 1.1 | 0.0 | 5.5 | 0.0 | 73/0/0 |
| sieve | 7554 | 78.0 | 19.7 | 0.3 | 0.0 | 1.8 | 0.2 | 24/0/0 |
| listchase | 4901 | 52.3 | 47.2 | 0.1 | 0.0 | 0.4 | 0.0 | 1/0/0 |
| mixedint | 6952 | 63.2 | 31.3 | 0.9 | 0.0 | 4.5 | 0.0 | 61/0/0 |
| **sram** (core on flat SRAM) | | | | | | | | |
| memcpy | 1222 | 53.9 | 41.9 | 0.8 | 0.7 | 2.2 | 0.5 | 5/0/0 |
| crc32 | 10013 | 88.3 | 3.8 | 1.3 | 0.0 | 6.5 | 0.0 | 129/0/0 |
| qsort | 8812 | 52.3 | 23.9 | 3.2 | 1.4 | 18.5 | 0.7 | 333/0/2 |
| matmul | 7114 | 60.2 | 33.3 | 1.1 | 0.0 | 5.4 | 0.0 | 73/0/0 |
| sieve | 8952 | 65.9 | 16.7 | 15.5 | 0.0 | 1.5 | 0.5 | 24/0/0 |
| listchase | 4639 | 55.3 | 44.3 | 0.1 | 0.0 | 0.4 | 0.0 | 1/0/0 |
| mixedint | 7835 | 56.1 | 36.8 | 1.6 | 0.0 | 4.0 | 1.5 | 61/0/0 |

What is left: the load-to-use latency of loads that start at the head of the ROB is the biggest class on
every memory kernel (17 to 47 %), then the refill after a mispredict (crc32's 129 loop exits, qsort's 333
data-dependent branches, 4 to 19 %). Both are O1/O2 work: an early-load queue, and kill-by-age with an
execute-time redirect.

Before P9, the same table (the column heads are the same):

| kernel | cycles | retire | LSU | ALU/BRU/SYS | after align | after commit | frontend | mispredicts cond/jal/jalr |
|---|---|---|---|---|---|---|---|---|
| **cache** (the SoC) | | | | | | | | |
| memcpy | 1555 | 42.4 | 54.0 | 0.6 | 0.5 | 2.3 | 0.2 | 5/0/0 |
| crc32 | 11091 | 79.7 | 2.7 | 9.3 | 2.3 | 4.9 | 1.1 | 129/0/0 |
| qsort | 11385 | 40.5 | 24.3 | 4.7 | 3.5 | 25.0 | 1.9 | 439/0/116 |
| matmul | 7661 | 55.9 | 31.8 | 1.2 | 0.0 | 5.0 | 6.0 | 73/0/0 |
| sieve | 11823 | 49.9 | 48.3 | 0.4 | 0.0 | 1.2 | 0.2 | 23/0/0 |
| listchase | 4909 | 52.2 | 47.1 | 0.1 | 0.0 | 0.6 | 0.0 | 1/0/0 |
| mixedint | 9415 | 46.7 | 46.1 | 2.5 | 0.0 | 3.4 | 1.3 | 61/0/0 |
| **sram** (core on flat SRAM) | | | | | | | | |
| memcpy | 1593 | 41.4 | 40.4 | 4.4 | 0.5 | 1.8 | 11.5 | 5/0/0 |
| crc32 | 11170 | 79.1 | 3.4 | 9.2 | 2.3 | 4.8 | 1.1 | 129/0/0 |
| qsort | 11540 | 40.0 | 23.5 | 5.5 | 3.7 | 25.2 | 2.2 | 439/0/116 |
| matmul | 8359 | 51.3 | 37.6 | 1.1 | 0.0 | 4.5 | 5.5 | 73/0/0 |
| sieve | 14627 | 40.3 | 29.5 | 0.4 | 0.0 | 0.9 | 28.9 | 23/0/0 |
| listchase | 5148 | 49.8 | 49.7 | 0.1 | 0.0 | 0.4 | 0.0 | 1/0/0 |
| mixedint | 9877 | 44.5 | 39.5 | 2.4 | 0.0 | 3.2 | 10.3 | 61/0/0 |

What it says:

- On the SoC a memory operation holding the ROB head is the biggest loss on six of the seven kernels
  (24 to 54 % of the cycles); only crc32 is not memory-bound. A load that hits holds the head for 3
  cycles and a store through the write-through D$ for 5.
- Mispredicts are the second loss, and mostly one kernel: qsort spends 25 % of its cycles refilling
  after commit's redirects (555 of them, 116 of them `ret`s, which are never predicted); crc32 loses
  about 5 % to its 129 loop exits.
- Starvation of the frontend with an empty ROB is small on the SoC (6 % at most), because the ROB is
  rarely empty. That does not mean fetch is fast enough: sieve's loop spans three dwords, which fetch
  delivers in 8 cycles, about what the commit path needs for it, so each bound hides the other, and the
  empty fetch buffer shows it (it is empty in half of sieve's cycles).
- On the shared SRAM the same loops are bus-bound: fetch takes two bus cycles per dword, and the
  LSU's request waits 8 to 12 % of the time for the arbiter. Sieve is starved by the frontend 29 % of
  its cycles there.
- A mispredicted branch that commit redirects on reaches the head the cycle after it finishes unless
  older instructions are still to commit; the cycles it waits beyond that (the most an execute-time
  redirect can save) are 6.0 % of qsort, 3.2 % of mixedint and 1.3 % of memcpy and matmul on the SoC.

### Ideal-store oracle (before the store buffer)

`run_perf.sh --oracle store` builds the cache configuration with `oracle_dcache.sv` in place of the
D$: a store is acknowledged like a load hit and written straight into the SRAM array, with no
downstream beat, so it costs nothing and contends with nothing. Its cycles are an upper bound for what
a store buffer can gain (`oracle_store_pipe.csv`; `check_cpi.py --new verification/perf/oracle_store_pipe.csv
--old verification/perf/baseline_pipe.csv --configs cache` prints the comparison):

| kernel | baseline | ideal stores | change |
|---|---|---|---|
| memcpy | 1555 | 1299 | -16.5 % |
| crc32 | 11091 | 11089 | 0.0 % |
| qsort | 11385 | 10785 | -5.3 % |
| matmul | 7661 | 7527 | -1.7 % |
| sieve | 11823 | 11801 | -0.2 % |
| listchase | 4909 | 4909 | 0.0 % |
| mixedint | 9415 | 8033 | -14.7 % |

Free stores help memcpy, mixedint and qsort, and sieve not at all (its fetch bound hides the gain), as
the P9 plan predicted. The bound is at least 5 % on three kernels, so the store buffer (P9d) was a go; it
did better than the bound on memcpy (-24.5 %) and mixedint (-23.0 %), since its drain also keeps the D$ free
for the loads behind it.

### Early-load oracle (before the load/store queue, O2.0)

`run_perf.sh --oracle early` (both configurations; `--mode s` too) built the core with `oracle_lsu.sv` in place of
`qv_lsu.sv`: a plain load from RAM starts before it is the ROB head, as soon as it is translated, aligned, allowed and
has no store-buffer match, and its result waits for its commit in a per-tag copy of the LSU's result. It is still one
op at a time with a lost cycle between ops, and it checks no barriers, so it is a timing model, not a core. The bound
column is the window minus the cycles the head waited for the LSU in the baseline's stack (everything memory costs
at the head). `oracle_early_pipe.csv`, `oracle_early_pipe_s.csv`; instret is unchanged on every kernel. (The option
and `oracle_lsu.sv` were removed in O7a: the engine they bounded shipped as O2a, and the copy no longer matched its
ports. The two CSVs are kept as data.)

| kernel | M SoC | early loads | change | M SRAM change | bound (SoC) | S SoC change |
|---|---|---|---|---|---|---|
| memcpy | 1148 | 1020 | -11.1 % | -3.0 % | -39.7 % | 0.0 % |
| crc32 | 9913 | 9786 | -1.3 % | -1.3 % | -3.0 % | 0.0 % |
| qsort | 8566 | 7819 | -8.7 % | -7.8 % | -22.5 % | -6.9 % |
| matmul | 6972 | 6012 | -13.8 % | -3.6 % | -32.2 % | -6.7 % |
| sieve | 7540 | 7512 | -0.4 % | -0.3 % | -19.7 % | 0.0 % |
| listchase | 4883 | 3348 | -31.4 % | -11.2 % | -47.3 % | -10.5 % |
| mixedint | 6939 | 6215 | -10.4 % | -2.3 % | -31.4 % | -0.1 % |
| trap | 13432 | 13432 | 0.0 % | -1.6 % | -35.9 % | 0.0 % |
| fmatmul | 7740 | 5749 | -25.7 % | -16.1 % | -30.6 % | -19.3 % |
| fpmix | 4427 | 4393 | -0.8 % | -1.5 % | -3.3 % | 0.0 % |

At least 5 % on six kernels of the SoC configuration, so the load/store queue is a go. What the oracle leaves: stores
still hold the head (sieve, trap, memcpy's stores), the engine loses a cycle between ops (the handoff), and in S mode
a load meets its translation only once it is in the engine, a cycle before it could start (memcpy, mixedint: O2c).

### Branch traces

`+BRTRACE` (a plusarg of `perf_tb`) makes the monitor print one line per control-flow instruction retired
inside the window; `brpred.py` replays such traces through a history table, a target buffer and a
return-address stack to see what each would buy before building it. Its cost model overestimates (a taken
branch's bubble is mostly hidden by the queues; a mispredict costs about 4.5 cycles in the stack above, not 8).

`check_cpi.py` compares a run's `baseline_pipe.csv` with the committed one: it fails when a kernel's
instret changes or its cycles rise on the SoC configuration.

### What out-of-order issue and two-wide would buy (O1.0)

`run_perf.sh --ilptrace DIR` writes one line per instruction retired in each window (`+ILPTRACE`: the cycles it
entered and left the instruction queue, was issued, reached the LSU, started its access, wrote back and committed),
and `ilp.py --traces DIR` replays the traces through a dataflow model of the core: in-order dispatch into the ROB and
the load/store queue, issue in order or (with a reservation station) out of order, one memory engine in order with the
handoff, the D$ shared by loads and the store buffer's drain (a beat holds the D$ for 3 cycles, 5 before the D$ store
pass-through: `--db`; a load that is ready, or waiting near the ROB head, holds the drain off until the buffer is full
or 16 cycles have passed), commit in order, and the refill after each commit redirect. What the structure does not
explain is kept as a per-instruction residual measured on the core as it is, so the traced configuration replays
exactly.

The model was checked against runs of the core with one knob changed (`--validate`, the SoC configuration, M mode),
before the D$ store pass-through and again after it: it predicts the cycle change of every kernel within 0.3
percentage points (0.2 after) for the queue off (`QV_PIPE_LSQ_DEPTH=0`, now: memcpy +49.1 %, listchase +74 %,
fmatmul +66 %), early accesses off, the handoff off, the bypass off (crc32 +23.5 %) and a store buffer of 2 (trap
+7.8 %); and it predicted the pass-through itself, before it was built, to the tenth of a point. It does not predict
the frontend: with `QV_PIPE_FETCH_STREAM=0` sieve measures +47 % and the model says +1 %, so the two-wide figures
below are given with the frontend's measured gaps kept (`res`, pessimistic) and with an ideal streaming frontend
(`ideal`: a dword a cycle, two instructions a cycle into the queue). The SRAM harness, where fetch and data share one
bus, is not modelled.

Change in cycles against the core after the D$ store pass-through, SoC configuration (S mode in brackets where it
differs by more than 2 points):

| kernel | OOO, RS 8 | + ROB 16 | drain beat 2 cycles | 2-wide in order | 2-wide OOO (res .. ideal) | 2-wide OOO + beat 2 cycles |
|---|---|---|---|---|---|---|
| memcpy | 0.0 % | 0.0 % | -0.9 % | -1.0 % | -1.0 % | -16.5 % |
| crc32 | 0.0 % | 0.0 % | 0.0 % | -30.2 % (-20.6 %) | -30.2 .. -31.5 % (-20.8 .. -30.7 %) | -31.5 % |
| qsort | -0.1 % | -0.1 % | -0.2 % | -14.8 % | -14.8 .. -16.7 % | -18.2 % |
| matmul | -0.4 % (-8.4 %) | -0.4 % (-8.4 %) | 0.0 % | -15.0 % | -18.6 .. -30.7 % (-26.3 .. -29.1 %) | -30.7 % |
| sieve | 0.0 % | 0.0 % | 0.0 % | -1.0 % (-44.7 %) | -1.1 .. -46.5 % (-44.7 .. -46.2 %) | -46.5 % |
| listchase | -0.7 % | -0.7 % | 0.0 % | -17.2 % (-0.1 %) | -17.2 % (-0.1 %) | -17.2 % (-0.1 %) |
| mixedint | 0.0 % | 0.0 % | 0.0 % | -2.5 % | -2.5 .. -6.5 % | -15.2 % |
| trap | -2.0 % | -2.0 % | -2.0 % | -7.8 % (-5.6 %) | -5.8 .. -5.9 % | -19.6 % |
| fmatmul | -0.8 % (-9.0 %) | -1.4 % (-9.0 %) | 0.0 % | -8.4 % (-11.6 %) | -9.3 .. -19.7 % (-18.8 .. -23.5 %) | -19.7 % (-23.5 %) |
| fpmix | -5.5 % | -10.7 % | 0.0 % | -0.8 % | -10.8 .. -11.0 % | -11.0 % |
| geomean | -1.0 % (-2.6 %) | -1.6 % (-3.2 %) | -0.3 % | -10.4 % (-12.6 %) | -11.6 .. -19.9 % (-15.7 .. -18.5 %) | -23.4 % (-22.1 %) |

(2-wide: two dispatches, two ALU pipes, two commits a cycle, a pair only behind a plain retirement, ROB 16, one memory
engine; "drain beat 2 cycles": the store buffer presents a beat in the cycle it decides it, where `qv_sb` registers it
today; the last column has the ideal frontend.)

What it says:
- Out-of-order issue alone still buys about 1 % (2.6 % in S mode): dispatch and commit stay one a cycle, and what the
  head waits for is mostly memory, which the queue already starts early. fpmix (the divides overlap the work behind
  them, more with a bigger ROB), trap and, in S mode, matmul and fmatmul gain.
- The drain no longer binds at one-wide: a 2-cycle beat buys 0.3 %.
- Two-wide in order gains 10.4 % (12.6 % in S mode); out of order adds 1 to 9 points on top (the measured frontend ..
  an ideal one), almost all of it on matmul, fmatmul and fpmix. sieve's M build gains 46 % only with an ideal frontend:
  its loop straddles two dwords (the S build's does not). trap is the one kernel where out of order is worse than in
  order at two-wide, by 2 points.
- At two-wide the drain binds again on the store-heavy kernels: with a 2-cycle beat memcpy goes from -1 % to -16.5 %,
  mixedint from -6.5 % to -15.2 %, trap from -5.9 % to -19.6 %.

Before the D$ store pass-through (the run that chose it; "D$ write 3 cycles" is the pass-through, with the ideal
frontend in the last column):

| kernel | OOO, RS 8 | + ROB 16 | D$ write 3 cycles | 2-wide in order | 2-wide OOO (res .. ideal) | 2-wide OOO + D$ write 3 |
|---|---|---|---|---|---|---|
| memcpy | 0.0 % | 0.0 % | -23.5 % | -1.2 % | -1.2 % | -24.3 % |
| crc32 | 0.0 % | 0.0 % | 0.0 % | -30.2 % (-20.6 %) | -30.2 .. -31.5 % | -31.5 % |
| qsort | -0.1 % | -0.1 % | -3.6 % | -15.2 % | -15.3 .. -17.1 % | -19.7 % |
| matmul | -0.4 % (-8.4 %) | -0.4 % (-8.4 %) | 0.0 % | -13.1 % | -18.6 .. -30.7 % | -30.7 % |
| sieve | 0.0 % | 0.0 % | 0.0 % | -1.0 % | -1.1 .. -3.1 % | -46.5 % |
| listchase | -0.7 % | -0.7 % | 0.0 % | -17.2 % (-0.1 %) | -17.2 % (-0.1 %) | -17.2 % |
| mixedint | 0.0 % | 0.0 % | -19.8 % | -5.0 % | -5.0 .. -6.1 % | -25.0 % |
| trap | 0.0 % | 0.0 % | -19.0 % | -4.7 % | -4.7 .. -4.8 % | -23.8 % |
| fmatmul | -0.8 % (-9.0 %) | -1.4 % (-9.0 %) | 0.0 % | -8.4 % | -9.3 .. -19.7 % | -19.7 % |
| fpmix | -5.5 % | -10.7 % | 0.0 % | -0.8 % | -10.8 .. -11.0 % | -11.0 % |
| geomean | -0.8 % (-2.4 %) | -1.4 % (-3.0 %) | -7.1 % | -10.2 % (-7.2 %) | -11.8 .. -14.9 % | -25.6 % |

Then the D$ write path was the biggest lever at one-wide (a store's drain held the D$ for 5 cycles, a load for 2:
memcpy's loop was exactly those 7 cycles), and store-heavy code gained from two-wide only with it.

### Two-wide with its pair rules (O4.0)

`ilp.py --set o4` runs the two-wide configurations with the pair rules of O4 as knobs (all off by default, so the O1.0
tables above are unchanged): at most one memory op in a dispatch pair (`mem1`), at most one uop touching FP state
(`fp1`), CSR, SYS, FENCE, divide, FP divide/square root, atomic and trapping uops dispatched alone (`alone`), branches and
multiplies on port 0 only (`p0`), no trap, CSR, SYS or FENCE in the second commit slot (`slot2`), at most one FP-state
write per commit pair (`fpw1`), and two commits with one dispatch (`dispatch1`). The fit is on traces with
`QV_PIPE_RS_DEPTH=0`, because it needs the units' own latencies; its "OOO, RS 4" reproduces what the station measured.

Change in cycles against the core before the station, SoC configuration (S mode in brackets):

| kernel | two commits, one dispatch | 2-wide in order, ROB 16 | 2-wide OOO, no rules, ROB 16, RS 8 | every rule, ROB 16, RS 8 | every rule, ROB 8, RS 4 | the same, ideal frontend |
|---|---|---|---|---|---|---|
| memcpy | -0.6 % (-1.0 %) | -1.0 % (-1.2 %) | -1.0 % (-1.2 %) | -1.2 % (-1.2 %) | -1.2 % (-1.2 %) | -1.2 % (-1.5 %) |
| crc32 | -1.3 % (-1.3 %) | -30.2 % (-20.6 %) | -30.2 % (-20.8 %) | -30.2 % (-20.8 %) | -30.2 % (-20.7 %) | -31.5 % (-30.7 %) |
| qsort | -3.7 % (-6.5 %) | -14.8 % (-13.3 %) | -14.8 % (-14.0 %) | -14.5 % (-13.4 %) | -14.5 % (-13.3 %) | -16.0 % (-14.2 %) |
| matmul | -3.4 % (-11.1 %) | -15.0 % (-13.2 %) | -18.6 % (-26.3 %) | -18.6 % (-26.3 %) | -18.5 % (-26.3 %) | -30.7 % (-29.1 %) |
| sieve | -0.2 % (-0.5 %) | -1.0 % (-44.7 %) | -1.1 % (-44.7 %) | -1.1 % (-44.7 %) | -1.1 % (-44.7 %) | -46.5 % (-46.1 %) |
| listchase | -0.9 % (0.0 %) | -17.2 % (-0.1 %) | -17.2 % (-0.1 %) | -17.2 % (-0.1 %) | -17.2 % (-0.1 %) | -17.2 % (-0.1 %) |
| mixedint | -1.3 % (-2.4 %) | -2.5 % (-3.9 %) | -2.5 % (-3.9 %) | -2.5 % (-3.8 %) | -2.5 % (-3.7 %) | -6.4 % (-7.3 %) |
| trap | -2.0 % (-1.9 %) | -7.8 % (-5.6 %) | -5.8 % (-3.8 %) | -1.9 % (0.0 %) | -1.9 % (0.0 %) | -2.0 % (-1.9 %) |
| fmatmul | -2.3 % (-10.5 %) | -8.4 % (-11.6 %) | -9.3 % (-18.8 %) | -9.3 % (-18.8 %) | -8.7 % (-16.5 %) | -14.3 % (-18.1 %) |
| fpmix | -5.2 % (-5.7 %) | -0.8 % (-0.8 %) | -10.8 % (-11.4 %) | -10.7 % (-11.4 %) | -5.6 % (-6.0 %) | -5.8 % (-6.1 %) |
| geomean | -2.1 % (-4.2 %) | -10.4 % (-12.6 %) | -11.6 % (-15.7 %) | -11.2 % (-15.3 %) | -10.6 % (-14.5 %) | -18.5 % (-16.9 %) |

("two commits, one dispatch": ROB 8, RS 4, with the commit rules `slot2` and `fpw1`.)

What it says:
- Each rule alone costs nothing on the geometric mean except `slot2` (0.4 points in both modes): the trap
  kernel's `ecall` and `mret` would otherwise retire beside the instruction before them. The other five together cost
  under 0.1.
- ROB 16 and RS 8 buy 0.6 points (0.8 in S mode), nearly all on fpmix, whose divides overlap more work with more room.
- Two commits with one dispatch buy 2.1 % (4.2 %), 1.2 (1.6) points more than the station alone ("OOO, RS 4"),
  mostly on qsort, matmul and fmatmul.
- The measured frontend is the largest gap: with an ideal one the same core gains 18.5 % (16.9 %) instead of 10.6 %
  (14.5 %), almost all on sieve's M build (its loop straddles two dwords), matmul and crc32. The model keeps the
  measured frontend gaps, which at one-wide include the IQ's back-pressure, so it cannot say how much of that the real
  frontend already has at two-wide: OX.0 measures it on the two-wide core (O4f became the store-buffer rule, see
  "Two-wide").
