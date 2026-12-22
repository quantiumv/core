# The frozen reference core (P3.3)

This directory holds `ref_core.sv` and its six leaf-module dependencies:
a frozen copy of the multi-cycle FSM core, which was `design/core.sv`
until the pipelining track's P8 switchover deleted that file and made the
pipelined core (`design/pipe/core.sv`) the module `core`. It is the golden
retirement-by-retirement reference the lockstep harness checks the core
against, and `-DQV_REF_AS_CORE` builds it as `core`, so the whole test
suite can also run against it (`make regress CORE=ref`). See the plan at
`C:\Users\Potato\.claude\plans\research-the-c-extension-reflective-candle.md`
for the full pipelining track context.

## Provenance

Frozen from commit `b52e9a3c047fa503ac00a4f1e130d1fd0a4c4389` ("Add
sail_diff.py, the P3.2 Sail differential audit") -- the state of
`design/core.sv` at that commit is byte-identical to `ref_core.sv` here
modulo the mechanical changes below. `design/core.sv` itself was last
substantively changed by `4972f90` ("Fix 11 pre-existing FSM bugs found
auditing it for the freeze"), P3.1's own bug-fix pass that this freeze
is built on top of. (`design/core.sv` is gone since P8;
`git show b52e9a3:design/core.sv` still shows it.)

## What changed, mechanically, relative to `design/*.sv`

Nothing behavioral. Every file here is a copy of its `design/` original
with exactly these substitutions:

- **`ref_core.sv`** (from `design/core.sv`):
  - Module header: `module core (` became
    ```systemverilog
    `ifdef QV_REF_AS_CORE
    module core
    `else
    module ref_core
    `endif
        #(parameter int QV_MUTANT = 0)
    (
    ```
    so `-DQV_REF_AS_CORE` makes this file compile AS `core` -- every
    testbench, `soc.sv`, `act_runner_tb.sv` and the formal `wrapper.sv`
    instantiate a module literally named `core`, so the whole existing
    verification suite runs against this file unedited, the same way it
    ran against `design/core.sv` before P8. `QV_MUTANT` selects the
    kill-matrix mutants (`ref_core #(k)` vs `#(0)`, see "Running mutants"
    below); 0 is the frozen behavior.
  - Leaf-module instance TYPES renamed to their `ref_*` counterparts
    below; INSTANCE NAMES are unchanged (`decoder0`, `regfile0`,
    `csr_file0`, `alu0`, `divider0`, `c_expand0`), so every hierarchical
    reference anywhere in the test suite (`dut.csr_file0.mcause_q` and
    the like) still resolves identically.
  - Every `` `INSTR_CODE(...) `` / `` `IS_INSTR(...) `` call site (117 of
    them) renamed to `` `REF_INSTR_CODE(...) `` / `` `REF_IS_INSTR(...) ``
    -- see `ref_macros.svh`'s own header comment for why.
  - Added `` `include "ref_macros.svh" `` alongside the existing
    `` `include ``s near the top.
- **`ref_decoder.sv`** (from `design/decoder.sv`): same macro-call-site
  rename (109 sites) and the same `` `include "ref_macros.svh" ``, but
  here it REPLACES the two original `` `define IS_INSTR ``/
  `` `define INSTR_CODE `` lines outright (this file is where the FSM's
  own originals live) rather than sitting alongside them.
- **`ref_alu.sv`, `ref_register_file.sv`, `ref_csr_file.sv`,
  `ref_divider.sv`, `ref_c_expand.sv`**: module (and, where present,
  `endmodule :`) name only -- `alu` -> `ref_alu`, etc. None of these
  five use `IS_INSTR`/`INSTR_CODE` at all (confirmed by grep before
  copying), so no macro handling was needed in them.

`design/defaults/*.sv` (the shared `` `include ``d bit-pattern/mask/ISA
constant files `decoder.sv` and `ref_decoder.sv` both pull in) is
**not** copied -- both cores `` `include `` the SAME files from
`design/defaults/`, by reference. That sharing is exactly why those
files have their own append-only rule (see below): a change to a
shared constant would otherwise silently change `ref_core.sv`'s
behavior without `ref_core.sv` itself ever being touched.

## Why `` `INSTR_CODE ``/`` `IS_INSTR `` needed renaming and nothing else did

`` `define `` is compilation-unit-global in SystemVerilog, not scoped to
a module or file. `design/decoder.sv` (whose macros the pipelined core's
`qv_decode.sv` calls) and this directory's `ref_core.sv`+`ref_decoder.sv`
are compiled together, in one run, by every lockstep and RVFI-diff
harness that exercises both -- redefining the SAME macro name in both
would either silently override `design/decoder.sv`'s own definition (if
this directory's copy loads second) or vice versa, and most toolchains at
minimum warn on any redefinition regardless of whether the two bodies
happen to match. `IS_INSTR` and `INSTR_CODE` are the only two macros
either file defines that are FUNCTION-LIKE with real logic in their body
and are used across file boundaries (`decoder.sv` defines them, its
callers use them -- `core.sv`, the FSM, when this was written) -- every
other macro `decoder.sv` defines (`OUTPUT_R_TYPE_INSTR` and its
siblings) is used only within `decoder.sv` itself, confirmed by grep,
so they needed no treatment. The bit-pattern-only constants
(`` `INSTR_CODE_ADD ``, `` `INSTR_MASK_ADD ``, etc.) aren't function-like
and live in the SHARED `design/defaults/` files described above, so
they're defined exactly once regardless of how many cores include them.

## Guards against accidental drift

- **`MANIFEST.sha256`** + **`check_manifest.sh`**: SHA-256 of every
  `ref_*.sv`/`ref_macros.svh` file as of the freeze. Run
  `wsl bash -lc "verification/reference/check_manifest.sh"` to confirm
  nothing here has changed since. A mismatch means an accidental edit
  (revert it), a deliberate errata fix, or a P3.4 mutant addition (see
  "Running mutants" below) that forgot to regenerate the manifest
  (regenerate it -- see below). The manifest has been regenerated for
  every deliberate change since the freeze: mutants 1-10
  (`ref_core.sv`, `ref_c_expand.sv`), errata E1 and E2, mutants 11-13,
  and since then each errata entry and feature addition below and mutants
  14-18.
  Each is a real, intentional diff from the original freeze snapshot, not
  an accidental edit -- `QV_MUTANT=0` (every existing caller) behaves
  identically before and after, shown by the unchanged regression and
  lockstep results.
- **`defaults_snapshot/`** + **`check_defaults.sh`**: a copy of
  `design/defaults/*.sv` as of the freeze. Run
  `wsl bash -lc "verification/reference/check_defaults.sh"` to confirm
  those shared files have only ever grown (new constants may be
  appended anywhere; no existing line may change or disappear).

## Errata rule

A reference bug found after this freeze (e.g. via the lockstep harness
disagreeing with the core, or a later Sail audit run) gets fixed in
`ref_core.sv` here, as a single, clearly-labeled errata commit -- and,
when the pipelined core (`design/pipe/`) has the same defect, in the core
too, in that commit or a labeled companion, so the lockstep harness is
never knowingly comparing against a reference that is wrong. After such a
fix, regenerate `MANIFEST.sha256` (`sha256sum ref_*.sv ref_macros.svh >
MANIFEST.sha256` run from this directory) and add an entry below.

Before the P8 switchover `design/core.sv` was the production core, and
every errata fix went into it and `ref_core.sv` together (E1 and E2
below). It no longer exists; `ref_core.sv` is the only copy of that FSM.

Line citations. Comments and READMEs elsewhere cite `core.sv:NNNN`. Those
are lines of the FSM as it stood when the comment was written, the text
that is `ref_core.sv` now, with its lines shifted by the module header, the
macro rename and the mutant hooks: find the logic by name rather than by
line number. The pipelined core's own file is `design/pipe/core.sv`, and
it is cited with its directory.

**Errata log:**

- **E1 + E2 (2026-10-19, both found while planning the P6 debug port; fixed
  together in `design/core.sv` and `ref_core.sv`).** Both are about an
  action=0 execute trigger (a breakpoint exception, cause 3):
  - E1: `trigger_exception_match` had no `!in_debug_mode` term, but it sits
    in `mem_phase_needed`'s exclusion list. A Program Buffer load or store
    whose drifting pc equalled an action=0 trigger's `tdata2` silently
    lost its bus access (a load wrote stale read-bus data to rd). Triggers
    never fire in Debug Mode, so the wire now includes `!in_debug_mode`.
  - E2: `trap_val` ranked the misaligned and access-fault arms above the
    trigger arm, while `exc_code` ranks the trigger above them, so a
    trigger exception on a misaligned or PMP-denied access reported cause
    3 with the data address as `mtval`. The trigger arm now sits just
    below the illegal-instruction arm, so `mtval` is the pc.
  Tests: `core_trigger_tb` scenarios `dut_trig_pbmem` and `dut_trig_misal`
  (both failed before the fix). Behavior change on the mainline paths:
  none; ACT, lockstep and the regression are unchanged.
- **E3 (2026-10-28, found while planning F/D; fixed together in
  `design/csr_file.sv` and `ref_csr_file.sv`).** `misa` read
  `0x8000000000000100`, the `I` letter only, although A, C, M, S and U are
  all implemented. OpenSBI decides from misa whether S-mode exists (it
  skips trap delegation without the `S` letter). misa is now
  `0x8000000000141105` (A C I M S U, the value Sail reports for this ISA,
  `verification/fpu/README.md` probe 10). The three tests that pinned the
  old value (`csr_file_tb`, `csr_file_random_tb`, `core_zicsr_tb`) pin the
  new one. Both cores share the constant and no generated program reads
  misa, so lockstep and ACT cannot see the change.
- **E7 (2026-10-29, found by ACT once the configs declared PMP: `pmpsm_csr_walk`,
  `pmpzca_cret_napot`; fixed together in `design/pipe/qv_decode.sv` and
  `ref_core.sv`).** Every unmapped CSR reads 0 and ignores writes, the PMP
  ones included, but on RV64 with 16 PMP CSRs (4 of them implemented)
  `pmpcfg1`, `pmpcfg3`-`pmpcfg15` and `pmpaddr16`-`pmpaddr63` do not exist,
  and Sail traps on them. An access to one is now an illegal instruction;
  `pmpcfg2` and `pmpaddr4`-`pmpaddr15` exist and still read 0. Other
  unmapped CSRs are unchanged. Tests: `qv_decode_tb` (every address
  0x3A0-0x3EF), `core_pmp_spec_tb` checks 1-7.
- **E4 (2026-10-29, found by ACT `S-00` once the configs declared Sv39;
  fixed together in `design/csr_file.sv` (so `ref_csr_file.sv`),
  `design/pipe/qv_commit.sv` and `ref_core.sv`).** `mtvec`/`stvec` stored
  MODE as written and the cores never read it: every trap went to BASE, so
  vectored mode read back as set but behaved as direct, and the reserved
  modes 2 and 3 read back too. MODE is now WARL {0, 1}: a write of 2 or 3
  keeps the old mode and takes the new base (Sail's rule), and an interrupt
  taken with MODE 1 goes to BASE + 4 * cause (exceptions still go to BASE).
  Tests: `core_pmp_spec_tb` checks 8-13 (WARL) and 29-32 (a vectored MTI in
  M, a vectored, delegated SEI in S).
- **E5 (2026-10-29, found by ACT `pmpsm_access_double_region`,
  `pmpsm_na4_boundary`, `pmpsm_tor_boundary` once the configs declared PMP;
  fixed together in `design/pipe/qv_pmp.sv` and `ref_core.sv`).** A PMP
  region that held only part of an access counted as no match, and the
  search went on to the next region: an 8-byte store straddling an NA4 or
  TOR edge succeeded on a more permissive region (or, in M mode, on none).
  The spec, and Sail, let the lowest-numbered region holding ANY byte
  decide, and the access fails unless that region holds all of them,
  whatever L, R, W and X say and in M mode too. Both cores now do that, for
  every stream (fetch, data, the walker's PTE reads); `ref_core.sv` has one
  function, `ref_pmp_xwr`, in place of the four copies of the old match
  logic. The fetch stream's span was still 8 bytes in this commit (E6).
  Tests: `core_pmp_spec_tb` checks 14-17, `qv_pmp_tb` (its model is the
  spec's rule now).
- **E6 (2026-10-29, found by ACT `pmpsm_napot_legal_lxwr` and the
  `pmpsm_*_boundary` fetch cases once the configs declared PMP; fixed
  together in `design/pipe/qv_decode.sv`, `qv_commit.sv` and `ref_core.sv`).**
  The fetch PMP check covered [pc, pc+7] (and [pc+8, pc+15] for a 32-bit
  instruction crossing a dword), so an instruction next to a denied region
  faulted although none of its bytes were in it. The spec checks the bytes
  the instruction occupies; Sail checks each 2-byte parcel, so a 32-bit
  instruction whose second parcel is denied reports mtval = pc + 2. Both
  cores now check [pc, pc+1] and, for a 32-bit instruction, [pc+2, pc+3]
  (in the next dword or the next page for a crossing one), and a fault in
  the second parcel, PMP or translation, reports pc + 2. This also fixes B10:
  a page fault in the second dword of a crossing instruction reported pc + 8
  and an access fault there pc. Tests: `core_pmp_spec_tb` checks 18-28,
  `qv_decode_tb`, `qv_commit_tb`, `core_sv39_fetch_tb` E,
  `core_bus_fault_trap_tb` B.
- **E8 (2026-10-30, found by ACT `S-00` (F/D config) once E4 let it past
  `stvec`; fixed in `design/csr_file.sv`, so `ref_csr_file.sv`).**
  `mcounteren` and `scounteren` stored all 64 bits as written. They are
  32-bit registers, and Sail keeps only CY, TM and IR (bits 0-2); the HPM
  bits read 0, since no hpmcounter exists. Both now store bits 0-2 and read
  the rest as 0. Nothing in either core reads them (the Zicntr views they
  gate are not implemented), so only a CSR read can see the change. Tests:
  `csr_file_tb`, `core_pmp_spec_tb` checks 33-38.
- **E9 (2026-10-30, found by ACT `S-00` (F/D config) once E8 let it past
  `scounteren`; fixed in `design/csr_file.sv`, so `ref_csr_file.sv`).**
  `menvcfg` and `senvcfg` were not implemented: they read 0 and ignored
  writes. Sail keeps FIOM (bit 0) in each and reads the other bits as 0
  (`writable_fiom` in both ACT configs). Both cores now store FIOM in each
  register; `senvcfg.FIOM` does not depend on `menvcfg`. The bit has no
  effect: neither core lets an I/O access pass a memory access or the
  reverse, so the ordering FIOM = 1 asks for always holds. Tests:
  `csr_file_tb`, `core_pmp_spec_tb` checks 39-44.
- **E10 (2026-10-31, found reading the cores for Linux; fixed together in
  `design/pipe/qv_decode.sv` and `ref_core.sv`, through the new
  `design/pipe/qv_csr_exists.sv` and its copy `ref_csr_exists.sv`).**
  Every CSR address `csr_file.sv` does not map read 0 and ignored writes,
  without a trap (E7 had made only the absent PMP CSRs illegal). The spec
  makes an access to a CSR that does not exist an illegal instruction, and
  software relies on it: OpenSBI probes Sstc, Smstateen and others by
  reading a CSR and watching for the trap, and S-mode Linux reads `time`,
  which read 0 here without a trap OpenSBI could emulate. An access to a CSR
  that does not exist is now illegal (cause 2, tval the instruction) from
  every privilege level, the read-suppressed forms and rd = x0 included.
  The set that exists is Sail's under the ACT configs
  (`probes/csr_table.txt`, made by `probes/csr_probe.py`), with
  `mcountinhibit` (0x320) and `mconfigptr` (0xF15) new and reading 0, and
  three differences from Sail: `mcycle`/`minstret` always exist (Sail ties
  them to Zicntr; Sm requires them), the trigger CSRs 0x7A1-0x7A4 exist
  (in Debug Mode only, as before; Sail has only `tselect`, and also lets M
  reach it outside Debug Mode), and `mcountinhibit`'s CY and IR bits read 0
  where Sail keeps them. E7's rule is part of the new set. Still as before:
  an action-0 trigger on an instruction that is also illegal reports cause
  2, not 3 (the ranking since E2). Tests: `qv_decode_tb` (every address at
  every privilege, read and write, against Sail's table),
  `core_pmp_spec_tb` checks 45-54, `core_debug_csr_violation_tb`.
- **E11 (2026-12-22, found planning the interrupts Linux needs; fixed in
  `design/csr_file.sv`, so `ref_csr_file.sv`, with the read-modify-write
  path in `design/pipe/qv_commit.sv` and `ref_core.sv`).** The interrupt
  CSRs kept every bit written. So `mideleg` could delegate the machine
  interrupts, `mie` and `mip` held bits that mean nothing, M software
  could not set `mip.SEIP`, and S software could clear or set `STIP`
  through `sip`, breaking the contract with OpenSBI, which owns `STIP`.
  They now keep Sail's bits (`probes/irq_table.txt`, made by
  `probes/irq_probe.py`): `mideleg` 0x222 (SSI, STI, SEI), `mie` 0xAAA,
  `mip` 0x222 from M, `sip` only SSIP, and only while SSI is delegated.
  `mip.SEIP` reads as the software bit ORed with the external line, and
  `csrrs`/`csrrc` on `mip` write back the software bit, not that OR, as
  the privileged spec requires (`csr_file`'s `o_csr_rmw_fix`): otherwise
  clearing `STIP` while the line is high would latch a `SEIP` nobody
  wrote. Sail has no external line, so that part rests on the directed
  tests. Tests: `csr_file_tb`, `core_pmp_spec_tb` checks 55-61,
  `core_interrupt_tb` case 7 (it delegated the machine timer; it now
  delegates SEI).

## Feature additions

The errata rule keeps the reference fixed except for bugs. A feature the
pipelined core gains that the reference must also model, so the lockstep
harness can check it, is a *feature addition*: a labelled commit series
that adds the feature here behind a define whose default leaves the
reference exactly as it was, verified on the reference alone (ACT and the
Sail diff) before the pipelined core is lockstepped against it. As for
errata, `MANIFEST.sha256` is regenerated and an entry goes below.

Where the feature's logic is shared with the pipelined core, the reference
gets private copies of those `design/` files, renamed and otherwise
identical (`gen_copies.sh` makes them, `check_copies.sh` checks that each
still equals its original): a later change to `design/` reaches the
reference only when the copies are regenerated on purpose. That logic is
then common to both cores, so lockstep cannot see a bug in it; it is
verified on its own (for the FPU: TestFloat, Sail and ACT).

**Feature log:**

- **F/D (2026-10-28): F, D and Zcd, behind `QV_FPU_EN`.** It defaulted to 0
  while the pipelined core caught up and is 1 since; `QV_FPU_EN=0` builds the
  reference as it was before.
  Copies: `ref_fpu_pkg.sv` (the F/D section of `qv_pkg.sv`),
  `ref_fp_dec.sv`, `ref_fpu_round.sv`, `ref_fpu_pipe.sv`,
  `ref_fpu_divsqrt.sv`, `ref_exu_fpu.sv`, `ref_fprf.sv`, and
  `ref_csr_file.sv` (`FP_EN`: mstatus.FS/SD and fcsr). `ref_c_expand.sv`
  got the Zcd arms by hand (it carries mutant 8). An FP instruction is
  shown to `ref_decoder` as an integer instruction of the same shape (an
  FP load as LD/LWU, a store as SD/SW of x0, anything else as an ADD), so
  addressing, faults, PMP, translation, triggers and RVFI take the
  integer paths; the FPU runs one op at a time in S_EXEC like the divider,
  its start guarded as the divider's is. RVFI gains `rvfi_frd_*` (an FP
  register write) and reports FP sources and destinations as register 0.
  Mutants 14-17 below. With `QV_FPU_EN` 0 the reference behaves as before
  (FP encodings are illegal, FS reads 0).
- **Zicntr (2026-10-31): cycle, time and instret, behind `QV_ZICNTR_EN`.** It
  defaulted to 0 until the pipelined core and both ACT configs had it, and is
  1 since. The three CSRs read `mcycle`, the new `i_time` input (the
  platform's mtime: in `soc.sv` the CLINT's) and `minstret`, the count before the reading
  instruction. Below M a read needs its `mcounteren` bit, and in U its
  `scounteren` bit too; the reserved privilege 2'b10 takes the U rule, as in
  the trigger and EBREAK selects. A write is illegal (read-only addresses).
  Copies: `ref_csr_file.sv` (`ZICNTR_EN`: the three read arms, the
  `i_time` input, the counter-enable exports) and `ref_csr_exists.sv` (the
  three addresses exist). The access rule is in `ref_core.sv`'s
  `is_illegal_instr`, written as `design/pipe/qv_decode.sv`'s. The Sail diff
  says little here: its programs never read the counters, and `cycle` and
  `time` cannot match Sail's. ACT is the evidence. `QV_ZICNTR_EN=0` builds
  the reference as before (the three CSRs do not exist, errata E10).
- **Software and supervisor-timer interrupts (2026-12-22), behind
  `QV_SWINT_EN`.** It defaulted to 0 until the pipelined core had them,
  and is 1 since. The
  reference takes MSI (cause 3: the new `i_msip` input, in `soc.sv` the
  CLINT's `msip`), SSI (1) and STI (5, both set by software in `mip`), and
  `mip.MSIP` reads `i_msip` (`ref_csr_file.sv`). The choice follows Sail
  (`probes/irq_table.txt`): an interrupt that goes to M is taken before one
  that goes to S, and within each the order is MEI, MSI, MTI, SEI, SSI,
  STI. Enables are the existing rule per source; the reserved privilege
  2'b10 takes no delegated interrupt, as before. `QV_SWINT_EN=0` never
  takes the three; the choice among the old three is unchanged, because
  since errata E11 MEI and MTI cannot be delegated. Kill-matrix mutant 19
  swaps SSI and STI in the order. Evidence: `core_swint_tb` (both cores),
  the Sail diff with `qvgen --swint`, ACT.
- **O4 (2026-11-10): `csr_file`'s `i_instr_retired2`.** The pipelined core
  can retire two instructions a cycle, so `csr_file` takes a second
  retirement pulse (minstret counts both). It defaults to 0 and the
  reference never drives it: the regenerated `ref_csr_file.sv` behaves as
  before. The same regeneration brought `ref_exu_fpu.sv` up to a comment
  that O1 had changed in `qv_exu_fpu.sv`.
- **W3e (2026-11-29): `csr_file`'s `i_instr_retired3`.** The pipelined core
  can retire three instructions a cycle, so `csr_file` takes a third pulse
  (with the first two, minstret counts three). It defaults to 0 and the
  reference never drives it: the regenerated `ref_csr_file.sv` behaves as
  before. Only that copy was regenerated (`ref_exu_fpu.sv`,
  `ref_fpu_divsqrt.sv` and `ref_fpu_pipe.sv` lag O3's inert kill port,
  a separate change).
- **O3 (2026-11-29): the FPU's `i_kill_vec`.** O3 (2026-11-13, recovery at
  execute) gave `qv_fpu_pipe.sv`, `qv_fpu_divsqrt.sv` and `qv_exu_fpu.sv` an
  `i_kill_vec` input (tags a recovery has killed) defaulting to 0, and the
  copies were not regenerated until `check_copies.sh` caught it. The
  reference never drives it, so the regenerated `ref_fpu_pipe.sv`,
  `ref_fpu_divsqrt.sv` and `ref_exu_fpu.sv` behave as before.

## Running the reference as `core`

Any existing harness works unedited: add `-DQV_REF_AS_CORE` to the
`iverilog`/`verilator` invocation, use `verification/regress/
ref_design_files.list` in place of `design_files.list` (it swaps in
this directory's 6 leaf files + `ref_core.sv`; everything else --
`soc.sv`, the buses, caches, debug module, peripherals -- is shared,
unmodified), and add `-I verification/reference` to the include path
(for `ref_macros.svh`). The checked-in scripts already do this:

```bash
wsl bash -lc "verification/regress/run_regress.sh --core ref"
wsl bash -lc "verification/regress/lint.sh --core ref"
CORE=ref wsl bash -lc "verification/riscv-arch-test/run_act_tests.sh"
```

## Running mutants

`ref_core #(.QV_MUTANT(k))` in place of the default `#(.QV_MUTANT(0))`
selects mutant `k` -- P3.4's own kill-matrix mutants, gated on
`QV_MUTANT`'s value at the specific injection point each one targets, so
`QV_MUTANT=0` (the default, used everywhere outside
verification/lockstep/) is provably identical to the pre-mutant RTL: see
the "Guards against accidental drift" note below on why this changed
`MANIFEST.sha256` without being an errata fix. `ref_c_expand.sv` also
gained its own `QV_MUTANT` parameter (mutant 8 needs it; it had none
before) -- ref_core.sv passes its own QV_MUTANT straight through at the
`c_expand0` instantiation, same as every other leaf module already gets
QV_MUTANT threaded to it structurally (only ref_alu.sv still doesn't --
mutant 1 lives in ref_core.sv instead, corrupting alu_result after the
ref_alu0 instantiation, since ref_alu.sv only ever sees operand VALUES,
never the register indices mutant 1 needs).

| k | Mutates | Where |
|---|---|---|
| 1 | ALU result off by one when rs1==rs2 (register index, via read_gpr_A_sel/read_gpr_B_sel) | ref_core.sv, after the ref_alu0 instantiation |
| 2 | SB at address offset 7 writes byte lane 6 instead of 7 | ref_core.sv, `mem_sel` |
| 3 | BLTU compares signed instead of unsigned | ref_core.sv, `branch_comparator` |
| 4 | ECALL from U-mode reports cause 9 (S-mode's) instead of 8 | ref_core.sv, `exc_code` |
| 5 | Interrupts sampled one retirement later than the real sampling point | ref_core.sv, `interrupt_sample_q` (double-registered `commit_now_q`) |
| 6 | minstret wrongly skips CSR instructions | ref_core.sv, `csr_file0`'s `i_instr_retired` |
| 7 | An ordinary store no longer clears the LR/SC reservation | ref_core.sv, the reservation-clear `always_ff` |
| 8 | C.ADDI16SP's `i_instr16[5]`/`i_instr16[2]` bit groups swapped | ref_c_expand.sv, `c_addi16sp` |
| 9 | FENCE.I never flushes the icache | ref_core.sv, `icache_flush_o` |
| 10 | Data-side page-fault mtval/stval off by 8 | ref_core.sv, `trap_val`'s `mem_fault_q` arm |
| 11 | A TLB hit skips the permission / U / A / D re-check (P7) | ref_core.sv, `ptw_pte_fault` |
| 12 | SFENCE.VMA does not flush the TLB (P7) | ref_core.sv, the SFENCE.VMA flush |
| 13 | A PMP-denied PTE read (data walk) is a page fault, not an access fault (P7) | ref_core.sv, the `ptw_pmp_fault` capture for the mem reason |
| 14 | FLW does not NaN-box the loaded single (F/D) | ref_core.sv, `fp_reg_wdata` |
| 15 | FP exception flags are not accrued into fflags (F/D) | ref_core.sv, `csr_file0`'s `i_fp_accrue` |
| 16 | An FP register write does not set mstatus.FS Dirty (F/D) | ref_core.sv, `csr_file0`'s `i_fp_frd_we` |
| 17 | A dynamic rounding mode (rm = 7) ignores frm and rounds to nearest (F/D) | ref_core.sv, `fpdec0`'s `i_frm` |
| 18 | A counter read in U ignores scounteren (Zicntr) | ref_core.sv, `cnt_ok` |
| 19 | SSI and STI swap places in the interrupt order (QV_SWINT_EN) | ref_core.sv, `pick` |

All 13 are caught (a REF-vs-REF run reports `LOCKSTEP_RESULT: FAIL`):
`verification/lockstep/run_kill_matrix.sh` runs each against `#(0)`
through `run_lockstep.sh --mode mutant --mutant k`, with the corpus entry
and options its condition needs (5, the interrupt timing, needs the irq
corpus with injected interrupts; 9, FENCE.I's flush, the self-modifying
code corpus on the cache memory configuration; 13, the PTE-read PMP
denial, the random corpus with `--pmp`). 13/13 at the P7 exit.
