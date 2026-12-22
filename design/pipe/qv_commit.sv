// SPDX-License-Identifier: MIT

/*
 * qv_commit -- retires the ROB head (and, with COMMIT_W 2 or 3, the entries behind it in the same cycle when the
 * group rules below allow: O4, W3e), and owns
 * every architectural side effect: the regfile0 write, csr_file0's side
 * channels (CSR read/write, trap, mret, retirement count), the
 * producer-table release back to issue, the architectural PC, redirects,
 * and RVFI.
 *
 * What the head does when it retires, in priority order:
 *   trap    a fault marked at fetch/decode (cause 1 or 2), one a memory op
 *           hit while executing (4-7, from the LSU's result), ECALL (8, 9 or
 *           11 by privilege) or EBREAK (3): nothing is written, csr_file0
 *           takes the trap, fetch restarts at the vector base of mtvec or,
 *           when the trap is delegated (medeleg, from below M), stvec (an
 *           exception always goes to the base; an interrupt goes to base +
 *           4 * cause when that xtvec's MODE is vectored)
 *   MRET    csr_file0 restores mstatus, privilege becomes MPP, fetch restarts
 *           at mepc
 *   SRET    likewise: privilege becomes SPP (S or U), fetch restarts at sepc
 *   CSR     the old value goes to rd, the new one (RW: src, RS: old | src,
 *           RC: old & ~src, src being the ALU pass value) to the CSR
 *           unless write-suppressed; then a serializing refetch
 *   FENCE.I once fetch has nothing outstanding (fetch is held meanwhile):
 *           icache flush, then a serializing refetch
 *   other   result to rd; redirect on a mispredict or serialize
 * mtval follows ref_core.sv's trap_val: the instruction bits for an illegal
 * instruction, the pc for a fetch fault, the access address for a
 * misaligned or faulting load/store, 0 otherwise. A trapped
 * instruction isn't a retirement as far as minstret goes.
 *
 * Every redirect kills everything younger: the same pulse flushes all
 * stages.
 *
 * RVFI follows ref_core.sv's own conventions field for field: rd_addr is 0
 * unless the instruction writes rd, rd_wdata is 0 unless it writes a
 * nonzero rd, pc_wdata is the real next pc (trap vector, mepc, or the
 * entry's own), intr flags a retirement whose pc doesn't follow the
 * previous one's pc_wdata, mode is the privilege the instruction ran at
 * and ixl is fixed (64-bit). The source registers come from the ROB, and
 * their values are the operands the instruction's unit took, which core.sv
 * keeps by ROB index (RISCV_FORMAL only); memory fields come from the
 * LSU's result for a memory op and are 0 otherwise.
 *
 * Interrupts are sampled exactly as ref_core.sv does: only in the cycle after
 * a retirement (commit_q), from the live mip/mie/mideleg/mstatus/privilege
 * values of that cycle, and one that is sampled takes the place of whatever
 * would retire in the same cycle (nothing commits, everything younger is
 * flushed). mepc is then the architectural pc, the next instruction to
 * retire; the order counter and the previous-pc register are untouched, so
 * the handler's first retirement shows up with rvfi_intr set.
 *
 * A debug halt request, or an armed single step, is sampled at the very same
 * point and wins over both an interrupt and the head's commit: nothing
 * commits, everything is flushed, and csr_file0 records dpc (the
 * architectural pc: the next instruction to retire, or the trap vector if
 * the retirement that led here was a trap), the privilege and the cause
 * (4 for a step, 3 for a halt request). It is not a retirement. The hart is
 * then halted (qv_dbg's in_debug) until the Debug Module's resume, which
 * restarts the pipeline at the live dpc, since a debugger may have
 * rewritten it. Nothing is sampled again until one instruction has retired.
 *
 * The other two ways into Debug Mode happen at the ROB head, not at a sample
 * point, and are not retirements either: an EBREAK while the dcsr ebreak bit
 * of the current privilege is set (cause 1), and an action-1 execute trigger
 * that decode matched on the head's pc (cause 2); the EBREAK wins when both
 * apply. Nothing of the head takes effect (it was neutralised ahead of
 * issue), dpc is its pc, everything younger is flushed. An action-0 trigger
 * instead makes the head a breakpoint exception (cause 3, tval = the pc), for
 * which a store, SC or AMO still clears the LR/SC reservation. A halt
 * request or interrupt sampled in the same cycle goes first.
 *
 * A Program Buffer run (i_pb_active) retires its instructions like any
 * other, one at a time and in order, but nothing it does counts
 * architecturally beyond its own register and CSR writes: a trap is not
 * taken (an exception ends the run as an abort, an EBREAK ends it cleanly;
 * the Debug Module hears about either in the cycle the last instruction
 * retires, and an aborted one writes nothing and is not counted by
 * minstret), MRET and SRET have no effect, and instructions retired
 * while dcsr.stopcount is set are not counted.
 *
 * It also keeps the privilege level (updated exactly as ref_core.sv's
 * current_priv is: trap, MRET, SRET; MPP is loaded raw, so privilege 2'b10
 * can occur and then behaves as written) and the LR/SC reservation (see
 * below), since only a retirement may change either.
 */
module qv_commit #(
    parameter logic [63:0] RESET_PC = 64'h0,
    parameter bit          SWINT_EN = 1'b0,      // MSI, SSI and STI are taken (QV_SWINT_EN)
    parameter int          COMMIT_W = 1          // O4: 2 (W3e: or 3) retire the entries behind the head when they may
) (
    input  logic                             clk,
    input  logic                             rst,

    input  logic                             i_head_valid,
    // the entry's own .valid duplicates i_head_valid
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::rob_entry_t               i_head_entry,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_head_tag,
    input  qv_pkg::rob_ctrl_t                i_head_ctrl,
    input  qv_pkg::lsu_res_t                 i_lsu_res,     // the head's, when it's a memory op
    output logic                             o_commit_pop,
    // O4 (COMMIT_W 2): the entry behind the head, and its LSU result (i_lsu_res1_ok: when it is a memory op, this
    // is its result); o_commit_pop2 retires it with the head. The defaults are a core that retires one.
    input  logic                             i_head1_valid = 1'b0,
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::rob_entry_t               i_head1_entry = '0,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_head1_tag = '0,
    input  qv_pkg::rob_ctrl_t                i_head1_ctrl = '0,
    input  qv_pkg::lsu_res_t                 i_lsu_res1 = '0,
    input  logic                             i_lsu_res1_ok = 1'b0,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic                             o_commit_pop2,
    // W3e (COMMIT_W 3): the entry two behind the head, likewise (i_lsu_res2: when it is a memory op, its result)
    input  logic                             i_head2_valid = 1'b0,
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::rob_entry_t               i_head2_entry = '0,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_head2_tag = '0,
    input  qv_pkg::rob_ctrl_t                i_head2_ctrl = '0,
    input  qv_pkg::lsu_res_t                 i_lsu_res2 = '0,
    input  logic                             i_lsu_res2_ok = 1'b0,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic                             o_commit_pop3,

    // LR/SC reservation, read by the LSU when an SC becomes the head
    output logic                             o_res_valid,
    output logic [63:0]                      o_res_addr,

    output logic                             o_regfile_we,
    output logic [4:0]                       o_regfile_sel,
    output logic [63:0]                      o_regfile_data,
    output logic                             o_regfile2_we,     // O4: the second retirement's write (regfile0 port 2)
    output logic [4:0]                       o_regfile2_sel,
    output logic [63:0]                      o_regfile2_data,
    output logic                             o_regfile3_we,     // W3e: the third's (regfile0 port 3)
    output logic [4:0]                       o_regfile3_sel,
    output logic [63:0]                      o_regfile3_data,

    output logic                             o_commit_valid,
    output logic [4:0]                       o_commit_rd,
    output logic                             o_commit_rd_wen,
    output logic                             o_commit_rd_fp,
    // F/D: the FP register write (fprf0), and csr_file0's side channels: an FP register written (FS Dirty) and the
    // flags an FPU op raised (accrued into fflags)
    output logic                             o_fprf_we,
    output logic [4:0]                       o_fprf_sel,
    output logic [63:0]                      o_fprf_data,
    output logic [4:0]                       o_fp_accrue,
    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  o_commit_tag,
    // O4: the second retirement, for issue's producer tables (its rd, as o_commit_* are the first's)
    output logic                             o_commit2_valid,
    output logic [4:0]                       o_commit2_rd,
    output logic                             o_commit2_rd_wen,
    output logic                             o_commit2_rd_fp,
    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  o_commit2_tag,
    // W3e: the third retirement, likewise
    output logic                             o_commit3_valid,
    output logic [4:0]                       o_commit3_rd,
    output logic                             o_commit3_rd_wen,
    output logic                             o_commit3_rd_fp,
    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  o_commit3_tag,

    // csr_file0
    output logic [11:0]                      o_csr_addr,
    input  logic [63:0]                      i_csr_rdata,
    input  logic [63:0]                      i_csr_rmw_fix = 64'b0,   // errata E11: csr_file's o_csr_rmw_fix
    output logic                             o_csr_we,
    output logic [63:0]                      o_csr_wdata,
    output logic                             o_instr_retired,
    output logic                             o_instr_retired2,  // O4: a second retirement this cycle (minstret)
    output logic                             o_instr_retired3,  // W3e: a third
    output logic                             o_trap_taken,
    output logic [63:0]                      o_trap_cause,
    output logic [63:0]                      o_trap_val,
    output logic                             o_mret_taken,
    // MODE bits [1:0]: vectored (1) shifts an interrupt's target; csr_file0 keeps them 0 or 1
    input  logic [63:0]                      i_mtvec,
    input  logic [63:0]                      i_mepc,
    output logic                             o_sret_taken,
    output logic                             o_trap_to_s,
    output logic [1:0]                       o_priv,
    // exported by csr_file0; MODE as for mtvec
    input  logic [63:0]                      i_stvec,
    input  logic [63:0]                      i_sepc,
    input  logic [63:0]                      i_medeleg,
    input  logic [1:0]                       i_mstatus_mpp,
    input  logic                             i_mstatus_spp,

    // interrupt sampling: MEI/MTI/SEI (bits 11, 7, 9), and with SWINT_EN MSI/SSI/STI (3, 1, 5)
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [63:0]                      i_mip = 64'b0,
    input  logic [63:0]                      i_mie = 64'b0,
    input  logic [63:0]                      i_mideleg = 64'b0,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic                             i_mstatus_mie = 1'b0,
    input  logic                             i_mstatus_sie = 1'b0,
    output logic                             o_irq_taken,

    // Debug Mode (qv_dbg keeps its flags); the defaults are a hart that is never asked to halt
    input  logic                             i_dbg_halt_req = 1'b0,     // the Debug Module's level
    input  logic                             i_dbg_stepping = 1'b0,
    input  logic                             i_dbg_in_debug = 1'b0,
    input  logic                             i_dbg_resume   = 1'b0,     // an accepted resume
    input  logic [63:0]                      i_dpc          = 64'b0,    // csr_file0's live dpc
    // only the ebreakm/ebreaks/ebreaku bits (15, 13, 12) are looked at
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [63:0]                      i_dcsr         = 64'b0,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic                             o_dbg_entry,               // any entry this cycle
    output logic [2:0]                       o_dbg_cause,
    output logic                             o_dbg_halt_entry,          // ... a halt or step one
    output logic                             o_dbg_ebreak_entry,        // ... an EBREAK one
    output logic                             o_dbg_trigger_entry,       // ... an execute-trigger one

    // Program Buffer run
    input  logic                             i_pb_active = 1'b0,
    output logic                             o_pb_commit,               // a Program Buffer instruction retires
    output logic                             o_pb_done,                 // ... the run's last: an EBREAK
    output logic                             o_pb_abort,                // ... the run's last: an exception

    // FENCE.I: fetch is held while it is the head; it retires only once
    // fetch has nothing outstanding, flushing the icache in that cycle
    output logic                             o_fetch_hold,
    input  logic                             i_fetch_idle,
    output logic                             o_icache_flush,
    // SFENCE.VMA: the TLBs are emptied at the edge that ends the retiring cycle (no wait, unlike FENCE.I: it is a
    // serializing instruction, so its redirect refetches against the empty TLB). Not for one that traps (TVM)
    output logic                             o_sfence,
    // The store buffer. A posted store (the LSU completed it without the bus) retires only when the buffer has room
    // and is pushed in the cycle it retires. FENCE.I and an EBREAK wait for the buffer to be empty: FENCE.I so that
    // the instructions it refetches are the stored ones, EBREAK because tests and debuggers treat it as the end of
    // the program and read memory then (a core that restarted at mtvec before the drain would hide the stores); so
    // does a FENCE that orders writes before reads (below).
    input  logic                             i_sb_ready = 1'b1,
    input  logic                             i_sb_empty = 1'b1,
    output logic                             o_sb_push,
    output logic                             o_sb_push1,        // O4: ... and the store pushed is the second retirement's
    output logic                             o_sb_push2,        // W3e: ... the third's
    // Branch target buffer training, from architectural outcomes only: a retiring branch or jump with its target in
    // the encoding or in a register (not a return), outside a Program Buffer run. taken says whether it went to the
    // target; a conditional branch that fell through removes its own entry; cross: a 32-bit instruction that starts in
    // the last halfword of its dword.
    output logic                             o_btb_upd_valid,
    output logic [63:0]                      o_btb_upd_pc,
    output logic                             o_btb_upd_taken,
    output logic                             o_btb_upd_cross,
    // Branch history table training: a retiring conditional branch and whether it was taken.
    output logic                             o_bht_upd_valid,
    output logic                             o_bht_upd_taken,
    // The committed return-address stack: a retiring call pushes its return address, a retiring return pops.
    output logic                             o_ras_push,
    output logic [63:0]                      o_ras_addr,
    output logic                             o_ras_pop,
    output logic [63:0]                      o_btb_upd_tgt,

    output logic                             o_commit_now,
    output logic [63:0]                      o_pc,
    output logic [63:0]                      o_next_pc,

    output logic                             o_redirect_valid,
    output logic [63:0]                      o_redirect_pc,
    // This redirect changes what address translation of the fetch depends on -- the privilege (a trap, an xRET, an
    // interrupt), satp and the TLBs (a serializing instruction) -- at the edge that ends this cycle, so fetch must
    // not issue from the target in this very cycle
    output logic                             o_redirect_ctx,

    output logic [63:0]                      o_rvfi_order,
    output logic [31:0]                      o_rvfi_insn,
    output logic                             o_rvfi_trap,
    output logic                             o_rvfi_intr,
    output logic [4:0]                       o_rvfi_rs1_addr,
    output logic [4:0]                       o_rvfi_rs2_addr,
    output logic [4:0]                       o_rvfi_rd_addr,
    output logic [63:0]                      o_rvfi_rd_wdata,
    output logic [63:0]                      o_rvfi_pc_rdata,
    output logic [63:0]                      o_rvfi_pc_wdata,
    output logic [63:0]                      o_rvfi_mem_addr,
    output logic [7:0]                       o_rvfi_mem_rmask,
    output logic [7:0]                       o_rvfi_mem_wmask,
    output logic [63:0]                      o_rvfi_mem_rdata,
    output logic [63:0]                      o_rvfi_mem_wdata,
    // F/D, not standard RVFI: the FP register this retirement wrote
    output logic                             o_rvfi_frd_wvalid,
    output logic [4:0]                       o_rvfi_frd_addr,
    output logic [63:0]                      o_rvfi_frd_wdata,
    // O4: RVFI channel 1, the second retirement (valid: o_commit_pop2). Never a trap, an interrupt or an FP
    // register write beside another FP state change.
    output logic [63:0]                      o_rvfi1_order,
    output logic [31:0]                      o_rvfi1_insn,
    output logic [4:0]                       o_rvfi1_rs1_addr,
    output logic [4:0]                       o_rvfi1_rs2_addr,
    output logic [4:0]                       o_rvfi1_rd_addr,
    output logic [63:0]                      o_rvfi1_rd_wdata,
    output logic [63:0]                      o_rvfi1_pc_rdata,
    output logic [63:0]                      o_rvfi1_pc_wdata,
    output logic [63:0]                      o_rvfi1_mem_addr,
    output logic [7:0]                       o_rvfi1_mem_rmask,
    output logic [7:0]                       o_rvfi1_mem_wmask,
    output logic [63:0]                      o_rvfi1_mem_rdata,
    output logic [63:0]                      o_rvfi1_mem_wdata,
    output logic                             o_rvfi1_frd_wvalid,
    output logic [4:0]                       o_rvfi1_frd_addr,
    output logic [63:0]                      o_rvfi1_frd_wdata,
    // W3e: RVFI channel 2, the third retirement (valid: o_commit_pop3), as channel 1
    output logic [63:0]                      o_rvfi2_order,
    output logic [31:0]                      o_rvfi2_insn,
    output logic [4:0]                       o_rvfi2_rs1_addr,
    output logic [4:0]                       o_rvfi2_rs2_addr,
    output logic [4:0]                       o_rvfi2_rd_addr,
    output logic [63:0]                      o_rvfi2_rd_wdata,
    output logic [63:0]                      o_rvfi2_pc_rdata,
    output logic [63:0]                      o_rvfi2_pc_wdata,
    output logic [63:0]                      o_rvfi2_mem_addr,
    output logic [7:0]                       o_rvfi2_mem_rmask,
    output logic [7:0]                       o_rvfi2_mem_wmask,
    output logic [63:0]                      o_rvfi2_mem_rdata,
    output logic [63:0]                      o_rvfi2_mem_wdata,
    output logic                             o_rvfi2_frd_wvalid,
    output logic [4:0]                       o_rvfi2_frd_addr,
    output logic [63:0]                      o_rvfi2_frd_wdata
);
    import qv_pkg::*;

    // ---------------- interrupts ----------------
    // current privilege: the one the head instruction runs at
    logic [1:0] priv_q;
    assign o_priv = priv_q;

    // ref_core.sv's enables, expression for expression: a delegated interrupt
    // is enabled in U, in S when SIE is set and never in M; an M one is
    // enabled below M and in M when MIE is set
    wire mei_pending = i_mie[11] & i_mip[11];
    wire mei_to_s    = i_mideleg[11];
    wire mei_enabled = mei_to_s
        ? ((priv_q == QV_PRIV_U) ? 1'b1 : (priv_q == QV_PRIV_S) ? i_mstatus_sie : 1'b0)
        : ((priv_q != QV_PRIV_M) ? 1'b1 : i_mstatus_mie);
    wire mti_pending = i_mie[7] & i_mip[7];
    wire mti_to_s    = i_mideleg[7];
    wire mti_enabled = mti_to_s
        ? ((priv_q == QV_PRIV_U) ? 1'b1 : (priv_q == QV_PRIV_S) ? i_mstatus_sie : 1'b0)
        : ((priv_q != QV_PRIV_M) ? 1'b1 : i_mstatus_mie);
    wire sei_pending = i_mie[9] & i_mip[9];
    wire sei_to_s    = i_mideleg[9];
    wire sei_enabled = sei_to_s
        ? ((priv_q == QV_PRIV_U) ? 1'b1 : (priv_q == QV_PRIV_S) ? i_mstatus_sie : 1'b0)
        : ((priv_q != QV_PRIV_M) ? 1'b1 : i_mstatus_mie);

    // MSI (the CLINT's msip line), SSI and STI (set by software in mip): never pending without SWINT_EN
    wire msi_pending = SWINT_EN & i_mie[3] & i_mip[3];
    wire msi_to_s    = i_mideleg[3];
    wire msi_enabled = msi_to_s
        ? ((priv_q == QV_PRIV_U) ? 1'b1 : (priv_q == QV_PRIV_S) ? i_mstatus_sie : 1'b0)
        : ((priv_q != QV_PRIV_M) ? 1'b1 : i_mstatus_mie);
    wire ssi_pending = SWINT_EN & i_mie[1] & i_mip[1];
    wire ssi_to_s    = i_mideleg[1];
    wire ssi_enabled = ssi_to_s
        ? ((priv_q == QV_PRIV_U) ? 1'b1 : (priv_q == QV_PRIV_S) ? i_mstatus_sie : 1'b0)
        : ((priv_q != QV_PRIV_M) ? 1'b1 : i_mstatus_mie);
    wire sti_pending = SWINT_EN & i_mie[5] & i_mip[5];
    wire sti_to_s    = i_mideleg[5];
    wire sti_enabled = sti_to_s
        ? ((priv_q == QV_PRIV_U) ? 1'b1 : (priv_q == QV_PRIV_S) ? i_mstatus_sie : 1'b0)
        : ((priv_q != QV_PRIV_M) ? 1'b1 : i_mstatus_mie);

    wire        mei_take = mei_pending && mei_enabled;
    wire        mti_take = mti_pending && mti_enabled;
    wire        sei_take = sei_pending && sei_enabled;
    wire        msi_take = msi_pending && msi_enabled;
    wire        ssi_take = ssi_pending && ssi_enabled;
    wire        sti_take = sti_pending && sti_enabled;
    // Which one: an interrupt that goes to M before one that goes to S (Sail does the same,
    // verification/reference/probes/irq_table.txt), and within each the spec's order MEI > MSI > MTI > SEI > SSI > STI.
    // The vectors list them in that order, MEI first.
    wire [5:0]  i_take = {mei_take, msi_take, mti_take, sei_take, ssi_take, sti_take};
    wire [5:0]  i_to_s = {mei_to_s, msi_to_s, mti_to_s, sei_to_s, ssi_to_s, sti_to_s};
    wire [5:0]  i_grp  = (|(i_take & ~i_to_s)) ? (i_take & ~i_to_s) : (i_take & i_to_s);
    wire [3:0]  int_cause = i_grp[5] ? 4'd11 : i_grp[4] ? 4'd3 : i_grp[3] ? 4'd7 : i_grp[2] ? 4'd9
                          : i_grp[1] ? 4'd1 : i_grp[0] ? 4'd5 : 4'd0;
    wire        int_to_s  = (|i_take) && !(|(i_take & ~i_to_s));

    // The sample point for interrupts, halt requests and single steps: the cycle after a retirement,
    // outside Debug Mode. A halt request or an armed step is taken in preference to an interrupt
    // (ref_core.sv's debug_halt_req_entry / interrupt_taken pair), and to the head's commit.
    logic commit_q;
    // The first retirement after a debug resume retires alone, so the sample point after it is where the reference
    // (one at a time) has its own: an interrupt that was pending through the halt is then taken at the same place.
    logic resumed_q;
    wire  sample_pt  = commit_q && !i_dbg_in_debug;
    wire  halt_take  = sample_pt && (i_dbg_halt_req || i_dbg_stepping);
    wire  irq        = sample_pt && !(i_dbg_halt_req || i_dbg_stepping) && (|i_take);
    assign o_irq_taken      = irq;
    assign o_dbg_halt_entry = halt_take;

    // ---------------- classify the head ----------------
    // a marked fault overrides whatever the entry would otherwise do, as
    // ref_core.sv's instr_faulted gating does
    wire is_sys  = (i_head_ctrl.cls == QV_FU_SYS) && !i_head_ctrl.xcpt;
    wire is_fence_i = is_sys && (i_head_ctrl.sys_op == QV_SYS_FENCE_I);

    // FENCE.I waits for fetch to drain: an icache fill finishing in the
    // flush cycle would revalidate its line (icache.sv), and anything
    // fetched before the flush is refetched by the serializing redirect
    // the head's own routes into Debug Mode (an interrupt or a halt sampled in the same cycle goes first). The
    // dcsr bit follows the privilege exactly as ref_core.sv's ebreak_to_debug does: M, S, else (U and 2'b10) U.
    wire head_ready    = i_head_valid && i_head_entry.complete;
    wire ebreak_bit    = (priv_q == QV_PRIV_M) ? i_dcsr[15] : (priv_q == QV_PRIV_S) ? i_dcsr[13] : i_dcsr[12];
    wire ebreak_entry  = head_ready && is_sys && (i_head_ctrl.sys_op == QV_SYS_EBREAK) && ebreak_bit
                         && !i_dbg_in_debug && !irq && !halt_take;
    wire trigger_entry = head_ready && i_head_ctrl.trig_debug && !i_dbg_in_debug && !irq && !halt_take && !ebreak_entry;
    wire head_dbg_entry = ebreak_entry || trigger_entry;
    assign o_dbg_ebreak_entry  = ebreak_entry;
    assign o_dbg_trigger_entry = trigger_entry;
    assign o_dbg_entry         = halt_take || head_dbg_entry;
    assign o_dbg_cause         = ebreak_entry ? 3'd1 : trigger_entry ? 3'd2 : i_dbg_stepping ? 3'd4 : 3'd3;

    wire sb_posted      = (i_head_ctrl.cls == QV_FU_LSU) && !i_head_ctrl.xcpt && i_lsu_res.posted;
    // A FENCE whose predecessor set has W and successor set has R (not FENCE.TSO, which leaves W->R open) waits too:
    // a younger load from RAM would otherwise read memory while an older store to another dword is still buffered,
    // which another master (the Debug Module's SBA) can see. W->W and the I/O orders hold already: the buffer drains
    // in order, and every access it does not take waits for it to be empty. FENCE retires as an ALU no-op.
    wire is_fence_wr    = (i_head_ctrl.cls == QV_FU_ALU) && !i_head_ctrl.xcpt && !i_head_ctrl.trig_exc
                          && (i_head_entry.raw[6:0] == 7'b0001111) && (i_head_entry.raw[14:12] == 3'b000)
                          && i_head_entry.raw[24] && i_head_entry.raw[21] && (i_head_entry.raw[31:28] != 4'b1000);
    wire sb_drain_first = is_fence_i || (is_sys && i_head_ctrl.sys_op == QV_SYS_EBREAK) || is_fence_wr;
    wire sb_ok          = (!sb_posted || i_sb_ready) && (!sb_drain_first || i_sb_empty);
    wire commit = head_ready && (!is_fence_i || i_fetch_idle) && sb_ok && !irq && !halt_take && !head_dbg_entry;
    // O4, W3: the slots of the commit group, the head in slot 0 (see "the commit group" below); ret[k]: slot k retires
    localparam int NS = 3;                               // slots the group rules are written for; COMMIT_W are used
    logic [NS-1:0] ret, s_post;
    assign o_sb_push1 = ret[1] && s_post[1];
    assign o_sb_push  = |(ret & s_post);
    assign o_sb_push2 = ret[2] && s_post[2];
    always_ff @(posedge clk) begin
        if (rst) commit_q <= 1'b0;
        else     commit_q <= commit;
        if (rst)                resumed_q <= 1'b0;
        else if (i_dbg_resume)  resumed_q <= 1'b1;
        else if (commit)        resumed_q <= 1'b0;
    end

    assign o_fetch_hold   = i_head_valid && is_fence_i;
    assign o_icache_flush = commit && is_fence_i;
    wire is_lsu  = (i_head_ctrl.cls == QV_FU_LSU) && !i_head_ctrl.xcpt;
    wire mem_xcpt = is_lsu && i_lsu_res.xcpt;          // found while executing, not at decode
    wire is_trap = i_head_ctrl.xcpt || mem_xcpt || i_head_ctrl.trig_exc
                || (is_sys && (i_head_ctrl.sys_op == QV_SYS_ECALL || i_head_ctrl.sys_op == QV_SYS_EBREAK));
    wire is_mret = is_sys && (i_head_ctrl.sys_op == QV_SYS_MRET);
    wire is_sret = is_sys && (i_head_ctrl.sys_op == QV_SYS_SRET);

    // In a Program Buffer run a trap is not taken and xRET has no effect; an EBREAK retires (the run is done)
    wire pb_ebreak = i_pb_active && is_sys && (i_head_ctrl.sys_op == QV_SYS_EBREAK);
    wire trap_fx   = is_trap && !i_pb_active;           // the trap path proper: csr_file0, privilege, vector
    wire mret_fx   = is_mret && !i_pb_active;
    wire sret_fx   = is_sret && !i_pb_active;
    wire faulted   = is_trap && !pb_ebreak;             // does not retire: no rd/CSR write, not counted
    assign o_pb_commit = commit && i_pb_active;
    assign o_pb_done   = commit && pb_ebreak;
    assign o_pb_abort  = commit && i_pb_active && is_trap && !pb_ebreak;
    assign o_sfence    = commit && is_sys && (i_head_ctrl.sys_op == QV_SYS_SFENCE_VMA) && !faulted;

    wire is_csr  = (i_head_ctrl.cls == QV_FU_CSR) && !i_head_ctrl.xcpt;

    logic [3:0] cause;
    always_comb begin
        if (i_head_ctrl.xcpt)                          cause = i_head_ctrl.cause;
        else if (i_head_ctrl.trig_exc)                 cause = 4'd3;        // an action-0 trigger: a breakpoint
        else if (mem_xcpt)                             cause = i_lsu_res.cause;
        else if (i_head_ctrl.sys_op == QV_SYS_EBREAK)  cause = 4'd3;
        else if (priv_q == QV_PRIV_U)                  cause = 4'd8;        // ECALL from U
        else if (priv_q == QV_PRIV_S)                  cause = 4'd9;        // ... S
        else if (priv_q == QV_PRIV_M)                  cause = 4'd11;       // ... M
        else                                           cause = 4'd0;        // privilege 2'b10: ref_core.sv falls through to 0
    end

    logic [63:0] tval;
    always_comb begin
        if (i_head_ctrl.xcpt && i_head_ctrl.cause == 4'd2)
            tval = {32'b0, i_head_entry.raw};      // raw is already {16'b0, hw} for RVC
        // a fetch fault in the instruction's second parcel (xcpt_hi) reports that parcel's address, pc + 2 (errata
        // E6; a page fault there reported pc + 8 before, erratum B10, and an access fault the pc)
        else if (i_head_ctrl.xcpt && (i_head_ctrl.cause == 4'd1 || i_head_ctrl.cause == 4'd12))
            tval = i_head_ctrl.xcpt_hi ? i_head_entry.pc + 64'd2 : i_head_entry.pc;
        else if (i_head_ctrl.trig_exc)
            tval = i_head_entry.pc;                // errata E2: the trigger ranks with its cause, so its tval is the pc
        else if (mem_xcpt)
            tval = i_lsu_res.tval;
        else
            tval = 64'b0;
    end

    // ---------------- CSR read-modify-write ----------------
    wire [63:0] csr_src = i_head_entry.value;
    wire [63:0] csr_old = i_csr_rdata ^ i_csr_rmw_fix;      // errata E11: mip.SEIP is modified as its software bit
    always_comb begin
        case (i_head_ctrl.csr_op)
            QV_CSR_RS: o_csr_wdata = csr_old | csr_src;
            QV_CSR_RC: o_csr_wdata = csr_old & ~csr_src;
            default:   o_csr_wdata = csr_src;
        endcase
    end
    assign o_csr_addr = i_head_ctrl.csr_addr;
    assign o_csr_we   = commit && is_csr && !i_head_ctrl.csr_wsup;

    // a trap from below M goes to S when medeleg says so; never from M
    wire trap_to_s = trap_fx && (priv_q != QV_PRIV_M) && i_medeleg[{2'b00, cause}];

    // an interrupt goes through the same csr_file0 trap channel: cause with
    // the interrupt bit, no tval, and its own delegation
    assign o_trap_taken    = (commit && trap_fx) || irq;
    assign o_trap_to_s     = irq ? int_to_s : trap_to_s;
    assign o_sret_taken    = commit && sret_fx;
    assign o_trap_cause    = irq ? {1'b1, 59'b0, int_cause} : {60'b0, cause};
    assign o_trap_val      = irq ? 64'b0 : tval;
    assign o_mret_taken    = commit && mret_fx;
    assign o_instr_retired = commit && !faulted && !(i_dbg_in_debug && i_dcsr[10]);   // dcsr.stopcount

    // ---------------- retirement ----------------
    wire [63:0] rd_value = is_csr ? i_csr_rdata : i_head_entry.value;

    assign o_commit_pop = commit;
    assign o_commit_now = commit;

    // The predictors train on the head, or (O4) on a younger retirement of the group when that is the branch or
    // jump: a group never holds two (below), and a group's older members always retire cleanly, outside a Program
    // Buffer run.
    // the group's slots: entry, control, LSU result, tag (one name per slot: Icarus cannot select a member of an
    // indexed array element)
    /* verilator lint_off UNUSEDSIGNAL */
    rob_entry_t he0, he1, he2;
    rob_ctrl_t  hc0, hc1, hc2;
    lsu_res_t   hr0, hr1, hr2;
    /* verilator lint_on UNUSEDSIGNAL */
    logic [QV_ROB_TAG_W-1:0] ht1, ht2;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [NS-1:0] hv, hrok;                     // (bit 0, the head's, is not looked at)
    /* verilator lint_on UNUSEDSIGNAL */
    logic [NS-1:0] s_ctl;
    /* verilator lint_off UNUSEDSIGNAL */
    rob_entry_t t_entry;                         // its pc, raw and next pc
    /* verilator lint_on UNUSEDSIGNAL */
    assign t_entry = (ret[2] && s_ctl[2]) ? he2 : (ret[1] && s_ctl[1]) ? he1 : he0;

    // ---------------- branch target buffer training ----------------
    wire [1:0]  h_kind = qv_ctl_kind(t_entry.raw);
    wire        h_rvc  = t_entry.raw[1:0] != 2'b11;
    assign o_btb_upd_valid = commit && !faulted && !i_pb_active && (h_kind == 2'd1 || h_kind == 2'd2);
    assign o_btb_upd_cross = !h_rvc && t_entry.pc[2:1] == 2'b11;

    // ---------------- branch history table training ----------------
    assign o_bht_upd_valid = commit && !faulted && !i_pb_active && qv_is_cond(t_entry.raw);
    assign o_bht_upd_taken = t_entry.next_pc != t_entry.pc + (h_rvc ? 64'd2 : 64'd4);

    // ---------------- return-address stack ----------------
    wire h_retires = commit && !faulted && !i_pb_active;
    assign o_ras_push = h_retires && qv_is_call(t_entry.raw);
    assign o_ras_addr = t_entry.pc + (h_rvc ? 64'd2 : 64'd4);
    assign o_ras_pop  = h_retires && h_kind == 2'd3;
    assign o_btb_upd_pc    = t_entry.pc;
    assign o_btb_upd_tgt   = t_entry.next_pc;
    assign o_btb_upd_taken = (h_kind == 2'd2) || (t_entry.next_pc != t_entry.pc + (h_rvc ? 64'd2 : 64'd4));

    // ---------------- the commit group (O4, W3) ----------------
    // With COMMIT_W above 1, the entries behind the head retire in the same cycle, in order, while none has anything
    // the one-wide rules order around a retirement. Every member but the last may be followed (s_pl): the head
    // commits, takes no trap and no Debug Mode entry (commit excludes those), is no CSR, system, serializing, FENCE,
    // atomic or mispredicted op, and runs outside a Program Buffer run and a single step (both retire one at a time);
    // a younger member is not mispredicted. Each younger member (s_ok): complete, no fault marker, trigger mark or
    // memory fault, none of those classes either, its memory result at hand (hrok), and, against every older member
    // (s_grp): at most one posted store a group (and room for it), one branch or jump (the predictors train once),
    // one write of FP state (one FP register write port, one fflags and FS update). The sample point follows the
    // group, so nothing an interrupt or a halt could take sits between two of its members. Slot 2 retires only with
    // COMMIT_W 3.
    assign he0 = i_head_entry;   assign hc0 = i_head_ctrl;   assign hr0 = i_lsu_res;
    assign he1 = i_head1_entry;  assign hc1 = i_head1_ctrl;  assign hr1 = i_lsu_res1;  assign ht1 = i_head1_tag;
    assign he2 = i_head2_entry;  assign hc2 = i_head2_ctrl;  assign hr2 = i_lsu_res2;  assign ht2 = i_head2_tag;
    assign hv   = {i_head2_valid, i_head1_valid, i_head_valid};
    assign hrok = {i_lsu_res2_ok, i_lsu_res1_ok, 1'b1};
    logic [NS-1:0] s_fpw, s_stc, s_mp, s_lsu;
    logic [63:0]   s_pc [NS], s_npc [NS];
    /* verilator lint_off UNUSEDSIGNAL */
    logic [NS-1:0] s_ok, s_grp;                  // (bit 0, the head's, is not looked at)
    logic [NS-1:0] s_pl;                         // (nor the last slot's)
    /* verilator lint_on UNUSEDSIGNAL */
    for (genvar k = 0; k < NS; k++) begin : g_slot
        /* verilator lint_off UNUSEDSIGNAL */
        rob_entry_t e;
        rob_ctrl_t  c;
        lsu_res_t   r;
        /* verilator lint_on UNUSEDSIGNAL */
        assign e = (k == 0) ? he0 : (k == 1) ? he1 : he2;
        assign c = (k == 0) ? hc0 : (k == 1) ? hc1 : hc2;
        assign r = (k == 0) ? hr0 : (k == 1) ? hr1 : hr2;
        wire s_fence  = e.raw[6:0] == 7'b0001111;
        wire s_atomic = e.raw[6:0] == 7'b0101111;
        assign s_lsu[k]  = (c.cls == QV_FU_LSU) && !c.xcpt;
        assign s_ctl[k]  = qv_ctl_kind(e.raw) != 2'd0;
        assign s_fpw[k]  = (c.rd_fp && e.rd_wen) || (c.cls == QV_FU_FPU);
        assign s_post[k] = s_lsu[k] && r.posted;
        assign s_stc[k]  = c.is_store_class;
        assign s_mp[k]   = e.mispredict && !e.recovered;
        assign s_pc[k]   = e.pc;
        assign s_npc[k]  = e.next_pc;
        if (k == 0) begin : g_head
            assign s_pl[k]  = !is_trap && (c.cls != QV_FU_CSR) && (c.cls != QV_FU_SYS) && !c.serialize
                              && !e.mispredict && !s_fence && !s_atomic && !i_pb_active && !i_dbg_stepping
                              && !(SWINT_EN && resumed_q);
            assign s_ok[k]  = 1'b1;
            assign s_grp[k] = 1'b1;
            assign ret[k]   = commit;
        end else begin : g_young
            assign s_pl[k]  = !e.mispredict;
            assign s_ok[k]  = hv[k] && e.complete && !c.xcpt && !c.trig_exc && !c.trig_debug
                              && (c.cls != QV_FU_CSR) && (c.cls != QV_FU_SYS) && !c.serialize
                              && !s_fence && !s_atomic && (!s_lsu[k] || (hrok[k] && !r.xcpt))
                              && (!s_post[k] || i_sb_ready);
            assign s_grp[k] = !(s_post[k] && |s_post[k-1:0]) && !(s_ctl[k] && |s_ctl[k-1:0])
                              && !(s_fpw[k] && |s_fpw[k-1:0]);
            assign ret[k]   = (k < COMMIT_W) && commit && &s_pl[k-1:0] && &s_ok[k:1] && &s_grp[k:1];
        end
    end
    assign o_commit_pop2   = ret[1];
    assign o_instr_retired2 = ret[1];           // a group retires outside Debug Mode, so stopcount never applies

    assign o_regfile2_we   = ret[1] && he1.rd_wen && !hc1.rd_fp;     // never a trap
    assign o_regfile2_sel  = he1.rd;
    assign o_regfile2_data = he1.value;
    assign o_commit2_valid  = ret[1];
    assign o_commit2_rd     = he1.rd;
    assign o_commit2_rd_wen = he1.rd_wen;
    assign o_commit2_rd_fp  = hc1.rd_fp;
    assign o_commit2_tag    = ht1;
    assign o_commit_pop3    = ret[2];
    assign o_instr_retired3 = ret[2];
    assign o_regfile3_we   = ret[2] && he2.rd_wen && !hc2.rd_fp;
    assign o_regfile3_sel  = he2.rd;
    assign o_regfile3_data = he2.value;
    assign o_commit3_valid  = ret[2];
    assign o_commit3_rd     = he2.rd;
    assign o_commit3_rd_wen = he2.rd_wen;
    assign o_commit3_rd_fp  = hc2.rd_fp;
    assign o_commit3_tag    = ht2;

    // ---------------- LR/SC reservation ----------------
    // Set by a clean LR, to the address it loaded. Cleared by retiring any
    // store-class op -- a store, an SC (whether or not it succeeded) or an
    // AMO -- faulting or not, at any address; ref_core.sv's rule exactly. Traps
    // and interrupts leave it alone. The LSU reads it when an SC reaches the
    // head: everything older has retired by then, so it can't change under it.
    logic        res_valid_q;
    logic [63:0] res_addr_q;
    always_ff @(posedge clk) begin
        if (rst) begin
            res_valid_q <= 1'b0;
        end else if (commit && i_head_ctrl.is_lr && !is_trap) begin
            res_valid_q <= 1'b1;
            res_addr_q  <= i_lsu_res.vaddr;
        end else if (|(ret & s_stc)) begin
            res_valid_q <= 1'b0;                     // (an LR never retires behind another, a store may)
        end
    end
    assign o_res_valid = res_valid_q;
    assign o_res_addr  = res_addr_q;

    // a memory op that faults while executing still has rd_wen set
    wire writes_rd = i_head_entry.rd_wen && !is_trap;
    wire rd_fp     = i_head_ctrl.rd_fp;
    assign o_regfile_we   = commit && writes_rd && !rd_fp;
    assign o_regfile_sel  = i_head_entry.rd;
    assign o_regfile_data = rd_value;

    assign o_commit_valid  = commit;
    assign o_commit_rd     = i_head_entry.rd;
    assign o_commit_rd_wen = i_head_entry.rd_wen;
    assign o_commit_rd_fp  = rd_fp;

    // one FP register write and one fflags accrual a cycle: a group writes FP state at most once (above)
    wire [NS-1:1] fp_w = ret[NS-1:1] & s_fpw[NS-1:1];             // ... by a younger member
    assign o_fprf_we   = (commit && writes_rd && rd_fp) || (fp_w[1] && he1.rd_wen && hc1.rd_fp)
                       || (fp_w[2] && he2.rd_wen && hc2.rd_fp);
    assign o_fprf_sel  = fp_w[2] ? he2.rd : fp_w[1] ? he1.rd : he0.rd;
    assign o_fprf_data = fp_w[2] ? he2.value : fp_w[1] ? he1.value : he0.value;
    assign o_fp_accrue = (commit && !faulted && hc0.cls == QV_FU_FPU) ? he0.fflags
                       : (fp_w[1] && hc1.cls == QV_FU_FPU) ? he1.fflags
                       : (fp_w[2] && hc2.cls == QV_FU_FPU) ? he2.fflags : 5'b0;
    assign o_commit_tag    = i_head_tag;

    // ---------------- next pc / redirect ----------------
    logic [63:0] actual_next_pc;
    logic [63:0] arch_pc_q;
    always_comb begin
        if (trap_fx)      actual_next_pc = trap_to_s ? {i_stvec[63:2], 2'b00} : {i_mtvec[63:2], 2'b00};
        else if (mret_fx) actual_next_pc = i_mepc;
        else if (sret_fx) actual_next_pc = i_sepc;
        else              actual_next_pc = i_head_entry.next_pc;
    end
    // probes read by name from outside (lockstep_side.sv: h_fpw; perf_common.svh: plain1): the head writes FP
    // state; the head retires and may be followed
    /* verilator lint_off UNUSEDSIGNAL */
    wire h_fpw  = s_fpw[0];
    wire plain1 = (COMMIT_W > 1) && commit && s_pl[0];
    /* verilator lint_on UNUSEDSIGNAL */
    // the group's last member: its next pc is where the architectural pc goes; and how many retire
    wire [63:0] last_next_pc = ret[2] ? he2.next_pc : ret[1] ? he1.next_pc : actual_next_pc;
    wire [1:0]  n_ret        = 2'(ret[0]) + 2'(ret[1]) + 2'(ret[2]);
    // a younger member that recovered at execute redirected fetch already; one that did not redirects now (it is
    // the group's last: a mispredicted member is never followed)
    wire        young_redir  = |(ret[NS-1:1] & s_mp[NS-1:1]);

    // privilege after this retirement; trap wins over xRET, as in ref_core.sv
    always_ff @(posedge clk) begin
        if (rst) begin
            priv_q <= QV_PRIV_M;
        end else if (irq) begin
            priv_q <= int_to_s ? QV_PRIV_S : QV_PRIV_M;
        end else if (commit) begin
            if (trap_fx)      priv_q <= trap_to_s ? QV_PRIV_S : QV_PRIV_M;
            else if (mret_fx) priv_q <= i_mstatus_mpp;
            else if (sret_fx) priv_q <= i_mstatus_spp ? QV_PRIV_S : QV_PRIV_U;
        end
    end

    // an interrupt redirects to the vector of the mode it is taken in: the base, plus 4 * cause when that
    // xtvec's MODE is vectored (errata E4; exceptions always go to the base)
    wire [63:0] irq_tvec   = int_to_s ? i_stvec : i_mtvec;
    wire [63:0] irq_vector = {irq_tvec[63:2], 2'b00} + ((irq_tvec[1:0] == 2'b01) ? {58'b0, int_cause, 2'b00} : 64'b0);
    // A debug entry redirects to the architectural pc (fetch is held, so it only records it and everything
    // in flight is flushed); a resume restarts at the live dpc.
    // (O4) a group redirects only for its last, a mispredicted branch: its older members can do none of these
    // (O3) a mispredict recovered at execute has redirected fetch already: none for it here
    assign o_redirect_valid = irq || halt_take || head_dbg_entry || i_dbg_resume
                              || (commit && (trap_fx || mret_fx || sret_fx || s_mp[0] || i_head_ctrl.serialize))
                              || young_redir;
    assign o_redirect_pc    = irq ? irq_vector : (halt_take || head_dbg_entry) ? arch_pc_q : i_dbg_resume ? i_dpc
                            : last_next_pc;
    assign o_redirect_ctx   = irq || (commit && (trap_fx || mret_fx || sret_fx || i_head_ctrl.serialize));

    // architectural PC: the next instruction to retire
    always_ff @(posedge clk) begin
        if (rst)                arch_pc_q <= RESET_PC;
        else if (irq)           arch_pc_q <= irq_vector;
        else if (i_dbg_resume)  arch_pc_q <= i_dpc;
        else if (commit)        arch_pc_q <= last_next_pc;
    end
    assign o_pc      = arch_pc_q;
    assign o_next_pc = actual_next_pc;

    // ---------------- RVFI ----------------
    logic [63:0] order_q, prev_pc_wdata_q;
    always_ff @(posedge clk) begin
        if (rst) begin
            order_q         <= 64'b0;
            prev_pc_wdata_q <= RESET_PC;
        end else if (commit) begin
            order_q         <= order_q + 64'(n_ret);
            prev_pc_wdata_q <= last_next_pc;
        end
    end

    assign o_rvfi_order     = order_q;
    assign o_rvfi_insn      = i_head_entry.raw;
    assign o_rvfi_trap      = commit && trap_fx;
    assign o_rvfi_intr      = commit && (i_head_entry.pc != prev_pc_wdata_q);
    assign o_rvfi_rs1_addr  = i_head_ctrl.rvfi_rs1;      // their values: kept by core.sv
    assign o_rvfi_rs2_addr  = i_head_ctrl.rvfi_rs2;
    assign o_rvfi_rd_addr   = (writes_rd && !rd_fp) ? i_head_entry.rd : 5'b0;
    assign o_rvfi_rd_wdata  = (writes_rd && !rd_fp && i_head_entry.rd != 5'b0) ? rd_value : 64'b0;
    assign o_rvfi_frd_wvalid = commit && writes_rd && rd_fp;
    assign o_rvfi_frd_addr   = (writes_rd && rd_fp) ? i_head_entry.rd : 5'b0;
    assign o_rvfi_frd_wdata  = (writes_rd && rd_fp) ? i_head_entry.value : 64'b0;
    assign o_rvfi_pc_rdata  = i_head_entry.pc;
    assign o_rvfi_pc_wdata  = actual_next_pc;
    // a trapping access still reports its would-be fields, as ref_core.sv does
    assign o_rvfi_mem_addr  = is_lsu ? i_lsu_res.mem_addr  : 64'b0;
    assign o_rvfi_mem_rmask = is_lsu ? i_lsu_res.mem_rmask : 8'b0;
    assign o_rvfi_mem_wmask = is_lsu ? i_lsu_res.mem_wmask : 8'b0;
    assign o_rvfi_mem_rdata = is_lsu ? i_lsu_res.mem_rdata : 64'b0;
    assign o_rvfi_mem_wdata = is_lsu ? i_lsu_res.mem_wdata : 64'b0;

    // channel 1: the second retirement (its pc is the head's next pc, so it is never an interrupt's first)
    assign o_rvfi1_order      = order_q + 64'd1;
    assign o_rvfi1_insn       = he1.raw;
    assign o_rvfi1_rs1_addr   = hc1.rvfi_rs1;
    assign o_rvfi1_rs2_addr   = hc1.rvfi_rs2;
    assign o_rvfi1_rd_addr    = (he1.rd_wen && !hc1.rd_fp) ? he1.rd : 5'b0;
    assign o_rvfi1_rd_wdata   = (he1.rd_wen && !hc1.rd_fp && he1.rd != 5'b0) ? he1.value : 64'b0;
    assign o_rvfi1_frd_wvalid = ret[1] && he1.rd_wen && hc1.rd_fp;
    assign o_rvfi1_frd_addr   = (he1.rd_wen && hc1.rd_fp) ? he1.rd : 5'b0;
    assign o_rvfi1_frd_wdata  = (he1.rd_wen && hc1.rd_fp) ? he1.value : 64'b0;
    assign o_rvfi1_pc_rdata   = he1.pc;
    assign o_rvfi1_pc_wdata   = he1.next_pc;
    assign o_rvfi1_mem_addr   = s_lsu[1] ? hr1.mem_addr  : 64'b0;
    assign o_rvfi1_mem_rmask  = s_lsu[1] ? hr1.mem_rmask : 8'b0;
    assign o_rvfi1_mem_wmask  = s_lsu[1] ? hr1.mem_wmask : 8'b0;
    assign o_rvfi1_mem_rdata  = s_lsu[1] ? hr1.mem_rdata : 64'b0;
    assign o_rvfi1_mem_wdata  = s_lsu[1] ? hr1.mem_wdata : 64'b0;

    // channel 2 (W3e): the third retirement, likewise
    assign o_rvfi2_order      = order_q + 64'd2;
    assign o_rvfi2_insn       = he2.raw;
    assign o_rvfi2_rs1_addr   = hc2.rvfi_rs1;
    assign o_rvfi2_rs2_addr   = hc2.rvfi_rs2;
    assign o_rvfi2_rd_addr    = (he2.rd_wen && !hc2.rd_fp) ? he2.rd : 5'b0;
    assign o_rvfi2_rd_wdata   = (he2.rd_wen && !hc2.rd_fp && he2.rd != 5'b0) ? he2.value : 64'b0;
    assign o_rvfi2_frd_wvalid = ret[2] && he2.rd_wen && hc2.rd_fp;
    assign o_rvfi2_frd_addr   = (he2.rd_wen && hc2.rd_fp) ? he2.rd : 5'b0;
    assign o_rvfi2_frd_wdata  = (he2.rd_wen && hc2.rd_fp) ? he2.value : 64'b0;
    assign o_rvfi2_pc_rdata   = he2.pc;
    assign o_rvfi2_pc_wdata   = he2.next_pc;
    assign o_rvfi2_mem_addr   = s_lsu[2] ? hr2.mem_addr  : 64'b0;
    assign o_rvfi2_mem_rmask  = s_lsu[2] ? hr2.mem_rmask : 8'b0;
    assign o_rvfi2_mem_wmask  = s_lsu[2] ? hr2.mem_wmask : 8'b0;
    assign o_rvfi2_mem_rdata  = s_lsu[2] ? hr2.mem_rdata : 64'b0;
    assign o_rvfi2_mem_wdata  = s_lsu[2] ? hr2.mem_wdata : 64'b0;

`ifndef SYNTHESIS
    // a group is consecutive instructions of the program
    for (genvar k = 1; k < NS; k++) begin : g_adj
        always @(posedge clk) if (!rst && ret[k] && s_pc[k] != s_npc[k-1])
            $error("qv_commit: a group member %0d that does not follow the one before it", k);
    end
`endif
endmodule
