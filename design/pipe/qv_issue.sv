// SPDX-License-Identifier: MIT

/*
 * qv_issue -- in-order issue: operand resolution, ROB allocation and
 * functional-unit dispatch, one uop per cycle.
 *
 * Each source operand resolves, in order:
 *   1. not a register (rsN_used=0, which includes x0)  -> the immediate;
 *   2. no in-flight producer                          -> regfile0;
 *   3. producer's result on the writeback bus now     -> bypass (BYPASS_EN);
 *   4. producer completed, waiting in the ROB         -> the ROB entry;
 *   5. otherwise                                      -> stall this cycle.
 *
 * The producer table holds, per architectural register, whether an
 * in-flight instruction will write it and that instruction's ROB tag. It
 * is set at issue and cleared when that same instruction commits -- the
 * tag compare matters: if a younger instruction has since claimed the
 * register, the older one's commit must leave the claim alone. x0 is
 * never claimed. On a same-cycle clear and claim of one register, the
 * claim (the younger) wins. A flush clears every claim: everything in
 * flight is dead and regfile0 holds the architectural state.
 *
 * RVFI's source registers are carried in the ROB; their values are the
 * operands the uop's unit takes, which core.sv keeps by ROB index.
 *
 * Debug knobs: SERIALIZE=1 issues only into an empty ROB (one
 * instruction in flight); BYPASS_EN=0 drops path 3, turning a back-to-
 * back dependence into a one-cycle stall.
 *
 * F/D: an operand that is an FP register (rs1_fp, rs2_fp; rs3 always) resolves the same way through a second
 * producer table, the FP register file (fprf0) and the ROB; f0 is claimed like any other register. Path 3 also
 * takes the FPU's writeback bus. FPU ops go to qv_exu_fpu; a divide or square root waits for its side unit to be
 * free. RVFI reports an FP source as register 0 (RVFI's rs fields are integer registers).
 *
 * LSU_BYPASS (O2d): path 3 also takes the LSU's writeback, so an op that needs a load's value issues in the cycle
 * the load completes rather than a cycle later from the ROB. (It is a long path, from the memory port's data input
 * through the LSU's extension into the operand registers; nothing here measures clock rate.)
 *
 * CSR_LATE (P10c): a CSR op's rd value is made at commit (its ROB value and
 * its writeback are only the ALU's pass of its source), so its claim is
 * marked late: paths 3 and 4 never apply to it, and a dependent waits until
 * the claim clears at the commit, then reads regfile0. (Without it, every CSR
 * op serializes and nothing younger survives to read the claim.)
 *
 * RS_DEPTH (O1): a reservation station (qv_rs) of that many entries. Dispatch (ROB allocation, the claim, the
 * operands resolved as above) stays in order, one uop a cycle; what changes is that a uop which cannot go to its unit
 * in the dispatch cycle -- an operand at step 5, or its unit's port taken -- goes into the station instead of
 * stalling dispatch, and leaves it when its operands exist and its unit is free, possibly before older uops. A uop
 * goes straight to its unit, exactly as without the station, when its operands are ready, its unit is free and the
 * station does not take that unit's port in this cycle (for a divide or an FP divide/square root: holds none of its
 * kind, so those keep program order). The station takes in every writeback bus and the commit bus (i_wbc: commit's
 * regfile write, which is what wakes a late operand). Memory ops do not use it. Without LSQ_WAIT they still dispatch
 * only with their operands ready and the LSU (or the load/store queue) free; with LSQ_WAIT (O1c: the station and the
 * queue both there) a memory op needs only room in the queue, and its operands (o_lsu_opa, o_lsu_opb, in the station's
 * form) wait there. RS_DEPTH 0 is the core without it, cycle for cycle.
 *
 * DISPATCH_W 2 (O4c): a second uop (i_uop1, the next instruction behind i_uop) dispatches in the same cycle when the
 * pair rules allow: slot 0 dispatches; there is ROB room for two; it is not a SERIALIZE build or a Program Buffer run;
 * neither is a CSR, system, FENCE, serializing, divide, FP divide/square root or atomic uop, or carries a fault or a
 * trigger mark (those dispatch alone); at most one is a memory op (one push into the queue), and at most one touches
 * FP state (one FP claim, the FP register file's three read ports and the third ROB lookup serve that one). Slot 1's
 * sources resolve as slot 0's do, from its own read ports (rs1b, rs2b) and ROB lookups (4, 5), except a source that
 * is slot 0's destination: that value cannot exist in this cycle, so the operand waits for slot 0's tag (never late:
 * slot 0 is no CSR op), and slot 1 cannot go straight to its unit -- it goes into the station, or waits in the queue,
 * or the pair splits. The ports go to the station's picks first, then slot 0, then slot 1. Slot 1's claim comes after
 * slot 0's, so it wins a register both write.
 *
 * ALU_PORTS 2 (O4d): a second ALU port, for ALU uops that need no multiplier (branches and multiplies keep port 0:
 * R6 of the O4 plan). Port 0 goes to the station's oldest ready ALU/BRU entry, else slot 0, else slot 1; port 1 to
 * the station's next ready such entry, else a ready plain ALU uop that got no port 0 (slot 0 first). Port 1's
 * writeback (i_wbp) is a bypass source and wakes operands, as port 0's does.
 */
module qv_issue #(
    parameter bit SERIALIZE = 1'b0,
    parameter bit BYPASS_EN = 1'b1,
    parameter bit CSR_LATE  = 1'b0,
    parameter bit LSU_BYPASS = 1'b0,            // path 3 also takes the LSU's writeback (O2d)
    parameter int RS_DEPTH  = 0,                // reservation-station entries (O1); 0: none
    parameter bit LSQ_WAIT  = 1'b0,             // a memory op's operands may wait in the load/store queue (O1c)
    parameter int DISPATCH_W = 1,               // O4c: 2 dispatches a second uop in the same cycle when it may
    parameter int ALU_PORTS  = 1,               // O4d: 2 adds a second ALU port (no branch, no multiply); W3g: 3
    parameter bit MEM2       = 1'b0             // W3c: two memory engines: a pair may hold two memory ops
) (
    input  logic                             clk,
    input  logic                             rst,
    input  logic                             i_flush,
    input  logic [(1<<qv_pkg::QV_ROB_TAG_W)-1:0] i_kill_vec = '0,   // (O3) tags killed by a recovery at execute
    // (O3) a recovery at execute this cycle, and the ROB entries it leaves (qv_rob's o_surv_*, oldest first): the
    // producer tables are rebuilt from them
    input  logic                             i_kill = 1'b0,
    input  logic [qv_pkg::QV_ROB_DEPTH-1:0]  i_surv_live = '0,
    input  logic [qv_pkg::QV_ROB_DEPTH-1:0][qv_pkg::QV_ROB_TAG_W-1:0] i_surv_tag = '0,
    input  logic [qv_pkg::QV_ROB_DEPTH-1:0][4:0] i_surv_rd = '0,
    input  logic [qv_pkg::QV_ROB_DEPTH-1:0]  i_surv_int = '0,
    input  logic [qv_pkg::QV_ROB_DEPTH-1:0]  i_surv_fp = '0,
    input  logic [qv_pkg::QV_ROB_DEPTH-1:0]  i_surv_csr = '0,

    input  logic                             i_uop_valid,
    // code is kept for debugging only
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::uop_t                     i_uop,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic                             o_issue,

    output logic [4:0]                       o_rs1_sel,
    output logic [4:0]                       o_rs2_sel,
    input  logic [63:0]                      i_rs1_data,
    input  logic [63:0]                      i_rs2_data,

    output logic                             o_alloc_valid,
    output logic [63:0]                      o_alloc_pc,
    output logic [31:0]                      o_alloc_raw,
    output logic [4:0]                       o_alloc_rd,
    output logic                             o_alloc_rd_wen,
    output logic [63:0]                      o_alloc_next_pc,
    output qv_pkg::rob_ctrl_t                o_alloc_ctrl,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_alloc_tag,
    input  logic                             i_alloc_ready,
    input  logic                             i_rob_empty,

    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  o_lookup1_tag,
    input  logic                             i_lookup1_complete,
    input  logic [63:0]                      i_lookup1_value,
    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  o_lookup2_tag,
    input  logic                             i_lookup2_complete,
    input  logic [63:0]                      i_lookup2_value,
    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  o_lookup3_tag,
    input  logic                             i_lookup3_complete = 1'b0,
    input  logic [63:0]                      i_lookup3_value = 64'b0,

    // F/D: the FP register file's read ports, the FPU's writeback (bypass), the FPU's request port
    output logic [4:0]                       o_frs1_sel,
    output logic [4:0]                       o_frs2_sel,
    output logic [4:0]                       o_frs3_sel,
    input  logic [63:0]                      i_frs1_data = 64'b0,
    input  logic [63:0]                      i_frs2_data = 64'b0,
    input  logic [63:0]                      i_frs3_data = 64'b0,
    // flags are for the ROB
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::wb_fp_t                   i_wbf = '0,
    // (LSU_BYPASS) the LSU's writeback: a load's value in its completion cycle
    input  qv_pkg::wb_t                      i_wbl = '0,
    input  qv_pkg::wb_t                      i_wbl1 = '0,      // W3c: the second engine's
    // (RS_DEPTH) the divider's writeback and the commit bus (commit's regfile write and the committing tag): they
    // wake the station's operands
    input  qv_pkg::wb_t                      i_wbd = '0,
    input  qv_pkg::wb_t                      i_wbc = '0,
    /* verilator lint_on UNUSEDSIGNAL */
    output qv_pkg::fpu_req_t                 o_fpu_req,
    input  logic                             i_fpu_ds_free = 1'b1,   // registered: one divide/sqrt at a time

    // bypass needs only valid/tag/value; next_pc/mispredict are for the ROB
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::wb_t                      i_wb,
    /* verilator lint_on UNUSEDSIGNAL */
    output qv_pkg::fu_req_t                  o_alu_req,
    output qv_pkg::fu_req_t                  o_bru_req,
    output qv_pkg::fu_req_t                  o_lsu_req,
    output qv_pkg::rs_opnd_t                 o_lsu_opa,    // (LSQ_WAIT) its operands: ready, or the producer's tag
    output qv_pkg::rs_opnd_t                 o_lsu_opb,
    input  logic                             i_lsu_free,   // registered: one memory op at a time
    // (W3c, MEM2) the second of two memory ops dispatched together (the queue takes both, in order), and room for two
    output qv_pkg::fu_req_t                  o_lsu_req1,
    output qv_pkg::rs_opnd_t                 o_lsu_opa1,
    output qv_pkg::rs_opnd_t                 o_lsu_opb1,
    input  logic                             i_lsu_free2 = 1'b0,
    output qv_pkg::fu_req_t                  o_div_req,
    input  logic                             i_div_free,   // registered: one divide at a time

    input  logic                             i_commit_valid,
    input  logic [4:0]                       i_commit_rd,
    input  logic                             i_commit_rd_wen,
    input  logic                             i_commit_rd_fp = 1'b0,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_commit_tag,
    // O4: a second retirement in the same cycle (the younger of the two): its claim is cleared the same way
    input  logic                             i_commit2_valid = 1'b0,
    input  logic [4:0]                       i_commit2_rd = 5'b0,
    input  logic                             i_commit2_rd_wen = 1'b0,
    input  logic                             i_commit2_rd_fp = 1'b0,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_commit2_tag = '0,
    // W3e: a third (the youngest of the three)
    input  logic                             i_commit3_valid = 1'b0,
    input  logic [4:0]                       i_commit3_rd = 5'b0,
    input  logic                             i_commit3_rd_wen = 1'b0,
    input  logic                             i_commit3_rd_fp = 1'b0,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_commit3_tag = '0,

    // O4c: the second dispatching uop (slot 1), and what it needs of its own; the defaults are a one-wide core
    input  logic                             i_uop1_valid = 1'b0,
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::uop_t                     i_uop1 = '0,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic                             i_pb_active = 1'b0,
    output logic                             o_issue2,
    output logic [4:0]                       o_rs1b_sel,
    output logic [4:0]                       o_rs2b_sel,
    input  logic [63:0]                      i_rs1b_data = 64'b0,
    input  logic [63:0]                      i_rs2b_data = 64'b0,
    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  o_lookup4_tag,
    input  logic                             i_lookup4_complete = 1'b0,
    input  logic [63:0]                      i_lookup4_value = 64'b0,
    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  o_lookup5_tag,
    input  logic                             i_lookup5_complete = 1'b0,
    input  logic [63:0]                      i_lookup5_value = 64'b0,
    output logic                             o_alloc2_valid,
    output logic [63:0]                      o_alloc2_pc,
    output logic [31:0]                      o_alloc2_raw,
    output logic [4:0]                       o_alloc2_rd,
    output logic                             o_alloc2_rd_wen,
    output logic [63:0]                      o_alloc2_next_pc,
    output qv_pkg::rob_ctrl_t                o_alloc2_ctrl,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_alloc_tag1 = '0,
    input  logic                             i_alloc_ready2 = 1'b0,
    // W3f: the third dispatching uop (slot 2), likewise; it dispatches only with slots 0 and 1
    input  logic                             i_uop2_valid = 1'b0,
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::uop_t                     i_uop2 = '0,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic                             o_issue3,
    output logic [4:0]                       o_rs1c_sel,
    output logic [4:0]                       o_rs2c_sel,
    input  logic [63:0]                      i_rs1c_data = 64'b0,
    input  logic [63:0]                      i_rs2c_data = 64'b0,
    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  o_lookup6_tag,
    input  logic                             i_lookup6_complete = 1'b0,
    input  logic [63:0]                      i_lookup6_value = 64'b0,
    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  o_lookup7_tag,
    input  logic                             i_lookup7_complete = 1'b0,
    input  logic [63:0]                      i_lookup7_value = 64'b0,
    output logic                             o_alloc3_valid,
    output logic [63:0]                      o_alloc3_pc,
    output logic [31:0]                      o_alloc3_raw,
    output logic [4:0]                       o_alloc3_rd,
    output logic                             o_alloc3_rd_wen,
    output logic [63:0]                      o_alloc3_next_pc,
    output qv_pkg::rob_ctrl_t                o_alloc3_ctrl,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_alloc_tag2 = '0,
    input  logic                             i_alloc_ready3 = 1'b0,
    // each slot's operands as resolved (ready with the value, or the producer), for RVFI's source values (core.sv)
    output qv_pkg::rs_opnd_t                 o_src0_a,
    output qv_pkg::rs_opnd_t                 o_src0_b,
    output qv_pkg::rs_opnd_t                 o_src1_a,
    output qv_pkg::rs_opnd_t                 o_src1_b,
    output qv_pkg::rs_opnd_t                 o_src2_a,       // (W3f)
    output qv_pkg::rs_opnd_t                 o_src2_b,

    // O4d: the second ALU port: its request, and its writeback
    output qv_pkg::fu_req_t                  o_alu1_req,
    output qv_pkg::fu_req_t                  o_alu2_req,      // (W3g) the third ALU port's
    input  qv_pkg::wb_t                      i_wbp = '0,
    input  qv_pkg::wb_t                      i_wbq = '0       // (W3g) the third ALU port's writeback
);
    import qv_pkg::*;

    // ---------------- producer table ----------------
    logic                    prod_busy_q [0:31];
    logic [QV_ROB_TAG_W-1:0] prod_tag_q  [0:31];
    logic                    prod_late_q [0:31];     // (CSR_LATE) the producer's value is made at its commit

    // F/D: the FP registers' producers (never late: no CSR op writes an FP register)
    logic                    fprod_busy_q [0:31];
    logic [QV_ROB_TAG_W-1:0] fprod_tag_q  [0:31];

    wire                    p1_busy = i_uop.rs1_fp ? fprod_busy_q[i_uop.rs1] : prod_busy_q[i_uop.rs1];
    wire [QV_ROB_TAG_W-1:0] p1_tag  = i_uop.rs1_fp ? fprod_tag_q[i_uop.rs1] : prod_tag_q[i_uop.rs1];
    wire                    p1_late = !i_uop.rs1_fp && prod_late_q[i_uop.rs1];
    wire                    p2_busy = i_uop.rs2_fp ? fprod_busy_q[i_uop.rs2] : prod_busy_q[i_uop.rs2];
    wire [QV_ROB_TAG_W-1:0] p2_tag  = i_uop.rs2_fp ? fprod_tag_q[i_uop.rs2] : prod_tag_q[i_uop.rs2];
    wire                    p2_late = !i_uop.rs2_fp && prod_late_q[i_uop.rs2];
    wire                    p3_busy = fprod_busy_q[i_uop.rs3];
    wire [QV_ROB_TAG_W-1:0] p3_tag  = fprod_tag_q[i_uop.rs3];
    wire [63:0]             r1_data = i_uop.rs1_fp ? i_frs1_data : i_rs1_data;
    wire [63:0]             r2_data = i_uop.rs2_fp ? i_frs2_data : i_rs2_data;

    // (O4c) what touches FP state: FP sources, an FP destination, the FPU (its flags). At most one slot of a pair does,
    // and the FP read ports and the third lookup serve it (slot 1 only when it is that one).
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic touches_fp(input uop_t u);
        return (u.rs1_used && u.rs1_fp) || (u.rs2_used && u.rs2_fp) || u.rs3_used || (u.rd_wen && u.rd_fp)
            || (u.fu == QV_FU_FPU);
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    wire fp_s0 = touches_fp(i_uop);
    wire fp_s1 = (DISPATCH_W > 1) && touches_fp(i_uop1) && !fp_s0;
    wire fp_s2 = (DISPATCH_W > 2) && i_uop2_valid && touches_fp(i_uop2) && !fp_s0 && !fp_s1;      // (W3f)

    // (O4c) slot 1's producers: the tables, or slot 0 when slot 0 writes that register (it is being allocated now)
    wire s0_wr_x = i_uop.rd_wen && !i_uop.rd_fp && (i_uop.rd != 5'd0);
    wire s0_wr_f = i_uop.rd_wen && i_uop.rd_fp;
    wire q1_hit  = i_uop1.rs1_used && (i_uop1.rs1_fp ? s0_wr_f : s0_wr_x) && (i_uop1.rs1 == i_uop.rd);
    wire q2_hit  = i_uop1.rs2_used && (i_uop1.rs2_fp ? s0_wr_f : s0_wr_x) && (i_uop1.rs2 == i_uop.rd);
    wire q3_hit  = i_uop1.rs3_used && s0_wr_f && (i_uop1.rs3 == i_uop.rd);
    wire                    q1_busy = q1_hit || (i_uop1.rs1_fp ? fprod_busy_q[i_uop1.rs1] : prod_busy_q[i_uop1.rs1]);
    wire [QV_ROB_TAG_W-1:0] q1_tag  = q1_hit ? i_alloc_tag
                                    : i_uop1.rs1_fp ? fprod_tag_q[i_uop1.rs1] : prod_tag_q[i_uop1.rs1];
    wire                    q1_late = !q1_hit && !i_uop1.rs1_fp && prod_late_q[i_uop1.rs1];
    wire                    q2_busy = q2_hit || (i_uop1.rs2_fp ? fprod_busy_q[i_uop1.rs2] : prod_busy_q[i_uop1.rs2]);
    wire [QV_ROB_TAG_W-1:0] q2_tag  = q2_hit ? i_alloc_tag
                                    : i_uop1.rs2_fp ? fprod_tag_q[i_uop1.rs2] : prod_tag_q[i_uop1.rs2];
    wire                    q2_late = !q2_hit && !i_uop1.rs2_fp && prod_late_q[i_uop1.rs2];
    wire                    q3_busy = q3_hit || fprod_busy_q[i_uop1.rs3];
    wire [QV_ROB_TAG_W-1:0] q3_tag  = q3_hit ? i_alloc_tag : fprod_tag_q[i_uop1.rs3];
    wire [63:0]             s1_r1   = i_uop1.rs1_fp ? i_frs1_data : i_rs1b_data;
    wire [63:0]             s1_r2   = i_uop1.rs2_fp ? i_frs2_data : i_rs2b_data;
    assign o_rs1b_sel    = i_uop1.rs1;
    assign o_rs2b_sel    = i_uop1.rs2;
    assign o_lookup4_tag = q1_tag;
    assign o_lookup5_tag = q2_tag;

    // (W3f) slot 2's producers: the tables, or slot 1, else slot 0, when that slot writes the register (the younger
    // writer is the one the program reads: slot 1 over slot 0)
    wire s1_wr_x = i_uop1.rd_wen && !i_uop1.rd_fp && (i_uop1.rd != 5'd0);
    wire s1_wr_f = i_uop1.rd_wen && i_uop1.rd_fp;
    wire r1_h1   = i_uop2.rs1_used && (i_uop2.rs1_fp ? s1_wr_f : s1_wr_x) && (i_uop2.rs1 == i_uop1.rd);
    wire r1_h0   = i_uop2.rs1_used && (i_uop2.rs1_fp ? s0_wr_f : s0_wr_x) && (i_uop2.rs1 == i_uop.rd);
    wire r2_h1   = i_uop2.rs2_used && (i_uop2.rs2_fp ? s1_wr_f : s1_wr_x) && (i_uop2.rs2 == i_uop1.rd);
    wire r2_h0   = i_uop2.rs2_used && (i_uop2.rs2_fp ? s0_wr_f : s0_wr_x) && (i_uop2.rs2 == i_uop.rd);
    wire r3_h1   = i_uop2.rs3_used && s1_wr_f && (i_uop2.rs3 == i_uop1.rd);
    wire r3_h0   = i_uop2.rs3_used && s0_wr_f && (i_uop2.rs3 == i_uop.rd);
    wire r1_hit  = r1_h1 || r1_h0;
    wire r2_hit  = r2_h1 || r2_h0;
    wire r3_hit  = r3_h1 || r3_h0;
    wire                    r1_busy = r1_hit || (i_uop2.rs1_fp ? fprod_busy_q[i_uop2.rs1] : prod_busy_q[i_uop2.rs1]);
    wire [QV_ROB_TAG_W-1:0] r1_tag  = r1_h1 ? i_alloc_tag1 : r1_h0 ? i_alloc_tag
                                    : i_uop2.rs1_fp ? fprod_tag_q[i_uop2.rs1] : prod_tag_q[i_uop2.rs1];
    wire                    r1_late = !r1_hit && !i_uop2.rs1_fp && prod_late_q[i_uop2.rs1];
    wire                    r2_busy = r2_hit || (i_uop2.rs2_fp ? fprod_busy_q[i_uop2.rs2] : prod_busy_q[i_uop2.rs2]);
    wire [QV_ROB_TAG_W-1:0] r2_tag  = r2_h1 ? i_alloc_tag1 : r2_h0 ? i_alloc_tag
                                    : i_uop2.rs2_fp ? fprod_tag_q[i_uop2.rs2] : prod_tag_q[i_uop2.rs2];
    wire                    r2_late = !r2_hit && !i_uop2.rs2_fp && prod_late_q[i_uop2.rs2];
    wire                    r3_busy = r3_hit || fprod_busy_q[i_uop2.rs3];
    wire [QV_ROB_TAG_W-1:0] r3_tag  = r3_h1 ? i_alloc_tag1 : r3_h0 ? i_alloc_tag : fprod_tag_q[i_uop2.rs3];
    wire [63:0]             s2_r1   = i_uop2.rs1_fp ? i_frs1_data : i_rs1c_data;
    wire [63:0]             s2_r2   = i_uop2.rs2_fp ? i_frs2_data : i_rs2c_data;
    assign o_rs1c_sel    = i_uop2.rs1;
    assign o_rs2c_sel    = i_uop2.rs2;
    assign o_lookup6_tag = r1_tag;
    assign o_lookup7_tag = r2_tag;

    assign o_rs1_sel     = i_uop.rs1;
    assign o_rs2_sel     = i_uop.rs2;
    assign o_lookup1_tag = p1_tag;
    assign o_lookup2_tag = p2_tag;
    assign o_lookup3_tag = fp_s2 ? r3_tag : fp_s1 ? q3_tag : p3_tag;
    assign o_frs1_sel    = fp_s2 ? i_uop2.rs1 : fp_s1 ? i_uop1.rs1 : i_uop.rs1;
    assign o_frs2_sel    = fp_s2 ? i_uop2.rs2 : fp_s1 ? i_uop1.rs2 : i_uop.rs2;
    assign o_frs3_sel    = fp_s2 ? i_uop2.rs3 : fp_s1 ? i_uop1.rs3 : i_uop.rs3;

    // ---------------- operand resolution ----------------
    // (W3r) the buses a source can be taken off this cycle (qv_pkg; an FP third source's producer is never an ALU op)
    localparam logic [QV_NB-1:0] BM   = qv_byp_mask(BYPASS_EN, LSU_BYPASS);
    localparam logic [QV_NB-1:0] BM_F = BM & ~QV_BM_ALU;
    qv_buses_t bus;
    assign bus = qv_mkbus(i_wb, i_wbp, i_wbq, i_wbl, i_wbl1, i_wbd, i_wbf, i_wbc);
    wire [QV_NB-1:0] byp1 = qv_bus_hit(bus, p1_tag, BM);
    wire [QV_NB-1:0] byp2 = qv_bus_hit(bus, p2_tag, BM);
    wire [QV_NB-1:0] byp3 = qv_bus_hit(bus, p3_tag, BM_F);
    wire [QV_NB-1:0] byq1 = qv_bus_hit(bus, q1_tag, BM);
    wire [QV_NB-1:0] byq2 = qv_bus_hit(bus, q2_tag, BM);
    wire [QV_NB-1:0] byq3 = qv_bus_hit(bus, q3_tag, BM_F);
    wire [QV_NB-1:0] byr1 = qv_bus_hit(bus, r1_tag, BM);         // (W3f) slot 2's
    wire [QV_NB-1:0] byr2 = qv_bus_hit(bus, r2_tag, BM);
    wire [QV_NB-1:0] byr3 = qv_bus_hit(bus, r3_tag, BM_F);

    logic        a_ready, b_ready, c_ready;
    logic [63:0] opa, opb, opc;

    always_comb begin
        a_ready = 1'b1;
        opa     = i_uop.imm1;
        if (i_uop.rs1_used) begin
            if (!p1_busy)                                          opa = r1_data;
            else if (p1_late)                                      a_ready = 1'b0;
            else if (byp1 != '0)                                   opa = qv_bus_val(bus, byp1);
            else if (i_lookup1_complete)                           opa = i_lookup1_value;
            else                                                   a_ready = 1'b0;
        end

        b_ready = 1'b1;
        opb     = i_uop.imm2;
        if (i_uop.rs2_used) begin
            if (!p2_busy)                                          opb = r2_data;
            else if (p2_late)                                      b_ready = 1'b0;
            else if (byp2 != '0)                                   opb = qv_bus_val(bus, byp2);
            else if (i_lookup2_complete)                           opb = i_lookup2_value;
            else                                                   b_ready = 1'b0;
        end

        // F/D: the FMA's third source (an FP register; its producer is the FPU or an FP load)
        c_ready = 1'b1;
        opc     = 64'b0;
        if (i_uop.rs3_used) begin
            if (!p3_busy)                                            opc = i_frs3_data;
            else if (byp3 != '0)                                     opc = qv_bus_val(bus, byp3);
            else if (i_lookup3_complete)                             opc = i_lookup3_value;
            else                                                     c_ready = 1'b0;
        end
    end

    // (O4c) slot 1's operands, as slot 0's, but a source that is slot 0's destination is never ready now
    logic        a1_ready, b1_ready, c1_ready;
    logic [63:0] opa1, opb1, opc1;
    always_comb begin
        a1_ready = 1'b1;
        opa1     = i_uop1.imm1;
        if (i_uop1.rs1_used) begin
            if (q1_hit)                                             a1_ready = 1'b0;
            else if (!q1_busy)                                      opa1 = s1_r1;
            else if (q1_late)                                       a1_ready = 1'b0;
            else if (byq1 != '0)                                    opa1 = qv_bus_val(bus, byq1);
            else if (i_lookup4_complete)                            opa1 = i_lookup4_value;
            else                                                    a1_ready = 1'b0;
        end
        b1_ready = 1'b1;
        opb1     = i_uop1.imm2;
        if (i_uop1.rs2_used) begin
            if (q2_hit)                                             b1_ready = 1'b0;
            else if (!q2_busy)                                      opb1 = s1_r2;
            else if (q2_late)                                       b1_ready = 1'b0;
            else if (byq2 != '0)                                    opb1 = qv_bus_val(bus, byq2);
            else if (i_lookup5_complete)                            opb1 = i_lookup5_value;
            else                                                    b1_ready = 1'b0;
        end
        c1_ready = 1'b1;
        opc1     = 64'b0;
        if (i_uop1.rs3_used) begin
            if (q3_hit)                                               c1_ready = 1'b0;
            else if (!q3_busy)                                        opc1 = i_frs3_data;
            else if (byq3 != '0)                                      opc1 = qv_bus_val(bus, byq3);
            else if (i_lookup3_complete)                              opc1 = i_lookup3_value;
            else                                                      c1_ready = 1'b0;
        end
    end

    // (W3f) slot 2's operands, as slot 1's: a source that slot 0 or slot 1 writes is never ready now
    logic        a2_ready, b2_ready, c2_ready;
    logic [63:0] opa2, opb2, opc2;
    always_comb begin
        a2_ready = 1'b1;
        opa2     = i_uop2.imm1;
        if (i_uop2.rs1_used) begin
            if (r1_hit)                                             a2_ready = 1'b0;
            else if (!r1_busy)                                      opa2 = s2_r1;
            else if (r1_late)                                       a2_ready = 1'b0;
            else if (byr1 != '0)                                    opa2 = qv_bus_val(bus, byr1);
            else if (i_lookup6_complete)                            opa2 = i_lookup6_value;
            else                                                    a2_ready = 1'b0;
        end
        b2_ready = 1'b1;
        opb2     = i_uop2.imm2;
        if (i_uop2.rs2_used) begin
            if (r2_hit)                                             b2_ready = 1'b0;
            else if (!r2_busy)                                      opb2 = s2_r2;
            else if (r2_late)                                       b2_ready = 1'b0;
            else if (byr2 != '0)                                    opb2 = qv_bus_val(bus, byr2);
            else if (i_lookup7_complete)                            opb2 = i_lookup7_value;
            else                                                    b2_ready = 1'b0;
        end
        c2_ready = 1'b1;
        opc2     = 64'b0;
        if (i_uop2.rs3_used) begin
            if (r3_hit)                                               c2_ready = 1'b0;
            else if (!r3_busy)                                        opc2 = i_frs3_data;
            else if (byr3 != '0)                                      opc2 = qv_bus_val(bus, byr3);
            else if (i_lookup3_complete)                              opc2 = i_lookup3_value;
            else                                                      c2_ready = 1'b0;
        end
    end

    wire to_bru = (i_uop.fu == QV_FU_BRU);
    wire to_lsu = (i_uop.fu == QV_FU_LSU);
    wire to_div = (i_uop.fu == QV_FU_DIV);
    wire to_fpu = (i_uop.fu == QV_FU_FPU);
    wire fpu_ds = (qv_fp_op_e'(i_uop.fp_op) == QV_FP_DIV) || (qv_fp_op_e'(i_uop.fp_op) == QV_FP_SQRT);

    // the station's view of the ports (all 0 without one)
    logic     rs_room, rs_room2, rs_has_div, rs_has_fds, rs_sel_ab, rs_sel_div, rs_sel_fpu, rs_sel_p1, rs_sel_p2;
    logic     rs_room3;                                         // (W3f) room for three
    fu_req_t  rs_alu_req, rs_bru_req, rs_div_req, rs_alu1_req, rs_alu2_req;
    fpu_req_t rs_fpu_req;

    // straight to the unit: operands ready and the unit's port free (not taken by the station; a divide or an FP
    // divide/square root also waits for every one of its kind in the station, which keeps them in program order)
    // (O4d) or, for a plain ALU uop (no branch, no multiply), port 1 when the station took port 0 (W3g: or port 2)
    wire plain0 = !to_bru && !to_lsu && !to_div && !to_fpu && !qv_is_mul(i_uop.alu_op);
    wire p1_ok0 = (ALU_PORTS > 1) && plain0 && !rs_sel_p1;
    wire p2_ok0 = (ALU_PORTS > 2) && plain0 && !rs_sel_p2;
    wire direct = a_ready && b_ready && c_ready
               && (to_lsu ? i_lsu_free
                   : to_div ? (i_div_free && !rs_has_div)
                   : to_fpu ? (!rs_sel_fpu && (!fpu_ds || (i_fpu_ds_free && !rs_has_fds)))
                   :          (!rs_sel_ab || p1_ok0 || p2_ok0));
    wire to_rs  = (RS_DEPTH > 0) && !to_lsu && !direct;
    // (LSQ_WAIT) a memory op needs only room in the queue: its operands may wait there
    wire to_lsq = LSQ_WAIT && to_lsu && i_lsu_free;

    assign o_issue = i_uop_valid && i_alloc_ready && (!SERIALIZE || i_rob_empty) && !i_flush
                  && (direct || to_lsq || (to_rs && rs_room));

    // ---------------- (O4c) slot 1 ----------------
    // alone: what dispatches by itself (in either slot)
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic alone(input uop_t u);
        return (u.fu == QV_FU_CSR) || (u.fu == QV_FU_SYS) || (u.fu == QV_FU_DIV) || u.is_atomic || u.serialize
            || u.xcpt || u.trig_debug || u.trig_exc || (u.raw[6:0] == 7'b0001111)
            || ((u.fu == QV_FU_FPU) && ((qv_fp_op_e'(u.fp_op) == QV_FP_DIV) || (qv_fp_op_e'(u.fp_op) == QV_FP_SQRT)));
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    wire to_bru1 = (i_uop1.fu == QV_FU_BRU);
    wire to_lsu1 = (i_uop1.fu == QV_FU_LSU);
    wire to_fpu1 = (i_uop1.fu == QV_FU_FPU);
    // slot 0 takes the ALU/BRU port (or the FPU's) straight to its unit this cycle
    wire s0_ab   = o_issue && direct && !to_lsu && !to_div && !to_fpu;     // slot 0 takes an ALU port:
    wire s0_p1   = s0_ab && rs_sel_ab && p1_ok0;                             // port 1 (the station has port 0)
    wire s0_p2   = s0_ab && rs_sel_ab && !p1_ok0;                            // (W3g) port 2 (it has 0 and 1)
    wire s0_p0   = s0_ab && !rs_sel_ab;                                      // port 0
    wire s0_fpu  = o_issue && direct && to_fpu;
    // (O4d) the ALU ports left for slot 1: port 0, or (a plain ALU uop) port 1
    wire plain1  = !to_bru1 && !to_lsu1 && !to_fpu1 && !qv_is_mul(i_uop1.alu_op);
    // (W3c) both slots memory ops: they go to the queue together, slot 1's on the second port (needs room for two)
    wire mem_pair = MEM2 && to_lsu && to_lsu1;
    wire p0_ok1  = !rs_sel_ab && !s0_p0;
    wire p1_ok1  = (ALU_PORTS > 1) && plain1 && !rs_sel_p1 && !s0_p1;
    wire p2_ok1  = (ALU_PORTS > 2) && plain1 && !rs_sel_p2 && !s0_p2;
    wire direct1 = a1_ready && b1_ready && c1_ready
                && (to_lsu1 ? (mem_pair ? i_lsu_free2 : i_lsu_free)
                    : to_fpu1 ? (!rs_sel_fpu && !s0_fpu)
                    :           (p0_ok1 || p1_ok1 || p2_ok1));
    wire to_rs1  = (RS_DEPTH > 0) && !to_lsu1 && !direct1;
    wire to_lsq1 = LSQ_WAIT && to_lsu1 && (mem_pair ? i_lsu_free2 : i_lsu_free);
    wire rs_ok1  = (o_issue && to_rs) ? rs_room2 : rs_room;     // the station's room behind slot 0's push
    wire pair_ok = (DISPATCH_W > 1) && i_uop1_valid && o_issue && i_alloc_ready2 && !SERIALIZE && !i_pb_active
                && !alone(i_uop) && !alone(i_uop1) && !(to_lsu && to_lsu1 && !MEM2) && !(fp_s0 && touches_fp(i_uop1));
    assign o_issue2 = pair_ok && (direct1 || to_lsq1 || (to_rs1 && rs_ok1));

    // ---------------- (W3f) slot 2 ----------------
    // As slot 1, against both older slots: the ports slot 0, slot 1 and the station leave free; a memory op goes
    // behind the group's older one (with two engines, on the second port), and is the group's first otherwise; the
    // station's room counted behind the pushes before it; at most one memory op a group (two with MEM2) and one uop
    // touching FP state; nothing that dispatches alone.
    wire to_bru2 = (i_uop2.fu == QV_FU_BRU);
    wire to_lsu2 = (i_uop2.fu == QV_FU_LSU);
    wire to_fpu2 = (i_uop2.fu == QV_FU_FPU);
    wire s1_ab   = o_issue2 && direct1 && !to_lsu1 && !to_fpu1;    // slot 1 takes an ALU port: port 0, else 1, else 2
    wire s1_p0   = s1_ab && p0_ok1;
    wire s1_p1   = s1_ab && !p0_ok1 && p1_ok1;
    wire s1_p2   = s1_ab && !p0_ok1 && !p1_ok1;
    wire s1_fpu  = o_issue2 && direct1 && to_fpu1;
    wire plain2  = !to_bru2 && !to_lsu2 && !to_fpu2 && !qv_is_mul(i_uop2.alu_op);
    wire m2_2nd  = to_lsu || to_lsu1;                                // an older memory op in the group
    wire p0_ok2  = !rs_sel_ab && !s0_p0 && !s1_p0;
    wire p1_ok2  = (ALU_PORTS > 1) && plain2 && !rs_sel_p1 && !s0_p1 && !s1_p1;
    wire p2_ok2  = (ALU_PORTS > 2) && plain2 && !rs_sel_p2 && !s0_p2 && !s1_p2;
    wire direct2 = a2_ready && b2_ready && c2_ready
                && (to_lsu2 ? (m2_2nd ? i_lsu_free2 : i_lsu_free)
                    : to_fpu2 ? (!rs_sel_fpu && !s0_fpu && !s1_fpu)
                    :           (p0_ok2 || p1_ok2 || p2_ok2));
    wire to_rs2  = (RS_DEPTH > 0) && !to_lsu2 && !direct2;
    wire to_lsq2 = LSQ_WAIT && to_lsu2 && (m2_2nd ? i_lsu_free2 : i_lsu_free);
    wire [1:0] n_rs_old = 2'(o_issue && to_rs) + 2'(o_issue2 && to_rs1);
    wire rs_ok2  = (n_rs_old == 2'd2) ? rs_room3 : (n_rs_old == 2'd1) ? rs_room2 : rs_room;
    wire trip_ok = (DISPATCH_W > 2) && i_uop2_valid && o_issue2 && i_alloc_ready3 && !SERIALIZE && !i_pb_active
                && !alone(i_uop2) && !(to_lsu2 && m2_2nd && !MEM2) && !(to_lsu2 && to_lsu && to_lsu1)
                && !((fp_s0 || fp_s1) && touches_fp(i_uop2));
    assign o_issue3 = trip_ok && (direct2 || to_lsq2 || (to_rs2 && rs_ok2));

    // (read by the CPI stack) the uop waits for room in a full station
    /* verilator lint_off UNUSEDSIGNAL */
    wire rs_full = i_uop_valid && to_rs && !rs_room;
    /* verilator lint_off UNUSEDSIGNAL */
    logic [7:0] rs_used;                // (O7) the station's entries held, for the perf monitor (0 without a station)
    /* verilator lint_on UNUSEDSIGNAL */
    /* verilator lint_on UNUSEDSIGNAL */

    // (LSQ_WAIT) the memory op's operands for the queue: ready with the value, or waiting for the producer's tag
    always_comb begin
        o_lsu_opa       = '0;
        o_lsu_opa.rdy   = a_ready;
        o_lsu_opa.late  = p1_late;
        o_lsu_opa.tag   = p1_tag;
        o_lsu_opa.value = opa;
        o_lsu_opb       = '0;
        o_lsu_opb.rdy   = b_ready;
        o_lsu_opb.late  = p2_late;
        o_lsu_opb.tag   = p2_tag;
        o_lsu_opb.value = opb;
        // (O4c) a pair's memory op may be slot 1's (W3c: both, slot 1's then on the second port)
        if (o_issue2 && to_lsu1 && !mem_pair) begin
            o_lsu_opa.rdy = a1_ready;  o_lsu_opa.late = q1_late;  o_lsu_opa.tag = q1_tag;  o_lsu_opa.value = opa1;
            o_lsu_opb.rdy = b1_ready;  o_lsu_opb.late = q2_late;  o_lsu_opb.tag = q2_tag;  o_lsu_opb.value = opb1;
        end
        o_lsu_opa1 = '0;  o_lsu_opa1.rdy = a1_ready;  o_lsu_opa1.late = q1_late;  o_lsu_opa1.tag = q1_tag;  o_lsu_opa1.value = opa1;
        o_lsu_opb1 = '0;  o_lsu_opb1.rdy = b1_ready;  o_lsu_opb1.late = q2_late;  o_lsu_opb1.tag = q2_tag;  o_lsu_opb1.value = opb1;
        o_src0_a = '0;  o_src0_a.rdy = a_ready;  o_src0_a.tag = p1_tag;  o_src0_a.value = opa;
        o_src0_b = '0;  o_src0_b.rdy = b_ready;  o_src0_b.tag = p2_tag;  o_src0_b.value = opb;
        o_src1_a = '0;  o_src1_a.rdy = a1_ready; o_src1_a.tag = q1_tag;  o_src1_a.value = opa1;
        o_src1_b = '0;  o_src1_b.rdy = b1_ready; o_src1_b.tag = q2_tag;  o_src1_b.value = opb1;
        // (W3f) slot 2's memory op: the group's first, or the second (MEM2) behind an older one
        if (o_issue3 && to_lsu2 && !m2_2nd) begin
            o_lsu_opa.rdy = a2_ready;  o_lsu_opa.late = r1_late;  o_lsu_opa.tag = r1_tag;  o_lsu_opa.value = opa2;
            o_lsu_opb.rdy = b2_ready;  o_lsu_opb.late = r2_late;  o_lsu_opb.tag = r2_tag;  o_lsu_opb.value = opb2;
        end
        if (o_issue3 && to_lsu2 && m2_2nd) begin
            o_lsu_opa1.rdy = a2_ready; o_lsu_opa1.late = r1_late; o_lsu_opa1.tag = r1_tag; o_lsu_opa1.value = opa2;
            o_lsu_opb1.rdy = b2_ready; o_lsu_opb1.late = r2_late; o_lsu_opb1.tag = r2_tag; o_lsu_opb1.value = opb2;
        end
        o_src2_a = '0;  o_src2_a.rdy = a2_ready; o_src2_a.tag = r1_tag;  o_src2_a.value = opa2;
        o_src2_b = '0;  o_src2_b.rdy = b2_ready; o_src2_b.tag = r2_tag;  o_src2_b.value = opb2;
    end

    // ---------------- ROB allocation ----------------
    assign o_alloc_valid   = o_issue;
    assign o_alloc_pc      = i_uop.pc;
    assign o_alloc_raw     = i_uop.raw;
    assign o_alloc_rd      = i_uop.rd;
    assign o_alloc_rd_wen  = i_uop.rd_wen;
    // the frontend's choice; the BRU checks it against the resolved one
    wire [63:0] pred_next  = i_uop.pred_taken ? i_uop.pred_tgt : i_uop.pc + (i_uop.rvc ? 64'd2 : 64'd4);
    assign o_alloc_next_pc = pred_next;

    always_comb begin
        o_alloc_ctrl           = '0;
        o_alloc_ctrl.cls       = i_uop.fu;
        o_alloc_ctrl.sys_op    = i_uop.sys_op;
        o_alloc_ctrl.csr_op    = i_uop.csr_op;
        o_alloc_ctrl.csr_addr  = i_uop.csr_addr;
        o_alloc_ctrl.csr_wsup  = i_uop.csr_wsup;
        o_alloc_ctrl.serialize = i_uop.serialize;
        // the reservation (LR sets it, any store-class op clears it) is kept
        // by commit; a decode fault never reaches the LSU, so it never counts
        o_alloc_ctrl.is_lr     = i_uop.is_atomic && i_uop.amo_op == QV_AMO_LR && !i_uop.xcpt;
        o_alloc_ctrl.is_store_class = (i_uop.is_store || (i_uop.is_atomic && i_uop.amo_op != QV_AMO_LR))
                                      && !i_uop.xcpt;
        o_alloc_ctrl.xcpt      = i_uop.xcpt;
        o_alloc_ctrl.cause     = i_uop.xcpt_cause;
        o_alloc_ctrl.xcpt_hi   = i_uop.xcpt_hi;
        o_alloc_ctrl.trig_debug = i_uop.trig_debug;
        o_alloc_ctrl.trig_exc   = i_uop.trig_exc;
        o_alloc_ctrl.rd_fp      = i_uop.rd_fp;
        // decode makes an unused source register 0
        o_alloc_ctrl.rvfi_rs1   = i_uop.rs1_fp ? 5'b0 : i_uop.rs1;
        o_alloc_ctrl.rvfi_rs2   = i_uop.rs2_fp ? 5'b0 : i_uop.rs2;
    end

    // (O4c) slot 1's allocation, as slot 0's
    wire [63:0] pred_next1  = i_uop1.pred_taken ? i_uop1.pred_tgt : i_uop1.pc + (i_uop1.rvc ? 64'd2 : 64'd4);
    assign o_alloc2_valid   = o_issue2;
    assign o_alloc2_pc      = i_uop1.pc;
    assign o_alloc2_raw     = i_uop1.raw;
    assign o_alloc2_rd      = i_uop1.rd;
    assign o_alloc2_rd_wen  = i_uop1.rd_wen;
    assign o_alloc2_next_pc = pred_next1;
    always_comb begin
        o_alloc2_ctrl           = '0;
        o_alloc2_ctrl.cls       = i_uop1.fu;
        o_alloc2_ctrl.sys_op    = i_uop1.sys_op;
        o_alloc2_ctrl.csr_op    = i_uop1.csr_op;
        o_alloc2_ctrl.csr_addr  = i_uop1.csr_addr;
        o_alloc2_ctrl.csr_wsup  = i_uop1.csr_wsup;
        o_alloc2_ctrl.serialize = i_uop1.serialize;
        o_alloc2_ctrl.is_lr     = i_uop1.is_atomic && i_uop1.amo_op == QV_AMO_LR && !i_uop1.xcpt;
        o_alloc2_ctrl.is_store_class = (i_uop1.is_store || (i_uop1.is_atomic && i_uop1.amo_op != QV_AMO_LR))
                                       && !i_uop1.xcpt;
        o_alloc2_ctrl.xcpt      = i_uop1.xcpt;
        o_alloc2_ctrl.cause     = i_uop1.xcpt_cause;
        o_alloc2_ctrl.xcpt_hi   = i_uop1.xcpt_hi;
        o_alloc2_ctrl.trig_debug = i_uop1.trig_debug;
        o_alloc2_ctrl.trig_exc   = i_uop1.trig_exc;
        o_alloc2_ctrl.rd_fp      = i_uop1.rd_fp;
        o_alloc2_ctrl.rvfi_rs1   = i_uop1.rs1_fp ? 5'b0 : i_uop1.rs1;
        o_alloc2_ctrl.rvfi_rs2   = i_uop1.rs2_fp ? 5'b0 : i_uop1.rs2;
    end

    // (W3f) slot 2's allocation, likewise
    wire [63:0] pred_next2  = i_uop2.pred_taken ? i_uop2.pred_tgt : i_uop2.pc + (i_uop2.rvc ? 64'd2 : 64'd4);
    assign o_alloc3_valid   = o_issue3;
    assign o_alloc3_pc      = i_uop2.pc;
    assign o_alloc3_raw     = i_uop2.raw;
    assign o_alloc3_rd      = i_uop2.rd;
    assign o_alloc3_rd_wen  = i_uop2.rd_wen;
    assign o_alloc3_next_pc = pred_next2;
    always_comb begin
        o_alloc3_ctrl           = '0;
        o_alloc3_ctrl.cls       = i_uop2.fu;
        o_alloc3_ctrl.sys_op    = i_uop2.sys_op;
        o_alloc3_ctrl.csr_op    = i_uop2.csr_op;
        o_alloc3_ctrl.csr_addr  = i_uop2.csr_addr;
        o_alloc3_ctrl.csr_wsup  = i_uop2.csr_wsup;
        o_alloc3_ctrl.serialize = i_uop2.serialize;
        o_alloc3_ctrl.is_lr     = i_uop2.is_atomic && i_uop2.amo_op == QV_AMO_LR && !i_uop2.xcpt;
        o_alloc3_ctrl.is_store_class = (i_uop2.is_store || (i_uop2.is_atomic && i_uop2.amo_op != QV_AMO_LR))
                                       && !i_uop2.xcpt;
        o_alloc3_ctrl.xcpt      = i_uop2.xcpt;
        o_alloc3_ctrl.cause     = i_uop2.xcpt_cause;
        o_alloc3_ctrl.xcpt_hi   = i_uop2.xcpt_hi;
        o_alloc3_ctrl.trig_debug = i_uop2.trig_debug;
        o_alloc3_ctrl.trig_exc   = i_uop2.trig_exc;
        o_alloc3_ctrl.rd_fp      = i_uop2.rd_fp;
        o_alloc3_ctrl.rvfi_rs1   = i_uop2.rs1_fp ? 5'b0 : i_uop2.rs1;
        o_alloc3_ctrl.rvfi_rs2   = i_uop2.rs2_fp ? 5'b0 : i_uop2.rs2;
    end

    // ---------------- dispatch: one request port per unit ----------------
    // CSR and SYS uops go through the ALU only to resolve their source
    // operand; commit carries out the operation itself at the ROB head.
    // Memory uops go to the LSU (op = {0, store, signed, size}; a = rs1,
    // b = rs2 or the I-immediate, imm = the S-immediate -- or, for an atomic,
    // op = {1, qv_amo_op_e}, a = rs1 (the address), b = rs2, is_word for .W),
    // which takes one at a time -- the next waits here until it is free. Divides likewise
    // go to the divider (op = {quotient, signed}, is_word for the W forms).
    // The ALU is the default for everything else, so every other unit must
    // be excluded from it by name.
    fu_req_t req, req1, req2;
    always_comb begin
        req         = '0;
        req.tag     = i_alloc_tag;
        if (to_bru)      req.op = 5'(i_uop.bru_op);
        else if (to_lsu) req.op = i_uop.is_atomic ? {1'b1, 4'(i_uop.amo_op)}
                                                  : {1'b0, i_uop.is_store, i_uop.mem_signed, i_uop.mem_size};
        else if (to_div) req.op = {3'b0, i_uop.div_quot, i_uop.div_signed};
        else             req.op = i_uop.alu_op;
        req.is_word = i_uop.is_word;
        req.a       = opa;
        req.b       = opb;
        req.pc      = i_uop.pc;
        req.imm     = i_uop.imm3;
        req.rvc     = i_uop.rvc;
        req.pred_next = pred_next;
        req.fp        = i_uop.rd_fp;

        o_alu_req       = req;
        o_alu_req.valid = o_issue && direct && !to_bru && !to_lsu && !to_div && !to_fpu && !s0_p1 && !s0_p2;
        o_alu1_req       = req;                                  // (O4d) slot 0 on port 1
        o_alu1_req.valid = s0_p1;
        o_alu2_req       = req;                                  // (W3g) slot 0 on port 2
        o_alu2_req.valid = s0_p2;
        o_bru_req       = req;
        o_bru_req.valid = o_issue && direct && to_bru;
        o_lsu_req       = req;
        o_lsu_req.valid = o_issue && to_lsu;
        o_div_req       = req;
        o_div_req.valid = o_issue && direct && to_div;

        // F/D: a = rs1 (an integer for FMV.W.X/D.X and the conversions from an integer), b = rs2, c = rs3
        o_fpu_req       = '0;
        o_fpu_req.valid = o_issue && direct && to_fpu;
        o_fpu_req.tag   = i_alloc_tag;
        o_fpu_req.op    = qv_fp_op_e'(i_uop.fp_op);
        o_fpu_req.fmt   = i_uop.fp_fmt;
        o_fpu_req.ityp  = i_uop.fp_ityp;
        o_fpu_req.rm    = i_uop.fp_rm;
        o_fpu_req.a     = opa;
        o_fpu_req.b     = opb;
        o_fpu_req.c     = opc;

        // (O4c) slot 1 straight to its unit: a port slot 0 and the station leave free
        req1         = '0;
        req1.tag     = i_alloc_tag1;
        if (to_bru1)      req1.op = 5'(i_uop1.bru_op);
        else if (to_lsu1) req1.op = {1'b0, i_uop1.is_store, i_uop1.mem_signed, i_uop1.mem_size};
        else              req1.op = i_uop1.alu_op;
        req1.is_word   = i_uop1.is_word;
        req1.a         = opa1;
        req1.b         = opb1;
        req1.pc        = i_uop1.pc;
        req1.imm       = i_uop1.imm3;
        req1.rvc       = i_uop1.rvc;
        req1.pred_next = pred_next1;
        req1.fp        = i_uop1.rd_fp;
        if (o_issue2 && direct1 && !to_bru1 && !to_lsu1 && !to_fpu1 && p0_ok1) begin
            o_alu_req = req1; o_alu_req.valid = 1'b1;
        end
        if (o_issue2 && direct1 && !to_bru1 && !to_lsu1 && !to_fpu1 && !p0_ok1 && p1_ok1) begin      // (O4d) port 1
            o_alu1_req = req1; o_alu1_req.valid = 1'b1;
        end
        if (o_issue2 && direct1 && !to_bru1 && !to_lsu1 && !to_fpu1 && !p0_ok1 && !p1_ok1) begin     // (W3g) port 2
            o_alu2_req = req1; o_alu2_req.valid = 1'b1;
        end
        if (o_issue2 && direct1 && to_bru1) begin
            o_bru_req = req1; o_bru_req.valid = 1'b1;
        end
        if (o_issue2 && to_lsu1 && !mem_pair) begin
            o_lsu_req = req1; o_lsu_req.valid = 1'b1;
        end
        o_lsu_req1       = req1;                                 // (W3c) the second of two memory ops
        o_lsu_req1.valid = o_issue2 && mem_pair;
        if (o_issue2 && direct1 && to_fpu1) begin
            o_fpu_req       = '0;
            o_fpu_req.valid = 1'b1;
            o_fpu_req.tag   = i_alloc_tag1;
            o_fpu_req.op    = qv_fp_op_e'(i_uop1.fp_op);
            o_fpu_req.fmt   = i_uop1.fp_fmt;
            o_fpu_req.ityp  = i_uop1.fp_ityp;
            o_fpu_req.rm    = i_uop1.fp_rm;
            o_fpu_req.a     = opa1;
            o_fpu_req.b     = opb1;
            o_fpu_req.c     = opc1;
        end

        // (W3f) slot 2 straight to its unit: a port slot 0, slot 1 and the station leave free
        req2         = '0;
        req2.tag     = i_alloc_tag2;
        if (to_bru2)      req2.op = 5'(i_uop2.bru_op);
        else if (to_lsu2) req2.op = {1'b0, i_uop2.is_store, i_uop2.mem_signed, i_uop2.mem_size};
        else              req2.op = i_uop2.alu_op;
        req2.is_word   = i_uop2.is_word;
        req2.a         = opa2;
        req2.b         = opb2;
        req2.pc        = i_uop2.pc;
        req2.imm       = i_uop2.imm3;
        req2.rvc       = i_uop2.rvc;
        req2.pred_next = pred_next2;
        req2.fp        = i_uop2.rd_fp;
        if (o_issue3 && direct2 && !to_bru2 && !to_lsu2 && !to_fpu2 && p0_ok2) begin
            o_alu_req = req2; o_alu_req.valid = 1'b1;
        end
        if (o_issue3 && direct2 && !to_bru2 && !to_lsu2 && !to_fpu2 && !p0_ok2 && p1_ok2) begin
            o_alu1_req = req2; o_alu1_req.valid = 1'b1;
        end
        if (o_issue3 && direct2 && !to_bru2 && !to_lsu2 && !to_fpu2 && !p0_ok2 && !p1_ok2) begin     // (W3g) port 2
            o_alu2_req = req2; o_alu2_req.valid = 1'b1;
        end
        if (o_issue3 && direct2 && to_bru2) begin
            o_bru_req = req2; o_bru_req.valid = 1'b1;
        end
        if (o_issue3 && to_lsu2 && !m2_2nd) begin
            o_lsu_req = req2; o_lsu_req.valid = 1'b1;
        end
        if (o_issue3 && to_lsu2 && m2_2nd) begin                          // (MEM2) the second of two memory ops
            o_lsu_req1 = req2; o_lsu_req1.valid = 1'b1;
        end
        if (o_issue3 && direct2 && to_fpu2) begin
            o_fpu_req       = '0;
            o_fpu_req.valid = 1'b1;
            o_fpu_req.tag   = i_alloc_tag2;
            o_fpu_req.op    = qv_fp_op_e'(i_uop2.fp_op);
            o_fpu_req.fmt   = i_uop2.fp_fmt;
            o_fpu_req.ityp  = i_uop2.fp_ityp;
            o_fpu_req.rm    = i_uop2.fp_rm;
            o_fpu_req.a     = opa2;
            o_fpu_req.b     = opb2;
            o_fpu_req.c     = opc2;
        end

        // the station's picks take their ports (the dispatching uop then went into the station, or to another unit)
        if (rs_sel_ab) begin
            o_alu_req = rs_alu_req;
            o_bru_req = rs_bru_req;
        end
        if (rs_sel_div) o_div_req = rs_div_req;
        if (rs_sel_p1)  o_alu1_req = rs_alu1_req;
        if (rs_sel_p2)  o_alu2_req = rs_alu2_req;
        if (rs_sel_fpu) o_fpu_req = rs_fpu_req;
    end

    // ---------------- the reservation station ----------------
    generate
        if (RS_DEPTH > 0) begin : g_rs
            rs_entry_t pe;                      // the dispatching uop, as the station holds it
            always_comb begin
                pe           = '0;
                pe.kind      = qv_rs_kind_e'(to_bru ? QV_RS_BRU : to_div ? QV_RS_DIV
                             : to_fpu ? (fpu_ds ? QV_RS_FDS : QV_RS_FPU) : QV_RS_ALU);
                pe.tag       = i_alloc_tag;
                pe.op        = to_fpu ? i_uop.fp_op : req.op;
                pe.is_word   = i_uop.is_word;
                pe.pc        = i_uop.pc;
                pe.imm       = i_uop.imm3;
                pe.rvc       = i_uop.rvc;
                pe.pred_next = pred_next;
                pe.fmt       = i_uop.fp_fmt;
                pe.ityp      = i_uop.fp_ityp;
                pe.rm        = i_uop.fp_rm;
                pe.a.rdy     = a_ready;  pe.a.late = p1_late;  pe.a.tag = p1_tag;  pe.a.value = opa;
                pe.b.rdy     = b_ready;  pe.b.late = p2_late;  pe.b.tag = p2_tag;  pe.b.value = opb;
                pe.c.rdy     = c_ready;  pe.c.late = 1'b0;     pe.c.tag = p3_tag;  pe.c.value = opc;
            end
            rs_entry_t pe1;                     // (O4c) slot 1, as the station holds it (never a divide)
            always_comb begin
                pe1           = '0;
                pe1.kind      = qv_rs_kind_e'(to_bru1 ? QV_RS_BRU : to_fpu1 ? QV_RS_FPU : QV_RS_ALU);
                pe1.tag       = i_alloc_tag1;
                pe1.op        = to_fpu1 ? i_uop1.fp_op : req1.op;
                pe1.is_word   = i_uop1.is_word;
                pe1.pc        = i_uop1.pc;
                pe1.imm       = i_uop1.imm3;
                pe1.rvc       = i_uop1.rvc;
                pe1.pred_next = pred_next1;
                pe1.fmt       = i_uop1.fp_fmt;
                pe1.ityp      = i_uop1.fp_ityp;
                pe1.rm        = i_uop1.fp_rm;
                pe1.a.rdy     = a1_ready;  pe1.a.late = q1_late;  pe1.a.tag = q1_tag;  pe1.a.value = opa1;
                pe1.b.rdy     = b1_ready;  pe1.b.late = q2_late;  pe1.b.tag = q2_tag;  pe1.b.value = opb1;
                pe1.c.rdy     = c1_ready;  pe1.c.late = 1'b0;     pe1.c.tag = q3_tag;  pe1.c.value = opc1;
            end
            rs_entry_t pe2;                     // (W3f) slot 2, likewise
            always_comb begin
                pe2           = '0;
                pe2.kind      = qv_rs_kind_e'(to_bru2 ? QV_RS_BRU : to_fpu2 ? QV_RS_FPU : QV_RS_ALU);
                pe2.tag       = i_alloc_tag2;
                pe2.op        = to_fpu2 ? i_uop2.fp_op : req2.op;
                pe2.is_word   = i_uop2.is_word;
                pe2.pc        = i_uop2.pc;
                pe2.imm       = i_uop2.imm3;
                pe2.rvc       = i_uop2.rvc;
                pe2.pred_next = pred_next2;
                pe2.fmt       = i_uop2.fp_fmt;
                pe2.ityp      = i_uop2.fp_ityp;
                pe2.rm        = i_uop2.fp_rm;
                pe2.a.rdy     = a2_ready;  pe2.a.late = r1_late;  pe2.a.tag = r1_tag;  pe2.a.value = opa2;
                pe2.b.rdy     = b2_ready;  pe2.b.late = r2_late;  pe2.b.tag = r2_tag;  pe2.b.value = opb2;
                pe2.c.rdy     = c2_ready;  pe2.c.late = 1'b0;     pe2.c.tag = r3_tag;  pe2.c.value = opc2;
            end
            qv_rs #(.DEPTH(RS_DEPTH), .BYPASS_EN(BYPASS_EN), .LSU_BYPASS(LSU_BYPASS), .ALU_PORTS(ALU_PORTS)) rs0 (
                .clk(clk), .rst(rst), .i_flush(i_flush), .i_kill_vec(i_kill_vec),
                .i_push(o_issue && to_rs), .i_push_e(pe), .o_room(rs_room),
                .i_push2(o_issue2 && to_rs1), .i_push2_e(pe1), .o_room2(rs_room2),
                .i_push3(o_issue3 && to_rs2), .i_push3_e(pe2), .o_room3(rs_room3),
                .o_has_div(rs_has_div), .o_has_fds(rs_has_fds),
                .o_used(rs_used),
                .i_wb(i_wb), .i_wbp(i_wbp), .i_wbq(i_wbq), .i_wbl(i_wbl), .i_wbd(i_wbd), .i_wbf(i_wbf), .i_wbc(i_wbc),
                .i_wbl1(i_wbl1),
                .i_div_free(i_div_free), .i_fpu_ds_free(i_fpu_ds_free),
                .o_sel_ab(rs_sel_ab), .o_sel_div(rs_sel_div), .o_sel_fpu(rs_sel_fpu),
                .o_alu_req(rs_alu_req), .o_bru_req(rs_bru_req), .o_div_req(rs_div_req), .o_fpu_req(rs_fpu_req),
                .o_sel_p1(rs_sel_p1), .o_alu1_req(rs_alu1_req),
                .o_sel_p2(rs_sel_p2), .o_alu2_req(rs_alu2_req)
            );
        end else begin : g_nors
            assign rs_room    = 1'b0;
            assign rs_room2   = 1'b0;
            assign rs_room3   = 1'b0;
            assign rs_has_div = 1'b0;
            assign rs_has_fds = 1'b0;
            assign rs_used    = '0;
            assign rs_sel_ab  = 1'b0;
            assign rs_sel_div = 1'b0;
            assign rs_sel_fpu = 1'b0;
            assign rs_alu_req = '0;
            assign rs_bru_req = '0;
            assign rs_div_req = '0;
            assign rs_fpu_req = '0;
            assign rs_sel_p1  = 1'b0;
            assign rs_alu1_req = '0;
            assign rs_sel_p2  = 1'b0;
            assign rs_alu2_req = '0;
        end
    endgenerate

    // ---------------- producer table update ----------------
    always_ff @(posedge clk) begin
        if (rst || i_flush) begin
            for (int r = 0; r < 32; r++) begin
                prod_busy_q[r] <= 1'b0; prod_late_q[r] <= 1'b0; fprod_busy_q[r] <= 1'b0;
            end
        end else if (i_kill) begin
            // (O3) a recovery at execute: each register's producer is the youngest surviving entry that writes it
            // (the survivors come oldest first, so the last write wins), as the claims made it; no claim is made in
            // this cycle (nothing dispatches) and this cycle's retirements are not among the survivors
            for (int r = 0; r < 32; r++) begin
                prod_busy_q[r] <= 1'b0; prod_late_q[r] <= 1'b0; fprod_busy_q[r] <= 1'b0;
            end
            for (int j = 0; j < QV_ROB_DEPTH; j++) begin
                if (i_surv_live[j] && i_surv_int[j]) begin
                    prod_busy_q[i_surv_rd[j]] <= 1'b1;
                    prod_tag_q[i_surv_rd[j]]  <= i_surv_tag[j];
                    prod_late_q[i_surv_rd[j]] <= CSR_LATE && i_surv_csr[j];
                end
                if (i_surv_live[j] && i_surv_fp[j]) begin
                    fprod_busy_q[i_surv_rd[j]] <= 1'b1;
                    fprod_tag_q[i_surv_rd[j]]  <= i_surv_tag[j];
                end
            end
        end else begin
            if (i_commit_valid && i_commit_rd_wen && i_commit_rd != 5'd0 && !i_commit_rd_fp
                    && prod_busy_q[i_commit_rd] && prod_tag_q[i_commit_rd] == i_commit_tag)
                prod_busy_q[i_commit_rd] <= 1'b0;
            if (i_commit_valid && i_commit_rd_wen && i_commit_rd_fp
                    && fprod_busy_q[i_commit_rd] && fprod_tag_q[i_commit_rd] == i_commit_tag)
                fprod_busy_q[i_commit_rd] <= 1'b0;
            // (O4) the second retirement's: two writes of one register leave the younger's claim, which the older's
            // tag does not match; a claim made this cycle comes later and wins, as for the first
            if (i_commit2_valid && i_commit2_rd_wen && i_commit2_rd != 5'd0 && !i_commit2_rd_fp
                    && prod_busy_q[i_commit2_rd] && prod_tag_q[i_commit2_rd] == i_commit2_tag)
                prod_busy_q[i_commit2_rd] <= 1'b0;
            if (i_commit2_valid && i_commit2_rd_wen && i_commit2_rd_fp
                    && fprod_busy_q[i_commit2_rd] && fprod_tag_q[i_commit2_rd] == i_commit2_tag)
                fprod_busy_q[i_commit2_rd] <= 1'b0;
            // (W3e) the third retirement's, the same way
            if (i_commit3_valid && i_commit3_rd_wen && i_commit3_rd != 5'd0 && !i_commit3_rd_fp
                    && prod_busy_q[i_commit3_rd] && prod_tag_q[i_commit3_rd] == i_commit3_tag)
                prod_busy_q[i_commit3_rd] <= 1'b0;
            if (i_commit3_valid && i_commit3_rd_wen && i_commit3_rd_fp
                    && fprod_busy_q[i_commit3_rd] && fprod_tag_q[i_commit3_rd] == i_commit3_tag)
                fprod_busy_q[i_commit3_rd] <= 1'b0;
            if (o_issue && i_uop.rd_wen && i_uop.rd_fp) begin
                fprod_busy_q[i_uop.rd] <= 1'b1;
                fprod_tag_q[i_uop.rd]  <= i_alloc_tag;
            end
            if (o_issue && i_uop.rd_wen && i_uop.rd != 5'd0 && !i_uop.rd_fp) begin
                prod_busy_q[i_uop.rd] <= 1'b1;
                prod_tag_q[i_uop.rd]  <= i_alloc_tag;
                prod_late_q[i_uop.rd] <= CSR_LATE && (i_uop.fu == QV_FU_CSR);
            end
            // (O4c) slot 1's claim, the younger: it wins a register both write
            if (o_issue2 && i_uop1.rd_wen && i_uop1.rd_fp) begin
                fprod_busy_q[i_uop1.rd] <= 1'b1;
                fprod_tag_q[i_uop1.rd]  <= i_alloc_tag1;
            end
            if (o_issue2 && i_uop1.rd_wen && i_uop1.rd != 5'd0 && !i_uop1.rd_fp) begin
                prod_busy_q[i_uop1.rd] <= 1'b1;
                prod_tag_q[i_uop1.rd]  <= i_alloc_tag1;
                prod_late_q[i_uop1.rd] <= 1'b0;                 // slot 1 is never a CSR op
            end
            // (W3f) slot 2's claim, the youngest: it wins a register an older slot writes too
            if (o_issue3 && i_uop2.rd_wen && i_uop2.rd_fp) begin
                fprod_busy_q[i_uop2.rd] <= 1'b1;
                fprod_tag_q[i_uop2.rd]  <= i_alloc_tag2;
            end
            if (o_issue3 && i_uop2.rd_wen && i_uop2.rd != 5'd0 && !i_uop2.rd_fp) begin
                prod_busy_q[i_uop2.rd] <= 1'b1;
                prod_tag_q[i_uop2.rd]  <= i_alloc_tag2;
                prod_late_q[i_uop2.rd] <= 1'b0;                 // nor slot 2
            end
        end
    end
endmodule
