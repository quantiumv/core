// SPDX-License-Identifier: MIT

/*
 * commit_props -- SymbiYosys properties for design/pipe/qv_commit.sv's commit group (O4, W3e): the first proof of the
 * rules by which the entries behind the ROB head retire in the head's cycle. Every input is free (the ROB's three head
 * views, their LSU results, the CSRs, interrupts, debug, the store buffer), under a short contract: a slot behind the
 * head is valid only when the one before it is, an entry's own valid bit is its view's, a resume comes only while
 * halted, and an LR carries the atomic opcode (decode's). The rules are written here from the plan (W3 Decision 6), on the inputs, not on the module's internals:
 *   - a younger slot retires only with every older one; the head may be followed only when it retires cleanly (no trap,
 *     no CSR, system, serializing, FENCE, atomic or mispredicted op, outside a Program Buffer run and a single step); a
 *     younger slot retires only when it is complete, carries no fault or trigger mark, is none of those classes, has
 *     its memory result at hand and no memory fault, and every member before it but the head is not mispredicted;
 *   - a group holds at most one posted store (and has room for it), one branch or jump, one write of FP state;
 *   - what a group retires: its register writes and producer clears per slot, the minstret pulses, the store pushed
 *     (the posting slot's), the FP write and flags (the FP slot's), the predictors' training (the branch's), the LR/SC
 *     reservation cleared by any store-class member, the RVFI channels (order, pc, insn, memory fields), and the order
 *     counter and the architectural pc moved past the group's last member;
 *   - a redirect for a group is the last member's mispredict that was not recovered at execute, to its next pc;
 *   - a third slot never changes what the first two do: a COMMIT_W 2 instance on the same inputs retires the same
 *     first two and never a third, and a COMMIT_W 1 instance never a second;
 *   - (R6, SWINT_EN as the core ships) an interrupt is taken exactly in the cycle after a retirement, outside Debug
 *     Mode and with no halt or step waiting, when one of the six sources may be; which one, the mode it goes to, its
 *     cause and its vector are a model's written from Sail's table (verification/reference/probes/irq_table.txt);
 *     nothing retires in that cycle; and the first retirement after a debug resume retires alone.
 */
module commit_props import qv_pkg::*; (
    input  logic clk,
    input  logic rst,
    input  logic i_head_valid,
    input  rob_entry_t i_head_entry,
    input  logic [QV_ROB_TAG_W-1:0] i_head_tag,
    input  rob_ctrl_t i_head_ctrl,
    input  lsu_res_t i_lsu_res,
    input  logic i_head1_valid,
    input  rob_entry_t i_head1_entry,
    input  logic [QV_ROB_TAG_W-1:0] i_head1_tag,
    input  rob_ctrl_t i_head1_ctrl,
    input  lsu_res_t i_lsu_res1,
    input  logic i_lsu_res1_ok,
    input  logic i_head2_valid,
    input  rob_entry_t i_head2_entry,
    input  logic [QV_ROB_TAG_W-1:0] i_head2_tag,
    input  rob_ctrl_t i_head2_ctrl,
    input  lsu_res_t i_lsu_res2,
    input  logic i_lsu_res2_ok,
    input  logic [63:0] i_csr_rdata,
    input  logic [63:0] i_mtvec,
    input  logic [63:0] i_mepc,
    input  logic [63:0] i_stvec,
    input  logic [63:0] i_sepc,
    input  logic [63:0] i_medeleg,
    input  logic [1:0] i_mstatus_mpp,
    input  logic i_mstatus_spp,
    input  logic [63:0] i_mip,
    input  logic [63:0] i_mie,
    input  logic [63:0] i_mideleg,
    input  logic i_mstatus_mie,
    input  logic i_mstatus_sie,
    input  logic i_dbg_halt_req,
    input  logic i_dbg_stepping,
    input  logic i_dbg_in_debug,
    input  logic i_dbg_resume,
    input  logic [63:0] i_dpc,
    input  logic [63:0] i_dcsr,
    input  logic i_pb_active,
    input  logic i_fetch_idle,
    input  logic i_sb_ready,
    input  logic i_sb_empty
);
    import qv_pkg::*;
    // (O7) every build of the module proofs pins QV_ROB_MAX at 8
    if (qv_pkg::QV_ROB_DEPTH != 8) begin : g_rob_pin
        $error("%m: built with qv_pkg::QV_ROB_DEPTH %0d: pin -D QV_ROB_MAX=8", qv_pkg::QV_ROB_DEPTH);
    end

    // the module under proof, at three commits; its outputs by their own names
    logic o_commit_pop;
    logic o_commit_pop2;
    logic o_commit_pop3;
    logic o_res_valid;
    logic [63:0] o_res_addr;
    logic o_regfile_we;
    logic [4:0] o_regfile_sel;
    logic [63:0] o_regfile_data;
    logic o_regfile2_we;
    logic [4:0] o_regfile2_sel;
    logic [63:0] o_regfile2_data;
    logic o_regfile3_we;
    logic [4:0] o_regfile3_sel;
    logic [63:0] o_regfile3_data;
    logic o_commit_valid;
    logic [4:0] o_commit_rd;
    logic o_commit_rd_wen;
    logic o_commit_rd_fp;
    logic o_fprf_we;
    logic [4:0] o_fprf_sel;
    logic [63:0] o_fprf_data;
    logic [4:0] o_fp_accrue;
    logic [QV_ROB_TAG_W-1:0] o_commit_tag;
    logic o_commit2_valid;
    logic [4:0] o_commit2_rd;
    logic o_commit2_rd_wen;
    logic o_commit2_rd_fp;
    logic [QV_ROB_TAG_W-1:0] o_commit2_tag;
    logic o_commit3_valid;
    logic [4:0] o_commit3_rd;
    logic o_commit3_rd_wen;
    logic o_commit3_rd_fp;
    logic [QV_ROB_TAG_W-1:0] o_commit3_tag;
    logic [11:0] o_csr_addr;
    logic o_csr_we;
    logic [63:0] o_csr_wdata;
    logic o_instr_retired;
    logic o_instr_retired2;
    logic o_instr_retired3;
    logic o_trap_taken;
    logic [63:0] o_trap_cause;
    logic [63:0] o_trap_val;
    logic o_mret_taken;
    logic o_sret_taken;
    logic o_trap_to_s;
    logic [1:0] o_priv;
    logic o_irq_taken;
    logic o_dbg_entry;
    logic [2:0] o_dbg_cause;
    logic o_dbg_halt_entry;
    logic o_dbg_ebreak_entry;
    logic o_dbg_trigger_entry;
    logic o_pb_commit;
    logic o_pb_done;
    logic o_pb_abort;
    logic o_fetch_hold;
    logic o_icache_flush;
    logic o_sfence;
    logic o_sb_push;
    logic o_sb_push1;
    logic o_sb_push2;
    logic o_btb_upd_valid;
    logic [63:0] o_btb_upd_pc;
    logic o_btb_upd_taken;
    logic o_btb_upd_cross;
    logic o_bht_upd_valid;
    logic o_bht_upd_taken;
    logic o_ras_push;
    logic [63:0] o_ras_addr;
    logic o_ras_pop;
    logic [63:0] o_btb_upd_tgt;
    logic o_commit_now;
    logic [63:0] o_pc;
    logic [63:0] o_next_pc;
    logic o_redirect_valid;
    logic [63:0] o_redirect_pc;
    logic o_redirect_ctx;
    logic [63:0] o_rvfi_order;
    logic [31:0] o_rvfi_insn;
    logic o_rvfi_trap;
    logic o_rvfi_intr;
    logic [4:0] o_rvfi_rs1_addr;
    logic [4:0] o_rvfi_rs2_addr;
    logic [4:0] o_rvfi_rd_addr;
    logic [63:0] o_rvfi_rd_wdata;
    logic [63:0] o_rvfi_pc_rdata;
    logic [63:0] o_rvfi_pc_wdata;
    logic [63:0] o_rvfi_mem_addr;
    logic [7:0] o_rvfi_mem_rmask;
    logic [7:0] o_rvfi_mem_wmask;
    logic [63:0] o_rvfi_mem_rdata;
    logic [63:0] o_rvfi_mem_wdata;
    logic o_rvfi_frd_wvalid;
    logic [4:0] o_rvfi_frd_addr;
    logic [63:0] o_rvfi_frd_wdata;
    logic [63:0] o_rvfi1_order;
    logic [31:0] o_rvfi1_insn;
    logic [4:0] o_rvfi1_rs1_addr;
    logic [4:0] o_rvfi1_rs2_addr;
    logic [4:0] o_rvfi1_rd_addr;
    logic [63:0] o_rvfi1_rd_wdata;
    logic [63:0] o_rvfi1_pc_rdata;
    logic [63:0] o_rvfi1_pc_wdata;
    logic [63:0] o_rvfi1_mem_addr;
    logic [7:0] o_rvfi1_mem_rmask;
    logic [7:0] o_rvfi1_mem_wmask;
    logic [63:0] o_rvfi1_mem_rdata;
    logic [63:0] o_rvfi1_mem_wdata;
    logic o_rvfi1_frd_wvalid;
    logic [4:0] o_rvfi1_frd_addr;
    logic [63:0] o_rvfi1_frd_wdata;
    logic [63:0] o_rvfi2_order;
    logic [31:0] o_rvfi2_insn;
    logic [4:0] o_rvfi2_rs1_addr;
    logic [4:0] o_rvfi2_rs2_addr;
    logic [4:0] o_rvfi2_rd_addr;
    logic [63:0] o_rvfi2_rd_wdata;
    logic [63:0] o_rvfi2_pc_rdata;
    logic [63:0] o_rvfi2_pc_wdata;
    logic [63:0] o_rvfi2_mem_addr;
    logic [7:0] o_rvfi2_mem_rmask;
    logic [7:0] o_rvfi2_mem_wmask;
    logic [63:0] o_rvfi2_mem_rdata;
    logic [63:0] o_rvfi2_mem_wdata;
    logic o_rvfi2_frd_wvalid;
    logic [4:0] o_rvfi2_frd_addr;
    logic [63:0] o_rvfi2_frd_wdata;
    qv_commit #(.RESET_PC(64'h0), .SWINT_EN(1'b1), .COMMIT_W(3)) dut (.*);

    // the same inputs at two and at one commit
    logic w2_pop, w2_pop2, w2_pop3, w1_pop2;
    for (genvar w = 1; w <= 2; w++) begin : g_w
        logic o_commit_pop;
        logic o_commit_pop2;
        logic o_commit_pop3;
        logic o_res_valid;
        logic [63:0] o_res_addr;
        logic o_regfile_we;
        logic [4:0] o_regfile_sel;
        logic [63:0] o_regfile_data;
        logic o_regfile2_we;
        logic [4:0] o_regfile2_sel;
        logic [63:0] o_regfile2_data;
        logic o_regfile3_we;
        logic [4:0] o_regfile3_sel;
        logic [63:0] o_regfile3_data;
        logic o_commit_valid;
        logic [4:0] o_commit_rd;
        logic o_commit_rd_wen;
        logic o_commit_rd_fp;
        logic o_fprf_we;
        logic [4:0] o_fprf_sel;
        logic [63:0] o_fprf_data;
        logic [4:0] o_fp_accrue;
        logic [QV_ROB_TAG_W-1:0] o_commit_tag;
        logic o_commit2_valid;
        logic [4:0] o_commit2_rd;
        logic o_commit2_rd_wen;
        logic o_commit2_rd_fp;
        logic [QV_ROB_TAG_W-1:0] o_commit2_tag;
        logic o_commit3_valid;
        logic [4:0] o_commit3_rd;
        logic o_commit3_rd_wen;
        logic o_commit3_rd_fp;
        logic [QV_ROB_TAG_W-1:0] o_commit3_tag;
        logic [11:0] o_csr_addr;
        logic o_csr_we;
        logic [63:0] o_csr_wdata;
        logic o_instr_retired;
        logic o_instr_retired2;
        logic o_instr_retired3;
        logic o_trap_taken;
        logic [63:0] o_trap_cause;
        logic [63:0] o_trap_val;
        logic o_mret_taken;
        logic o_sret_taken;
        logic o_trap_to_s;
        logic [1:0] o_priv;
        logic o_irq_taken;
        logic o_dbg_entry;
        logic [2:0] o_dbg_cause;
        logic o_dbg_halt_entry;
        logic o_dbg_ebreak_entry;
        logic o_dbg_trigger_entry;
        logic o_pb_commit;
        logic o_pb_done;
        logic o_pb_abort;
        logic o_fetch_hold;
        logic o_icache_flush;
        logic o_sfence;
        logic o_sb_push;
        logic o_sb_push1;
        logic o_sb_push2;
        logic o_btb_upd_valid;
        logic [63:0] o_btb_upd_pc;
        logic o_btb_upd_taken;
        logic o_btb_upd_cross;
        logic o_bht_upd_valid;
        logic o_bht_upd_taken;
        logic o_ras_push;
        logic [63:0] o_ras_addr;
        logic o_ras_pop;
        logic [63:0] o_btb_upd_tgt;
        logic o_commit_now;
        logic [63:0] o_pc;
        logic [63:0] o_next_pc;
        logic o_redirect_valid;
        logic [63:0] o_redirect_pc;
        logic o_redirect_ctx;
        logic [63:0] o_rvfi_order;
        logic [31:0] o_rvfi_insn;
        logic o_rvfi_trap;
        logic o_rvfi_intr;
        logic [4:0] o_rvfi_rs1_addr;
        logic [4:0] o_rvfi_rs2_addr;
        logic [4:0] o_rvfi_rd_addr;
        logic [63:0] o_rvfi_rd_wdata;
        logic [63:0] o_rvfi_pc_rdata;
        logic [63:0] o_rvfi_pc_wdata;
        logic [63:0] o_rvfi_mem_addr;
        logic [7:0] o_rvfi_mem_rmask;
        logic [7:0] o_rvfi_mem_wmask;
        logic [63:0] o_rvfi_mem_rdata;
        logic [63:0] o_rvfi_mem_wdata;
        logic o_rvfi_frd_wvalid;
        logic [4:0] o_rvfi_frd_addr;
        logic [63:0] o_rvfi_frd_wdata;
        logic [63:0] o_rvfi1_order;
        logic [31:0] o_rvfi1_insn;
        logic [4:0] o_rvfi1_rs1_addr;
        logic [4:0] o_rvfi1_rs2_addr;
        logic [4:0] o_rvfi1_rd_addr;
        logic [63:0] o_rvfi1_rd_wdata;
        logic [63:0] o_rvfi1_pc_rdata;
        logic [63:0] o_rvfi1_pc_wdata;
        logic [63:0] o_rvfi1_mem_addr;
        logic [7:0] o_rvfi1_mem_rmask;
        logic [7:0] o_rvfi1_mem_wmask;
        logic [63:0] o_rvfi1_mem_rdata;
        logic [63:0] o_rvfi1_mem_wdata;
        logic o_rvfi1_frd_wvalid;
        logic [4:0] o_rvfi1_frd_addr;
        logic [63:0] o_rvfi1_frd_wdata;
        logic [63:0] o_rvfi2_order;
        logic [31:0] o_rvfi2_insn;
        logic [4:0] o_rvfi2_rs1_addr;
        logic [4:0] o_rvfi2_rs2_addr;
        logic [4:0] o_rvfi2_rd_addr;
        logic [63:0] o_rvfi2_rd_wdata;
        logic [63:0] o_rvfi2_pc_rdata;
        logic [63:0] o_rvfi2_pc_wdata;
        logic [63:0] o_rvfi2_mem_addr;
        logic [7:0] o_rvfi2_mem_rmask;
        logic [7:0] o_rvfi2_mem_wmask;
        logic [63:0] o_rvfi2_mem_rdata;
        logic [63:0] o_rvfi2_mem_wdata;
        logic o_rvfi2_frd_wvalid;
        logic [4:0] o_rvfi2_frd_addr;
        logic [63:0] o_rvfi2_frd_wdata;
        qv_commit #(.RESET_PC(64'h0), .SWINT_EN(1'b1), .COMMIT_W(w)) d (.*);
        if (w == 2) begin : g2
            assign w2_pop = o_commit_pop; assign w2_pop2 = o_commit_pop2; assign w2_pop3 = o_commit_pop3;
        end else begin : g1
            assign w1_pop2 = o_commit_pop2;
        end
    end

    // ---------------- the slots, from the inputs ----------------
    wire pop = o_commit_pop, pop2 = o_commit_pop2, pop3 = o_commit_pop3;
    function automatic logic is_lsu(input rob_ctrl_t c);
        return (c.cls == QV_FU_LSU) && !c.xcpt;
    endfunction
    function automatic logic is_fpw(input rob_entry_t e, input rob_ctrl_t c);
        return (c.rd_fp && e.rd_wen) || (c.cls == QV_FU_FPU);
    endfunction
    function automatic logic young_ok(input rob_entry_t e, input rob_ctrl_t c, input lsu_res_t r, input logic ok);
        return e.complete && !c.xcpt && !c.trig_exc && !c.trig_debug && (c.cls != QV_FU_CSR) && (c.cls != QV_FU_SYS)
            && !c.serialize && (e.raw[6:0] != 7'b0001111) && (e.raw[6:0] != 7'b0101111)
            && (!is_lsu(c) || (ok && !r.xcpt));
    endfunction
    wire post0 = is_lsu(i_head_ctrl)  && i_lsu_res.posted;
    wire post1 = is_lsu(i_head1_ctrl) && i_lsu_res1.posted;
    wire post2 = is_lsu(i_head2_ctrl) && i_lsu_res2.posted;
    wire ctl0  = qv_ctl_kind(i_head_entry.raw)  != 2'd0;
    wire ctl1  = qv_ctl_kind(i_head1_entry.raw) != 2'd0;
    wire ctl2  = qv_ctl_kind(i_head2_entry.raw) != 2'd0;
    wire fpw0  = is_fpw(i_head_entry, i_head_ctrl);
    wire fpw1  = is_fpw(i_head1_entry, i_head1_ctrl);
    wire fpw2  = is_fpw(i_head2_entry, i_head2_ctrl);
    wire mp1   = i_head1_entry.mispredict && !i_head1_entry.recovered;
    wire mp2   = i_head2_entry.mispredict && !i_head2_entry.recovered;
    // the head retires and may be followed
    wire head_plain = pop && !i_head_ctrl.xcpt && !i_head_ctrl.trig_exc && !(is_lsu(i_head_ctrl) && i_lsu_res.xcpt)
                      && (i_head_ctrl.cls != QV_FU_CSR) && (i_head_ctrl.cls != QV_FU_SYS) && !i_head_ctrl.serialize
                      && !i_head_entry.mispredict && (i_head_entry.raw[6:0] != 7'b0001111)
                      && (i_head_entry.raw[6:0] != 7'b0101111) && !i_pb_active && !i_dbg_stepping;

    // ---------------- the contract ----------------
    always @* begin
        assume (!i_head1_valid || i_head_valid);
        assume (!i_head2_valid || i_head1_valid);
        assume (i_head_entry.valid == i_head_valid && i_head1_entry.valid == i_head1_valid
                && i_head2_entry.valid == i_head2_valid);
        assume (!i_dbg_resume || i_dbg_in_debug);
        // decode's: an LR is an atomic (AMO opcode)
        assume (!i_head_ctrl.is_lr  || i_head_entry.raw[6:0]  == 7'b0101111);
        assume (!i_head1_ctrl.is_lr || i_head1_entry.raw[6:0] == 7'b0101111);
        assume (!i_head2_ctrl.is_lr || i_head2_entry.raw[6:0] == 7'b0101111);
    end
    logic init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    always @* if (init) assume (rst);

    // ---------------- interrupts: the model ----------------
    // A source whose mideleg bit is clear goes to M: allowed below M, and in M when MIE is set. A delegated one goes to
    // S: allowed in U, and in S when SIE is set. Those for M go first; within a set MEI, MSI, MTI, SEI, SSI, STI.
    localparam logic [63:0] SOURCES = 64'hAAA;
    function automatic logic [5:0] first_of(input logic [63:0] v);
        if (v[11]) return 6'd11;
        if (v[3])  return 6'd3;
        if (v[7])  return 6'd7;
        if (v[9])  return 6'd9;
        if (v[1])  return 6'd1;
        return 6'd5;
    endfunction
    wire        m_on    = (o_priv != 2'b11) || i_mstatus_mie;
    wire        s_on    = (o_priv == 2'b00) || (o_priv == 2'b01 && i_mstatus_sie);
    wire [63:0] irq_m   = i_mip & i_mie & SOURCES & ~i_mideleg & {64{m_on}};
    wire [63:0] irq_s   = i_mip & i_mie & SOURCES & i_mideleg & {64{s_on}};
    wire        irq_toS = (irq_m == 64'b0);
    wire [5:0]  irq_no  = irq_toS ? first_of(irq_s) : first_of(irq_m);
    wire [63:0] irq_tv  = irq_toS ? i_stvec : i_mtvec;
    wire [63:0] irq_pc  = {irq_tv[63:2], 2'b00} + ((irq_tv[1:0] == 2'b01) ? 64'(irq_no) * 64'd4 : 64'd0);
    // the cycle after a retirement; from a debug resume to the first retirement after it
    logic g_ret = 1'b0, g_resumed = 1'b0;
    always @(posedge clk) begin
        g_ret <= !rst && pop;
        if (rst)               g_resumed <= 1'b0;
        else if (i_dbg_resume) g_resumed <= 1'b1;
        else if (pop)          g_resumed <= 1'b0;
    end
    always @* if (!rst) begin
        assert (o_irq_taken == (g_ret && !i_dbg_in_debug && !i_dbg_halt_req && !i_dbg_stepping
                                && ((irq_m | irq_s) != 64'b0)));
        if (o_irq_taken) begin
            assert (!pop && !o_dbg_entry);
            assert (o_trap_taken && o_trap_to_s == irq_toS && o_trap_val == 64'b0);
            assert (o_trap_cause == {1'b1, 57'b0, irq_no});
            assert (o_redirect_valid && o_redirect_pc == irq_pc);
        end
        assert (!(pop2 && g_resumed));
        // (lemma) the sample point and the resume flag are these, in all three instances
        assert (dut.commit_q == g_ret && dut.resumed_q == g_resumed);
        assert (g_w[2].d.resumed_q == g_resumed && g_w[1].d.resumed_q == g_resumed);
    end
    always @(posedge clk) if (!init && !rst && !$past(rst) && $past(o_irq_taken)) begin
        assert (o_priv == ($past(irq_toS) ? 2'b01 : 2'b11));
        assert (o_pc == $past(irq_pc));
    end

    // ---------------- the rules ----------------
    always @* if (!rst) begin
        // who retires
        assert (!pop3 || pop2);
        assert (!pop2 || pop);
        assert (!pop2 || head_plain);
        assert (!pop2 || (i_head1_valid && young_ok(i_head1_entry, i_head1_ctrl, i_lsu_res1, i_lsu_res1_ok)));
        assert (!pop3 || (i_head2_valid && young_ok(i_head2_entry, i_head2_ctrl, i_lsu_res2, i_lsu_res2_ok)
                          && !i_head1_entry.mispredict));
        // the group's limits
        assert (!pop2 || !(post0 && post1));
        assert (!pop3 || !((post0 || post1) && post2));
        assert (!pop2 || !(ctl0 && ctl1));
        assert (!pop3 || !((ctl0 || ctl1) && ctl2));
        assert (!pop2 || !(fpw0 && fpw1));
        assert (!pop3 || !((fpw0 || fpw1) && fpw2));
        assert (!(pop2 && post1) || i_sb_ready);
        assert (!(pop3 && post2) || i_sb_ready);
        // a third slot changes nothing about the first two; one commit is one commit
        assert (w2_pop == pop && w2_pop2 == pop2 && !w2_pop3);
        assert (!w1_pop2);
        // (lemma) what decides the head's commit is the same in the three: the privilege and the sample point
        assert (g_w[2].d.priv_q == dut.priv_q && g_w[1].d.priv_q == dut.priv_q);
        assert (g_w[2].d.commit_q == dut.commit_q && g_w[1].d.commit_q == dut.commit_q);
        // what it retires
        assert (o_instr_retired2 == pop2 && o_instr_retired3 == pop3);
        assert (o_commit2_valid == pop2 && o_commit2_tag == i_head1_tag && o_commit2_rd == i_head1_entry.rd);
        assert (o_commit3_valid == pop3 && o_commit3_tag == i_head2_tag && o_commit3_rd == i_head2_entry.rd
                && o_commit3_rd_wen == i_head2_entry.rd_wen && o_commit3_rd_fp == i_head2_ctrl.rd_fp);
        assert (o_regfile2_we == (pop2 && i_head1_entry.rd_wen && !i_head1_ctrl.rd_fp));
        assert (!o_regfile2_we || (o_regfile2_sel == i_head1_entry.rd && o_regfile2_data == i_head1_entry.value));
        assert (o_regfile3_we == (pop3 && i_head2_entry.rd_wen && !i_head2_ctrl.rd_fp));
        assert (!o_regfile3_we || (o_regfile3_sel == i_head2_entry.rd && o_regfile3_data == i_head2_entry.value));
        // the store pushed is the posting member's
        assert (o_sb_push1 == (pop2 && post1));
        assert (o_sb_push2 == (pop3 && post2));
        assert (!(pop2 && (post1 || (pop3 && post2))) || o_sb_push);
        // the FP write and flags are the FP member's
        if (pop3 && fpw2) begin
            assert (o_fprf_we == (i_head2_entry.rd_wen && i_head2_ctrl.rd_fp));
            assert (!o_fprf_we || (o_fprf_sel == i_head2_entry.rd && o_fprf_data == i_head2_entry.value));
            assert (o_fp_accrue == ((i_head2_ctrl.cls == QV_FU_FPU) ? i_head2_entry.fflags : 5'b0));
        end
        if (pop2 && fpw1) begin
            assert (o_fprf_we == (i_head1_entry.rd_wen && i_head1_ctrl.rd_fp));
            assert (!o_fprf_we || (o_fprf_sel == i_head1_entry.rd && o_fprf_data == i_head1_entry.value));
            assert (o_fp_accrue == ((i_head1_ctrl.cls == QV_FU_FPU) ? i_head1_entry.fflags : 5'b0));
        end
        // the predictors train on the group's branch
        if (pop3 && ctl2) assert (o_btb_upd_pc == i_head2_entry.pc && o_btb_upd_tgt == i_head2_entry.next_pc);
        if (pop2 && ctl1) assert (o_btb_upd_pc == i_head1_entry.pc && o_btb_upd_tgt == i_head1_entry.next_pc);
        // the redirect is the last member's unrecovered mispredict, to its next pc
        if (pop2 && !i_dbg_resume) begin
            assert (o_redirect_valid == (pop3 ? mp2 : mp1));
            assert (o_redirect_pc == (pop3 ? i_head2_entry.next_pc : i_head1_entry.next_pc));
        end
        // RVFI: channel k is slot k, numbered after the head
        assert (o_rvfi1_order == o_rvfi_order + 64'd1 && o_rvfi2_order == o_rvfi_order + 64'd2);
        assert (o_rvfi2_pc_rdata == i_head2_entry.pc && o_rvfi2_pc_wdata == i_head2_entry.next_pc
                && o_rvfi2_insn == i_head2_entry.raw);
        assert (o_rvfi2_mem_addr  == (is_lsu(i_head2_ctrl) ? i_lsu_res2.mem_addr  : 64'b0));
        assert (o_rvfi2_mem_wmask == (is_lsu(i_head2_ctrl) ? i_lsu_res2.mem_wmask : 8'b0));
        assert (o_rvfi2_rd_addr == ((i_head2_entry.rd_wen && !i_head2_ctrl.rd_fp) ? i_head2_entry.rd : 5'b0));
        assert (o_rvfi2_frd_wvalid == (pop3 && i_head2_entry.rd_wen && i_head2_ctrl.rd_fp));
    end

    // across the cycle: the order counter and the architectural pc move past the group's last member, a store-class
    // member clears the reservation
    always @(posedge clk) if (!init && !rst && !$past(rst)) begin
        if ($past(pop))
            assert (o_rvfi_order == $past(o_rvfi_order) + 64'd1 + 64'($past(pop2)) + 64'($past(pop3)));
        if ($past(pop3) && !$past(i_dbg_resume)) assert (o_pc == $past(i_head2_entry.next_pc));
        else if ($past(pop2) && !$past(i_dbg_resume)) assert (o_pc == $past(i_head1_entry.next_pc));
        if (($past(pop2) && ($past(i_head_ctrl.is_store_class) || $past(i_head1_ctrl.is_store_class)))
                || ($past(pop3) && $past(i_head2_ctrl.is_store_class)))
            assert (!o_res_valid);
    end

    // ---------------- covers ----------------
    always @* if (!rst) begin
        cover (pop3);
        cover (pop3 && post2);
        cover (pop3 && ctl2 && mp2);
        cover (pop3 && fpw2 && i_head2_ctrl.cls == QV_FU_FPU);
        cover (pop3 && is_lsu(i_head2_ctrl) && is_lsu(i_head1_ctrl) && is_lsu(i_head_ctrl));
        cover (pop2 && !pop3 && i_head2_valid);
        // each source taken in M, and the three that Sail lets S have taken in S
        cover (o_irq_taken && !o_trap_to_s && o_trap_cause[5:0] == 6'd11);
        cover (o_irq_taken && !o_trap_to_s && o_trap_cause[5:0] == 6'd3);
        cover (o_irq_taken && !o_trap_to_s && o_trap_cause[5:0] == 6'd7);
        cover (o_irq_taken && !o_trap_to_s && o_trap_cause[5:0] == 6'd9);
        cover (o_irq_taken && !o_trap_to_s && o_trap_cause[5:0] == 6'd1);
        cover (o_irq_taken && !o_trap_to_s && o_trap_cause[5:0] == 6'd5);
        cover (o_irq_taken && o_trap_to_s && o_trap_cause[5:0] == 6'd9);
        cover (o_irq_taken && o_trap_to_s && o_trap_cause[5:0] == 6'd1);
        cover (o_irq_taken && o_trap_to_s && o_trap_cause[5:0] == 6'd5);
        // STI, last in the order, for M ahead of a delegated SEI that S could take
        cover (o_irq_taken && !o_trap_to_s && o_trap_cause[5:0] == 6'd5 && irq_s[9]);
        // a retirement alone after a resume, with a complete entry behind it
        cover (pop && g_resumed && i_head1_valid && i_head1_entry.complete);
    end
endmodule
