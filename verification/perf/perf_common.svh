`ifndef QV_PERF_COMMON_SVH
`define QV_PERF_COMMON_SVH

// Reads the two 64-bit result words perf.h's perf_report() wrote
// (cycles, then instret) directly out of a wb4_sram.sv-style word-
// addressed `memory` array, and prints the single PERF_RESULT: line
// run_perf.sh parses. A macro, not a task, so it can be dropped inline
// in either perf_tb.sv generate branch without a cross-scope call --
// each branch is its own named scope (g_fsm/g_cache), so a shared task
// couldn't reach a branch-local `dut` by name anyway.
`define PERF_REPORT(MEM_ARRAY, ADDR) \
    begin \
        longint _perf_cycles, _perf_instret; \
        _perf_cycles  = MEM_ARRAY[ADDR[31:3]]; \
        _perf_instret = MEM_ARRAY[ADDR[31:3] + 1]; \
        $display("PERF_RESULT: cycles=%0d instret=%0d", _perf_cycles, _perf_instret); \
    end

// The CPI stack (perf_stack.sv) belongs to the pipelined core; the reference has none of the nets it reads, so under
// QV_REF_AS_CORE the report is empty (and there is no S-mode build: its result is the stack's window).
`ifdef QV_REF_AS_CORE
`define PERF_STACK_REPORT(STACK, MEM_ARRAY, ADDR)
`define PERF_RESULT_AND_STACK(STACK, MEM_ARRAY, ADDR) `PERF_REPORT(MEM_ARRAY, ADDR)
`else
// the monitor, named `stack`, wired to the core's own nets (CORE is the hierarchical path to the core instance)
// (WIN_CSR: the window's CSR, a localparam of the instantiating module; DCREF/ICREF: the D$ and I$ refill a line,
// 0 without caches)
// (W3c) the second memory engine, CORE.g_mem2.lsu1, exists only with QV_PIPE_MEM_ENGINES 2: its view is 0 otherwise
// (W3e) the third commit slot's nets exist at every QV_PIPE_COMMIT_W (its retirement, commit_pop3, is 0 below 3);
// plain2, the second retires and may be followed, is read from qv_commit's per-slot rule s_pl and the core's
// COMMIT_W, as qv_commit's own plain1 is for the head
`ifdef QV_PIPE_MEM_ENGINES
`define PERF_MEM_ENG `QV_PIPE_MEM_ENGINES
`else
`define PERF_MEM_ENG 1
`endif
`define PERF_STACK_INST(CORE, BUSWAIT, DCREF, ICREF) \
    logic pe1_acc, pe1_go, pe1_early, pe1_in_bus, pe1_eld, pe1_est, pe1_hand, pe1_busy; \
    logic [qv_pkg::QV_ROB_TAG_W-1:0] pe1_acc_tag, pe1_tag; \
    if (`PERF_MEM_ENG > 1) begin : g_perf_e1 \
        assign pe1_acc     = CORE.g_mem2.lsu1.accept; \
        assign pe1_acc_tag = CORE.g_mem2.lsu1.i_req.tag; \
        assign pe1_go      = CORE.g_mem2.lsu1.start || CORE.g_mem2.lsu1.post_done || CORE.g_mem2.lsu1.done_nobus \
                             || CORE.g_mem2.lsu1.done_dc || CORE.g_mem2.lsu1.dc_miss; \
        assign pe1_early   = !CORE.g_mem2.lsu1.at_head; \
        assign pe1_tag     = CORE.g_mem2.lsu1.tag_q; \
        assign pe1_in_bus  = CORE.g_mem2.lsu1.in_bus; \
        assign pe1_eld     = CORE.g_mem2.lsu1.start && !CORE.g_mem2.lsu1.at_head; \
        assign pe1_est     = CORE.g_mem2.lsu1.post_done && !CORE.g_mem2.lsu1.at_head; \
        assign pe1_hand    = CORE.g_mem2.lsu1.handoff && CORE.g_mem2.lsu1.accept; \
        assign pe1_busy    = (CORE.g_mem2.lsu1.state_q == 2'd1) || (CORE.g_mem2.lsu1.state_q == 2'd2); \
    end else begin : g_perf_e1n \
        assign {pe1_acc, pe1_go, pe1_early, pe1_in_bus, pe1_eld, pe1_est, pe1_hand, pe1_busy, pe1_acc_tag, pe1_tag} = '0; \
    end \
    perf_stack #(.WIN_CSR(WIN_CSR), .TAG_W(qv_pkg::QV_ROB_TAG_W)) stack ( \
        .clk(clk), .rst(rst), \
        .commit(CORE.commit_now_w), .instr_retired(CORE.c_instr_retired), \
        .instr_retired2(CORE.c_instr_retired2), .mispredict2(CORE.commit_pop2 && CORE.head1_entry.mispredict), \
        .head_valid(CORE.head_valid), .head_complete(CORE.head_entry.complete), \
        .head_cls(CORE.head_ctrl.cls), .head_raw(CORE.head_entry.raw), .head_pc(CORE.head_entry.pc), .head_next_pc(CORE.head_entry.next_pc), \
        .head_mispredict(CORE.head_entry.mispredict), \
        .head_serialize(CORE.head_ctrl.serialize), .head_csr_wsup(CORE.head_ctrl.csr_wsup), .head_csr_addr(CORE.head_ctrl.csr_addr), \
        .head_tag(CORE.head_tag), \
        .flush(CORE.flush), .fe_flush(CORE.fe_flush), .fe_redirect(CORE.fe_redirect_valid), .rob_empty(CORE.rob_empty), \
        .fb_valid(CORE.fb_valid), .iq_valid(CORE.iq_valid), .uop_valid(CORE.uop_valid), .uop_fu(CORE.uop.fu), \
        .issue_fire(CORE.issue_fire), .a_ready(CORE.issue0.a_ready), .b_ready(CORE.issue0.b_ready), .c_ready(CORE.issue0.c_ready), \
        .alloc_ready(CORE.alloc_ready), .lsu_free(CORE.lsu_free), .div_free(CORE.div_free), \
        .rs_full(CORE.issue0.rs_full),         .rob_used(8'(CORE.rob0.count)), .rs_used(CORE.issue0.rs_used), .alloc_ready2(CORE.alloc_ready2), \
        .wb_valid(CORE.wb_bus.valid), .wb_mispredict(CORE.wb_bus.mispredict), .wb_tag(CORE.wb_bus.tag), \
        .lsu_bus_wait(BUSWAIT), \
        .f_issue(CORE.fetch0.can_issue), .f_issue_pc(CORE.fetch0.issue_pc), .f_xl_on(CORE.fetch_xl_on), \
        .f_xl_req(CORE.f_xl_req), .f_xl_done(CORE.f_xl_done), .f_xl_fault(CORE.f_xl_pf || CORE.f_xl_af), .f_xl_va(CORE.f_xl_va), \
        .f_hold(CORE.fetch_hold), .f_redirect(CORE.fetch_redirect), .f_redirect_ctx(CORE.fetch_redirect_ctx), \
        .sfence(CORE.c_sfence), .in_debug(CORE.dbg_in_debug), \
        .lsu_wait_head(CORE.lsu0.state_q == 2'd1), .lsu_at_head(CORE.lsu0.at_head), \
        .x_req(CORE.lx_req), .x_done(CORE.x_done), .x_fault(CORE.x_pf || CORE.x_af), \
        .lsq_early_ld(CORE.lsu0.start && !CORE.lsu0.at_head), .lsq_early_st(CORE.lsu0.post_done && !CORE.lsu0.at_head), \
        .lsq_bar_wait(CORE.lsu0.EARLY && CORE.lsu0.state_q == 2'd1 && !CORE.lsu0.at_head && !CORE.lsu0.i_early \
                      && (CORE.lsu0.ram_ld || CORE.lsu0.postable) && CORE.lsu0.pa_valid && !CORE.lsu0.misaligned_q \
                      && !CORE.lsu0.pmp_deny), \
        .lsq_match_wait(CORE.lsu0.state_q == 2'd1 && CORE.lsu0.match_case && CORE.lsu0.pa_valid && CORE.lsu0.i_sb_match), \
        .lsq_qmatch(CORE.lsu0.state_q == 2'd1 && CORE.lsu0.match_case && CORE.lsu0.pa_valid && CORE.lsq_match), \
        .lsq_handoff(CORE.lsu0.handoff && CORE.lsu0.accept), \
        .lsq_drain(CORE.flush && CORE.lsu0.in_bus && CORE.lsu0.early_q), \
        .iq_push0(CORE.p0_valid), .iq_push1(CORE.p1_valid), .iq_pop(CORE.iq_pop && CORE.iq_valid), \
        .alloc_valid(CORE.alloc_valid), .alloc_tag(CORE.alloc_tag), \
        .lsu_acc(CORE.lsu0.accept), .lsu_acc_tag(CORE.lsu0.i_req.tag), \
        .lsu_go(CORE.lsu0.start || CORE.lsu0.post_done || CORE.lsu0.done_nobus || CORE.lsu0.done_dc || CORE.lsu0.dc_miss), \
        .lsu_go_early(!CORE.lsu0.at_head), \
        .lsu_go_tag(CORE.lsu0.tag_q), \
        .wb2_valid(CORE.lsu_wb.valid), .wb2_tag(CORE.lsu_wb.tag), .wb3_valid(CORE.div_wb.valid), .wb3_tag(CORE.div_wb.tag), \
        .wb4_valid(CORE.fpu_wb.valid), .wb4_tag(CORE.fpu_wb.tag), \
        .trap(CORE.trap_taken), .mem_addr(CORE.lsu_res.mem_addr), \
        .commit2(CORE.commit_pop2), .head1_pc(CORE.head1_entry.pc), .head1_raw(CORE.head1_entry.raw), \
        .head1_tag(CORE.head1_tag), .head1_mispredict(CORE.head1_entry.mispredict), \
        .xr_fire(CORE.xr_kill), .xr_tag(CORE.xr_kill_tag), .kill_vec(CORE.kill_vec), \
        .head_recovered(CORE.head_entry.recovered), .head1_recovered(CORE.head1_entry.recovered), .mem_addr1(CORE.lsu_res1.mem_addr), \
        .head1_valid(CORE.head1_valid), .head1_complete(CORE.head1_entry.complete), .head1_cls(CORE.head1_ctrl.cls), \
        .plain1(CORE.commit0.plain1), .alloc2_valid(CORE.alloc2_valid), .alloc_tag1(CORE.alloc_tag1), \
        .iq_pop2(CORE.iq_pop2), .wb5_valid(CORE.wbp_bus.valid), .wb5_tag(CORE.wbp_bus.tag), \
        .req_alu(CORE.alu_req.valid), .req_alu_tag(CORE.alu_req.tag), .req_alu1(CORE.alu1_req.valid), \
        .req_alu1_tag(CORE.alu1_req.tag), .req_alu2(CORE.alu2_req.valid), .req_alu2_tag(CORE.alu2_req.tag), \
        .wb6_valid(CORE.wbq_bus.valid), .wb6_tag(CORE.wbq_bus.tag), .req_bru(CORE.bru_req.valid), .req_bru_tag(CORE.bru_req.tag), \
        .req_div(CORE.div_req.valid), .req_div_tag(CORE.div_req.tag), .req_fpu(CORE.fpu_req.valid), \
        .req_fpu_tag(CORE.fpu_req.tag), .fb_push(CORE.fetch0.fb_push), .fb_pop(CORE.fetch0.fb_pop), \
        .fb_pop2(CORE.fetch0.fb_pop2), .fb_push2(CORE.fetch0.fb_push2), \
        .fb_flush(CORE.fetch_redirect), .lsu_in_bus(CORE.lsu0.in_bus), .dc_refill(DCREF), .ic_refill(ICREF), \
        .sb_resp(CORE.sb_beat && (CORE.wb_mem_ack_i || CORE.wb_mem_err_i)), \
        .sb_b2b(CORE.sb_beat && CORE.sb_cyc && (CORE.wb_mem_ack_i || CORE.wb_mem_err_i)), \
        .e1_acc(pe1_acc), .e1_acc_tag(pe1_acc_tag), .e1_go(pe1_go), .e1_go_early(pe1_early), .e1_go_tag(pe1_tag), \
        .e1_in_bus(pe1_in_bus), .e1_early_ld(pe1_eld), .e1_early_st(pe1_est), .e1_handoff(pe1_hand), \
        .mem_pair(CORE.issue_fire2 && CORE.issue0.mem_pair), \
        .e_both(pe1_busy && ((CORE.lsu0.state_q == 2'd1) || (CORE.lsu0.state_q == 2'd2))), \
        .alloc3_valid(CORE.alloc3_valid), .alloc_tag2(CORE.alloc_tag2), .iq_pop3(CORE.iq_pop3), \
        .iq_push2(CORE.p2_valid), \
        .held3_rob(CORE.uop2_valid && CORE.issue_fire2 && !CORE.issue_fire3 && !CORE.alloc_ready3), \
        .held3_rule(CORE.uop2_valid && CORE.issue_fire2 && !CORE.issue_fire3 && CORE.alloc_ready3), \
        .instr_retired3(CORE.c_instr_retired3), .mispredict3(CORE.commit_pop3 && CORE.head2_entry.mispredict), \
        .commit3(CORE.commit_pop3), .head2_pc(CORE.head2_entry.pc), .head2_raw(CORE.head2_entry.raw), \
        .head2_tag(CORE.head2_tag), .head2_mispredict(CORE.head2_entry.mispredict), \
        .head2_recovered(CORE.head2_entry.recovered), .mem_addr2(CORE.lsu_res2.mem_addr), \
        .head2_valid(CORE.head2_valid), .head2_complete(CORE.head2_entry.complete), .head2_cls(CORE.head2_ctrl.cls), \
        .plain2((CORE.COMMIT_W > 2) && CORE.commit_pop2 && CORE.commit0.s_pl[1]) \
    );
`define PERF_STACK_REPORT(STACK, MEM_ARRAY, ADDR) \
    begin \
        longint unsigned _perf_instret_s; \
        _perf_instret_s = MEM_ARRAY[ADDR[31:3] + 1]; \
        STACK.report(_perf_instret_s); \
    end
// the result line and the stack: the kernel's own numbers, or in the S-mode build (SMODE) the window's
`define PERF_RESULT_AND_STACK(STACK, MEM_ARRAY, ADDR) \
    if (SMODE) begin \
        STACK.report_result(); \
        STACK.report(STACK.c_instret); \
    end else begin \
        `PERF_REPORT(MEM_ARRAY, ADDR) \
        `PERF_STACK_REPORT(STACK, MEM_ARRAY, ADDR) \
    end
`endif

`endif
