// SPDX-License-Identifier: MIT

/*
 * qv_lsq2 -- the load/store queue for two memory engines (W3c, MEM_ENGINES 2): qv_lsq's queue, in front of two
 * qv_lsu instances instead of one. qv_lsq stays the one-engine build; this module keeps its structure (read that one
 * first) and changes what two engines need:
 *
 *   in order    the engines take ops in program order: slot 0 is the oldest op not taken yet (a queued one, or issue's
 *               request when nothing is queued), slot 1 the next (the second queued one, or issue's first or second
 *               request), and slot 1 is offered only together with slot 0. So when an engine holds an op, every older
 *               op is done or in the other engine. Engine 0 gets slot 0 when it can take one (i_eng0_avail: idle or
 *               handing off), engine 1 slot 0 when engine 0 cannot, else slot 1. Slot k's entry is send_q + k.
 *   done bits   completion is no longer in order (a younger op in one engine can finish before an older one in the
 *               other), so each entry has a done bit (cleared at its push) in place of qv_lsq's cmpl_q, and each
 *               engine's held entry is ev_q/ep_q (set when it takes one, cleared at its writeback or a kill).
 *   copies      one per engine: its o_res is copied into its entry the cycle after its writeback; the head views read
 *               either copy until it lands.
 *   match       per engine, and age-filtered: a done entry older than the asking engine's holds a posted store to its
 *               dword. (A younger store the other engine posted early must not count: an older load would wait on it
 *               for ever, and must not see it anyway.)
 *   early       per engine: no older barrier (as qv_lsq), and the cross-engine rule: when the other engine holds an
 *               older op, this one may go early only if that op is a plain RAM access whose physical address is known
 *               (i_engX_plain, qv_lsu's o_pa_plain) and on another dword. That one term keeps a load behind an older
 *               store whose address is unknown or the same (also in the store's post_done cycle: the engine still
 *               holds it then, and the next cycle it is a done entry the match sees), behind an older atomic, MMIO
 *               access, Program Buffer access or write past the buffer, and keeps two accesses to one dword in order
 *               (CoRR, around another master's write). A younger op never holds an older one back.
 *   pushes      issue may push two ops a cycle (i_req2, only with i_req; o_free2: room for two, registered).
 *   pre-xl      the oldest queued op's lookup, as qv_lsq; a same-cycle hit goes to whichever engine takes slot 0.
 *   o_older0    engine 0's op is older than engine 1's (when both hold one): for the core's hold-off between them.
 */
module qv_lsq2 #(
    parameter int DEPTH  = 4,                   // a power of 2, >= 2
    parameter bit PRE_XL = 1'b0,
    parameter bit XL_FWD = 1'b0,
    parameter bit OPW        = 1'b0,
    parameter bit BYPASS_EN  = 1'b1,
    parameter bit LSU_BYPASS = 1'b0
) (
    input  logic                             clk,
    input  logic                             rst,
    input  logic                             i_flush,
    input  logic                             i_kill = 1'b0,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_kill_tag = '0,
    input  logic [(1<<qv_pkg::QV_ROB_TAG_W)-1:0] i_kill_vec = '0,

    // issue: one or two memory ops a cycle (i_req2 only with i_req, and only with o_free2)
    input  qv_pkg::fu_req_t                  i_req,
    output logic                             o_free,           // room for one more
    input  qv_pkg::rs_opnd_t                 i_opa = '0,
    input  qv_pkg::rs_opnd_t                 i_opb = '0,
    input  qv_pkg::fu_req_t                  i_req2 = '0,
    output logic                             o_free2,          // room for two more
    input  qv_pkg::rs_opnd_t                 i_opa2 = '0,
    input  qv_pkg::rs_opnd_t                 i_opb2 = '0,
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::wb_t                      i_wb = '0,
    input  qv_pkg::wb_t                      i_wbp = '0,
    input  qv_pkg::wb_t                      i_wbq = '0,       // W3g: the third ALU port
    input  qv_pkg::wb_t                      i_wbd = '0,
    input  qv_pkg::wb_fp_t                   i_wbf = '0,
    input  qv_pkg::wb_t                      i_wbc = '0,
    /* verilator lint_on UNUSEDSIGNAL */

    // the engines (two qv_lsu)
    output qv_pkg::fu_req_t                  o_eng0_req,
    output qv_pkg::fu_req_t                  o_eng1_req,
    input  logic                             i_eng0_avail,     // its o_avail
    input  logic                             i_eng1_avail,
    input  logic                             i_eng0_take,      // its o_take
    input  logic                             i_eng1_take,
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::wb_t                      i_eng0_wb,        // its o_wb
    input  qv_pkg::wb_t                      i_eng1_wb,
    /* verilator lint_on UNUSEDSIGNAL */
    input  qv_pkg::lsu_res_t                 i_eng0_res,       // its o_res
    input  qv_pkg::lsu_res_t                 i_eng1_res,
    input  logic                             i_eng0_plain,     // its o_pa_plain
    input  logic                             i_eng1_plain,
    input  logic [31:3]                      i_eng0_addr,      // its o_sb_addr
    input  logic [31:3]                      i_eng1_addr,
    output logic                             o_eng0_early,
    output logic                             o_eng1_early,
    output logic                             o_eng0_match,
    output logic                             o_eng1_match,
    output logic                             o_eng0_xl,
    output logic [43:0]                      o_eng0_ppn,
    output logic                             o_eng1_xl,
    output logic [43:0]                      o_eng1_ppn,
    output logic                             o_older0,

    // commit
    input  logic                             i_pop,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_pop_tag,
    output qv_pkg::lsu_res_t                 o_head_res,
    input  logic                             i_pop2 = 1'b0,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_pop2_tag = '0,
    output qv_pkg::lsu_res_t                 o_head1_res,
    input  logic                             i_pop3 = 1'b0,     // W3e: a third retirement (with i_pop2)
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_pop3_tag = '0,
    output qv_pkg::lsu_res_t                 o_head2_res,

    // barriers
    input  logic                             i_bar_alloc = 1'b0,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_bar_tag = '0,

    // pre-translation
    output logic                             o_xl_req,
    output logic [63:0]                      o_xl_va,
    output logic                             o_xl_wr,
    input  logic                             i_xl_free = 1'b0,     // no engine asks anything of the port
    input  logic                             i_xl_active = 1'b0,
    input  logic                             i_xl_done = 1'b0,
    input  logic                             i_xl_pf = 1'b0,
    input  logic                             i_xl_af = 1'b0,
    input  logic [43:0]                      i_xl_ppn = '0
);
    import qv_pkg::*;

    localparam int IW = $clog2(DEPTH);

    logic [IW:0]             head_q, send_q, tail_q;
    fu_req_t                 req_q [DEPTH];
    logic [QV_ROB_TAG_W-1:0] tag_q [DEPTH];
    lsu_res_t                res_q [DEPTH];
    logic                    done_q [DEPTH];         // performed (by either engine), waiting to retire
    logic                    ev_q [2];               // engine e holds an entry ...
    logic [IW:0]             ep_q [2];               // ... this one (a pointer, with its wrap bit)
    logic                    copy_q [2];             // engine e completed an entry last cycle ...
    logic [IW-1:0]           cidx_q [2];             // ... this one: its o_res still holds the result
    logic                    bar_q     [DEPTH];
    logic [QV_ROB_TAG_W-1:0] bar_tag_q [DEPTH];
    logic                    lbar_q;
    logic [QV_ROB_TAG_W-1:0] lbar_tag_q;
    logic                    xl_q      [DEPTH];
    logic [43:0]             ppn_q     [DEPTH];

    wire [IW:0]   send1_q = send_q + 1'b1;
    wire [IW-1:0] head_i  = head_q[IW-1:0];
    wire [IW-1:0] send_i  = send_q[IW-1:0];
    wire [IW-1:0] send1_i = send1_q[IW-1:0];
    wire [IW-1:0] tail_i  = tail_q[IW-1:0];
    wire [IW-1:0] tail1_i = tail_i + 1'b1;
    wire [IW-1:0] ep0_i   = ep_q[0][IW-1:0];
    wire [IW-1:0] ep1_i   = ep_q[1][IW-1:0];

    wire [IW:0] count = tail_q - head_q;
    wire [IW:0] nq    = tail_q - send_q;                // ops queued, not taken yet
    wire        empty = (count == '0);
    assign o_free  = (count != (IW + 1)'(DEPTH));
    assign o_free2 = (count <= (IW + 1)'(DEPTH - 2));

    wire push  = i_req.valid && !i_flush;
    wire push2 = i_req2.valid && !i_flush;

    // ---------------- (OPW) waiting operands ----------------
    localparam logic [QV_NB-1:0] BM = qv_byp_mask(BYPASS_EN, LSU_BYPASS);
    qv_buses_t bus;
    assign bus = qv_mkbus(i_wb, i_wbp, i_wbq, i_eng0_wb, i_eng1_wb, i_wbd, i_wbf, i_wbc);
    rs_opnd_t opa_q [DEPTH];
    rs_opnd_t opb_q [DEPTH];

    rs_opnd_t sa, sb, sa1, sb1;                          // the operands of slot 0's and slot 1's queued ops
    assign sa  = opa_q[send_i];
    assign sb  = opb_q[send_i];
    assign sa1 = opa_q[send1_i];
    assign sb1 = opb_q[send1_i];
    wire s_ok0  = !OPW || ((sa.rdy || qv_opnd_byp(sa, bus, BM)) && (sb.rdy || qv_opnd_byp(sb, bus, BM)));
    wire s_ok1  = !OPW || ((sa1.rdy || qv_opnd_byp(sa1, bus, BM)) && (sb1.rdy || qv_opnd_byp(sb1, bus, BM)));
    wire in_ok  = !OPW || (i_opa.rdy && i_opb.rdy);
    wire in_ok2 = !OPW || (i_opa2.rdy && i_opb2.rdy);

    // ---------------- the two slots, in program order ----------------
    wire s0_q = (nq != '0);                              // slot 0 is a queued op (else issue's i_req)
    wire s1_q = (nq > (IW + 1)'(1));                     // slot 1 is a queued op (else i_req, or i_req2)
    fu_req_t q0, q1, s0, s1;
    assign q0 = req_q[send_i];
    assign q1 = req_q[send1_i];
    always_comb begin
        s0 = s0_q ? q0 : i_req;
        if (OPW && s0_q) begin
            s0.a = qv_opnd_now(sa, bus, BM);
            s0.b = qv_opnd_now(sb, bus, BM);
        end
        s0.valid = s0_q ? s_ok0 : (i_req.valid && in_ok);
        if (i_kill_vec[s0.tag]) s0.valid = 1'b0;
        s1 = s1_q ? q1 : (s0_q ? i_req : i_req2);
        if (OPW && s1_q) begin
            s1.a = qv_opnd_now(sa1, bus, BM);
            s1.b = qv_opnd_now(sb1, bus, BM);
        end
        s1.valid = s0.valid && (s1_q ? s_ok1 : s0_q ? (i_req.valid && in_ok) : (i_req2.valid && in_ok2));
        if (i_kill_vec[s1.tag]) s1.valid = 1'b0;
    end

    // steering: engine 0 takes slot 0 when it can; engine 1 slot 0 when engine 0 cannot, else slot 1
    wire e1_s0 = i_eng1_avail && !i_eng0_avail;
    assign o_eng0_req = s0;
    assign o_eng1_req = e1_s0 ? s0 : s1;
    wire t0 = i_eng0_take && !i_flush;
    wire t1 = i_eng1_take && !i_flush;
    wire [IW:0] sends = (IW + 1)'(t0) + (IW + 1)'(t1);

    // ---------------- completion, retirement ----------------
    wire c0 = i_eng0_wb.valid && !i_flush;
    wire c1 = i_eng1_wb.valid && !i_flush;

    wire pop  = i_pop && !empty && (i_pop_tag == tag_q[head_i]) && !i_flush;
    wire [IW-1:0] head1_i = head_i + 1'b1;
    wire [IW-1:0] h2_i    = pop ? head1_i : head_i;
    wire pop2 = i_pop2 && !i_flush && (count > (pop ? (IW + 1)'(1) : (IW + 1)'(0))) && (i_pop2_tag == tag_q[h2_i]);
    // (W3e) the third retirement leaves too when it is the next memory op after those
    wire [IW-1:0] head2_i = head_i + IW'(2);
    wire [IW:0]   n_pop12 = (IW + 1)'(pop) + (IW + 1)'(pop2);
    wire [IW-1:0] h3_i    = head_i + n_pop12[IW-1:0];
    wire pop3 = i_pop3 && !i_flush && (count > n_pop12) && (i_pop3_tag == tag_q[h3_i]);

    // an entry's result: the copy of either engine in flight, else what is stored (written out where it is read: a
    // function reading the module's state would not be re-evaluated when that state changes)
    assign o_head_res  = (copy_q[0] && cidx_q[0] == head_i)  ? i_eng0_res
                       : (copy_q[1] && cidx_q[1] == head_i)  ? i_eng1_res : res_q[head_i];
    assign o_head1_res = (copy_q[0] && cidx_q[0] == head1_i) ? i_eng0_res
                       : (copy_q[1] && cidx_q[1] == head1_i) ? i_eng1_res : res_q[head1_i];
    assign o_head2_res = (copy_q[0] && cidx_q[0] == head2_i) ? i_eng0_res
                       : (copy_q[1] && cidx_q[1] == head2_i) ? i_eng1_res : res_q[head2_i];

    // ---------------- age, barriers, the cross-engine rule ----------------
    wire [IW:0] pos0 = ep_q[0] - head_q;                 // how far each engine's entry is from the head
    wire [IW:0] pos1 = ep_q[1] - head_q;
    wire        older0 = (pos0 < pos1);
    assign o_older0 = older0;
    // a barrier retires as the head; a branch that a kill made the barrier (below) may retire second, so both
    // retirements count (qv_lsq looks at the first only: there such a barrier stays until the next one or a flush)
    wire bar_retire  = i_pop && !i_flush;
    wire bar_retire2 = i_pop2 && !i_flush;
    wire bar_retire3 = i_pop3 && !i_flush;
    function automatic logic retires(input logic [QV_ROB_TAG_W-1:0] t);
        return (bar_retire && i_pop_tag == t) || (bar_retire2 && i_pop2_tag == t) || (bar_retire3 && i_pop3_tag == t);
    endfunction
    // the other engine's older op lets this one go early only if it is plain RAM on another dword
    wire x_ok0 = !(ev_q[1] && !older0) || (i_eng1_plain && (i_eng1_addr != i_eng0_addr));
    wire x_ok1 = !(ev_q[0] && older0)  || (i_eng0_plain && (i_eng0_addr != i_eng1_addr));
    assign o_eng0_early = ev_q[0] && !bar_q[ep0_i] && !i_kill_vec[tag_q[ep0_i]] && x_ok0;
    assign o_eng1_early = ev_q[1] && !bar_q[ep1_i] && !i_kill_vec[tag_q[ep1_i]] && x_ok1;

    // ---------------- (O3) a kill: the entries that survive it ----------------
    logic [IW:0] keep;
    always_comb begin
        keep = count;
        for (int i = DEPTH - 1; i >= 0; i--)
            if ((IW + 1)'(i) < count && i_kill_vec[tag_q[IW'(head_i + IW'(i))]]) keep = (IW + 1)'(i);
    end
    wire [IW:0] keep_tail = head_q + keep;

    // ---------------- the posted stores not retired yet, older than each engine's op ----------------
    logic [DEPTH-1:0] phit0, phit1;
    always_comb begin
        for (int i = 0; i < DEPTH; i++) begin
            /* verilator lint_off UNUSEDSIGNAL */
            lsu_res_t      r;
            /* verilator lint_on UNUSEDSIGNAL */
            logic [IW-1:0] pos;
            r   = (copy_q[0] && cidx_q[0] == IW'(i)) ? i_eng0_res
                : (copy_q[1] && cidx_q[1] == IW'(i)) ? i_eng1_res : res_q[i];
            pos = IW'(i) - head_i;
            phit0[i] = done_q[i] && ({1'b0, pos} < pos0) && r.posted && (r.mem_addr[31:3] == i_eng0_addr);
            phit1[i] = done_q[i] && ({1'b0, pos} < pos1) && r.posted && (r.mem_addr[31:3] == i_eng1_addr);
        end
    end
    assign o_eng0_match = |phit0;
    assign o_eng1_match = |phit1;

    // ---------------- (PRE_XL) the oldest queued op's translation ----------------
    wire        p_atomic = q0.op[4];
    wire        p_lr     = p_atomic && (qv_amo_op_e'(q0.op[3:0]) == QV_AMO_LR);
    wire        p_sc     = p_atomic && (qv_amo_op_e'(q0.op[3:0]) == QV_AMO_SC);
    wire        p_store  = !p_atomic && q0.op[3];
    wire [1:0]  p_size   = p_atomic ? (q0.is_word ? 2'd2 : 2'd3) : q0.op[1:0];
    wire [63:0] p_a      = OPW ? sa.value : q0.a;
    wire [63:0] p_b      = OPW ? sb.value : q0.b;
    wire        p_va_ok  = !OPW || (sa.rdy && (p_atomic || p_store || sb.rdy));
    wire [63:0] p_va     = p_atomic ? p_a : p_a + (p_store ? q0.imm : p_b);
    wire        p_mis    = (p_size == 2'd1) ? p_va[0] : (p_size == 2'd2) ? (p_va[1:0] != 2'd0)
                         : (p_size == 2'd3) ? (p_va[2:0] != 3'd0) : 1'b0;
    assign o_xl_req  = PRE_XL && i_xl_active && s0_q && !xl_q[send_i] && !p_sc && !p_mis && !i_flush && p_va_ok;
    assign o_xl_va   = p_va;
    assign o_xl_wr   = p_atomic ? !p_lr : p_store;
    wire   pre_hit   = o_xl_req && i_xl_free && i_xl_done && !i_xl_pf && !i_xl_af;
    wire        xl_s0  = PRE_XL && s0_q && (xl_q[send_i] || (XL_FWD && pre_hit));
    wire [43:0] ppn_s0 = (XL_FWD && !xl_q[send_i]) ? i_xl_ppn : ppn_q[send_i];
    wire        xl_s1  = PRE_XL && s1_q && xl_q[send1_i];
    assign o_eng0_xl  = xl_s0;
    assign o_eng0_ppn = ppn_s0;
    assign o_eng1_xl  = e1_s0 ? xl_s0 : xl_s1;
    assign o_eng1_ppn = e1_s0 ? ppn_s0 : ppn_q[send1_i];

    always_ff @(posedge clk) begin
        if (rst || i_flush) begin
            head_q <= '0;
            send_q <= '0;
            tail_q <= '0;
            ev_q[0] <= 1'b0;   ev_q[1] <= 1'b0;
            copy_q[0] <= 1'b0; copy_q[1] <= 1'b0;
            lbar_q <= 1'b0;
        end else begin
            if (pre_hit) begin
                xl_q[send_i]  <= 1'b1;
                ppn_q[send_i] <= i_xl_ppn;
            end
            if (OPW)
                for (int i = 0; i < DEPTH; i++) begin
                    opa_q[i] <= qv_opnd_wake(opa_q[i], bus);
                    opb_q[i] <= qv_opnd_wake(opb_q[i], bus);
                end
            if (push) begin
                if (OPW) begin
                    opa_q[tail_i] <= qv_opnd_wake(i_opa, bus);
                    opb_q[tail_i] <= qv_opnd_wake(i_opb, bus);
                end
                xl_q[tail_i]      <= 1'b0;
                done_q[tail_i]    <= 1'b0;
                req_q[tail_i]     <= i_req;
                tag_q[tail_i]     <= i_req.tag;
                bar_q[tail_i]     <= lbar_q && !retires(lbar_tag_q);
                bar_tag_q[tail_i] <= lbar_tag_q;
                tail_q            <= tail_q + 1'b1;
                if (push2) begin
                    if (OPW) begin
                        opa_q[tail1_i] <= qv_opnd_wake(i_opa2, bus);
                        opb_q[tail1_i] <= qv_opnd_wake(i_opb2, bus);
                    end
                    xl_q[tail1_i]      <= 1'b0;
                    done_q[tail1_i]    <= 1'b0;
                    req_q[tail1_i]     <= i_req2;
                    tag_q[tail1_i]     <= i_req2.tag;
                    bar_q[tail1_i]     <= lbar_q && !retires(lbar_tag_q);
                    bar_tag_q[tail1_i] <= lbar_tag_q;
                    tail_q             <= tail_q + (IW + 1)'(2);
                end
            end
            for (int i = 0; i < DEPTH; i++)
                if (retires(bar_tag_q[i]) && !(push && tail_i == IW'(i))
                    && !(push && push2 && tail1_i == IW'(i))) bar_q[i] <= 1'b0;
            if (i_bar_alloc) begin
                lbar_q     <= 1'b1;
                lbar_tag_q <= i_bar_tag;
            end else if (retires(lbar_tag_q)) begin
                lbar_q     <= 1'b0;
            end
            // the engines: a completion marks the entry done and frees the engine; a take (also a handoff in the
            // completion cycle) gives it the slot's entry
            if (c0) begin done_q[ep0_i] <= 1'b1; ev_q[0] <= 1'b0; end
            if (c1) begin done_q[ep1_i] <= 1'b1; ev_q[1] <= 1'b0; end
            if (t0) begin ev_q[0] <= 1'b1; ep_q[0] <= send_q; end
            if (t1) begin ev_q[1] <= 1'b1; ep_q[1] <= e1_s0 ? send_q : send1_q; end
            if (t0 || t1) send_q <= send_q + sends;
            if (pop || pop2 || pop3) head_q <= head_q + (IW + 1)'(pop) + (IW + 1)'(pop2) + (IW + 1)'(pop3);
            if (copy_q[0]) res_q[cidx_q[0]] <= i_eng0_res;
            if (copy_q[1]) res_q[cidx_q[1]] <= i_eng1_res;
            copy_q[0] <= c0;  cidx_q[0] <= ep0_i;
            copy_q[1] <= c1;  cidx_q[1] <= ep1_i;
            if (i_kill) begin
                tail_q <= keep_tail;
                if (send_q + sends - head_q > keep) send_q <= keep_tail;
                // an engine whose entry is killed holds nothing (it drops its op, or drains it without a writeback)
                if (ev_q[0] && !t0 && pos0 >= keep) ev_q[0] <= 1'b0;
                if (ev_q[1] && !t1 && pos1 >= keep) ev_q[1] <= 1'b0;
                if (i_kill_vec[lbar_tag_q] && !i_bar_alloc) begin
                    lbar_tag_q <= i_kill_tag;
                    if ((i_pop && i_pop_tag == i_kill_tag) || (i_pop2 && i_pop2_tag == i_kill_tag)
                        || (i_pop3 && i_pop3_tag == i_kill_tag)) lbar_q <= 1'b0;
                end
            end
        end
    end

`ifndef SYNTHESIS
    always @(posedge clk) if (!rst && !i_flush) begin
        if (push && !o_free)
            $error("qv_lsq2: a dispatch into a full queue");
        if (push2 && (!push || !o_free2))
            $error("qv_lsq2: a second dispatch without the first, or without room for two");
        if (c0 && (!ev_q[0] || i_eng0_wb.tag != tag_q[ep0_i]))
            $error("qv_lsq2: engine 0 completed an op it does not hold");
        if (c1 && (!ev_q[1] || i_eng1_wb.tag != tag_q[ep1_i]))
            $error("qv_lsq2: engine 1 completed an op it does not hold");
        if (t1 && !e1_s0 && !t0)
            $error("qv_lsq2: slot 1 taken without slot 0");
        if (t0 && t1 && e1_s0)
            $error("qv_lsq2: both engines took slot 0");
        if ((t0 && (!i_eng0_avail || !o_eng0_req.valid)) || (t1 && (!i_eng1_avail || !o_eng1_req.valid)))
            $error("qv_lsq2: an engine took an op it was not offered");
        if (ev_q[0] && ev_q[1] && ep_q[0] == ep_q[1])
            $error("qv_lsq2: both engines hold one entry");
        if (pop && !done_q[head_i])
            $error("qv_lsq2: an op retires before it is done");
        if (pop2 && !done_q[h2_i])
            $error("qv_lsq2: a second op retires before it is done");
        if (pop3 && !done_q[h3_i])
            $error("qv_lsq2: a third op retires before it is done");
        if (i_kill && (push || i_bar_alloc))
            $error("qv_lsq2: a dispatch in a kill cycle");
        for (int i = 0; i < DEPTH; i++)
            if ((IW + 1)'(i) >= keep && (IW + 1)'(i) < count && !i_kill_vec[tag_q[IW'(head_i + IW'(i))]])
                $error("qv_lsq2: an op survives a kill behind a killed one");
    end
`endif
endmodule: qv_lsq2
