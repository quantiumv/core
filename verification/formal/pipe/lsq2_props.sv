// SPDX-License-Identifier: MIT

/*
 * lsq2_props -- SymbiYosys properties for design/pipe/qv_lsq2.sv (W3c): the load/store queue for two memory engines,
 * on its own, between a model of issue and the ROB (as lsq_props') and two model engines.
 *
 * Issue allocates up to two uops a cycle, the way the core's pair rules allow: one or two memory ops (two only with
 * room for two in the queue; the first on i_req, the second on i_req2), a memory op and another uop in either order
 * (a memory op in slot 1 alone goes on i_req), or one other uop; a barrier dispatches alone. Commit retires the head,
 * and the entry behind it with it, once complete (a memory op when its engine has written it back, another uop when
 * the environment says so). A recovery at execute names a live uop that is not a memory op as the branch and kills
 * everything younger (never in a flush cycle; nothing is dispatched in its cycle, and the entry behind the branch does
 * not retire in it); a flush empties everything.
 *
 * Each model engine is qv_lsu as the queue sees it: it takes what it is offered whenever it can take one (idle, or
 * in a completion cycle when it hands off), holds the op at least a cycle, then writes it back (a free result it holds
 * until its next completion) or, when the op is killed (or flushed), drops it and may drain a while, taking nothing.
 * Its plain flag and dword (3 bits of it) are free; the results carry a free posted flag, dword and two data bits
 * (the request's other fields are 0: the queue only stores and forwards them).
 *
 * Properties:
 *   - the engines take the memory ops in program order: whichever takes slot 0 gets the oldest one not taken yet
 *     (not killed), and engine 1 taking slot 1 gets the one after it while engine 0 takes slot 0;
 *   - what the queue records each engine holds is what the engine holds;
 *   - an engine's op goes early only with no unretired barrier older than it, not killed, and, when the other engine
 *     holds an older op, only if that one is plain and on another dword; an engine that holds nothing is never early;
 *   - an engine's match is exactly "a done store, posted, not retired, older than this engine's op, on its dword";
 *   - o_older0 says which engine's op is older when both hold one;
 *   - a memory op that retires (first or second) retires its queue entry, and commit reads the result its engine
 *     wrote; the queue never holds more than DEPTH ops.
 * Bounded model checking (bmc; d4_bmc at DEPTH 4) with covers.
 */
module lsq2_props (
    input logic                             clk,
    input logic                             rst,
    input logic                             flush,
    // issue: what each slot holds (0 nothing, 1 a memory op, 2 another uop, 3 a barrier; slot 1 ignores 3)
    input logic [1:0]                       k0, k1,
    // commit
    input logic                             want_pop, want_pop2,
    input logic                             other_done0, other_done1,   // the head / the entry behind it, not memory ops
    input logic                             want_kill,
    input logic [1:0]                       kill_k,
    // the engines
    input logic [1:0]                       fin, hand, drain, undrain,
    input logic [1:0]                       plain,
    input logic [2:0]                       addr0, addr1,
    input logic [1:0]                       rposted,
    input logic [2:0]                       raddr0, raddr1,
    input logic [1:0]                       rdat0, rdat1
);
    if (qv_pkg::QV_ROB_DEPTH != 8) begin : g_rob_pin
        $error("%m: built with qv_pkg::QV_ROB_DEPTH %0d: pin -D QV_ROB_MAX=8", qv_pkg::QV_ROB_DEPTH);
    end
    import qv_pkg::*;

    localparam int ROB = 4;                     // entries alive at most: tags [head, tail), tag[1:0] unique among them
`ifdef LSQ2_D4
    localparam int QD  = 4;
`else
    localparam int QD  = 2;
`endif
    localparam int TW  = QV_ROB_TAG_W;

    // ---------------- the ROB model ----------------
    logic [TW-1:0] head_t, tail_t;
    wire  [TW-1:0] count = tail_t - head_t;
    logic          is_mem [ROB], done [ROB], is_bar [ROB], taken [ROB];
    lsu_res_t      r_res  [ROB];
    wire  [1:0]    hi = head_t[1:0], h1i = head_t[1:0] + 2'd1, ti = tail_t[1:0], t1i = tail_t[1:0] + 2'd1;

    function automatic logic alive(input logic [TW-1:0] t);
        return (t - head_t) < count;
    endfunction
    function automatic logic older(input logic [TW-1:0] t, input logic [TW-1:0] u);
        return (t - head_t) < (u - head_t);
    endfunction

    logic lsq_free, lsq_free2;
    wire  [TW-1:0] kill_tag = head_t + TW'(kill_k);
    wire  kill = !rst && !flush && want_kill && (TW'(kill_k) < count) && !is_mem[kill_tag[1:0]];
    logic [(1<<TW)-1:0] kv;
    always_comb
        for (int g = 0; g < (1 << TW); g++)
            kv[g] = kill && alive(TW'(g)) && older(kill_tag, TW'(g));

    // dispatch
    wire m0 = (k0 == 2'd1), m1 = (k1 == 2'd1);
    wire a0 = !rst && !flush && !kill && (k0 != 2'd0) && (count < TW'(ROB));
    wire a1 = a0 && (k0 != 2'd3) && (k1 == 2'd1 || k1 == 2'd2) && (count < TW'(ROB - 1));
    wire d0 = a0 && (!m0 || lsq_free);
    wire d1 = d0 && a1 && (!m1 || (m0 ? lsq_free2 : lsq_free));
    wire dm0 = d0 && m0, dm1 = d1 && m1;
    fu_req_t req, req2;
    always_comb begin
        req = '0; req2 = '0;
        if (dm0) begin
            req.valid = 1'b1; req.tag = tail_t;
            if (dm1) begin req2.valid = 1'b1; req2.tag = tail_t + 1'b1; end
        end else if (dm1) begin
            req.valid = 1'b1; req.tag = tail_t + 1'b1;
        end
    end

    // commit (the entry behind a branch being killed does not retire with it)
    wire head_complete = is_mem[hi] ? done[hi] : other_done0;
    wire sec_complete  = is_mem[h1i] ? done[h1i] : other_done1;
    wire pop  = !rst && !flush && want_pop && (count != '0) && head_complete;
    wire pop2 = pop && want_pop2 && (count > TW'(1)) && sec_complete && !kv[head_t + 1'b1];

    // ---------------- the two model engines ----------------
    // (per engine as separate signals: no unpacked arrays of combinational logic in this module)
    logic [1:0]    h, dr;                        // holds an op / drains (a dropped access on the bus)
    logic [TW-1:0] et0, et1;                     // the op it holds
    lsu_res_t      eres0, eres1;                 // the result of its last completion (qv_lsu's o_res)
    fu_req_t       oreq0, oreq1;
    logic          early0, early1, match0, match1;
    wire  [31:3]   ea0 = {26'b0, addr0}, ea1 = {26'b0, addr1};
    lsu_res_t      rin0, rin1;
    always_comb begin
        rin0 = '0; rin0.posted = rposted[0]; rin0.mem_addr = {32'b0, 26'b0, raddr0, 3'b0}; rin0.mem_rdata = {62'b0, rdat0};
        rin1 = '0; rin1.posted = rposted[1]; rin1.mem_addr = {32'b0, 26'b0, raddr1, 3'b0}; rin1.mem_rdata = {62'b0, rdat1};
    end
    wire wbv0   = !rst && !flush && h[0] && fin[0] && !kv[et0];
    wire wbv1   = !rst && !flush && h[1] && fin[1] && !kv[et1];
    wire avail0 = !rst && !flush && !dr[0] && (!h[0] || (wbv0 && hand[0]));
    wire avail1 = !rst && !flush && !dr[1] && (!h[1] || (wbv1 && hand[1]));
    wire take0  = avail0 && oreq0.valid;
    wire take1  = avail1 && oreq1.valid;
    wb_t wb0, wb1;
    always_comb begin
        wb0 = '0; wb0.valid = wbv0; wb0.tag = et0;
        wb1 = '0; wb1.valid = wbv1; wb1.tag = et1;
    end
    logic older0;
    lsu_res_t head_res, head1_res;
    logic xl_req, xl_wr, xl0, xl1;
    logic [63:0] xl_va;
    logic [43:0] ppn0, ppn1;

    qv_lsq2 #(.DEPTH(QD)) dut (
        .clk(clk), .rst(rst), .i_flush(flush), .i_kill(kill), .i_kill_tag(kill_tag), .i_kill_vec(kv),
        .i_req(req), .o_free(lsq_free), .i_req2(req2), .o_free2(lsq_free2),
        .o_eng0_req(oreq0), .o_eng1_req(oreq1), .i_eng0_avail(avail0), .i_eng1_avail(avail1),
        .i_eng0_take(take0), .i_eng1_take(take1), .i_eng0_wb(wb0), .i_eng1_wb(wb1),
        .i_eng0_res(eres0), .i_eng1_res(eres1), .i_eng0_plain(plain[0]), .i_eng1_plain(plain[1]),
        .i_eng0_addr(ea0), .i_eng1_addr(ea1),
        .o_eng0_early(early0), .o_eng1_early(early1), .o_eng0_match(match0), .o_eng1_match(match1),
        .o_eng0_xl(xl0), .o_eng0_ppn(ppn0), .o_eng1_xl(xl1), .o_eng1_ppn(ppn1), .o_older0(older0),
        .i_pop(pop), .i_pop_tag(head_t), .o_head_res(head_res),
        .i_pop2(pop2), .i_pop2_tag(head_t + 1'b1), .o_head1_res(head1_res),
        .i_bar_alloc(d0 && (k0 == 2'd3)), .i_bar_tag(tail_t),
        .o_xl_req(xl_req), .o_xl_va(xl_va), .o_xl_wr(xl_wr)
    );

    always @(posedge clk) begin
        if (rst) begin
            h <= '0; dr <= '0;
        end else if (flush) begin
            dr <= dr | (h & drain);
            h  <= '0;
        end else begin
            if (h[0] && kv[et0]) begin h[0] <= 1'b0; dr[0] <= drain[0]; end
            if (h[1] && kv[et1]) begin h[1] <= 1'b0; dr[1] <= drain[1]; end
            if (wbv0) begin h[0] <= 1'b0; eres0 <= rin0; end
            if (wbv1) begin h[1] <= 1'b0; eres1 <= rin1; end
            if (take0) begin h[0] <= 1'b1; et0 <= oreq0.tag; end
            if (take1) begin h[1] <= 1'b1; et1 <= oreq1.tag; end
            if (dr[0] && undrain[0]) dr[0] <= 1'b0;
            if (dr[1] && undrain[1]) dr[1] <= 1'b0;
        end
        if (rst || flush) begin
            head_t <= tail_t;
            for (int i = 0; i < ROB; i++) begin is_mem[i] <= 1'b0; done[i] <= 1'b0; is_bar[i] <= 1'b0; taken[i] <= 1'b0; end
            if (rst) begin head_t <= '0; tail_t <= '0; end
        end else begin
            if (d0) begin
                is_mem[ti] <= m0; is_bar[ti] <= (k0 == 2'd3); done[ti] <= 1'b0; taken[ti] <= 1'b0;
                tail_t <= tail_t + 1'b1;
            end
            if (d1) begin
                is_mem[t1i] <= m1; is_bar[t1i] <= 1'b0; done[t1i] <= 1'b0; taken[t1i] <= 1'b0;
                tail_t <= tail_t + 2'd2;
            end
            if (take0) taken[oreq0.tag[1:0]] <= 1'b1;
            if (take1) taken[oreq1.tag[1:0]] <= 1'b1;
            if (wbv0) begin done[et0[1:0]] <= 1'b1; r_res[et0[1:0]] <= rin0; end
            if (wbv1) begin done[et1[1:0]] <= 1'b1; r_res[et1[1:0]] <= rin1; end
            if (pop) begin head_t <= head_t + (pop2 ? 2'd2 : 2'd1); is_bar[hi] <= 1'b0; if (pop2) is_bar[h1i] <= 1'b0; end
            if (kill) begin
                tail_t <= kill_tag + 1'b1;
                for (int k = 0; k < ROB; k++) begin
                    logic [TW-1:0] t;
                    t = head_t + TW'(k);
                    if (kv[t]) begin is_mem[t[1:0]] <= 1'b0; done[t[1:0]] <= 1'b0; is_bar[t[1:0]] <= 1'b0; end
                end
            end
        end
    end

    // the oldest and next memory ops not taken yet (and not being killed), among the live entries and this cycle's
    // dispatches
    logic          u0v, u1v;
    logic [TW-1:0] u0, u1;
    always_comb begin
        u0v = 1'b0; u1v = 1'b0; u0 = '0; u1 = '0;
        for (int k = 0; k < ROB + 2; k++) begin
            logic [TW-1:0] t;
            logic          c;
            t = head_t + TW'(k);
            c = (TW'(k) < count) ? (is_mem[t[1:0]] && !taken[t[1:0]] && !kv[t])
              : (TW'(k) == count) ? dm0 : (TW'(k) == count + 1'b1) ? dm1 : 1'b0;
            if (c && u0v && !u1v) begin u1v = 1'b1; u1 = t; end
            if (c && !u0v) begin u0v = 1'b1; u0 = t; end
        end
    end

    // per engine: an unretired barrier older than its op; a done posted store older than it on its dword
    logic [1:0] bar_older, post_older;
    always_comb begin
        bar_older = '0; post_older = '0;
        for (int k = 0; k < ROB; k++) begin
            logic [TW-1:0] t;
            logic          a, pst;
            t   = head_t + TW'(k);
            a   = alive(t);
            pst = done[t[1:0]] && r_res[t[1:0]].posted;
            if (a && older(t, et0) && is_bar[t[1:0]]) bar_older[0] = 1'b1;
            if (a && older(t, et1) && is_bar[t[1:0]]) bar_older[1] = 1'b1;
            if (a && older(t, et0) && pst && r_res[t[1:0]].mem_addr[31:3] == ea0) post_older[0] = 1'b1;
            if (a && older(t, et1) && pst && r_res[t[1:0]].mem_addr[31:3] == ea1) post_older[1] = 1'b1;
        end
    end

    reg init = 1'b1;
    always @(posedge clk) init <= 1'b0;
    wire e1s0 = avail1 && !avail0;
    wire ev0 = dut.ev_q[0], ev1 = dut.ev_q[1];

    always @(*) if (init) assume (rst);

    always @(*) if (!init && !rst) begin
        // program order
        if (take0) assert (u0v && oreq0.tag == u0);
        if (take1 && e1s0) assert (u0v && oreq1.tag == u0 && !take0);
        if (take1 && !e1s0) assert (take0 && u1v && oreq1.tag == u1);
        // the queue's record of the engines
        assert (ev0 == h[0] && ev1 == h[1]);
        if (h[0]) assert (alive(et0) && is_mem[et0[1:0]]);
        if (h[1]) assert (alive(et1) && is_mem[et1[1:0]]);
        // early
        if (early0) assert (h[0] && !bar_older[0] && !kv[et0]
                            && (!(h[1] && older(et1, et0)) || (plain[1] && ea1 != ea0)));
        if (early1) assert (h[1] && !bar_older[1] && !kv[et1]
                            && (!(h[0] && older(et0, et1)) || (plain[0] && ea0 != ea1)));
        // the age-filtered match
        if (h[0]) assert (match0 == post_older[0]);
        if (h[1]) assert (match1 == post_older[1]);
        if (h[0] && h[1]) assert (et0 != et1 && older0 == older(et0, et1));
        // retirement and the results commit reads
        assert (dut.pop == (pop && is_mem[hi]));
        assert (dut.pop2 == (pop2 && is_mem[h1i]));
        if (pop && is_mem[hi]) assert (done[hi] && head_res == r_res[hi]);
        if (pop2 && is_mem[h1i]) assert (done[h1i] && (is_mem[hi] ? head1_res : head_res) == r_res[h1i]);
        assert (dut.count <= QD);
    end

    always @(*) if (!init && !rst) begin
        cover (h[0] && h[1]);
        cover (dm0 && dm1);
        cover (take1 && e1s0);
        cover (take0 && take1);
        cover (early1 && h[0] && older(et0, et1));
        cover (h[1] && match1);
        cover (pop2 && is_mem[hi] && is_mem[h1i]);
        cover (kill && h[0] && h[1]);
        cover (take0 && wbv0);
    end
endmodule
