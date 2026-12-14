// SPDX-License-Identifier: MIT

/*
 * qv_lsq2_tb -- design/pipe/qv_lsq2.sv (the queue for two memory engines, W3c) against two model engines, a model ROB
 * and a model commit.
 *
 * The ROB model holds memory ops and barrier uops in age order with consecutive tags (a kill takes a random suffix and
 * its tags come back, as the ROB's tail does); one or two memory ops are dispatched a cycle, and barriers now and then.
 * Each engine takes one op when it can (idle, or in the cycle it completes: the handoff), completes it after 0 to 3
 * cycles (o_wb for one cycle, o_res registered at that edge), and drops a killed or flushed op, or drains it for a few
 * cycles with no writeback. Each op's address names its dword (from a small set, so dwords collide), whether it is a
 * plain RAM access (what qv_lsu's o_pa_plain says of it), and whether it is a posted store. Commit retires the oldest
 * ROB entry once a memory op has been done for a cycle (a barrier at any time), sometimes two.
 *
 * Checked every cycle, against the model: the engines take the ops in program order (both in one cycle: engine 0 the
 * older), and engine 1 the oldest when engine 0 cannot take; no killed op is offered; o_free/o_free2 are room for one
 * and for two; each engine's o_early is "no older barrier unretired, and the other engine's older op, if any, plain
 * on another dword"; each engine's o_match is "a done posted store older than its op on its dword" (a younger one never
 * counts); every retirement reads its own op's result, also two at once and in the cycle after a completion; with
 * PRE_XL a pre-translated op is taken with its own page.
 * OPW: a third of the memory ops are dispatched with their address operand still owed by a producer (a tag half the
 * tag space ahead, so it is no memory op's), which writes back on the ALU bus a few cycles later; an op is never taken
 * before its operand exists (it may be in the very cycle the bus carries it), and a younger ready one never passes it.
 */
module qv_lsq2_tb #(
    parameter int DEPTH  = 4,
    parameter bit PRE_XL = 1'b0,
    parameter bit XL_FWD = 1'b0,
    parameter int CYCLES = 20000,
    parameter bit OPW    = 1'b0
);
    import qv_pkg::*;

    int   pass_count = 0;
    int   fail_count = 0;
    logic quiet_on_pass = 1'b1;
    `include "check_lib.sv"

    logic clk = 1'b0;
    always #5 clk = ~clk;
    logic rst = 1'b1;
    logic flush = 1'b0;

    fu_req_t                 req = '0, req2 = '0;
    logic                    free, free2;
    rs_opnd_t                opa = '0, opa2 = '0, opb_r;
    wb_t                     wbus = '0;                // (OPW) the producers' writebacks
    always_comb begin opb_r = '0; opb_r.rdy = 1'b1; end
    // (Icarus cannot select a field of an element of an array of structs: one struct per engine, and plain arrays of
    // the fields the checks read)
    fu_req_t                 er0, er1;
    wb_t                     ewb0, ewb1;
    lsu_res_t                eres0, eres1;
    logic [43:0]             eppn0, eppn1;
    logic                    er_valid [2];
    logic [QV_ROB_TAG_W-1:0] er_tag [2];
    logic                    avail [2];
    logic                    take [2];
    logic                    ewb_valid [2];
    logic [QV_ROB_TAG_W-1:0] ewb_tag [2];
    logic                    eplain [2];
    logic [31:3]             eaddr [2];
    logic                    early [2], match [2], exl [2];
    logic                    e_busy [2], e_drain [2];
    logic [QV_ROB_TAG_W-1:0] e_tag [2];
    logic [63:0]             e_a [2];
    logic                    older0;
    logic                    pop = 1'b0, pop2 = 1'b0;
    logic [QV_ROB_TAG_W-1:0] pop_tag = '0, pop2_tag = '0;
    lsu_res_t                head_res, head1_res;
    logic                    pop3 = 1'b0;               // W3e: a third retirement
    logic [QV_ROB_TAG_W-1:0] pop3_tag = '0;
    lsu_res_t                head2_res;
    logic                    bar_alloc = 1'b0;
    logic [QV_ROB_TAG_W-1:0] bar_tag = '0;
    logic                    kill = 1'b0;
    logic [QV_ROB_TAG_W-1:0] kill_tag = '0;
    logic [(1<<QV_ROB_TAG_W)-1:0] kill_vec = '0;
    logic                    xl_req, xl_wr, xl_free = 1'b1, xl_miss = 1'b0;
    logic [63:0]             xl_va;
    function automatic logic [43:0] page_of(input logic [63:0] va); return va[55:12] ^ 44'h0AB_CDEF_0123; endfunction

    // (Icarus leaves an output port connected to an element of an unpacked array unconnected: the ports drive scalars,
    // copied into the arrays here)
    logic                    avail0, avail1, take0, take1, plain0, plain1, busy0, busy1, drain0, drain1;
    logic                    early0, early1, match0, match1, exl0, exl1;
    logic [31:3]             addr0, addr1;
    logic [QV_ROB_TAG_W-1:0] tag0, tag1;
    logic [63:0]             a0, a1;
    always_comb begin
        er_valid[0]  = er0.valid;   er_valid[1]  = er1.valid;
        er_tag[0]    = er0.tag;     er_tag[1]    = er1.tag;
        ewb_valid[0] = ewb0.valid;  ewb_valid[1] = ewb1.valid;
        ewb_tag[0]   = ewb0.tag;    ewb_tag[1]   = ewb1.tag;
        avail[0] = avail0;  avail[1] = avail1;   take[0]  = take0;   take[1]  = take1;
        eplain[0] = plain0; eplain[1] = plain1;  eaddr[0] = addr0;   eaddr[1] = addr1;
        e_busy[0] = busy0;  e_busy[1] = busy1;   e_drain[0] = drain0; e_drain[1] = drain1;
        e_tag[0]  = tag0;   e_tag[1]  = tag1;    e_a[0]   = a0;      e_a[1]   = a1;
        early[0]  = early0; early[1]  = early1;  match[0] = match0;  match[1] = match1;
        exl[0]    = exl0;   exl[1]    = exl1;
    end
    qv_lsq2 #(.DEPTH(DEPTH), .PRE_XL(PRE_XL), .XL_FWD(XL_FWD), .OPW(OPW)) dut (
        .clk(clk), .rst(rst), .i_flush(flush), .i_kill(kill), .i_kill_tag(kill_tag), .i_kill_vec(kill_vec),
        .i_req(req), .o_free(free), .i_req2(req2), .o_free2(free2),
        .i_opa(opa), .i_opb(opb_r), .i_opa2(opa2), .i_opb2(opb_r), .i_wb(wbus),
        .o_eng0_req(er0), .o_eng1_req(er1),
        .i_eng0_avail(avail0), .i_eng1_avail(avail1), .i_eng0_take(take0), .i_eng1_take(take1),
        .i_eng0_wb(ewb0), .i_eng1_wb(ewb1), .i_eng0_res(eres0), .i_eng1_res(eres1),
        .i_eng0_plain(plain0), .i_eng1_plain(plain1), .i_eng0_addr(addr0), .i_eng1_addr(addr1),
        .o_eng0_early(early0), .o_eng1_early(early1), .o_eng0_match(match0), .o_eng1_match(match1),
        .o_eng0_xl(exl0), .o_eng0_ppn(eppn0), .o_eng1_xl(exl1), .o_eng1_ppn(eppn1), .o_older0(older0),
        .i_pop(pop), .i_pop_tag(pop_tag), .o_head_res(head_res),
        .i_pop2(pop2), .i_pop2_tag(pop2_tag), .o_head1_res(head1_res),
        .i_pop3(pop3), .i_pop3_tag(pop3_tag), .o_head2_res(head2_res),
        .i_bar_alloc(bar_alloc), .i_bar_tag(bar_tag),
        .o_xl_req(xl_req), .o_xl_va(xl_va), .o_xl_wr(xl_wr), .i_xl_free(xl_free), .i_xl_active(1'b1),
        .i_xl_done(xl_req && !xl_miss), .i_xl_pf(1'b0), .i_xl_af(1'b0), .i_xl_ppn(page_of(xl_va))
    );

    // ---------------- an op's address says what it is ----------------
    //   a[63] a posted store   a[62] a plain RAM access (o_pa_plain)   a[5:3] its dword (8 dwords: they collide)
    function automatic lsu_res_t res_of(input logic [QV_ROB_TAG_W-1:0] t, input logic [63:0] a);
        lsu_res_t r;
        r = '0;
        r.tval     = {a[59:0], 4'(t)};
        r.mem_addr = {32'b0, 26'b0, a[5:3], 3'b000};
        r.posted   = a[63];
        return r;
    endfunction
    function automatic logic [63:0] exp_tval(input logic [QV_ROB_TAG_W-1:0] t, input logic [63:0] a);
        lsu_res_t r; r = res_of(t, a); return r.tval;
    endfunction

    // ---------------- the model engines ----------------
    qv_lsq2_tb_eng eng0 (.clk(clk), .rst(rst), .flush(flush), .kill_vec(kill_vec), .req(er0),
        .avail(avail0), .take(take0), .wb(ewb0), .res(eres0), .plain(plain0), .addr(addr0),
        .busy(busy0), .drain(drain0), .tag(tag0), .a(a0));
    qv_lsq2_tb_eng eng1 (.clk(clk), .rst(rst), .flush(flush), .kill_vec(kill_vec), .req(er1),
        .avail(avail1), .take(take1), .wb(ewb1), .res(eres1), .plain(plain1), .addr(addr1),
        .busy(busy1), .drain(drain1), .tag(tag1), .a(a1));

    // ---------------- the ROB model ----------------
    // oldest first: memory op (else a barrier), tag, address, done (the cycle; -1 not yet), taken, barred by (a tag)
    logic                    r_mem [$];
    logic [QV_ROB_TAG_W-1:0] r_tag [$];
    logic [63:0]             r_a [$];
    int                      r_done [$];
    logic                    r_taken [$];
    logic                    r_barred [$];
    logic [QV_ROB_TAG_W-1:0] r_bar_tag [$];
    logic                    r_rdy [$];              // (OPW) the address operand exists
    logic [QV_ROB_TAG_W-1:0] r_ptag [$];             // ... else its producer's tag
    // (OPW) the producers still to write back: tag and value
    logic [QV_ROB_TAG_W-1:0] p_tag [$];
    logic [63:0]             p_val [$];
    logic [QV_ROB_TAG_W-1:0] p_next = '0;
    logic [QV_ROB_TAG_W-1:0] next_tag = '0;
    int cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;
    function automatic logic [63:0] b(input logic x); return {63'b0, x}; endfunction

    function automatic int mem_count();
        int n = 0;
        for (int i = 0; i < r_mem.size(); i++) if (r_mem[i]) n++;
        return n;
    endfunction
    function automatic int idx_of(input logic [QV_ROB_TAG_W-1:0] t);
        for (int i = 0; i < r_tag.size(); i++) if (r_tag[i] == t) return i;
        return -1;
    endfunction
    // the youngest barrier allocated and not retired, as the queue tracks it: a kill that removes it hands it to the
    // branch (the entry before the first killed one), which is older than every op dispatched after
    logic                    m_lbar = 1'b0;
    logic [QV_ROB_TAG_W-1:0] m_lbar_tag = '0;

    function automatic logic [63:0] rnd_a();
        logic [63:0] a;
        a = {$urandom, $urandom};
        a[63] = ($urandom_range(0, 2) == 0);           // a posted store
        a[62] = ($urandom_range(0, 3) != 0);           // plain
        a[2:0] = 3'b000;
        return a;
    endfunction

    // the expected early and match of engine e (it holds the op at ROB index i)
    // (Icarus: an element of an array is copied before its bits are selected)
    function automatic logic exp_early(input int e, input int i);
        int o, j;
        logic ok;
        logic [63:0] ao, ai;
        if (r_barred[i] && idx_of(r_bar_tag[i]) >= 0) return 1'b0;
        ok = 1'b1;
        o = 1 - e;
        if (e_busy[o]) begin
            j = idx_of(e_tag[o]);
            ao = e_a[o];
            ai = r_a[i];
            if (j >= 0 && j < i) ok = ao[62] && (ao[5:3] != ai[5:3]);
        end
        return ok;
    endfunction
    function automatic logic exp_match(input int i);
        logic [63:0] ak, ai;
        ai = r_a[i];
        for (int k = 0; k < i; k++) begin
            ak = r_a[k];
            if (r_mem[k] && r_done[k] >= 0 && ak[63] && ak[5:3] == ai[5:3]) return 1'b1;
        end
        return 1'b0;
    endfunction

    int n_triples = 0;
    int n_take2 = 0, n_e1first = 0, n_pops = 0, n_pairs = 0, n_kill = 0, n_flush = 0, n_xblock = 0, n_mhit = 0;
    int n_xl = 0, n_push2 = 0, n_wait = 0;
    // liveness: how long the oldest op not taken yet has had its operand (it must be taken within a few cycles: the
    // engines hold an op for at most 3 cycles, or drain one for 3)
    int                      stuck = 0;
    logic [QV_ROB_TAG_W-1:0] stuck_tag = '0;

    initial begin
        int kidx, nmem, pushed;
        repeat (3) @(posedge clk);
        #1 rst = 1'b0;
        for (int k = 0; k < CYCLES; k++) begin
            // the last 400 cycles dispatch nothing, kill nothing and flush nothing: everything must then retire (an
            // op whose operand missed its producer's writeback would wait for ever)
            logic draining;
            draining = (k >= CYCLES - 400);
            req = '0; req2 = '0; pop = 1'b0; pop2 = 1'b0; pop3 = 1'b0; flush = 1'b0; kill = 1'b0; kill_vec = '0; bar_alloc = 1'b0;
            xl_free = ($urandom_range(0, 3) != 0); xl_miss = ($urandom_range(0, 3) == 0);
            // a kill of the youngest ROB entries (memory ops and barriers), from a random one on
            kidx = -1;
            if (!draining && r_tag.size() > 1 && $urandom_range(0, 49) == 0) begin
                kidx = $urandom_range(1, r_tag.size() - 1);        // the branch, r_tag[kidx - 1], is in the ROB
                kill = 1'b1;
                kill_tag = r_tag[kidx] - 1'b1;
                for (int i = kidx; i < r_tag.size(); i++) kill_vec[r_tag[i]] = 1'b1;
            end
            // dispatch: a barrier now and then, else one or two memory ops (the ROB holds at most 7 entries: the live
            // tags must span less than half the tag space)
            pushed = 0;
            if (draining) begin
            end else if (!kill && r_tag.size() < 6 && $urandom_range(0, 11) == 0) begin
                bar_alloc = 1'b1; bar_tag = next_tag;
                pushed = -1;
            end else if (!kill && free && r_tag.size() < 6 && $urandom_range(0, 2) != 0) begin
                req.valid = 1'b1; req.tag = next_tag; req.op = 5'b00011; req.a = rnd_a(); pushed = 1;
                opa = '0; opa.rdy = 1'b1; opa.value = req.a;
                if (OPW && $urandom_range(0, 2) == 0) begin
                    opa.rdy = 1'b0; opa.tag = req.tag + QV_ROB_TAG_W'(1 << (QV_ROB_TAG_W - 1));
                    p_tag.push_back(opa.tag); p_val.push_back(req.a); n_wait++;     // (it may write back at once)
                end
                if (free2 && r_tag.size() < 5 && $urandom_range(0, 1)) begin
                    req2.valid = 1'b1; req2.tag = next_tag + 1'b1; req2.op = 5'b00011; req2.a = rnd_a(); pushed = 2;
                    opa2 = '0; opa2.rdy = 1'b1; opa2.value = req2.a;
                    if (OPW && $urandom_range(0, 2) == 0) begin
                        opa2.rdy = 1'b0; opa2.tag = req2.tag + QV_ROB_TAG_W'(1 << (QV_ROB_TAG_W - 1));
                        p_tag.push_back(opa2.tag); p_val.push_back(req2.a);
                    end
                end
            end
            // retirement: the oldest ROB entry, maybe the one behind it as well
            if (r_tag.size() > 0 && (!r_mem[0] || (r_done[0] >= 0 && cyc > r_done[0])) && $urandom_range(0, 2) != 0) begin
                pop = 1'b1; pop_tag = r_tag[0];
                // (a barrier never retires second: commit pairs nothing serializing, no FENCE, behind the head)
                if (r_tag.size() > 1 && r_mem[1] && r_done[1] >= 0 && cyc > r_done[1] && $urandom_range(0, 1))
                    begin pop2 = 1'b1; pop2_tag = r_tag[1]; end
                // (W3e) and the one behind that, a memory op too
                if (pop2 && r_tag.size() > 2 && r_mem[2] && r_done[2] >= 0 && cyc > r_done[2] && $urandom_range(0, 1))
                    begin pop3 = 1'b1; pop3_tag = r_tag[2]; end
                // (W3e) or a third that is no memory op
                if (pop2 && r_tag.size() > 2 && !r_mem[2] && $urandom_range(0, 1))
                    begin pop3 = 1'b1; pop3_tag = r_tag[2]; end
            end
            if (kill && pop2 && kidx <= 1) pop2 = 1'b0;
            if (!pop2 || (kill && kidx <= 2)) pop3 = 1'b0;
            if (!kill && !draining && $urandom_range(0, 299) == 0) flush = 1'b1;
            wbus = '0;
            if (p_tag.size() > 0 && $urandom_range(0, 2) == 0) begin
                int k;
                k = $urandom_range(0, p_tag.size() - 1);
                wbus.valid = 1'b1; wbus.tag = p_tag[k]; wbus.value = p_val[k];
            end
            #1;
            if ($test$plusargs("TRACE"))
                $display("t=%0t push=%0d/%0d (%0d,%0d) take=%0d,%0d (%0d,%0d) wb=%0d,%0d pop=%0d,%0d (%0d,%0d) kill=%0d flush=%0d | h=%0d s=%0d t=%0d ev=%0d%0d ep=%0d,%0d free=%0d,%0d | model mem=%0d rob=%0d",
                         $time, req.valid, req2.valid, req.tag, req2.tag, take0, take1, er_tag[0], er_tag[1],
                         ewb_valid[0], ewb_valid[1], pop, pop2, pop_tag, pop2_tag, kill, flush,
                         dut.head_q, dut.send_q, dut.tail_q, dut.ev_q[0], dut.ev_q[1], dut.ep_q[0], dut.ep_q[1],
                         free, free2, mem_count(), r_tag.size());
            if ($test$plusargs("TRACE")) begin
                string m;
                m = "  rob:";
                for (int i = 0; i < r_tag.size(); i++) m = {m, $sformatf(" %0d%s%s", r_tag[i], r_mem[i] ? "" : "B", r_taken[i] ? "t" : "")};
                $display("%s", m);
            end
            // ---- the checks of this cycle ----
            nmem = mem_count();
            check("o_free: room for one", b(free), b(nmem < DEPTH));
            check("o_free2: room for two", b(free2), b(nmem <= DEPTH - 2));
            for (int e = 0; e < 2; e++)
                if (er_valid[e] && kill_vec[er_tag[e]]) check("a killed op is never offered", 64'd1, 64'd0);
            if (!flush) begin
                // what is taken: the oldest untaken memory ops, in order; both: engine 0 the older
                int first, second;
                first = -1; second = -1;
                for (int i = 0; i < r_tag.size(); i++)
                    if (r_mem[i] && !r_taken[i] && !kill_vec[r_tag[i]]) begin
                        if (first < 0) first = i; else if (second < 0) second = i;
                    end
                if (first >= 0 && r_rdy[first] && !(take[0] && er_tag[0] == r_tag[first])
                    && !(take[1] && er_tag[1] == r_tag[first])) begin
                    if (stuck > 0 && stuck_tag == r_tag[first]) stuck++; else begin stuck = 1; stuck_tag = r_tag[first]; end
                    if (stuck == 20) check("liveness: the oldest op waits with its operand", 64'(r_tag[first]), 64'hFFFF);
                end else stuck = 0;
                // (the ops being pushed this cycle come after the ROB's)
                if (take[0] && take[1]) begin
                    n_take2++;
                    if (first >= 0) check("two takes: engine 0 the oldest", 64'(er_tag[0]), 64'(r_tag[first]));
                    else check("two takes: engine 0 issue's first", 64'(er_tag[0]), 64'(next_tag));
                    if (second >= 0) check("two takes: engine 1 the next", 64'(er_tag[1]), 64'(r_tag[second]));
                    else if (first >= 0) check("two takes: engine 1 issue's first", 64'(er_tag[1]), 64'(next_tag));
                    else check("two takes: engine 1 issue's second", 64'(er_tag[1]), 64'(QV_ROB_TAG_W'(next_tag + 1'b1)));
                end else begin
                    for (int e = 0; e < 2; e++)
                        if (take[e]) begin
                            if (e == 1) n_e1first++;
                            if (first >= 0) check("one take: the oldest", 64'(er_tag[e]), 64'(r_tag[first]));
                            else check("one take: issue's first", 64'(er_tag[e]), 64'(next_tag));
                        end
                end
                if (take[1] && !take[0] && avail[0]) check("engine 1 takes alone only when engine 0 cannot", 64'd1, 64'd0);
                for (int e = 0; e < 2; e++)
                    if (OPW && take[e]) begin
                        int i;
                        i = idx_of(er_tag[e]);
                        if (i >= 0 && !r_rdy[i] && !(wbus.valid && wbus.tag == r_ptag[i]))
                            check("OPW: an op is taken before its operand exists", 64'd1, 64'd0);
                        if (i < 0 && req.valid && er_tag[e] == req.tag && !opa.rdy)
                            check("OPW: issue's request is passed through before its operand exists", 64'd1, 64'd0);
                        if (i < 0 && req2.valid && er_tag[e] == req2.tag && !opa2.rdy)
                            check("OPW: issue's second request is passed through before its operand exists", 64'd1, 64'd0);
                    end
                // early and match of each engine that holds an op
                for (int e = 0; e < 2; e++)
                    if (e_busy[e] && !kill_vec[e_tag[e]]) begin
                        int i;
                        i = idx_of(e_tag[e]);
                        if (i >= 0) begin
                            if ($test$plusargs("TRACE") && early[e] != exp_early(e, i))
                                $display("  EARLY e=%0d tag=%0d i=%0d barred=%0d bar_tag=%0d bar_live=%0d | dut bar=%0d x_ok0=%0d x_ok1=%0d older0=%0d kill=%0d",
                                         e, e_tag[e], i, r_barred[i], r_bar_tag[i], idx_of(r_bar_tag[i]) >= 0,
                                         e == 0 ? dut.bar_q[dut.ep0_i] : dut.bar_q[dut.ep1_i], dut.x_ok0, dut.x_ok1,
                                         dut.older0, kill_vec[e_tag[e]]);
                            check($sformatf("engine %0d: o_early", e), b(early[e]), b(exp_early(e, i)));
                            check($sformatf("engine %0d: o_match", e), b(match[e]), b(exp_match(i)));
                            if (match[e]) n_mhit++;
                            if (!early[e] && exp_early(e, i) == 1'b0 && !r_barred[i]) n_xblock++;
                        end
                    end
                // a pre-translated op is taken with its own page
                if (PRE_XL && take0 && exl0) begin
                    n_xl++;
                    check("engine 0: a pre-translated op comes with its own page", 64'(eppn0), 64'(page_of(er0.a)));
                end
                if (PRE_XL && take1 && exl1) begin
                    n_xl++;
                    check("engine 1: a pre-translated op comes with its own page", 64'(eppn1), 64'(page_of(er1.a)));
                end
                // a retirement reads its own op's result
                if (pop && r_mem[0]) begin
                    check("a retirement reads its own op's result", head_res.tval, exp_tval(r_tag[0], r_a[0]));
                    n_pops++;
                    if (pop2 && r_mem[1]) begin
                        check("a second retirement reads its own", head1_res.tval, exp_tval(r_tag[1], r_a[1]));
                        n_pairs++;
                    end
                end else if (pop && pop2 && r_mem[1]) begin
                    check("a second retirement behind a barrier reads its own", head_res.tval, exp_tval(r_tag[1], r_a[1]));
                    n_pairs++;
                end
                // (W3e) the third: the queue entry after however many of the two older ones are memory ops
                if (pop && pop2 && pop3 && r_mem[2]) begin
                    check("a third retirement reads its own", r_mem[0] ? head2_res.tval : head1_res.tval,
                          exp_tval(r_tag[2], r_a[2]));
                    n_triples++;
                end
            end
            @(posedge clk);
            // ---- what that edge did, to the model ----
            if (flush) begin
                m_lbar = 1'b0;
                r_mem.delete(); r_tag.delete(); r_a.delete(); r_done.delete(); r_taken.delete();
                r_barred.delete(); r_bar_tag.delete(); r_rdy.delete(); r_ptag.delete();
                p_tag.delete(); p_val.delete();
                n_flush++;
            end else begin
                if (kill) begin
                    n_kill++;
                    if (m_lbar && kill_vec[m_lbar_tag] && !bar_alloc) begin
                        m_lbar_tag = kill_tag;
                        if ((pop && pop_tag == kill_tag) || (pop2 && pop2_tag == kill_tag)
                            || (pop3 && pop3_tag == kill_tag)) m_lbar = 1'b0;
                    end
                    next_tag = r_tag[kidx];
                    while (r_tag.size() > kidx) begin
                        void'(r_mem.pop_back()); void'(r_tag.pop_back()); void'(r_a.pop_back()); void'(r_done.pop_back());
                        void'(r_taken.pop_back()); void'(r_barred.pop_back()); void'(r_bar_tag.pop_back());
                        void'(r_rdy.pop_back()); void'(r_ptag.pop_back());
                    end
                    // (OPW) a killed op's producer is gone too (its tag comes back for a new op)
                    for (int k = p_tag.size() - 1; k >= 0; k--)
                        if (kill_vec[p_tag[k] - QV_ROB_TAG_W'(1 << (QV_ROB_TAG_W - 1))]) begin p_tag.delete(k); p_val.delete(k); end
                end
                // (OPW) the producer that wrote back; an op's operand exists from now on
                if (wbus.valid) begin
                    for (int i = 0; i < r_tag.size(); i++) if (!r_rdy[i] && r_ptag[i] == wbus.tag) r_rdy[i] = 1'b1;
                    for (int k = p_tag.size() - 1; k >= 0; k--) if (p_tag[k] == wbus.tag) begin p_tag.delete(k); p_val.delete(k); end
                end
                for (int e = 0; e < 2; e++) begin
                    if (ewb_valid[e]) begin
                        int i;
                        i = idx_of(ewb_tag[e]);
                        if (i >= 0) r_done[i] = cyc;
                    end
                end
                // (takes first: an op pushed and taken in one cycle is marked taken once it is in the model)
                begin
                    logic [QV_ROB_TAG_W-1:0] tk [$];
                    tk.delete();                    // (a block's variables are static here: it would keep old tags)
                    for (int e = 0; e < 2; e++) if (take[e]) tk.push_back(er_tag[e]);
                    if (pushed > 0) begin
                        logic barred;
                        barred = m_lbar && !(pop && pop_tag == m_lbar_tag) && !(pop2 && pop2_tag == m_lbar_tag)
                                 && !(pop3 && pop3_tag == m_lbar_tag);
                        r_mem.push_back(1'b1); r_tag.push_back(req.tag); r_a.push_back(req.a); r_done.push_back(-1);
                        r_taken.push_back(1'b0); r_barred.push_back(barred); r_bar_tag.push_back(m_lbar_tag);
                        r_rdy.push_back(opa.rdy || (wbus.valid && wbus.tag == opa.tag)); r_ptag.push_back(opa.tag);
                        if (pushed == 2) begin
                            n_push2++;
                            r_mem.push_back(1'b1); r_tag.push_back(req2.tag); r_a.push_back(req2.a); r_done.push_back(-1);
                            r_taken.push_back(1'b0); r_barred.push_back(barred); r_bar_tag.push_back(m_lbar_tag);
                            r_rdy.push_back(opa2.rdy || (wbus.valid && wbus.tag == opa2.tag)); r_ptag.push_back(opa2.tag);
                        end
                        next_tag = next_tag + QV_ROB_TAG_W'(pushed);
                    end else if (pushed < 0) begin
                        r_mem.push_back(1'b0); r_tag.push_back(bar_tag); r_a.push_back('0); r_done.push_back(-1);
                        r_taken.push_back(1'b0); r_barred.push_back(1'b0); r_bar_tag.push_back('0);
                        r_rdy.push_back(1'b1); r_ptag.push_back('0);
                        next_tag = next_tag + 1'b1;
                    end
                    foreach (tk[j]) begin
                        int i;
                        i = idx_of(tk[j]);
                        if (i >= 0) r_taken[i] = 1'b1;
                    end
                end
                if (bar_alloc) begin m_lbar = 1'b1; m_lbar_tag = bar_tag; end
                else if ((pop && pop_tag == m_lbar_tag) || (pop2 && pop2_tag == m_lbar_tag)
                         || (pop3 && pop3_tag == m_lbar_tag)) m_lbar = 1'b0;
                if (pop) begin
                    void'(r_mem.pop_front()); void'(r_tag.pop_front()); void'(r_a.pop_front()); void'(r_done.pop_front());
                    void'(r_taken.pop_front()); void'(r_barred.pop_front()); void'(r_bar_tag.pop_front());
                    void'(r_rdy.pop_front()); void'(r_ptag.pop_front());
                    if (pop2) begin
                        void'(r_mem.pop_front()); void'(r_tag.pop_front()); void'(r_a.pop_front());
                        void'(r_done.pop_front()); void'(r_taken.pop_front()); void'(r_barred.pop_front());
                        void'(r_bar_tag.pop_front());
                        void'(r_rdy.pop_front()); void'(r_ptag.pop_front());
                        if (pop3) begin
                            void'(r_mem.pop_front()); void'(r_tag.pop_front()); void'(r_a.pop_front());
                            void'(r_done.pop_front()); void'(r_taken.pop_front()); void'(r_barred.pop_front());
                            void'(r_bar_tag.pop_front());
                            void'(r_rdy.pop_front()); void'(r_ptag.pop_front());
                        end
                    end
                end
            end
            #1;                                     // the DUT's edge has settled: the next cycle's inputs see it
        end
        req = '0; req2 = '0; pop = 1'b0; pop2 = 1'b0; pop3 = 1'b0;
        check("drain: everything dispatched retired", 64'(r_tag.size()), 64'd0);
        check("drain: the queue is empty", 64'(dut.tail_q - dut.head_q), 64'd0);
        $display("qv_lsq2_tb: %0d retirements, %0d pairs, %0d double takes, %0d engine-1-alone takes, %0d double pushes",
                 n_pops, n_pairs, n_take2, n_e1first, n_push2);
        $display("qv_lsq2_tb: %0d kills, %0d flushes, %0d cycles an engine was held by the other, %0d matches, %0d pre-translated takes",
                 n_kill, n_flush, n_xblock, n_mhit, n_xl);
        check("random: retirements", b(n_pops > CYCLES / 20), 64'd1);
        check("random: pairs", b(n_pairs > 50), 64'd1);
        $display("qv_lsq2_tb: %0d triples", n_triples);
        check("random: both engines took in one cycle", b(n_take2 > 50), 64'd1);
        check("random: engine 1 took alone", b(n_e1first > 50), 64'd1);
        check("random: two pushes in one cycle", b(n_push2 > 50), 64'd1);
        check("random: kills", b(n_kill > 20), 64'd1);
        check("random: an engine held back by the other's older op", b(n_xblock > 20), 64'd1);
        check("random: posted stores matched", b(n_mhit > 20), 64'd1);
        if (PRE_XL) check("random: pre-translated takes", b(n_xl > 20), 64'd1);
        if (OPW) check("random: ops dispatched with an operand owed", b(n_wait > 200), 64'd1);
        $display("");
        $display("qv_lsq2_tb: %0d passed, %0d failed", pass_count, fail_count);
        if (fail_count > 0) $display("qv_lsq2_tb: FAILURES PRESENT");
        $finish;
    end

    initial begin
        #20_000_000;
        $display("TIMEOUT");
        $finish;
    end
endmodule

// one model engine (see qv_lsq2_tb)
module qv_lsq2_tb_eng (
    input  logic                             clk, rst, flush,
    input  logic [(1<<qv_pkg::QV_ROB_TAG_W)-1:0] kill_vec,
    input  qv_pkg::fu_req_t                  req,
    output logic                             avail, take,
    output qv_pkg::wb_t                      wb,
    output qv_pkg::lsu_res_t                 res,
    output logic                             plain,
    output logic [31:3]                      addr,
    output logic                             busy, drain,
    output logic [qv_pkg::QV_ROB_TAG_W-1:0]  tag,
    output logic [63:0]                      a
);
    import qv_pkg::*;
    function automatic lsu_res_t res_of(input logic [QV_ROB_TAG_W-1:0] t, input logic [63:0] x);
        lsu_res_t r;
        r = '0;
        r.tval     = {x[59:0], 4'(t)};
        r.mem_addr = {32'b0, 26'b0, x[5:3], 3'b000};
        r.posted   = x[63];
        return r;
    endfunction
    int   cnt = 0;
    logic done;
    initial begin busy = 1'b0; drain = 1'b0; end
    assign done  = busy && (cnt == 0) && !flush && !kill_vec[tag];
    assign avail = ((!busy && !drain) || done) && !flush;
    assign take  = avail && req.valid;
    always_comb begin
        wb       = '0;
        wb.valid = done;
        wb.tag   = tag;
    end
    assign plain = busy && a[62];
    assign addr  = {26'b0, a[5:3]};
    always @(posedge clk) begin
        if (rst) begin
            busy <= 1'b0; drain <= 1'b0;
        end else begin
            if (take) begin
                busy <= 1'b1; tag <= req.tag; a <= req.a; cnt <= $urandom_range(0, 3);
            end else if (busy && (flush || kill_vec[tag])) begin
                busy <= 1'b0;
                if ($urandom_range(0, 1)) begin drain <= 1'b1; cnt <= $urandom_range(1, 3); end
            end else if (busy && cnt > 0) begin
                cnt <= cnt - 1;
            end else if (done) begin
                busy <= 1'b0;
            end
            if (done) res <= res_of(tag, a);
            if (drain && !take) begin
                if (cnt == 0) drain <= 1'b0;
                else          cnt <= cnt - 1;
            end
        end
    end
endmodule
