// SPDX-License-Identifier: MIT

/*
 * qv_lsq_tb -- design/pipe/qv_lsq.sv against a model engine and a model commit.
 *
 * The engine takes one op when it is free, completes it after 0 to 3 cycles in its WAIT_HEAD/BUS states (o_wb for
 * one cycle, o_res registered at that edge, then free again), and on a flush drops the op it holds, or drains it for
 * a few cycles with no writeback. Commit retires the oldest dispatched op once it has been complete for a cycle, at a
 * random later cycle, and pops ROB entries that are not memory ops in between (their tags never match the queue's).
 *
 * Directed: a dispatch into an empty queue reaches the engine in the same cycle; the queue fills to DEPTH and frees a
 * slot only when an op retires; the result is read in the cycle after completion (from the engine) and later (from
 * the queue's copy); a pop whose tag is not the oldest entry's does nothing; a flush empties it.
 * PRE_XL = 1 (O2c): while the port is free, the oldest queued op is looked up (a model TLB answers at once with a page
 * of its own, or misses, or faults), and the engine takes it with that page; not an SC, not a misaligned op, not while
 * the engine holds the port, not a miss or a fault, not a dispatch that goes straight to the engine, not across a
 * slot's reuse. XL_FWD = 1 (O5a): a lookup that hits in the very cycle the engine takes the op goes with it (without
 * XL_FWD the op is then taken untranslated).
 * Random: 4000 cycles of dispatches, completions, retirements and flushes, checking that the engine sees the ops in
 * dispatch order, that every retirement reads its own op's result, and that o_free is "fewer than DEPTH in the queue".
 * (O3) Kills too: a recovery at execute kills the youngest ops (a random suffix of what is dispatched); none is
 * offered to the engine from its kill cycle on, the engine drops the one it holds, the next dispatch reuses the first
 * killed tag (as the ROB's tail does), and everything that survives retires with its own result. Directed: a killed
 * op's slot and tag come back for a new op, which the engine then takes with its own address.
 */
module qv_lsq_tb #(
    parameter int DEPTH  = 4,
    parameter bit PRE_XL = 1'b0,
    parameter bit XL_FWD = 1'b0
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

    fu_req_t                 req;
    logic                    free;
    fu_req_t                 eng_req;
    logic                    eng_free;
    wb_t                     eng_wb;
    lsu_res_t                eng_res;
    logic                    pop = 1'b0;
    logic [QV_ROB_TAG_W-1:0] pop_tag = '0;
    lsu_res_t                head_res;
    logic                    pop2 = 1'b0;              // O4: a second retirement in the same cycle
    logic [QV_ROB_TAG_W-1:0] pop2_tag = '0;
    lsu_res_t                head1_res;
    logic                    pop3 = 1'b0;              // W3e: a third
    logic [QV_ROB_TAG_W-1:0] pop3_tag = '0;
    lsu_res_t                head2_res;
    // (W3e) the queue's tags, copied out at constant indices (Icarus reads X off a variable index into a hierarchical
    // array), for the retirements that carry a stale tag
    logic [QV_ROB_TAG_W-1:0] dut_tag [DEPTH];
    logic [QV_ROB_TAG_W-1:0] dut_head_tag;     // the one at the queue's head
    for (genvar g = 0; g < DEPTH; g++) begin : g_dut_tag
        assign dut_tag[g] = dut.tag_q[g];
    end
    always @* begin
        dut_head_tag = dut_tag[0];
        for (int i = 1; i < DEPTH; i++) if (int'(dut.head_i) == i) dut_head_tag = dut_tag[i];
    end
    logic                    bar_alloc = 1'b0;
    logic [QV_ROB_TAG_W-1:0] bar_tag = '0;
    logic                    early, match;
    logic [31:3]             match_addr = '0;
    // the model TLB for pre-translation: answers the queue's lookup at once (xl_miss: not at all; xl_fault: with a fault);
    // a page with VA bit 32 set is read-only: a lookup that writes faults there
    logic                    xl_req, xl_wr, xl_free = 1'b1, xl_miss = 1'b0, xl_fault = 1'b0, eng_xl;
    logic                    xl_free_on_take = 1'b0;   // the port frees exactly in the cycle the engine takes an op
    logic [63:0]             xl_va;
    logic [43:0]             eng_ppn;
    function automatic logic [43:0] page_of(input logic [63:0] va); return va[55:12] ^ 44'h0AB_CDEF_0123; endfunction

    logic                    e_take;             // the model engine takes eng_req (below)
    logic                    kill = 1'b0;        // (O3) a recovery at execute
    logic [QV_ROB_TAG_W-1:0] kill_tag = '0;
    logic [(1<<QV_ROB_TAG_W)-1:0] kill_vec = '0;
    qv_lsq #(.DEPTH(DEPTH), .PRE_XL(PRE_XL), .XL_FWD(XL_FWD)) dut (
        .clk(clk), .rst(rst), .i_flush(flush), .i_kill(kill), .i_kill_tag(kill_tag), .i_kill_vec(kill_vec),
        .i_req(req), .o_free(free),
        .o_eng_req(eng_req), .i_eng_take(e_take), .i_eng_wb(eng_wb), .i_eng_res(eng_res),
        .i_pop(pop), .i_pop_tag(pop_tag), .o_head_res(head_res),
        .i_pop2(pop2), .i_pop2_tag(pop2_tag), .o_head1_res(head1_res),
        .i_pop3(pop3), .i_pop3_tag(pop3_tag), .o_head2_res(head2_res),
        .i_bar_alloc(bar_alloc), .i_bar_tag(bar_tag), .o_early(early), .i_match_addr(match_addr), .o_match(match),
        .o_xl_req(xl_req), .o_xl_va(xl_va), .o_xl_wr(xl_wr), .i_xl_free(xl_free || (xl_free_on_take && e_take)),
        .i_xl_active(1'b1),
        .i_xl_done(xl_req && !xl_miss), .i_xl_pf(xl_fault || (xl_wr && xl_va[32])), .i_xl_af(1'b0),
        .i_xl_ppn(page_of(xl_va)),
        .o_eng_xl(eng_xl), .o_eng_ppn(eng_ppn)
    );

    // ---------------- the model engine ----------------
    // a result that names its op: tval = the tag and a sequence number of the dispatch
    function automatic lsu_res_t res_of(input logic [QV_ROB_TAG_W-1:0] t, input logic [63:0] a);
        lsu_res_t r;
        r = '0;
        r.tval     = {a[59:0], 4'(t)};
        r.mem_addr = a ^ 64'hFFFF_0000_0000_0000;      // the dword (bits 31:3) is the request's own
        r.posted   = a[63];                            // the test marks a posted store by the top bit of a
        return r;
    endfunction

    // the fields the checks compare (Icarus cannot select a field of a function's result)
    function automatic logic [63:0] exp_tval(input logic [QV_ROB_TAG_W-1:0] t, input logic [63:0] a);
        lsu_res_t r; r = res_of(t, a); return r.tval;
    endfunction
    function automatic logic [63:0] exp_maddr(input logic [QV_ROB_TAG_W-1:0] t, input logic [63:0] a);
        lsu_res_t r; r = res_of(t, a); return r.mem_addr;
    endfunction

    logic                    e_busy = 1'b0, e_drain = 1'b0;
    logic [QV_ROB_TAG_W-1:0] e_tag;
    logic [63:0]             e_a;
    int                      e_cnt = 0;
    int                      e_lat = 0;          // the latency of the next op the engine takes (set by the test)
    assign eng_free = !e_busy && !e_drain;
    assign e_take = eng_free && eng_req.valid && !flush;
    wire e_done = e_busy && (e_cnt == 0) && !flush && !kill_vec[e_tag];   // (a killed op writes nothing back)
    always_comb begin
        eng_wb       = '0;
        eng_wb.valid = e_done;
        eng_wb.tag   = e_tag;
    end
    int seen_tags [$];                           // what the engine took, in order
    always @(posedge clk) begin
        if (rst) begin
            e_busy <= 1'b0; e_drain <= 1'b0;
        end else begin
            if (e_take) begin
                e_busy <= 1'b1; e_tag <= eng_req.tag; e_a <= eng_req.a; e_cnt <= e_lat;
                seen_tags.push_back(int'(eng_req.tag));
            end else if (e_busy && (flush || kill_vec[e_tag])) begin
                e_busy <= 1'b0;
                if ($urandom_range(0, 1)) begin e_drain <= 1'b1; e_cnt <= $urandom_range(1, 3); end
            end else if (e_done) begin
                e_busy <= 1'b0;
                eng_res <= res_of(e_tag, e_a);
            end else if (e_busy) begin
                e_cnt <= e_cnt - 1;
            end
            if (e_drain) begin
                if (e_cnt == 0) e_drain <= 1'b0;
                else            e_cnt <= e_cnt - 1;
            end
        end
    end

    // what the engine took last, and how; whether a lookup asked as a write
    logic [QV_ROB_TAG_W-1:0] took_tag;
    logic                    took_xl;
    logic [43:0]             took_ppn;
    logic                    saw_wr = 1'b0;
    always @(posedge clk) begin
        if (e_take) begin took_tag <= eng_req.tag; took_xl <= eng_xl; took_ppn <= eng_ppn; end
        if (xl_req) saw_wr <= xl_wr;
    end

    // ---------------- helpers ----------------
    logic [QV_ROB_TAG_W-1:0] next_tag = '0;
    // (O7) a tag no queued op or barrier holds: half the tag space ahead of the next one (8 and 9 at 4-bit tags), so
    // the live tags (the queue's ops and the barriers between them) must span less than half the tag space
    function automatic logic [QV_ROB_TAG_W-1:0] not_queued(input int k);
        return next_tag + QV_ROB_TAG_W'((1 << (QV_ROB_TAG_W - 1)) + k - 1);
    endfunction
    initial if (DEPTH + 2 > QV_ROB_DEPTH)
        $fatal(1, "qv_lsq_tb: DEPTH %0d needs a larger QV_ROB_MAX (the live tags would reach the made-up ones)", DEPTH);
    logic [63:0]             next_a   = 64'h100;

    task automatic present(output logic [QV_ROB_TAG_W-1:0] t, output logic [63:0] a);
        req = '0; req.valid = 1'b1; req.tag = next_tag; req.a = next_a; req.op = 5'b00011;
        t = next_tag; a = next_a;
        next_tag = next_tag + 1'b1; next_a = next_a + 64'h40;
    endtask
    task automatic idle(); req = '0; endtask
    task automatic tick(); @(posedge clk); #1; endtask

    function automatic logic [63:0] b(input logic x); return {63'b0, x}; endfunction

    // ---------------- random run state ----------------
    // dispatched and not retired, oldest first: tag, request a, the cycle it completed (-1: not yet)
    logic [QV_ROB_TAG_W-1:0] q_tag [$];
    logic [63:0]             q_a [$];
    int                      q_done [$];
    int  cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    initial begin
        logic [QV_ROB_TAG_W-1:0] t0, t1, t2;
        logic [63:0]             a0, a1, a2;
        lsu_res_t                r0;
        idle();
        repeat (3) @(posedge clk);
        #1 rst = 1'b0;

        // ---- an empty queue passes the dispatch to a free engine in the same cycle ----
        e_lat = 1;
        present(t0, a0);
        #1;
        check("empty queue: the engine sees the dispatch at once", b(eng_req.valid), 64'd1);
        check("... its tag", 64'(eng_req.tag), 64'(t0));
        check("... and it is free to dispatch", b(free), 64'd1);
        tick(); idle();
        check("one op in the engine: room left", b(free), 64'd1);
        check("... the engine is busy", b(eng_free), 64'd0);
        // it completes (latency 1: one cycle held, then done)
        tick();
        check("completion cycle: writeback", b(eng_wb.valid), 64'd1);
        tick();
        check("the cycle after: the head's result is the engine's", head_res.tval, exp_tval(t0, a0));
        tick();
        check("later: the head's result is the queue's copy", head_res.tval, exp_tval(t0, a0));
        check("... the whole record", head_res.mem_addr, exp_maddr(t0, a0));
        // a pop of another tag (a ROB entry that is not a memory op) leaves it
        pop = 1'b1; pop_tag = t0 + 4'd7;
        tick(); pop = 1'b0;
        check("a pop of another tag: the op is still the head", head_res.tval, exp_tval(t0, a0));
        pop = 1'b1; pop_tag = t0;
        tick(); pop = 1'b0;

        // ---- fill it: while the engine holds one, the others queue; room comes back only at a retirement ----
        e_lat = 2;
        present(t0, a0); tick();
        present(t1, a1); #1;
        check("engine busy: a dispatch queues (the engine is not offered it as new)", 64'(eng_req.tag), 64'(t1));
        check("... and the engine does not take it", b(eng_free), 64'd0);
        tick();
        for (int i = 2; i < DEPTH; i++) begin present(t2, a2); tick(); end
        idle();
        check("DEPTH ops dispatched: no room", b(free), 64'd0);
        // wait for all of them to complete (each 2 cycles held + one lost cycle between ops)
        repeat (4 * DEPTH + 4) tick();
        check("all done, none retired: still no room", b(free), 64'd0);
        check("the head's result is the first op's", head_res.tval, exp_tval(t0, a0));
        pop = 1'b1; pop_tag = t0; #1;
        check("retiring the head (combinational result)", head_res.tval, exp_tval(t0, a0));
        tick(); pop = 1'b0;
        check("one retired: room again", b(free), 64'd1);
        check("the next head's result", head_res.tval, exp_tval(t1, a1));

        // ---- a flush empties it ----
        flush = 1'b1; tick(); flush = 1'b0;
        check("after a flush: room", b(free), 64'd1);
        check("after a flush: nothing offered to the engine", b(eng_req.valid), 64'd0);
        repeat (4) tick();

        // ---- barriers: an op dispatched while a barrier is unretired may not go early until it retires ----
        flush = 1'b1; tick(); flush = 1'b0;
        e_lat = 6;
        present(t0, a0); #1;                             // no barrier yet
        tick(); idle();
        check("no barrier: the op in the engine may go early", b(early), 64'd1);
        repeat (8) tick();
        pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
        // a barrier is allocated (its own tag, the next one)
        bar_alloc = 1'b1; bar_tag = next_tag; t2 = next_tag; next_tag = next_tag + 1'b1;
        tick(); bar_alloc = 1'b0;
        present(t0, a0); tick(); idle();
        check("barrier older: the op in the engine may not go early", b(early), 64'd0);
        present(t1, a1); tick(); idle();
        // a second barrier, then a third op
        bar_alloc = 1'b1; bar_tag = next_tag; next_tag = next_tag + 1'b1;
        tick(); bar_alloc = 1'b0;
        check("still the first op in the engine: may not", b(early), 64'd0);
        // the first barrier retires: the first op may go
        pop = 1'b1; pop_tag = t2; tick(); pop = 1'b0;
        check("its barrier retired: the first op may go early", b(early), 64'd1);
        repeat (8) tick();
        check("the second op (behind the same barrier) is in the engine now and may go", b(early), 64'd1);
        // the second op's barrier is the first one too (it was dispatched before the second barrier)
        pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
        repeat (8) tick();                               // the second op completes
        pop = 1'b1; pop_tag = t1; tick(); pop = 1'b0;
        // an op dispatched now is behind the second barrier
        present(t0, a0); tick(); idle();
        check("behind the second barrier: may not", b(early), 64'd0);
        pop = 1'b1; pop_tag = not_queued(1); tick(); pop = 1'b0;        // another ROB entry retires (not a barrier)
        check("an unrelated retirement: still may not", b(early), 64'd0);
        pop = 1'b1; pop_tag = next_tag - 4'd2; tick(); pop = 1'b0;      // the second barrier's tag
        check("the second barrier retired: may go", b(early), 64'd1);
        repeat (8) tick();
        pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
        // a barrier that retires in the very cycle an op is dispatched does not hold it
        bar_alloc = 1'b1; bar_tag = next_tag; t2 = next_tag; next_tag = next_tag + 1'b1;
        tick(); bar_alloc = 1'b0;
        present(t0, a0); pop = 1'b1; pop_tag = t2; tick(); pop = 1'b0; idle();
        check("barrier retiring as the op is dispatched: the op may go", b(early), 64'd1);
        repeat (8) tick();
        pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
        // a barrier that retired before the op is dispatched does not hold it
        bar_alloc = 1'b1; bar_tag = next_tag; t2 = next_tag; next_tag = next_tag + 1'b1;
        tick(); bar_alloc = 1'b0;
        pop = 1'b1; pop_tag = t2; tick(); pop = 1'b0;
        repeat (2) tick();
        present(t0, a0); tick(); idle();
        check("barrier retired before the dispatch: the op may go", b(early), 64'd1);
        repeat (8) tick();
        pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
        // a flush forgets the barrier
        bar_alloc = 1'b1; bar_tag = next_tag; next_tag = next_tag + 1'b1;
        tick(); bar_alloc = 1'b0;
        flush = 1'b1; tick(); flush = 1'b0;
        repeat (4) tick();
        present(t0, a0); tick(); idle();
        check("after a flush: no barrier", b(early), 64'd1);
        repeat (8) tick();
        pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;

        // ---- the match: a posted store that is done and not retired, on the dword asked about ----
        e_lat = 1;
        next_a = 64'h8000_0000_0000_0200;                // posted (top bit) at 0x200
        present(t0, a0); tick(); idle();
        next_a = 64'h0000_0000_0000_0208;                // a plain op at 0x208, behind it
        repeat (2) tick();                               // the store completes
        match_addr = 29'(64'h200 >> 3); #1;
        check("done posted store, copy pending: matches its dword", b(match), 64'd1);
        tick();
        check("... and once copied", b(match), 64'd1);
        match_addr = 29'(64'h208 >> 3); #1;
        check("... not another dword", b(match), 64'd0);
        present(t1, a1); tick(); idle();
        repeat (3) tick();
        match_addr = 29'(64'h208 >> 3); #1;
        check("a done entry that is not posted does not match", b(match), 64'd0);
        match_addr = 29'(64'h200 >> 3);
        pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
        check("the posted store retired (into the buffer): no longer the queue's to match", b(match), 64'd0);
        pop = 1'b1; pop_tag = t1; tick(); pop = 1'b0;
        // a posted store still in the engine (not done) does not match
        e_lat = 5;
        next_a = 64'h8000_0000_0000_0300;
        present(t0, a0); tick(); idle();
        match_addr = 29'(64'h300 >> 3); #1;
        check("a posted store not done yet does not match", b(match), 64'd0);
        repeat (8) tick();
        check("... and does once done", b(match), 64'd1);
        pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
        // a slot that once held a posted store and now holds the op in the engine: its old result does not match
        flush = 1'b1; tick(); flush = 1'b0;
        e_lat = 1;
        next_a = 64'h8000_0000_0000_0340;                // a posted store at 0x340 through slot 0
        present(t0, a0); tick(); idle();
        repeat (3) tick();
        pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
        next_a = 64'h0000_0000_0000_0500;
        for (int i = 1; i < DEPTH; i++) begin            // slots 1 .. DEPTH-1, each done and retired
            present(t0, a0); tick(); idle();
            repeat (3) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
        end
        e_lat = 5;
        present(t0, a0); tick(); idle();                 // slot 0 again, in the engine
        match_addr = 29'(64'h340 >> 3); #1;
        check("the op in the engine, in a slot that held a posted store: no match", b(match), 64'd0);
        repeat (8) tick();
        pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
        next_a = 64'h100;
        match_addr = '0;

        // ---- pre-translation ----
        if (PRE_XL) begin
            logic [QV_ROB_TAG_W-1:0] tq;
            logic [63:0]             aq;
            flush = 1'b1; tick(); flush = 1'b0;
            e_lat = 6;
            next_a = 64'h0000_0000_1234_5100;
            // a dispatch that goes straight to the engine is not translated
            present(t0, a0); #1;
            check("pre-xl: straight to the engine: not translated", b(eng_xl), 64'd0);
            tick(); idle();
            // the next one waits in the queue and is looked up there
            present(t1, a1); tick(); idle(); #1;
            check("pre-xl: the queued op is looked up", b(xl_req), 64'd1);
            repeat (8) tick();
            check("pre-xl: the engine took it ...", 64'(took_tag), 64'(t1));
            check("... translated", b(took_xl), 64'd1);
            check("... to its page", {20'b0, took_ppn}, {20'b0, page_of(a1)});
            repeat (8) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = t1; tick(); pop = 1'b0;
            // the port is the engine's: no lookup is taken
            present(t0, a0); tick(); idle();
            xl_free = 1'b0;
            present(t1, a1); tick(); idle();
            repeat (8) tick();
            xl_free = 1'b1;
            check("pre-xl: port busy throughout: taken untranslated", b(took_xl), 64'd0);
            repeat (8) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = t1; tick(); pop = 1'b0;
            // (XL_FWD) the port frees only in the cycle the engine takes the op: translated with XL_FWD, else not
            present(t0, a0); tick(); idle();
            xl_free = 1'b0; xl_free_on_take = 1'b1;
            next_a = 64'h0000_00AA_C000_0100;              // a page no other case uses (bit 32 clear: writable)
            present(t1, aq); tick(); idle();
            next_a = a1 + 64'h40;                          // back to the sequence the later cases use
            repeat (8) tick();
            xl_free = 1'b1; xl_free_on_take = 1'b0;
            check("pre-xl: looked up in the cycle it is taken: translated only with XL_FWD", b(took_xl), b(XL_FWD));
            if (XL_FWD) check("... to its page", {20'b0, took_ppn}, {20'b0, page_of(aq)});
            repeat (8) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = t1; tick(); pop = 1'b0;
            // a miss and a fault leave it to the engine
            present(t0, a0); tick(); idle();
            xl_miss = 1'b1;
            present(t1, a1); tick(); idle();
            repeat (8) tick();
            xl_miss = 1'b0;
            check("pre-xl: a miss: taken untranslated", b(took_xl), 64'd0);
            repeat (8) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = t1; tick(); pop = 1'b0;
            present(t0, a0); tick(); idle();
            xl_fault = 1'b1;
            present(t1, a1); tick(); idle();
            repeat (8) tick();
            xl_fault = 1'b0;
            check("pre-xl: a fault: taken untranslated", b(took_xl), 64'd0);
            repeat (8) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = t1; tick(); pop = 1'b0;
            // an SC and a misaligned op are never looked up
            present(t0, a0); tick(); idle();
            req = '0; req.valid = 1'b1; req.tag = next_tag; req.a = 64'h1234_6000; req.op = {1'b1, 4'(QV_AMO_SC)};
            tq = next_tag; next_tag = next_tag + 1'b1;
            tick(); idle(); #1;
            check("pre-xl: an SC is not looked up", b(xl_req), 64'd0);
            repeat (8) tick();
            check("... nor taken translated", b(took_xl), 64'd0);
            repeat (8) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = tq; tick(); pop = 1'b0;
            present(t0, a0); tick(); idle();
            req = '0; req.valid = 1'b1; req.tag = next_tag; req.a = 64'h1234_6004; req.op = 5'b00011;   // ld at +4
            tq = next_tag; next_tag = next_tag + 1'b1;
            tick(); idle(); #1;
            check("pre-xl: a misaligned op is not looked up", b(xl_req), 64'd0);
            repeat (16) tick();
            check("... nor taken translated", b(took_xl), 64'd0);
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = tq; tick(); pop = 1'b0;
            // a store is looked up as one that writes
            present(t0, a0); tick(); idle();
            req = '0; req.valid = 1'b1; req.tag = next_tag; req.a = 64'h1234_7000; req.op = 5'b01011;   // sd
            tq = next_tag; next_tag = next_tag + 1'b1;
            #1;
            tick(); idle(); #1;
            repeat (8) tick();
            check("pre-xl: a store is taken translated", b(took_xl), 64'd1);
            check("... and was looked up as a write", b(saw_wr), 64'd1);
            repeat (8) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = tq; tick(); pop = 1'b0;
            // a read-only page: a load there is translated, a store is not (it is looked up as one that writes)
            present(t0, a0); tick(); idle();
            req = '0; req.valid = 1'b1; req.tag = next_tag; req.a = 64'h1234_8100 | 64'h1_0000_0000; req.op = 5'b00011;   // ld
            tq = next_tag; next_tag = next_tag + 1'b1;
            tick(); idle();
            repeat (8) tick();
            check("pre-xl: a load on a read-only page is taken translated", b(took_xl), 64'd1);
            repeat (8) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = tq; tick(); pop = 1'b0;
            present(t0, a0); tick(); idle();
            req = '0; req.valid = 1'b1; req.tag = next_tag; req.a = 64'h1234_8108 | 64'h1_0000_0000; req.op = 5'b01011;   // sd
            tq = next_tag; next_tag = next_tag + 1'b1;
            tick(); idle();
            repeat (8) tick();
            check("pre-xl: a store on a read-only page is not", b(took_xl), 64'd0);
            repeat (8) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = tq; tick(); pop = 1'b0;
            // a dispatch straight to the engine into a slot whose last op was translated: not translated. Slot 1 gets a
            // translation, a flush leaves it there, and the second dispatch after the flush goes straight into slot 1.
            flush = 1'b1; tick(); flush = 1'b0;
            repeat (6) tick();
            e_lat = 12;
            present(t0, a0); tick(); idle();                 // slot 0, straight
            present(t1, a1); tick(); idle();                 // slot 1, queued: looked up
            repeat (2) tick();
            flush = 1'b1; tick(); flush = 1'b0;
            repeat (16) tick();
            e_lat = 1;
            present(t0, a0); tick(); idle();                 // slot 0, straight
            repeat (4) tick();
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            present(t2, a2); #1;                             // slot 1, straight
            check("pre-xl: straight to the engine into a slot that held a translation: not translated", b(eng_xl), 64'd0);
            tick(); idle();
            repeat (4) tick();
            pop = 1'b1; pop_tag = t2; tick(); pop = 1'b0;
            e_lat = 6;
            // a slot used again starts untranslated: fill every slot with translated ops, then miss
            for (int i = 0; i < DEPTH; i++) begin
                present(t0, a0); tick(); idle();
                present(t1, a1); tick(); idle();
                repeat (16) tick();
                pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
                pop = 1'b1; pop_tag = t1; tick(); pop = 1'b0;
            end
            present(t0, a0); tick(); idle();
            xl_miss = 1'b1;
            present(t1, a1); tick(); idle();
            repeat (16) tick();
            xl_miss = 1'b0;
            check("pre-xl: a slot used again does not keep the old translation", b(took_xl), 64'd0);
            pop = 1'b1; pop_tag = t0; tick(); pop = 1'b0;
            pop = 1'b1; pop_tag = t1; tick(); pop = 1'b0;
            next_a = 64'h100;
        end

        // ---- (O3) a kill: the killed ops' slots and tags come back for new ops ----
        if (DEPTH >= 4) begin
            flush = 1'b1; tick(); flush = 1'b0;
            next_tag = 4'd2;
            e_lat = 3;
            present(t0, a0); tick(); idle();               // t0 goes straight to the engine (held 3 cycles)
            present(t1, a1); tick(); idle();               // t1, t2 queue behind it
            present(t2, a2); tick(); idle();
            kill = 1'b1; kill_tag = t0; kill_vec = '0; kill_vec[t1] = 1'b1; kill_vec[t2] = 1'b1; #1;
            check("kill: a killed op is not offered", b(eng_req.valid && kill_vec[eng_req.tag]), 64'd0);
            tick();
            kill = 1'b0; kill_vec = '0;
            check("kill: room again", b(free), 64'd1);
            next_tag = t1;                                 // the ROB reuses the killed tags
            next_a = 64'hBEE00;
            present(t1, a1); tick(); idle();
            while (!(e_take && eng_req.tag == t1)) tick();
            check("kill: the new op with the reused tag reaches the engine with its own address", eng_req.a, a1);
            tick();
            while (q_tag.size() > 0) void'(q_tag.pop_front());
            flush = 1'b1; tick(); flush = 1'b0;
            next_a = 64'h100;
        end

        // ---- random ----
        seen_tags.delete();
        begin
            int n_pops, n_flush, n_pairs, n_kill, n_killed, n_triples, m3, n_stale, n_stale3, n_empty, n_unk;
            logic stale_now;
            int kidx;
            n_pops = 0; n_flush = 0; n_pairs = 0; n_kill = 0; n_killed = 0;
            for (int k = 0; k < 4000; k++) begin
                // drive this cycle's inputs
                idle(); pop = 1'b0; pop2 = 1'b0; pop3 = 1'b0; flush = 1'b0; kill = 1'b0; kill_vec = '0;
                m3 = -1;
                e_lat = $urandom_range(0, 3);
                // (O3) a kill of the youngest ops, from a random one on (no dispatch in its cycle)
                kidx = -1;
                if (q_tag.size() > 0 && $urandom_range(0, 99) == 0) begin
                    kidx = $urandom_range(0, q_tag.size() - 1);
                    kill = 1'b1;
                    kill_tag = q_tag[kidx] - 1'b1;                // the ROB entry before the first killed one
                    for (int i = kidx; i < q_tag.size(); i++) kill_vec[q_tag[i]] = 1'b1;
                end
                // (W3e) the stale-tag case below: decided first, with no dispatch in its cycle
                stale_now = (q_tag.size() == 0) && !kill && $urandom_range(0, 1) && !$isunknown(dut_head_tag);
                if (q_tag.size() == 0) n_empty++;
                if (q_tag.size() == 0 && $isunknown(dut_head_tag)) n_unk++;
                if (!kill && free && !stale_now && $urandom_range(0, 2) != 0) begin
                    present(t0, a0);
                    q_tag.push_back(t0); q_a.push_back(a0); q_done.push_back(-1);
                end
                // (O4) a second retirement in the cycle: the op behind a retiring one, or the oldest one behind a
                // retirement that is no memory op
                if (q_tag.size() > 0 && q_done[0] >= 0 && cyc > q_done[0] && $urandom_range(0, 2) != 0) begin
                    pop = 1'b1; pop_tag = q_tag[0];
                    if (q_tag.size() > 1 && q_done[1] >= 0 && cyc > q_done[1] && $urandom_range(0, 1) != 0) begin
                        pop2 = 1'b1; pop2_tag = q_tag[1];
                    end
                end else if ($urandom_range(0, 9) == 0) begin
                    pop = 1'b1; pop_tag = not_queued(1);          // a ROB entry that is not a memory op
                    if (q_tag.size() > 0 && q_done[0] >= 0 && cyc > q_done[0] && $urandom_range(0, 1) != 0) begin
                        pop2 = 1'b1; pop2_tag = q_tag[0];
                    end
                end else if ($urandom_range(0, 19) == 0) begin
                    pop = 1'b1; pop_tag = not_queued(2);          // two retirements, neither a memory op
                    pop2 = 1'b1; pop2_tag = not_queued(1);
                end
                // (W3e) with the queue empty, retirements that are no memory op, the second or the third with the
                // stale tag at the queue's head (an entry popped long ago, its tag reused by the ROB): the queue
                // must not pop on it
                if (stale_now && !pop) begin
                    pop = 1'b1; pop_tag = not_queued(2);
                    pop2 = 1'b1;
                    if ($urandom_range(0, 1)) begin
                        pop2_tag = dut_head_tag; n_stale++;
                    end else begin
                        pop2_tag = not_queued(1); pop3 = 1'b1; pop3_tag = dut_head_tag; n_stale3++;
                    end
                end
                // (W3e) a third retirement behind those two: the next memory op after them, or no memory op
                if (pop2 && !pop3 && $urandom_range(0, 1) == 0) begin
                    int m;
                    m = (q_tag.size() > 0 && pop_tag == q_tag[0]) ? 1 : 0;
                    m += (q_tag.size() > m && pop2_tag == q_tag[m]) ? 1 : 0;
                    pop3 = 1'b1;
                    if (q_tag.size() > m && q_done[m] >= 0 && cyc > q_done[m] && $urandom_range(0, 2) != 0) begin
                        pop3_tag = q_tag[m]; m3 = m;
                    end else begin
                        pop3_tag = not_queued(3);
                    end
                end
                if (!kill && $urandom_range(0, 199) == 0) flush = 1'b1;
                // (a killed op never retires: the ROB retires only what is older than the branch)
                if (kill && pop && q_tag.size() > 0 && pop_tag == q_tag[0] && kidx == 0) begin pop = 1'b0; pop2 = 1'b0; end
                if (kill && pop2 && q_tag.size() > 1 && pop2_tag == q_tag[1] && kidx <= 1) pop2 = 1'b0;
                if (kill && pop2 && pop2_tag == q_tag[0] && kidx == 0) pop2 = 1'b0;
                if (!pop2 || (kill && m3 >= 0 && m3 >= kidx)) begin pop3 = 1'b0; m3 = -1; end
                #1;
                if (kill) check("random: a killed op is not offered to the engine",
                                b(eng_req.valid && kill_vec[eng_req.tag]), 64'd0);
                // checks on this cycle's combinational outputs
                check("random: o_free is fewer than DEPTH in the queue", b(free),
                      b(q_tag.size() - (req.valid ? 1 : 0) < DEPTH));
                if (pop && q_tag.size() > 0 && pop_tag == q_tag[0] && !flush) begin
                    check("random: a retirement reads its own op's result", head_res.tval, exp_tval(q_tag[0], q_a[0]));
                    check("random: ... all of it", head_res.mem_addr, exp_maddr(q_tag[0], q_a[0]));
                    n_pops++;
                    if (pop2) begin
                        check("random: a second retirement reads its own op's result (behind the head)",
                              head1_res.tval, exp_tval(q_tag[1], q_a[1]));
                        n_pairs++;
                    end
                end else if (pop2 && q_tag.size() > 0 && pop2_tag == q_tag[0] && !flush) begin
                    check("random: a second retirement reads its own op's result (the head)",
                          head_res.tval, exp_tval(q_tag[0], q_a[0]));
                    n_pairs++;
                end
                if (pop3 && m3 >= 0 && !flush) begin
                    check("random: a third retirement reads its own op's result",
                          (m3 == 0) ? head_res.tval : (m3 == 1) ? head1_res.tval : head2_res.tval,
                          exp_tval(q_tag[m3], q_a[m3]));
                    check("random: ... all of it",
                          (m3 == 0) ? head_res.mem_addr : (m3 == 1) ? head1_res.mem_addr : head2_res.mem_addr,
                          exp_maddr(q_tag[m3], q_a[m3]));
                    n_triples++;
                end
                @(posedge clk);
                // what that edge did, to the model
                if (flush) begin
                    q_tag.delete(); q_a.delete(); q_done.delete(); n_flush++;
                end else begin
                    if (kill) begin                                  // the killed suffix leaves; its tags come back
                        n_kill++;
                        n_killed += q_tag.size() - kidx;
                        next_tag = q_tag[kidx];
                        while (q_tag.size() > kidx) begin
                            void'(q_tag.pop_back()); void'(q_a.pop_back()); void'(q_done.pop_back());
                        end
                    end
                    if (eng_wb.valid) begin
                        for (int i = 0; i < q_tag.size(); i++)
                            if (q_tag[i] == eng_wb.tag && q_done[i] < 0) begin q_done[i] = cyc; break; end
                    end
                    if (pop && q_tag.size() > 0 && pop_tag == q_tag[0]) begin
                        void'(q_tag.pop_front()); void'(q_a.pop_front()); void'(q_done.pop_front());
                    end
                    if (pop2 && q_tag.size() > 0 && pop2_tag == q_tag[0]) begin
                        void'(q_tag.pop_front()); void'(q_a.pop_front()); void'(q_done.pop_front());
                    end
                    if (pop3 && q_tag.size() > 0 && pop3_tag == q_tag[0]) begin
                        void'(q_tag.pop_front()); void'(q_a.pop_front()); void'(q_done.pop_front());
                    end
                end
                #1;
            end
            idle(); pop = 1'b0; pop2 = 1'b0; pop3 = 1'b0; flush = 1'b0;
            $display("qv_lsq_tb: random: %0d retirements checked, %0d flushes, %0d ops taken by the engine, %0d pairs, %0d triples",
                     n_pops, n_flush, seen_tags.size(), n_pairs, n_triples);
            check("random: memory ops retired third", b(n_triples > 0), 64'd1);
            $display("qv_lsq_tb: random: %0d stale-tag seconds, %0d stale-tag thirds (%0d cycles empty, %0d unknown)",
                     n_stale, n_stale3, n_empty, n_unk);
            check("random: stale-tag retirements", b(n_stale > 0 && n_stale3 > 0), 64'd1);
            check("random: retirements happened", b(n_pops > 500), 64'd1);
            check("random: flushes happened", b(n_flush > 5), 64'd1);
            check("random: pairs happened", b(n_pairs > 20), 64'd1);
            $display("qv_lsq_tb: random: %0d kills of %0d ops", n_kill, n_killed);
            check("random: kills happened", b(n_kill > 10), 64'd1);
        end

        $display("");
        $display("qv_lsq_tb: %0d passed, %0d failed", pass_count, fail_count);
        if (fail_count > 0) $display("qv_lsq_tb: FAILURES PRESENT");
        $finish;
    end

    // the engine sees the ops in dispatch order: every op it takes is the oldest dispatched one not yet taken
    // (checked against the queue's own record of what it pushed, tags in the order of the pushes)
    int pushed [$];
    always @(posedge clk) if (!rst) begin
        if (flush) pushed.delete();
        else begin
            // (O3) killed ops the engine never took leave the record of what is due
            if (kill) for (int i = pushed.size() - 1; i >= 0; i--) if (kill_vec[pushed[i]]) pushed.delete(i);
            if (req.valid) pushed.push_back(int'(req.tag));
            if (e_take) begin
                if (pushed.size() == 0) begin
                    fail_count++; $display("FAIL: the engine took an op nothing dispatched");
                end else begin
                    if (pushed[0] != int'(eng_req.tag)) begin
                        fail_count++; $display("FAIL: the engine took tag %0d, the oldest not taken is %0d", eng_req.tag, pushed[0]);
                    end
                    void'(pushed.pop_front());
                end
            end
        end
    end

    initial begin
        #2_000_000;
        $display("TIMEOUT");
        $finish;
    end
endmodule
