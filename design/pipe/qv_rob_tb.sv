// SPDX-License-Identifier: MIT

/*
 * qv_rob_tb -- standalone test for design/pipe/qv_rob.sv.
 *
 * Drives what the end-to-end pipeline can't reach yet (every ALU uop has
 * the same one-cycle latency and commits immediately, so a completed-
 * but-uncommitted entry is always the head): filling the ROB, completing
 * entries out of order (on any of the three writeback ports), looking up
 * non-head entries by tag, tag
 * wraparound -- including reusing an index whose previous occupant
 * completed -- the mispredict next-pc override, and flush. Run at
 * ROB_DEPTH=8, 4 and 2.
 *
 * (O3) Kills: the tail goes back to the entry after the branch, the kill
 * vector marks exactly the younger tags at every position of the pointers
 * (across the wrap too), an allocation in the kill cycle is dropped, the
 * branch may retire in its kill cycle, a flush beats a kill, and a
 * mispredict written back as recovered is marked so.
 */
module qv_rob_tb #(
    parameter int ROB_DEPTH = 8
);
    import qv_pkg::*;

    int   pass_count = 0;
    int   fail_count = 0;
    logic quiet_on_pass = 1'b1;
    `include "check_lib.sv"

    logic clk = 1'b0;
    always #5 clk = ~clk;
    logic rst = 1'b1;

    logic                    flush = 1'b0;
    logic                    alloc_valid = 1'b0;
    logic [63:0]             alloc_pc, alloc_next_pc;
    logic [31:0]             alloc_raw;
    logic [4:0]              alloc_rd;
    logic                    alloc_rd_wen;
    rob_ctrl_t               alloc_ctrl, head_ctrl;
    logic [QV_ROB_TAG_W-1:0] alloc_tag, head_tag;
    logic                    alloc_ready, empty;
    wb_t                     wb = '0, wb2 = '0, wb3 = '0;
    logic [QV_ROB_TAG_W-1:0] l1_tag = '0, l2_tag = '0;
    logic                    l1_complete, l2_complete;
    logic [63:0]             l1_value, l2_value;
    logic                    head_valid;
    rob_entry_t              head;
    logic                    pop = 1'b0, pop2 = 1'b0;
    logic                    head1_valid;            // O4: the entry behind the head
    rob_entry_t              head1;
    logic [QV_ROB_TAG_W-1:0] head1_tag;
    rob_ctrl_t               head1_ctrl;
    logic                    pop3 = 1'b0;            // W3e: the entry two behind the head, a third pop
    // W3f: the second and third allocations of a cycle, and the third uop's lookups
    logic                    alloc2_valid = 1'b0, alloc3_valid = 1'b0;
    logic [63:0]             alloc2_pc, alloc3_pc, alloc2_next_pc, alloc3_next_pc;
    logic [31:0]             alloc2_raw, alloc3_raw;
    logic [4:0]              alloc2_rd, alloc3_rd;
    logic                    alloc2_rd_wen, alloc3_rd_wen;
    rob_ctrl_t               alloc2_ctrl, alloc3_ctrl;
    logic [QV_ROB_TAG_W-1:0] alloc_tag1, alloc_tag2, l6_tag = '0, l7_tag = '0;
    logic                    alloc_ready2, alloc_ready3, l6_complete, l7_complete;
    logic [63:0]             l6_value, l7_value;
    logic                    head2_valid;
    rob_entry_t              head2;
    logic [QV_ROB_TAG_W-1:0] head2_tag;
    rob_ctrl_t               head2_ctrl;
    logic                    kill = 1'b0, wb_recover = 1'b0;       // O3
    logic [QV_ROB_TAG_W-1:0] kill_tag = '0;
    logic [(1<<QV_ROB_TAG_W)-1:0] kill_vec;

    qv_rob #(.ROB_DEPTH(ROB_DEPTH)) dut (
        .clk(clk), .rst(rst), .i_flush(flush),
        .i_alloc_valid(alloc_valid), .i_alloc_pc(alloc_pc), .i_alloc_raw(alloc_raw),
        .i_alloc_rd(alloc_rd), .i_alloc_rd_wen(alloc_rd_wen), .i_alloc_next_pc(alloc_next_pc),
        .i_alloc_ctrl(alloc_ctrl),
        .i_alloc2_valid(alloc2_valid), .i_alloc2_pc(alloc2_pc), .i_alloc2_raw(alloc2_raw), .i_alloc2_rd(alloc2_rd),
        .i_alloc2_rd_wen(alloc2_rd_wen), .i_alloc2_next_pc(alloc2_next_pc), .i_alloc2_ctrl(alloc2_ctrl),
        .o_alloc_tag1(alloc_tag1), .o_alloc_ready2(alloc_ready2),
        .i_alloc3_valid(alloc3_valid), .i_alloc3_pc(alloc3_pc), .i_alloc3_raw(alloc3_raw), .i_alloc3_rd(alloc3_rd),
        .i_alloc3_rd_wen(alloc3_rd_wen), .i_alloc3_next_pc(alloc3_next_pc), .i_alloc3_ctrl(alloc3_ctrl),
        .o_alloc_tag2(alloc_tag2), .o_alloc_ready3(alloc_ready3),
        .i_lookup6_tag(l6_tag), .o_lookup6_complete(l6_complete), .o_lookup6_value(l6_value),
        .i_lookup7_tag(l7_tag), .o_lookup7_complete(l7_complete), .o_lookup7_value(l7_value),
        .o_alloc_tag(alloc_tag), .o_alloc_ready(alloc_ready),
        .o_empty(empty), .i_wb(wb), .i_wb2(wb2), .i_wb3(wb3),
        .i_lookup1_tag(l1_tag), .o_lookup1_complete(l1_complete), .o_lookup1_value(l1_value),
        .i_lookup2_tag(l2_tag), .o_lookup2_complete(l2_complete), .o_lookup2_value(l2_value),
        .o_head_valid(head_valid), .o_head_entry(head), .o_head_tag(head_tag),
        .o_head_ctrl(head_ctrl), .i_commit_pop(pop),
        .o_head1_valid(head1_valid), .o_head1_entry(head1), .o_head1_tag(head1_tag), .o_head1_ctrl(head1_ctrl),
        .i_commit_pop2(pop2),
        .o_head2_valid(head2_valid), .o_head2_entry(head2), .o_head2_tag(head2_tag), .o_head2_ctrl(head2_ctrl),
        .i_commit_pop3(pop3),
        .i_kill(kill), .i_kill_tag(kill_tag), .o_kill_vec(kill_vec), .i_wb_recover(wb_recover)
    );

    // Entry n's fields are a pure function of n, so any slot can be
    // checked later without bookkeeping.
    function automatic logic [63:0] val_of(input int n); return 64'hA000_0000_0000_0000 + 64'(n * 17); endfunction

    int seq = 0;   // allocation sequence number
    logic [QV_ROB_TAG_W-1:0] tag_of [0:8*ROB_DEPTH+255];    // (O7) enough for every phase at any depth

    task automatic do_alloc();
        @(negedge clk);
        alloc_valid  = 1'b1;
        alloc_pc     = 64'h1000 + 64'(4 * seq);
        alloc_next_pc= 64'h1004 + 64'(4 * seq);
        alloc_raw    = 32'h5000_0000 + 32'(seq);
        alloc_rd     = 5'(seq % 31 + 1);
        alloc_rd_wen = seq[0];
        alloc_ctrl = '0;
        alloc_ctrl.csr_addr  = 12'(seq * 37);
        alloc_ctrl.serialize = seq[1];
        alloc_ctrl.cause     = 4'(seq);
        alloc_ctrl.rvfi_rs1  = 5'(seq % 7);
        alloc_ctrl.rvfi_rs2  = 5'(seq % 11);
        #1;
        tag_of[seq] = alloc_tag;
        @(posedge clk);
        #1;
        alloc_valid = 1'b0;
        seq++;
    endtask

    // (W3f) the entry fields of number n, as do_alloc makes them
    function automatic rob_ctrl_t ctrl_of(input int n);
        rob_ctrl_t c;
        c = '0;
        c.csr_addr  = 12'(n * 37);
        c.serialize = n[1];
        c.cause     = 4'(n);
        c.rvfi_rs1  = 5'(n % 7);
        c.rvfi_rs2  = 5'(n % 11);
        return c;
    endfunction
    // allocate k (1 to 3) in one cycle, as a dispatch group does (each slot only with the ones before it)
    task automatic do_alloc_n(input int k);
        @(negedge clk);
        alloc_valid  = 1'b1;
        alloc_pc     = 64'h1000 + 64'(4 * seq);       alloc_next_pc  = 64'h1004 + 64'(4 * seq);
        alloc_raw    = 32'h5000_0000 + 32'(seq);       alloc_rd       = 5'(seq % 31 + 1);
        alloc_rd_wen = seq[0];                          alloc_ctrl     = ctrl_of(seq);
        alloc2_valid = k >= 2;
        alloc2_pc    = 64'h1000 + 64'(4 * (seq + 1)); alloc2_next_pc = 64'h1004 + 64'(4 * (seq + 1));
        alloc2_raw   = 32'h5000_0000 + 32'(seq + 1);   alloc2_rd      = 5'((seq + 1) % 31 + 1);
        alloc2_rd_wen= (seq + 1) % 2 == 1;              alloc2_ctrl    = ctrl_of(seq + 1);
        alloc3_valid = k >= 3;
        alloc3_pc    = 64'h1000 + 64'(4 * (seq + 2)); alloc3_next_pc = 64'h1004 + 64'(4 * (seq + 2));
        alloc3_raw   = 32'h5000_0000 + 32'(seq + 2);   alloc3_rd      = 5'((seq + 2) % 31 + 1);
        alloc3_rd_wen= (seq + 2) % 2 == 1;              alloc3_ctrl    = ctrl_of(seq + 2);
        #1;
        tag_of[seq] = alloc_tag; tag_of[seq + 1] = alloc_tag1; tag_of[seq + 2] = alloc_tag2;
        @(posedge clk);
        #1;
        alloc_valid = 1'b0; alloc2_valid = 1'b0; alloc3_valid = 1'b0;
        seq += k;
    endtask

    task automatic do_complete(input int n);
        @(negedge clk);
        wb       = '0;
        wb.valid = 1'b1;
        wb.tag   = tag_of[n];
        wb.value = val_of(n);
        @(posedge clk);
        #1;
        wb = '0;
    endtask

    task automatic check_lookup(input string tag, input int n, input logic exp_complete);
        l1_tag = tag_of[n];
        l2_tag = tag_of[n];
        #1;
        check($sformatf("%s: entry %0d complete (port 1)", tag, n), {63'b0, l1_complete}, {63'b0, exp_complete});
        check($sformatf("%s: entry %0d complete (port 2)", tag, n), {63'b0, l2_complete}, {63'b0, exp_complete});
        if (exp_complete) begin
            check($sformatf("%s: entry %0d value (port 1)", tag, n), l1_value, val_of(n));
            check($sformatf("%s: entry %0d value (port 2)", tag, n), l2_value, val_of(n));
        end
    endtask

    task automatic pop_and_check(input string tag, input int n);
        #1;
        check($sformatf("%s: head %0d valid", tag, n), {63'b0, head_valid}, 64'd1);
        check($sformatf("%s: head %0d complete", tag, n), {63'b0, head.complete}, 64'd1);
        check($sformatf("%s: head %0d tag", tag, n), {60'b0, head_tag}, {60'b0, tag_of[n]});
        check($sformatf("%s: head %0d pc", tag, n), head.pc, 64'h1000 + 64'(4 * n));
        check($sformatf("%s: head %0d next_pc", tag, n), head.next_pc, 64'h1004 + 64'(4 * n));
        check($sformatf("%s: head %0d raw", tag, n), {32'b0, head.raw}, 64'h5000_0000 + 64'(n));
        check($sformatf("%s: head %0d rd", tag, n), {59'b0, head.rd}, 64'(n % 31 + 1));
        check($sformatf("%s: head %0d rd_wen", tag, n), {63'b0, head.rd_wen}, 64'(n % 2));
        check($sformatf("%s: head %0d value", tag, n), head.value, val_of(n));
        check($sformatf("%s: head %0d ctrl rvfi_rs1", tag, n), {59'b0, head_ctrl.rvfi_rs1}, 64'(n % 7));
        check($sformatf("%s: head %0d ctrl rvfi_rs2", tag, n), {59'b0, head_ctrl.rvfi_rs2}, 64'(n % 11));
        check($sformatf("%s: head %0d ctrl csr_addr", tag, n), {52'b0, head_ctrl.csr_addr}, {52'b0, 12'(n * 37)});
        check($sformatf("%s: head %0d ctrl serialize", tag, n), {63'b0, head_ctrl.serialize}, 64'((n >> 1) & 1));
        check($sformatf("%s: head %0d ctrl cause", tag, n), {60'b0, head_ctrl.cause}, 64'(n % 16));
        @(negedge clk);
        pop = 1'b1;
        @(posedge clk);
        #1;
        pop = 1'b0;
    endtask

    int i, base, n3;

    initial begin
        repeat (2) @(posedge clk);
        #1 rst = 1'b0;
        #1;
        check("reset: empty", {63'b0, empty}, 64'd1);
        check("reset: ready", {63'b0, alloc_ready}, 64'd1);
        check("reset: no head", {63'b0, head_valid}, 64'd0);

        // a pop while empty is ignored, not an underflow
        @(negedge clk);
        pop = 1'b1;
        repeat (2) @(posedge clk);
        #1;
        pop = 1'b0;
        check("empty pop: still empty", {63'b0, empty}, 64'd1);
        check("empty pop: still ready", {63'b0, alloc_ready}, 64'd1);
        check("empty pop: next tag still 0", {60'b0, alloc_tag}, 64'd0);

        // ---- fill to full, nothing completed ----
        for (i = 0; i < ROB_DEPTH; i++) begin
            #1;
            check($sformatf("fill: ready before entry %0d", i), {63'b0, alloc_ready}, 64'd1);
            do_alloc();
        end
        check("fill: not ready when full", {63'b0, alloc_ready}, 64'd0);
        check("fill: not empty", {63'b0, empty}, 64'd0);
        for (i = 0; i < ROB_DEPTH; i++)
            check($sformatf("fill: tag %0d", i), {60'b0, tag_of[i]}, 64'(i));
        // an allocation attempt while full is refused
        @(negedge clk);
        alloc_valid = 1'b1;
        @(posedge clk); #1;
        alloc_valid = 1'b0;
        check("full: refused allocation didn't move the tail", {60'b0, alloc_tag}, 64'(ROB_DEPTH));

        // ---- complete out of order (youngest first) ----
        for (i = ROB_DEPTH - 1; i >= 0; i--) begin
            do_complete(i);
            check_lookup($sformatf("ooo after %0d", i), i, 1'b1);
            if (i > 0) check_lookup($sformatf("ooo after %0d", i), i - 1, 1'b0);
            #1;
            check($sformatf("ooo: head not complete until entry 0 is (after %0d)", i),
                  {63'b0, head.complete}, 64'(i == 0));
        end
        // every non-head entry readable by tag
        for (i = 0; i < ROB_DEPTH; i++) check_lookup("all complete", i, 1'b1);

        // ---- commit in order ----
        for (i = 0; i < ROB_DEPTH / 2; i++) pop_and_check("commit", i);
        #1;
        check("partial drain: ready again", {63'b0, alloc_ready}, 64'd1);
        // remaining (older-index) entries still readable after the head moved
        for (i = ROB_DEPTH / 2; i < ROB_DEPTH; i++) check_lookup("after partial drain", i, 1'b1);

        // ---- wraparound: reuse indices whose previous occupant completed ----
        base = seq;
        for (i = 0; i < ROB_DEPTH / 2; i++) begin
            do_alloc();
            check_lookup("wrap: fresh entry not complete", base + i, 1'b0);
        end
        check("wrap: full again", {63'b0, alloc_ready}, 64'd0);
        for (i = 0; i < ROB_DEPTH / 2; i++)
            check($sformatf("wrap: tag %0d carries the wrap bit", base + i), {60'b0, tag_of[base + i]},
                  64'(ROB_DEPTH + i));
        // complete the wrapped entries in reverse, drain everything in order
        for (i = ROB_DEPTH / 2 - 1; i >= 0; i--) do_complete(base + i);
        for (i = ROB_DEPTH / 2; i < seq; i++) pop_and_check("drain", i);
        #1;
        check("drain: empty", {63'b0, empty}, 64'd1);

        // ---- mispredict: resolved next pc replaces the prediction ----
        base = seq;
        do_alloc();                                      // base: will mispredict
        do_alloc();                                      // base+1: completes normally
        @(negedge clk);
        wb = '0; wb.valid = 1'b1; wb.tag = tag_of[base]; wb.value = val_of(base);
        wb.mispredict = 1'b1; wb.next_pc = 64'hDEAD_BEE0;
        @(posedge clk); #1;
        wb = '0;
        @(negedge clk);
        wb = '0; wb.valid = 1'b1; wb.tag = tag_of[base + 1]; wb.value = val_of(base + 1);
        wb.next_pc = 64'hBAD0;                           // ignored without mispredict
        @(posedge clk); #1;
        wb = '0;
        check("mispredict: head flagged", {63'b0, head.mispredict}, 64'd1);
        check("mispredict: head next_pc resolved", head.next_pc, 64'hDEAD_BEE0);
        check("mispredict: value still written", head.value, val_of(base));
        @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;
        check("normal: head not flagged", {63'b0, head.mispredict}, 64'd0);
        check("normal: predicted next_pc kept", head.next_pc, 64'h1004 + 64'(4 * (base + 1)));
        @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;
        // every slot, including the one that mispredicted, comes back clean
        for (i = 0; i < ROB_DEPTH; i++) begin
            do_alloc();
            do_complete(seq - 1);
            #1;
            check($sformatf("reuse %0d: not flagged", i), {63'b0, head.mispredict}, 64'd0);
            check($sformatf("reuse %0d: predicted next_pc", i), head.next_pc, 64'h1004 + 64'(4 * (seq - 1)));
            @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;
        end

        // ---- the second (slow) writeback port ----
        base = seq;
        do_alloc();                                      // base: completes on port 2
        do_alloc();                                      // base+1: completes on port 1, same cycle
        @(negedge clk);
        wb  = '0; wb.valid  = 1'b1; wb.tag  = tag_of[base + 1]; wb.value  = val_of(base + 1);
        wb2 = '0; wb2.valid = 1'b1; wb2.tag = tag_of[base];     wb2.value = val_of(base);
        wb2.mispredict = 1'b1; wb2.next_pc = 64'hBAD0;   // port 2 never redirects: ignored
        @(posedge clk); #1;
        wb = '0; wb2 = '0;
        check_lookup("port 2", base, 1'b1);
        check_lookup("port 1 same cycle", base + 1, 1'b1);
        #1;
        check("port 2: head complete", {63'b0, head.complete}, 64'd1);
        check("port 2: head value", head.value, val_of(base));
        check("port 2: never a mispredict", {63'b0, head.mispredict}, 64'd0);
        check("port 2: predicted next_pc kept", head.next_pc, 64'h1004 + 64'(4 * base));
        @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;
        @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;
        // port 2 is ignored during a flush, like port 1
        base = seq;
        do_alloc();
        @(negedge clk);
        wb2 = '0; wb2.valid = 1'b1; wb2.tag = tag_of[base]; wb2.value = 64'hDEAD;
        flush = 1'b1;
        @(posedge clk); #1;
        wb2 = '0; flush = 1'b0;
        do_alloc();                                      // reuses the flushed index
        #1;
        check("port 2 during flush: reused entry not complete", {63'b0, head.complete}, 64'd0);
        @(negedge clk);
        wb = '0; wb.valid = 1'b1; wb.tag = tag_of[seq - 1]; wb.value = val_of(seq - 1);
        @(posedge clk); #1;
        wb = '0;
        @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;

        // ---- the third (slow) writeback port: every port at once ----
        // (a 2-entry ROB can only hold two, so it drives ports 3 and 1)
        base = seq;
        n3   = (ROB_DEPTH >= 4) ? 3 : 2;
        for (i = 0; i < n3; i++) do_alloc();
        @(negedge clk);
        wb  = '0; wb.valid  = 1'b1; wb.tag  = tag_of[base + n3 - 1]; wb.value  = val_of(base + n3 - 1);
        wb3 = '0; wb3.valid = 1'b1; wb3.tag = tag_of[base];          wb3.value = val_of(base);
        wb3.mispredict = 1'b1; wb3.next_pc = 64'hBAD0;   // port 3 never redirects: ignored
        if (n3 == 3) begin
            wb2 = '0; wb2.valid = 1'b1; wb2.tag = tag_of[base + 1]; wb2.value = val_of(base + 1);
        end
        @(posedge clk); #1;
        wb = '0; wb2 = '0; wb3 = '0;
        for (i = 0; i < n3; i++) check_lookup("every port, one cycle", base + i, 1'b1);
        #1;
        check("port 3: head complete", {63'b0, head.complete}, 64'd1);
        check("port 3: never a mispredict", {63'b0, head.mispredict}, 64'd0);
        check("port 3: predicted next_pc kept", head.next_pc, 64'h1004 + 64'(4 * base));
        for (i = 0; i < n3; i++) begin @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0; end
        // port 3 is ignored during a flush, like the others
        base = seq;
        do_alloc();
        @(negedge clk);
        wb3 = '0; wb3.valid = 1'b1; wb3.tag = tag_of[base]; wb3.value = 64'hDEAD;
        flush = 1'b1;
        @(posedge clk); #1;
        wb3 = '0; flush = 1'b0;
        do_alloc();                                      // reuses the flushed index
        #1;
        check("port 3 during flush: reused entry not complete", {63'b0, head.complete}, 64'd0);
        @(negedge clk);
        wb = '0; wb.valid = 1'b1; wb.tag = tag_of[seq - 1]; wb.value = val_of(seq - 1);
        @(posedge clk); #1;
        wb = '0;
        @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;

        // ---- flush with the head popping the same cycle ----
        base = seq;
        for (i = 0; i < 3; i++) do_alloc();
        do_complete(base);
        @(negedge clk);
        flush = 1'b1;
        pop   = 1'b1;
        @(posedge clk); #1;
        flush = 1'b0;
        pop   = 1'b0;
        check("flush: empty", {63'b0, empty}, 64'd1);
        check("flush: ready", {63'b0, alloc_ready}, 64'd1);
        // tags wrap modulo 2*ROB_DEPTH (index + wrap bit), not modulo 2^QV_ROB_TAG_W
        check("flush: next tag follows the popped head", {60'b0, alloc_tag},
              64'((int'(tag_of[base]) + 1) % (2 * ROB_DEPTH)));
        // allocation after a flush lands as a fresh, incomplete entry at the head
        do_alloc();
        #1;
        check("post-flush: head valid", {63'b0, head_valid}, 64'd1);
        check("post-flush: head not complete", {63'b0, head.complete}, 64'd0);
        check("post-flush: head is the new entry", head.pc, 64'h1000 + 64'(4 * (seq - 1)));

        // ---- O4: the entry behind the head, and two pops in one cycle ----
        check("one entry: nothing behind the head", {63'b0, head1_valid}, 64'd0);
        do_complete(seq - 1);
        @(negedge clk); pop = 1'b1; pop2 = 1'b1; @(posedge clk); #1; pop = 1'b0; pop2 = 1'b0;   // a second pop alone
        check("a second pop with one entry pops one", {63'b0, empty}, 64'd1);
        base = seq;
        do_alloc(); do_alloc();
        #1;
        check("two entries: one behind the head", {63'b0, head1_valid}, 64'd1);
        check("behind the head: its tag", {60'b0, head1_tag}, {60'b0, tag_of[base + 1]});
        check("behind the head: its pc", head1.pc, 64'h1000 + 64'(4 * (base + 1)));
        check("behind the head: its raw", {32'b0, head1.raw}, 64'h5000_0000 + 64'(base + 1));
        check("behind the head: its rd", {59'b0, head1.rd}, 64'((base + 1) % 31 + 1));
        check("behind the head: its ctrl", {59'b0, head1_ctrl.rvfi_rs1}, 64'((base + 1) % 7));
        check("behind the head: not complete yet", {63'b0, head1.complete}, 64'd0);
        do_complete(base + 1);
        #1;
        check("behind the head: complete", {63'b0, head1.complete}, 64'd1);
        check("behind the head: its value", head1.value, val_of(base + 1));
        do_complete(base);
        @(negedge clk); pop = 1'b1; pop2 = 1'b1; @(posedge clk); #1; pop = 1'b0; pop2 = 1'b0;
        check("two pops: empty", {63'b0, empty}, 64'd1);
        check("two pops: the next tag is two past the old head", {60'b0, alloc_tag},
              64'((int'(tag_of[base]) + 2) % (2 * ROB_DEPTH)));
        // a second pop without the first pops nothing
        base = seq;
        do_alloc(); do_alloc();
        do_complete(base); do_complete(base + 1);
        @(negedge clk); pop2 = 1'b1; @(posedge clk); #1; pop2 = 1'b0;
        check("a second pop alone: the head stays", {60'b0, head_tag}, {60'b0, tag_of[base]});
        // two pops and a flush in the same cycle: the tail follows the head past both
        @(negedge clk); pop = 1'b1; pop2 = 1'b1; flush = 1'b1; @(posedge clk); #1;
        pop = 1'b0; pop2 = 1'b0; flush = 1'b0;
        check("two pops and a flush: empty", {63'b0, empty}, 64'd1);
        check("two pops and a flush: the tail is past both", {60'b0, alloc_tag},
              64'((int'(tag_of[base]) + 2) % (2 * ROB_DEPTH)));

        // ---- W3f: three allocations in one cycle, and the third uop's lookups ----
        if (ROB_DEPTH >= 4) begin
            check("empty: room for three", {63'b0, alloc_ready3}, 64'd1);
            base = seq;
            do_alloc_n(3);
            check("three allocations: tags in order", 64'(alloc_tag), 64'((int'(tag_of[base]) + 3) % (2 * ROB_DEPTH)));
            check("three allocations: the second's tag", 64'(tag_of[base + 1]),
                  64'((int'(tag_of[base]) + 1) % (2 * ROB_DEPTH)));
            check("three allocations: the third's tag", 64'(tag_of[base + 2]),
                  64'((int'(tag_of[base]) + 2) % (2 * ROB_DEPTH)));
            check("three allocations: the head is the first", head.pc, 64'h1000 + 64'(4 * base));
            check("three allocations: two behind it the third", head2.pc, 64'h1000 + 64'(4 * (base + 2)));
            check("three allocations: its raw", {32'b0, head2.raw}, 64'h5000_0000 + 64'(base + 2));
            check("three allocations: its rd", {59'b0, head2.rd}, 64'((base + 2) % 31 + 1));
            check("three allocations: its ctrl", {59'b0, head2_ctrl.rvfi_rs2}, 64'((base + 2) % 11));
            do_complete(base + 2);
            l6_tag = tag_of[base + 2]; l7_tag = tag_of[base + 1];
            #1;
            check("lookup 6: complete", {63'b0, l6_complete}, 64'd1);
            check("lookup 6: its value", l6_value, val_of(base + 2));
            check("lookup 7: not complete", {63'b0, l7_complete}, 64'd0);
            do_complete(base); do_complete(base + 1);
            #1;
            check("lookup 7: complete", {63'b0, l7_complete}, 64'd1);
            check("lookup 7: its value", l7_value, val_of(base + 1));
            @(negedge clk); pop = 1'b1; pop2 = 1'b1; pop3 = 1'b1; @(posedge clk); #1;
            pop = 1'b0; pop2 = 1'b0; pop3 = 1'b0;
            check("three allocated, three retired: empty", {63'b0, empty}, 64'd1);
            // fill to DEPTH - 2: room for two but not three; a third allocation then is refused
            base = seq;
            for (i = 0; i < ROB_DEPTH - 2; i++) do_alloc();
            #1;
            check("DEPTH - 2 entries: room for two", {63'b0, alloc_ready2}, 64'd1);
            check("DEPTH - 2 entries: no room for three", {63'b0, alloc_ready3}, 64'd0);
            do_alloc_n(3);                               // takes two, the third is refused
            seq--;                                       // (its number is not used)
            #1;
            check("a third allocation without room: the ROB is full", {63'b0, alloc_ready}, 64'd0);
            for (i = 0; i < ROB_DEPTH; i++) do_complete(base + i);
            @(negedge clk); flush = 1'b1; @(posedge clk); #1; flush = 1'b0;
            check("flushed: empty", {63'b0, empty}, 64'd1);
        end

        // ---- W3e: the entry two behind the head, and three pops in one cycle ----
        if (ROB_DEPTH >= 4) begin
            base = seq;
            do_alloc(); do_alloc();
            #1;
            check("two entries: nothing two behind the head", {63'b0, head2_valid}, 64'd0);
            do_complete(base); do_complete(base + 1);
            @(negedge clk); pop = 1'b1; pop2 = 1'b1; pop3 = 1'b1; @(posedge clk); #1;
            pop = 1'b0; pop2 = 1'b0; pop3 = 1'b0;
            check("a third pop with two entries pops two", {63'b0, empty}, 64'd1);
            base = seq;
            do_alloc(); do_alloc(); do_alloc();
            #1;
            check("three entries: one two behind the head", {63'b0, head2_valid}, 64'd1);
            check("two behind the head: its tag", 64'(head2_tag), 64'(tag_of[base + 2]));
            check("two behind the head: its pc", head2.pc, 64'h1000 + 64'(4 * (base + 2)));
            check("two behind the head: its raw", {32'b0, head2.raw}, 64'h5000_0000 + 64'(base + 2));
            check("two behind the head: its rd", {59'b0, head2.rd}, 64'((base + 2) % 31 + 1));
            check("two behind the head: its ctrl", {59'b0, head2_ctrl.rvfi_rs1}, 64'((base + 2) % 7));
            check("two behind the head: not complete yet", {63'b0, head2.complete}, 64'd0);
            do_complete(base + 2);
            #1;
            check("two behind the head: complete", {63'b0, head2.complete}, 64'd1);
            check("two behind the head: its value", head2.value, val_of(base + 2));
            do_complete(base); do_complete(base + 1);
            // a third pop without the second pops one
            @(negedge clk); pop = 1'b1; pop3 = 1'b1; @(posedge clk); #1; pop = 1'b0; pop3 = 1'b0;
            check("a third pop without the second: one leaves", 64'(head_tag), 64'(tag_of[base + 1]));
            base = seq;
            do_alloc();
            do_complete(base);
            @(negedge clk); pop = 1'b1; pop2 = 1'b1; pop3 = 1'b1; @(posedge clk); #1;
            pop = 1'b0; pop2 = 1'b0; pop3 = 1'b0;
            check("three pops: empty", {63'b0, empty}, 64'd1);
            check("three pops: the next tag is three past the old head", 64'(alloc_tag),
                  64'((int'(tag_of[base - 2]) + 3) % (2 * ROB_DEPTH)));
            // three pops and a flush in the same cycle: the tail follows the head past all three
            base = seq;
            do_alloc(); do_alloc(); do_alloc();
            do_complete(base); do_complete(base + 1); do_complete(base + 2);
            @(negedge clk); pop = 1'b1; pop2 = 1'b1; pop3 = 1'b1; flush = 1'b1; @(posedge clk); #1;
            pop = 1'b0; pop2 = 1'b0; pop3 = 1'b0; flush = 1'b0;
            check("three pops and a flush: empty", {63'b0, empty}, 64'd1);
            check("three pops and a flush: the tail is past all three", 64'(alloc_tag),
                  64'((int'(tag_of[base]) + 3) % (2 * ROB_DEPTH)));
        end

        // ---- O3: kill everything younger than a branch, at every position of the pointers ----
        for (int r = 0; r < 2 * ROB_DEPTH; r++) begin
            int nk, bad;
            nk = (ROB_DEPTH < 3) ? ROB_DEPTH : 3;
            base = seq;
            for (i = 0; i < nk; i++) do_alloc();
            @(negedge clk);
            kill = 1'b1; kill_tag = tag_of[base];
            alloc_valid = 1'b1;                          // an allocation in the kill cycle is dropped
            #1;
            bad = 0;
            for (int t = 0; t < (1 << QV_ROB_TAG_W); t++) begin
                logic exp;
                exp = 1'b0;
                for (int j = 1; j < nk; j++) if (QV_ROB_TAG_W'(t) == tag_of[base + j]) exp = 1'b1;
                if (kill_vec[t] !== exp) bad++;
            end
            check($sformatf("kill %0d: the vector marks exactly the younger tags", r), 64'(bad), 64'd0);
            @(posedge clk); #1;
            kill = 1'b0; alloc_valid = 1'b0;
            check($sformatf("kill %0d: nothing is left behind the branch", r), {63'b0, head1_valid}, 64'd0);
            check($sformatf("kill %0d: the branch is the head", r), {60'b0, head_tag}, {60'b0, tag_of[base]});
            check($sformatf("kill %0d: the next tag is the one after the branch", r), {60'b0, alloc_tag},
                  64'((int'(tag_of[base]) + 1) % (2 * ROB_DEPTH)));
            check($sformatf("kill %0d: no kill, no vector", r), 64'(kill_vec), 64'd0);
            seq = base + 1;                              // the killed entries' numbers (and tags) are reused
            do_complete(base);
            @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;
        end
        // the branch is the head and retires in its kill cycle
        base = seq;
        do_alloc(); do_alloc();
        do_complete(base);
        @(negedge clk); kill = 1'b1; kill_tag = tag_of[base]; pop = 1'b1; @(posedge clk); #1;
        kill = 1'b0; pop = 1'b0;
        check("kill as the branch retires: empty", {63'b0, empty}, 64'd1);
        check("kill as the branch retires: the next tag is the one after it", {60'b0, alloc_tag},
              64'((int'(tag_of[base]) + 1) % (2 * ROB_DEPTH)));
        seq = base + 1;
        // a flush beats a kill
        base = seq;
        do_alloc(); do_alloc();
        @(negedge clk); kill = 1'b1; kill_tag = tag_of[base]; flush = 1'b1; @(posedge clk); #1;
        kill = 1'b0; flush = 1'b0;
        check("flush and kill: empty", {63'b0, empty}, 64'd1);
        check("flush and kill: the tail is back at the head", {60'b0, alloc_tag}, {60'b0, tag_of[base]});
        seq = base;
        // a mispredict recovered at execute is marked; a new allocation clears the mark
        base = seq;
        do_alloc();
        @(negedge clk);
        wb = '0; wb.valid = 1'b1; wb.tag = tag_of[base]; wb.value = val_of(base); wb.mispredict = 1'b1;
        wb.next_pc = 64'h7777_0000; wb_recover = 1'b1;
        @(posedge clk); #1;
        wb = '0; wb_recover = 1'b0;
        check("recovered: mispredict", {63'b0, head.mispredict}, 64'd1);
        check("recovered: marked", {63'b0, head.recovered}, 64'd1);
        check("recovered: the resolved next pc", head.next_pc, 64'h7777_0000);
        @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;
        // every slot allocated again (that one too) starts unmarked, before any writeback
        for (int k = 0; k < ROB_DEPTH; k++) do_alloc();
        for (int k = 0; k < ROB_DEPTH; k++) begin
            #1 check("a reused slot: not marked", {63'b0, head.recovered}, 64'd0);
            @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;
        end
        base = seq;
        do_alloc();
        @(negedge clk);
        wb = '0; wb.valid = 1'b1; wb.tag = tag_of[base]; wb.value = val_of(base); wb.mispredict = 1'b1;
        @(posedge clk); #1;
        wb = '0;
        check("a mispredict not recovered: not marked", {63'b0, head.recovered}, 64'd0);
        @(negedge clk); pop = 1'b1; @(posedge clk); #1; pop = 1'b0;

        $display("");
        $display("qv_rob_tb (ROB_DEPTH=%0d): %0d passed, %0d failed", ROB_DEPTH, pass_count, fail_count);
        if (fail_count > 0) $display("qv_rob_tb: FAILURES PRESENT");
        $finish;
    end

    initial begin
        #200000;
        $display("TIMEOUT: qv_rob_tb");
        $finish;
    end
endmodule
