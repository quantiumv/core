// SPDX-License-Identifier: MIT

/*
 * qv_fifo_tb -- the instruction queue against a model queue: random pushes of zero to three (as the room signals
 * allow) and pops of zero to three, with flushes; every cycle the three head views (valid and data), the room
 * signals and the count. DEPTH 2, 4 or 8 (with 2 a third push or pop never happens).
 */
`timescale 1ns/1ps
module qv_fifo_tb;
    parameter int DEPTH = 8;
    parameter int SEED  = 1;
    localparam int W = 16;

    logic clk = 1'b0, rst = 1'b1, flush = 1'b0;
    always #5 clk = ~clk;

    logic         p0 = 1'b0, p1 = 1'b0, p2 = 1'b0, pop = 1'b0, pop2 = 1'b0, pop3 = 1'b0;
    logic [W-1:0] d0 = '0, d1 = '0, d2 = '0;
    logic         ready, ready1, ready3, hv, hv1, hv2;
    logic [W-1:0] hd, hd1, hd2;

    qv_fifo #(.WIDTH(W), .DEPTH(DEPTH)) dut (
        .clk(clk), .rst(rst), .i_flush(flush),
        .i_push0_valid(p0), .i_push0_data(d0), .i_push1_valid(p1), .i_push1_data(d1),
        .o_push_ready(ready), .o_push_ready1(ready1),
        .i_push2_valid(p2), .i_push2_data(d2), .o_push_ready3(ready3),
        .o_head_valid(hv), .o_head_data(hd), .i_pop(pop),
        .o_head1_valid(hv1), .o_head1_data(hd1), .i_pop2(pop2),
        .o_head2_valid(hv2), .o_head2_data(hd2), .i_pop3(pop3)
    );

    int pass_count = 0, fail_count = 0;
    task automatic check(input string name, input logic [63:0] got, input logic [63:0] exp);
        if (got === exp) pass_count++;
        else begin
            fail_count++;
            if (fail_count <= 10) $display("FAIL: %s -- expected %h, got %h", name, exp, got);
        end
    endtask

    logic [W-1:0] q [$];
    int n3push = 0, n3pop = 0, seq = 0;

    initial begin
        begin int s; s = SEED; void'($urandom(s)); end
        repeat (2) @(posedge clk);
        rst = 1'b0;
        for (int cyc = 0; cyc < 20000; cyc++) begin
            int np, nq;
            @(negedge clk);
            // the room signals and the views, against the model
            check("room for one", 64'(ready1), 64'(q.size() <= DEPTH - 1));
            check("room for two", 64'(ready), 64'(q.size() <= DEPTH - 2));
            check("room for three", 64'(ready3), 64'(DEPTH >= 3 && q.size() <= DEPTH - 3));
            check("head valid", 64'(hv), 64'(q.size() >= 1));
            check("head1 valid", 64'(hv1), 64'(q.size() >= 2));
            check("head2 valid", 64'(hv2), 64'(DEPTH >= 3 && q.size() >= 3));
            if (q.size() >= 1) check("head data", 64'(hd), 64'(q[0]));
            if (q.size() >= 2) check("head1 data", 64'(hd1), 64'(q[1]));
            if (q.size() >= 3) check("head2 data", 64'(hd2), 64'(q[2]));
            // this cycle's pushes (as the room allows) and pops (any request: the queue ignores what it cannot do)
            np = $urandom_range(0, 3);
            if (np == 3 && !ready3) np = 2;
            if (np == 2 && !ready)  np = 1;
            if (np == 1 && !ready1) np = 0;
            p0 = np >= 1; p1 = np >= 2; p2 = np >= 3;
            d0 = W'(seq); d1 = W'(seq + 1); d2 = W'(seq + 2);
            nq = $urandom_range(0, 3);
            pop = nq >= 1; pop2 = nq >= 2; pop3 = nq >= 3;
            if ($urandom_range(0, 7) == 0) begin pop = 1'b0; pop3 = 1'b1; end        // a third pop alone does nothing
            if (nq == 3 && $urandom_range(0, 7) == 0) pop2 = 1'b0;              // ... nor one without the second
            flush = ($urandom_range(0, 299) == 0);
            @(posedge clk);
            #1;
            if (flush) q.delete();
            else begin
                int taken;
                taken = 0;
                if (pop && q.size() >= 1) begin
                    taken = 1;
                    if (pop2 && q.size() >= 2) begin
                        taken = 2;
                        if (pop3 && q.size() >= 3) taken = 3;
                    end
                end
                if (taken == 3) n3pop++;
                repeat (taken) void'(q.pop_front());
                if (p0) q.push_back(d0);
                if (p1) q.push_back(d1);
                if (p2) begin q.push_back(d2); n3push++; end
                seq += np;
            end
            p0 = 1'b0; p1 = 1'b0; p2 = 1'b0; pop = 1'b0; pop2 = 1'b0; pop3 = 1'b0; flush = 1'b0;
        end
        $display("qv_fifo_tb (DEPTH=%0d): %0d three-wide pushes, %0d three-wide pops", DEPTH, n3push, n3pop);
        if (DEPTH >= 4) check("three-wide pushes and pops happened", 64'(n3push > 100 && n3pop > 100), 64'd1);
        else            check("no three-wide push or pop at DEPTH 2", 64'(n3push + n3pop), 64'd0);
        $display("");
        $display("qv_fifo_tb (DEPTH=%0d): %0d passed, %0d failed", DEPTH, pass_count, fail_count);
        if (fail_count > 0) $display("qv_fifo_tb: FAILURES PRESENT");
        $finish;
    end
endmodule
