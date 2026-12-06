// SPDX-License-Identifier: MIT

/*
 * qv_fifo -- the instruction queue: up to three pushes and three pops a cycle (W3f: the third of each; O4: the second).
 *
 * Width-generic over plain bit vectors rather than a struct-typed
 * parameter (callers pass $bits(qv_pkg::fe_instr_t) and cast at the
 * boundary) -- the portable choice across iverilog, Verilator and
 * yosys-slang. Storage is only ever read or written a whole element at a
 * time; iverilog crashes elaborating `array[i].field` on an array of
 * packed structs.
 *
 * Contract: push1 only with push0, and only while o_push_ready (room for
 * two); push0 alone needs o_push_ready1 (room for one); push2 only with push1,
 * and only while o_push_ready3 (room for three). A pop while empty is
 * ignored. DEPTH must be a power of two (pointers wrap naturally).
 */
module qv_fifo #(
    parameter int WIDTH = 8,
    parameter int DEPTH = 4
) (
    input  logic             clk,
    input  logic             rst,
    input  logic             i_flush,

    input  logic             i_push0_valid,
    input  logic [WIDTH-1:0] i_push0_data,
    input  logic             i_push1_valid,
    input  logic [WIDTH-1:0] i_push1_data,
    output logic             o_push_ready,
    output logic             o_push_ready1,
    input  logic             i_push2_valid = 1'b0,     // W3f: a third push (with the first two)
    input  logic [WIDTH-1:0] i_push2_data = '0,
    output logic             o_push_ready3,

    output logic             o_head_valid,
    output logic [WIDTH-1:0] o_head_data,
    input  logic             i_pop,
    // O4: the entry behind the head (valid when there are two), and a second pop (with the first) that takes it too
    output logic             o_head1_valid,
    output logic [WIDTH-1:0] o_head1_data,
    input  logic             i_pop2 = 1'b0,
    // W3f: the entry two behind the head (valid when there are three), and a third pop (with the first two)
    output logic             o_head2_valid,
    output logic [WIDTH-1:0] o_head2_data,
    input  logic             i_pop3 = 1'b0
);
    localparam int PTR_W = $clog2(DEPTH);
    localparam int CNT_W = $clog2(DEPTH + 1);

    logic [WIDTH-1:0] mem [0:DEPTH-1];
    logic [PTR_W-1:0] rd_q, wr_q;
    logic [CNT_W-1:0] count_q;

    wire pop  = i_pop && (count_q != '0);
    wire pop2 = pop && i_pop2 && (count_q >= CNT_W'(2));
    wire pop3 = pop2 && i_pop3 && (DEPTH >= 3) && (count_q >= CNT_W'(3));
    wire [CNT_W-1:0] n_push = CNT_W'(i_push0_valid) + CNT_W'(i_push1_valid) + CNT_W'(i_push2_valid);
    wire [CNT_W-1:0] n_pop  = CNT_W'(pop) + CNT_W'(pop2) + CNT_W'(pop3);

    assign o_push_ready = (count_q <= CNT_W'(DEPTH - 2));
    assign o_push_ready1 = (count_q <= CNT_W'(DEPTH - 1));
    assign o_head_valid = (count_q != '0);
    assign o_head_data  = mem[rd_q];
    assign o_head1_valid = (count_q >= CNT_W'(2));
    assign o_head1_data  = mem[rd_q + PTR_W'(1)];
    assign o_push_ready3 = (DEPTH >= 3) && (count_q <= CNT_W'(DEPTH - 3));
    assign o_head2_valid = (DEPTH >= 3) && (count_q >= CNT_W'(3));
    assign o_head2_data  = mem[rd_q + PTR_W'(2)];

    always_ff @(posedge clk) begin
        if (rst || i_flush) begin
            rd_q    <= '0;
            wr_q    <= '0;
            count_q <= '0;
        end else begin
            if (i_push0_valid) mem[wr_q] <= i_push0_data;
            if (i_push1_valid) mem[wr_q + PTR_W'(1)] <= i_push1_data;
            if (i_push2_valid) mem[wr_q + PTR_W'(2)] <= i_push2_data;
            wr_q    <= wr_q + PTR_W'(n_push);
            if (pop) rd_q <= rd_q + PTR_W'(n_pop);
            count_q <= count_q + n_push - n_pop;
        end
    end
endmodule
