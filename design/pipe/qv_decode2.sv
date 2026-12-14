// SPDX-License-Identifier: MIT

/*
 * qv_decode2 -- O4c: the decode stage of a core that dispatches two instructions a cycle (W3f: or three, SLOTS 3). It
 * holds up to SLOTS decoded uops (slot 0 the oldest, then the next ones in program order; a slot only when the ones
 * before it are held) and decodes the SLOTS oldest IQ entries with that many copies of qv_decode's builder
 * (BUILD_ONLY).
 *
 * Issue takes 0 to SLOTS of them a cycle (i_issue_n, the oldest ones, never more than are held). What is left moves
 * down by that many, and the free slots refill from the IQ in order: its head first, then the entries behind it. Both builders see the same live privilege, FS, trigger and PMP
 * state as qv_decode does, and the rule that makes that exact holds for two uops as for one: every change of that
 * state flushes decode (qv_decode.sv's header), so a held uop never outlives the state it was decoded against.
 */
module qv_decode2 #(
    parameter bit FPU_EN    = 1'b0,
    parameter bit CSR_NOSER = 1'b0,
    parameter bit ZICNTR_EN = 1'b0,
    parameter int SLOTS     = 2                 // W3f: 3 holds and decodes a third
) (
    input  logic              clk,
    input  logic              rst,
    input  logic              i_flush,

    // the live state qv_decode reads (see there)
    input  logic [1:0]        i_priv,
    input  logic              i_tsr,
    input  logic              i_tvm,
    input  logic [1:0]        i_fs,
    input  logic [2:0]        i_frm,
    input  logic [2:0]        i_mcounteren,
    input  logic [2:0]        i_scounteren,
    input  logic              i_in_debug,
    input  logic              i_pb_active,
    input  logic [63:0]       i_tdata1_0,
    input  logic [63:0]       i_tdata2_0,
    input  logic [63:0]       i_tdata1_1,
    input  logic [63:0]       i_tdata2_1,
    input  logic [63:0]       i_pmpcfg0,
    input  logic [63:0]       i_pmpaddr0,
    input  logic [63:0]       i_pmpaddr1,
    input  logic [63:0]       i_pmpaddr2,
    input  logic [63:0]       i_pmpaddr3,

    // the IQ's two oldest entries, and how many of them are taken
    input  logic              i_iq_valid,
    input  qv_pkg::fe_instr_t i_iq_data,
    input  logic              i_iq1_valid,
    input  qv_pkg::fe_instr_t i_iq1_data,
    output logic              o_iq_pop,
    output logic              o_iq_pop2,
    input  logic              i_iq2_valid = 1'b0,   // (W3f) the entry two behind the IQ head, and a third pop
    input  qv_pkg::fe_instr_t i_iq2_data = '0,
    output logic              o_iq_pop3,

    output logic              o_valid,          // slot 0
    output qv_pkg::uop_t      o_uop,
    output logic              o_valid1,         // slot 1 (only with slot 0)
    output qv_pkg::uop_t      o_uop1,
    output logic              o_valid2,         // (W3f) slot 2 (only with slot 1)
    output qv_pkg::uop_t      o_uop2,
    input  logic [1:0]        i_issue_n         // 0 to SLOTS (the oldest that many) issue this cycle
);
    import qv_pkg::*;

    uop_t b0, b1, b2;                           // the IQ head and the entries behind it, decoded now
    /* verilator lint_off PINCONNECTEMPTY */
    qv_decode #(.FPU_EN(FPU_EN), .CSR_NOSER(CSR_NOSER), .ZICNTR_EN(ZICNTR_EN), .BUILD_ONLY(1'b1)) build0 (
        .clk(clk), .rst(rst), .i_flush(i_flush),
        .i_priv(i_priv), .i_tsr(i_tsr), .i_tvm(i_tvm), .i_fs(i_fs), .i_frm(i_frm),
        .i_mcounteren(i_mcounteren), .i_scounteren(i_scounteren), .i_in_debug(i_in_debug), .i_pb_active(i_pb_active),
        .i_tdata1_0(i_tdata1_0), .i_tdata2_0(i_tdata2_0), .i_tdata1_1(i_tdata1_1), .i_tdata2_1(i_tdata2_1),
        .i_pmpcfg0(i_pmpcfg0), .i_pmpaddr0(i_pmpaddr0), .i_pmpaddr1(i_pmpaddr1),
        .i_pmpaddr2(i_pmpaddr2), .i_pmpaddr3(i_pmpaddr3),
        .i_iq_valid(i_iq_valid), .i_iq_data(i_iq_data), .o_iq_pop(),
        .o_valid(), .o_uop(b0), .i_issue_ready(1'b0)
    );
    qv_decode #(.FPU_EN(FPU_EN), .CSR_NOSER(CSR_NOSER), .ZICNTR_EN(ZICNTR_EN), .BUILD_ONLY(1'b1)) build1 (
        .clk(clk), .rst(rst), .i_flush(i_flush),
        .i_priv(i_priv), .i_tsr(i_tsr), .i_tvm(i_tvm), .i_fs(i_fs), .i_frm(i_frm),
        .i_mcounteren(i_mcounteren), .i_scounteren(i_scounteren), .i_in_debug(i_in_debug), .i_pb_active(i_pb_active),
        .i_tdata1_0(i_tdata1_0), .i_tdata2_0(i_tdata2_0), .i_tdata1_1(i_tdata1_1), .i_tdata2_1(i_tdata2_1),
        .i_pmpcfg0(i_pmpcfg0), .i_pmpaddr0(i_pmpaddr0), .i_pmpaddr1(i_pmpaddr1),
        .i_pmpaddr2(i_pmpaddr2), .i_pmpaddr3(i_pmpaddr3),
        .i_iq_valid(i_iq1_valid), .i_iq_data(i_iq1_data), .o_iq_pop(),
        .o_valid(), .o_uop(b1), .i_issue_ready(1'b0)
    );
    generate
        if (SLOTS > 2) begin : g_build2
            /* verilator lint_off PINCONNECTEMPTY */
            qv_decode #(.FPU_EN(FPU_EN), .CSR_NOSER(CSR_NOSER), .ZICNTR_EN(ZICNTR_EN), .BUILD_ONLY(1'b1)) build2 (
                .clk(clk), .rst(rst), .i_flush(i_flush),
                .i_priv(i_priv), .i_tsr(i_tsr), .i_tvm(i_tvm), .i_fs(i_fs), .i_frm(i_frm),
                .i_mcounteren(i_mcounteren), .i_scounteren(i_scounteren), .i_in_debug(i_in_debug),
                .i_pb_active(i_pb_active),
                .i_tdata1_0(i_tdata1_0), .i_tdata2_0(i_tdata2_0), .i_tdata1_1(i_tdata1_1), .i_tdata2_1(i_tdata2_1),
                .i_pmpcfg0(i_pmpcfg0), .i_pmpaddr0(i_pmpaddr0), .i_pmpaddr1(i_pmpaddr1),
                .i_pmpaddr2(i_pmpaddr2), .i_pmpaddr3(i_pmpaddr3),
                .i_iq_valid(i_iq2_valid), .i_iq_data(i_iq2_data), .o_iq_pop(),
                .o_valid(), .o_uop(b2), .i_issue_ready(1'b0)
            );
            /* verilator lint_on PINCONNECTEMPTY */
        end else begin : g_nobuild2
            assign b2 = '0;
            /* verilator lint_off UNUSEDSIGNAL */
            wire iq2_unused = i_iq2_valid || (|i_iq2_data);
            /* verilator lint_on UNUSEDSIGNAL */
        end
    endgenerate
    /* verilator lint_on PINCONNECTEMPTY */

    logic v0_q, v1_q, v2_q;
    uop_t u0_q, u1_q, u2_q;
    assign o_valid  = v0_q;
    assign o_uop    = u0_q;
    assign o_valid1 = v1_q;
    assign o_uop1   = u1_q;
    assign o_valid2 = v2_q;
    assign o_uop2   = u2_q;

    // what is left after this cycle's issue (the oldest n_take go), moved down by that many
    wire [1:0] n_held = 2'(v0_q) + 2'(v1_q) + 2'(v2_q);
    wire [1:0] n_take = (i_issue_n > n_held) ? n_held : i_issue_n;
    wire [1:0] n_left = n_held - n_take;
    uop_t l0, l1;
    assign l0 = (n_take == 2'd0) ? u0_q : (n_take == 2'd1) ? u1_q : u2_q;
    assign l1 = (n_take == 2'd0) ? u1_q : u2_q;

    // refill in order from the IQ: its head into the first free slot, the entries behind it into the next ones
    wire [1:0] n_free = 2'(SLOTS) - n_left;
    wire [1:0] n_iq   = !i_iq_valid ? 2'd0 : !i_iq1_valid ? 2'd1 : ((SLOTS > 2) && i_iq2_valid) ? 2'd3 : 2'd2;
    wire [1:0] n_pop  = i_flush ? 2'd0 : (n_iq < n_free) ? n_iq : n_free;
    assign o_iq_pop  = n_pop >= 2'd1;
    assign o_iq_pop2 = n_pop >= 2'd2;
    assign o_iq_pop3 = n_pop == 2'd3;

    // slot i after this cycle: what is left of it, else the next refill
    wire [2:0] n_new = 3'(n_left) + 3'(n_pop);
    uop_t w0, w1, w2;
    assign w0 = (n_left != 2'd0) ? l0 : b0;
    assign w1 = (n_left >= 2'd2) ? l1 : (n_left == 2'd1) ? b0 : b1;
    assign w2 = (n_left == 2'd3) ? u2_q : (n_left == 2'd2) ? b0 : (n_left == 2'd1) ? b1 : b2;

    always_ff @(posedge clk) begin
        if (rst || i_flush) begin
            v0_q <= 1'b0;
            v1_q <= 1'b0;
            v2_q <= 1'b0;
        end else begin
            v0_q <= n_new >= 3'd1;
            v1_q <= n_new >= 3'd2;
            v2_q <= (SLOTS > 2) && (n_new >= 3'd3);
            if (n_new >= 3'd1) u0_q <= w0;
            if (n_new >= 3'd2) u1_q <= w1;
            if ((SLOTS > 2) && (n_new >= 3'd3)) u2_q <= w2;
        end
    end

`ifndef SYNTHESIS
    always @(posedge clk) if (!rst && !i_flush) begin
        if (i_issue_n > n_held)
            $error("qv_decode2: %0d issue with %0d held", i_issue_n, n_held);
        if (32'(i_issue_n) > SLOTS)
            $error("qv_decode2: %0d issue from %0d slots", i_issue_n, SLOTS);
        if (v1_q && !v0_q)
            $error("qv_decode2: slot 1 held without slot 0");
        if (v2_q && !v1_q)
            $error("qv_decode2: slot 2 held without slot 1");
    end
`endif
endmodule
