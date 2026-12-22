/*
 * lockstep_irq.sv -- Mode A interrupt injection (pipelining track plan,
 * P3.4). Instantiated once per side, driven off that side's OWN
 * retirement stream, so two sides retiring the same instruction sequence
 * see identical injected timing even though they run on independent
 * clocks with independently perturbed bus delay. Levels are a pure
 * function of retirement index and SEED, only ever cleared by a retired
 * store to the MAGIC_CLR register (observed via RVFI/the MMIO write
 * strobe, not by snooping the bus mid-transaction) -- matching
 * gen/qvgen.py's M/S-mode trap handlers, which blindly write 1 to
 * MAGIC_CLR without distinguishing which line fired.
 *
 * IRQ_MODE: 0 = disabled (never asserts; this is the default, and
 * matches every pre-P3.4 corpus run byte for byte), 1 = MTIP only,
 * 2 = MTIP+MEIP+SEIP, 3 = those and MSIP (the software interrupt line, for QV_SWINT_EN).
 *
 * late_i delays every level change by one more cycle, so a new level is
 * first visible two cycles after the retirement that raised it instead
 * of one. A core that samples interrupts only in the cycle right after a
 * retirement (the rule both ref_core and the pipelined core follow) then misses it
 * there and takes it after the NEXT retirement; one that samples a cycle
 * late (QV_MUTANT==5) takes it a retirement earlier, so the retirement
 * streams differ. Without late_i both kinds take it at the same boundary.
 *
 * Mode B (bnd_mode_i, lockstep_tb.sv): the other side retires in groups and samples only after a group, so this side
 * (the reference) may see a level change only where a group ended (bnd_i: this retirement ends one). The levels
 * still step per retirement; what this side sees is latched at each boundary, and with late_i at the boundary after
 * that (the group after the one that raised it: what a core that samples after each group sees one cycle late).
 */
module lockstep_irq (
    input  logic clk,
    input  logic rst,

    input  logic [31:0]  density_i,        // runtime: ~density_i/256 chance of a new assert per retirement, per line

    input  logic [31:0]  irq_mode_i,       // runtime: 0=disabled, 1=MTIP only, 2=MTIP+MEIP+SEIP, 3=and MSIP
    input  logic [31:0]  seed_i,           // runtime: re-seeds the LFSR at reset
    input  logic         late_i,           // runtime: level changes visible one cycle later
    input  logic         bnd_mode_i,       // runtime: mode B, the levels this side sees change only at boundaries
    input  logic         bnd_i,            // (mode B) this cycle's retirement ends a group of the other side's

    input  logic         rvfi_valid,       // this side's own retirement pulse
    input  logic         magic_clr_we,     // this side's own retired store to MAGIC_CLR
    input  logic [31:0]  magic_clr_wdata,
    // a second retirement in the same cycle (a core that retires two, O4): the levels step for it too, after the first
    input  logic         rvfi_valid2 = 1'b0,
    input  logic         magic_clr_we2 = 1'b0,
    input  logic [31:0]  magic_clr_wdata2 = 32'b0,
    // ... and a third (a core that retires three, W3): one more step, after the second
    input  logic         rvfi_valid3 = 1'b0,
    input  logic         magic_clr_we3 = 1'b0,
    input  logic [31:0]  magic_clr_wdata3 = 32'b0,

    output logic o_mtip,
    output logic o_meip,
    output logic o_seip,
    output logic o_msip
);
    logic [31:0] lfsr_q;
    wire  [31:0] lfsr_next  = lfsr_q ^ (lfsr_q << 13) ^ (lfsr_q >> 17) ^ (lfsr_q << 5);
    wire  [31:0] lfsr_next2 = lfsr_next ^ (lfsr_next << 13) ^ (lfsr_next >> 17) ^ (lfsr_next << 5);
    wire  [31:0] lfsr_next3 = lfsr_next2 ^ (lfsr_next2 << 13) ^ (lfsr_next2 >> 17) ^ (lfsr_next2 << 5);

    logic pending_mtip_q, pending_meip_q, pending_seip_q, pending_msip_q;
    wire  do_clear  = magic_clr_we && (magic_clr_wdata != 32'b0);
    wire  do_clear2 = magic_clr_we2 && (magic_clr_wdata2 != 32'b0);
    wire  do_clear3 = magic_clr_we3 && (magic_clr_wdata3 != 32'b0);

    // the levels after this cycle's retirement, or retirements, each as one step (a clear wins over a new assert):
    // m_* after the first, n_* after the second, t_* after the third (the cycle's result)
    logic m_mtip, m_meip, m_seip, n_mtip, n_meip, n_seip, t_mtip, t_meip, t_seip, m_msip, n_msip, t_msip;
    always_comb begin
        m_mtip = pending_mtip_q;
        m_meip = pending_meip_q;
        m_seip = pending_seip_q;
        m_msip = pending_msip_q;
        if (do_clear) begin
            m_mtip = 1'b0;
            m_meip = 1'b0;
            m_seip = 1'b0;
            m_msip = 1'b0;
        end else if (irq_mode_i != 32'b0 && rvfi_valid) begin
            if (lfsr_next[7:0] < density_i[7:0])                           m_mtip = 1'b1;
            if (irq_mode_i >= 32'd2 && lfsr_next[15:8] < density_i[7:0])  m_meip = 1'b1;
            if (irq_mode_i >= 32'd2 && lfsr_next[23:16] < density_i[7:0]) m_seip = 1'b1;
            if (irq_mode_i >= 32'd3 && lfsr_next[31:24] < density_i[7:0]) m_msip = 1'b1;
        end
        n_mtip = m_mtip;
        n_meip = m_meip;
        n_seip = m_seip;
        n_msip = m_msip;
        if (do_clear2) begin
            n_mtip = 1'b0;
            n_meip = 1'b0;
            n_seip = 1'b0;
            n_msip = 1'b0;
        end else if (irq_mode_i != 32'b0 && rvfi_valid2) begin
            if (lfsr_next2[7:0] < density_i[7:0])                           n_mtip = 1'b1;
            if (irq_mode_i >= 32'd2 && lfsr_next2[15:8] < density_i[7:0])  n_meip = 1'b1;
            if (irq_mode_i >= 32'd2 && lfsr_next2[23:16] < density_i[7:0]) n_seip = 1'b1;
            if (irq_mode_i >= 32'd3 && lfsr_next2[31:24] < density_i[7:0]) n_msip = 1'b1;
        end
        t_mtip = n_mtip;
        t_meip = n_meip;
        t_seip = n_seip;
        t_msip = n_msip;
        if (do_clear3) begin
            t_mtip = 1'b0;
            t_meip = 1'b0;
            t_seip = 1'b0;
            t_msip = 1'b0;
        end else if (irq_mode_i != 32'b0 && rvfi_valid3) begin
            if (lfsr_next3[7:0] < density_i[7:0])                           t_mtip = 1'b1;
            if (irq_mode_i >= 32'd2 && lfsr_next3[15:8] < density_i[7:0])  t_meip = 1'b1;
            if (irq_mode_i >= 32'd2 && lfsr_next3[23:16] < density_i[7:0]) t_seip = 1'b1;
            if (irq_mode_i >= 32'd3 && lfsr_next3[31:24] < density_i[7:0]) t_msip = 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            lfsr_q         <= (seed_i == 32'b0) ? 32'hC0FF_EE11 : seed_i;
            pending_mtip_q <= 1'b0;
            pending_meip_q <= 1'b0;
            pending_seip_q <= 1'b0;
            pending_msip_q <= 1'b0;
        end else begin
            if (irq_mode_i != 32'b0 && rvfi_valid)
                lfsr_q <= rvfi_valid3 ? lfsr_next3 : rvfi_valid2 ? lfsr_next2 : lfsr_next;
            pending_mtip_q <= t_mtip;
            pending_meip_q <= t_meip;
            pending_seip_q <= t_seip;
            pending_msip_q <= t_msip;
        end
    end

    logic late_mtip_q, late_meip_q, late_seip_q, late_msip_q;
    always_ff @(posedge clk) begin
        if (rst) begin
            late_mtip_q <= 1'b0;
            late_meip_q <= 1'b0;
            late_seip_q <= 1'b0;
            late_msip_q <= 1'b0;
        end else begin
            late_mtip_q <= pending_mtip_q;
            late_meip_q <= pending_meip_q;
            late_seip_q <= pending_seip_q;
            late_msip_q <= pending_msip_q;
        end
    end

    // mode B: vis_* is what this side sees, prv_* the levels at the last boundary (for late_i)
    logic vis_mtip_q, vis_meip_q, vis_seip_q, prv_mtip_q, prv_meip_q, prv_seip_q, vis_msip_q, prv_msip_q;
    always_ff @(posedge clk) begin
        if (rst) begin
            {vis_mtip_q, vis_meip_q, vis_seip_q, vis_msip_q} <= 4'b0;
            {prv_mtip_q, prv_meip_q, prv_seip_q, prv_msip_q} <= 4'b0;
        end else if (rvfi_valid && bnd_i) begin
            {prv_mtip_q, prv_meip_q, prv_seip_q, prv_msip_q} <= {t_mtip, t_meip, t_seip, t_msip};
            {vis_mtip_q, vis_meip_q, vis_seip_q, vis_msip_q} <= late_i ? {prv_mtip_q, prv_meip_q, prv_seip_q, prv_msip_q}
                                                                       : {t_mtip, t_meip, t_seip, t_msip};
        end
    end

    assign o_mtip = bnd_mode_i ? vis_mtip_q : late_i ? late_mtip_q : pending_mtip_q;
    assign o_meip = bnd_mode_i ? vis_meip_q : late_i ? late_meip_q : pending_meip_q;
    assign o_seip = bnd_mode_i ? vis_seip_q : late_i ? late_seip_q : pending_seip_q;
    assign o_msip = bnd_mode_i ? vis_msip_q : late_i ? late_msip_q : pending_msip_q;
endmodule
