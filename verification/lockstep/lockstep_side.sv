/*
 * lockstep_side.sv -- one full side of the lockstep comparison: a core
 * instance (ref_core, optionally mutated via QV_MUTANT, or with
 * CORE_PIPE=1 the pipelined core, design/pipe/core.sv, module `core`) plus
 * its own bus fabric, memory, delay injection, MMIO and interrupt injection.
 *
 * Both cores have the same port list and the same internal net names
 * for everything read below, so the two generate branches share one
 * label (g_core) and one instance name (core0), and the references below
 * work for either. ref_core keeps its native name here (no
 * -DQV_REF_AS_CORE): the pipelined core reuses design/'s leaf modules,
 * ref_core its ref_* copies, so both can sit in one compilation unit.
 *
 * This is the only module in verification/lockstep/ that reaches into
 * g_core.core0's internals by hierarchical reference (always legal: a module
 * may reference its own child instance's ports and internal signals).
 * Every other lockstep_*.sv file consumes those values as plain flat
 * ports, so nothing downstream needs a hierarchical reference of its
 * own -- keeps lockstep_rec.sv/lockstep_cmp.sv fully portable and
 * sidesteps any Verilator cross-module hierarchical-reference limits.
 *
 * Most CSR state (mtvec, mip, mie, mideleg, medeleg, satp, dcsr, dpc,
 * pmpcfg0, pmpaddr0-3, the decomposed mstatus bits, and -- under
 * RISCV_FORMAL, always defined for this harness -- mcause/scause) is
 * already wired out to ref_core.sv's own top-level internal nets
 * (`<name>_w`, see its csr_file0 instantiation). Only current_priv
 * (core0's own register, not csr_file's) and the handful of CSRs
 * csr_file.sv never re-exports at all (mtval, stval, mscratch, sscratch,
 * minstret) need a deeper peek into csr_file0 itself.
 */
`include "lockstep_defs.svh"
`ifndef QV_FPU_EN
`define QV_FPU_EN 1
`endif
`ifndef QV_PIPE_SB_PIPE
`define QV_PIPE_SB_PIPE 1                 // the core's default (design/pipe/core.sv)
`endif
`ifndef QV_PIPE_FETCH16
`define QV_PIPE_FETCH16 1                 // (W3b) 16-byte fetch: the cache configuration only, as design/soc.sv
`endif

module lockstep_side #(
    parameter int QV_MUTANT        = 0,    // structural: selects a generate-gated RTL mutant (ref_core)
    parameter bit CORE_PIPE        = 1'b0, // structural: the pipelined core instead of ref_core
    parameter bit MEMCFG_CACHE     = 1'b0, // structural: selects the memory topology
    parameter int DELAY_MAX        = 0,    // structural: 0 disables both delay-shim FSMs
    parameter bit BUS_DC           = 1'b1  // (W3a) MEMCFG_CACHE: 0 leaves the bus D$ out, as soc.sv (memcfg soc)
) (
    input  logic clk,
    input  logic rst,

    input  logic [31:0] delay_seed_fetch_i,  // runtime
    input  logic [31:0] delay_seed_mem_i,    // runtime
    input  logic [31:0] irq_mode_i,          // runtime
    input  logic [31:0] irq_seed_i,          // runtime
    input  logic [31:0] irq_density_i,       // runtime, see lockstep_irq.sv
    input  logic        irq_late_i,          // runtime, see lockstep_irq.sv
    input  logic [31:0] dbg_mode_i,          // runtime, see lockstep_dbg.sv (0 = no debug script)
    input  logic [31:0] dbg_seed_i,          // runtime
    input  logic [31:0] dbg_density_i,       // runtime
    input  logic [31:0] dbg_feat_i,          // runtime, feature mask
    input  logic        dbg_late_i,          // runtime, halt level visible one cycle later
    input  logic [63:0] dbg_max_retire_i,    // runtime, the run's MAX_RETIRE (0 = tohost-terminated)
    // The run is over for this side's retirements (it has pushed its stop_at records): halt the core at that
    // boundary, so it retires nothing more while it keeps clocking until its store buffer has drained (the pipelined
    // core writes the bus after a store retires; ref_core before). The halt belongs to the harness, not to the
    // compared behavior: the debug script is silenced, so it logs no event and writes nothing from here on.
    input  logic        stop_i,
    // Mode B (lockstep_tb.sv): this side, the reference, sees interrupt levels and the debug script's halt only where
    // the other side ended a group of retirements (bnd_i: the retirement in this cycle ends one), as the other side
    // samples them only there.
    input  logic        bnd_mode_i,
    input  logic        bnd_i,

    // RVFI passthrough (core/ref_core always built with -DRISCV_FORMAL
    // by this harness -- see run_lockstep.sh)
    output logic        rvfi_valid,
    output logic [63:0] rvfi_order,
    output logic [31:0] rvfi_insn,
    output logic        rvfi_trap, rvfi_halt, rvfi_intr,
    output logic [1:0]  rvfi_mode, rvfi_ixl,
    output logic [4:0]  rvfi_rs1_addr, rvfi_rs2_addr,
    output logic [63:0] rvfi_rs1_rdata, rvfi_rs2_rdata,
    output logic [4:0]  rvfi_rd_addr,
    output logic [63:0] rvfi_rd_wdata,
    output logic [63:0] rvfi_pc_rdata, rvfi_pc_wdata,
    output logic [63:0] rvfi_mem_addr,
    output logic [7:0]  rvfi_mem_rmask, rvfi_mem_wmask,
    output logic [63:0] rvfi_mem_rdata, rvfi_mem_wdata,
    output logic [63:0] rvfi_csr_mepc_rmask, rvfi_csr_mepc_wmask, rvfi_csr_mepc_rdata, rvfi_csr_mepc_wdata,
    output logic [63:0] rvfi_csr_mcause_rmask, rvfi_csr_mcause_wmask, rvfi_csr_mcause_rdata, rvfi_csr_mcause_wdata,
    output logic [63:0] rvfi_csr_sepc_rmask, rvfi_csr_sepc_wmask, rvfi_csr_sepc_rdata, rvfi_csr_sepc_wdata,
    output logic [63:0] rvfi_csr_scause_rmask, rvfi_csr_scause_wmask, rvfi_csr_scause_rdata, rvfi_csr_scause_wdata,
    output logic [63:0] rvfi_csr_pmpcfg0_rmask, rvfi_csr_pmpcfg0_wmask, rvfi_csr_pmpcfg0_rdata, rvfi_csr_pmpcfg0_wdata,
    output logic [63:0] rvfi_csr_pmpaddr0_rmask, rvfi_csr_pmpaddr0_wmask, rvfi_csr_pmpaddr0_rdata, rvfi_csr_pmpaddr0_wdata,
    output logic [63:0] rvfi_csr_medeleg_rmask, rvfi_csr_medeleg_wmask, rvfi_csr_medeleg_rdata, rvfi_csr_medeleg_wdata,
    output logic [63:0] rvfi_csr_satp_rmask, rvfi_csr_satp_wmask, rvfi_csr_satp_rdata, rvfi_csr_satp_wdata,
    output logic        rvfi_any_trap_taken,
    output logic        rvfi_any_debug_entry,

    // (O4) a second retirement in the same cycle: channel 1 of a core that retires two a cycle (0 otherwise). It is
    // never a trap; its CSR snapshot is channel 0's (a pair writes none of those CSRs) except minstret and the FP
    // state, which channel 0 may have moved.
    output logic        rvfi1_valid,
    output logic [63:0] rvfi1_order,
    output logic [31:0] rvfi1_insn,
    output logic        rvfi1_trap, rvfi1_intr,
    output logic [1:0]  rvfi1_mode,
    output logic [4:0]  rvfi1_rs1_addr, rvfi1_rs2_addr, rvfi1_rd_addr,
    output logic [63:0] rvfi1_rs1_rdata, rvfi1_rs2_rdata, rvfi1_rd_wdata,
    output logic [63:0] rvfi1_pc_rdata, rvfi1_pc_wdata,
    output logic [63:0] rvfi1_mem_addr, rvfi1_mem_rdata, rvfi1_mem_wdata,
    output logic [7:0]  rvfi1_mem_rmask, rvfi1_mem_wmask,
    output logic [63:0] o1_minstret,
    output logic [15:0] o1_fp_word,
    output logic [63:0] o1_fp_wdata,
    // (W3) a third, channel 2 of a core that retires three a cycle (0 otherwise), behind channel 1: the same rules,
    // its minstret and FP state as channels 0 and 1 left them
    output logic        rvfi2_valid,
    output logic [63:0] rvfi2_order,
    output logic [31:0] rvfi2_insn,
    output logic        rvfi2_trap, rvfi2_intr,
    output logic [1:0]  rvfi2_mode,
    output logic [4:0]  rvfi2_rs1_addr, rvfi2_rs2_addr, rvfi2_rd_addr,
    output logic [63:0] rvfi2_rs1_rdata, rvfi2_rs2_rdata, rvfi2_rd_wdata,
    output logic [63:0] rvfi2_pc_rdata, rvfi2_pc_wdata,
    output logic [63:0] rvfi2_mem_addr, rvfi2_mem_rdata, rvfi2_mem_wdata,
    output logic [7:0]  rvfi2_mem_rmask, rvfi2_mem_wmask,
    output logic [63:0] o2_minstret,
    output logic [15:0] o2_fp_word,
    output logic [63:0] o2_fp_wdata,

    // derived cause/tval, same technique as testbench/rvfi_tracer.sv
    output logic [63:0] o_cause,
    output logic [63:0] o_tval,

    // full CSR + privilege snapshot, live (not RVFI-trace-conditional)
    output logic [1:0]  o_current_priv,
    output logic [63:0] o_mtvec, o_stvec,
    output logic [63:0] o_mepc, o_sepc,
    output logic [63:0] o_mcause, o_scause,
    output logic [63:0] o_mtval, o_stval,
    output logic [63:0] o_satp, o_medeleg, o_mideleg,
    output logic [63:0] o_mie, o_mip,
    output logic [63:0] o_mscratch, o_sscratch, o_minstret,
    output logic [63:0] o_pmpcfg0,
    output logic [63:0] o_pmpaddr0, o_pmpaddr1, o_pmpaddr2, o_pmpaddr3,
    output logic [63:0] o_dcsr, o_dpc,
    output logic        o_mstatus_spp, o_mstatus_tsr, o_mstatus_mie, o_mstatus_sie,
    output logic        o_mstatus_mprv, o_mstatus_sum, o_mstatus_mxr, o_mstatus_tvm,
    output logic [1:0]  o_mstatus_mpp,
    // F/D: {the FP register this retirement wrote: valid, number; mstatus.FS; frm; fflags} and the value written
    output logic [15:0] o_fp_word,
    output logic [63:0] o_fp_wdata,

    // ordered committed-write log
    output logic        o_wr_valid,
    output logic [31:0] o_wr_addr,
    output logic [7:0]  o_wr_sel,
    output logic [63:0] o_wr_data,

    // ordered MMIO-read log
    output logic        o_mmio_rd_valid,
    output logic [31:0] o_mmio_rd_addr,
    output logic [63:0] o_mmio_rd_data,

    // debug-script event log (lockstep_dbg.sv)
    output logic        o_ev_valid,
    output logic [3:0]  o_ev_kind,
    output logic [63:0] o_ev_order,
    output logic [63:0] o_ev_a,
    output logic [63:0] o_ev_b
);
    logic i_mtip, i_meip, i_seip, i_msip;
    logic icache_flush;

    logic [31:0] wb_fetch_addr, wb_mem_addr;
    logic        wb_fetch_cyc, wb_fetch_stb, wb_fetch_ack, wb_fetch_err;
    logic [63:0] wb_fetch_dat;
    // (W3b) 16-byte fetch: the pipelined core in the cache configuration, whose I$ returns the block's upper dword
    localparam bit LS_FETCH16 = CORE_PIPE && MEMCFG_CACHE && (`QV_PIPE_FETCH16 != 0);
    logic [63:0] wb_fetch_dat_hi;
    logic [63:0] wb_mem_dat_o, wb_mem_dat_i;
    logic [7:0]  wb_mem_sel;
    logic        wb_mem_we, wb_mem_cyc, wb_mem_stb, wb_mem_ack, wb_mem_err, wb_mem_lock;

    // Debug Module wiring, as soc.sv does it: dm0's plain register interface is driven by lockstep_dbg.sv
    // (a scripted debugger), everything between dm0 and the core is the real thing.
    logic        dbg_halted;                        // core0.o_debug_mode
    logic        dm_halt_req, dm_resume_req, script_halt_req, core_halt_req;
    logic        dm_gpr_we, dm_csr_we;
    logic [4:0]  dm_gpr_sel;
    logic [11:0] dm_csr_addr;
    logic [63:0] dm_gpr_wdata, dm_csr_wdata, dm_gpr_rdata, dm_csr_rdata;
    logic        dm_fpr_we;                         // F/D: Access Register to the FP registers
    logic [4:0]  dm_fpr_sel;
    logic [63:0] dm_fpr_wdata, dm_fpr_rdata;
    logic        progbuf_start, progbuf_done, progbuf_abort;
    logic [3:0]  progbuf_pc;
    logic [31:0] progbuf_data;
    logic [6:0]  dmi_addr;
    logic [31:0] dmi_wdata, dmi_rdata;
    logic        dmi_we;
    // (mode B) whether this side's last retirement ended a group: a sample point the other side has too
    logic        last_bnd_q;
    always_ff @(posedge clk) if (rst) last_bnd_q <= 1'b1; else if (rvfi_valid) last_bnd_q <= bnd_i;
    assign core_halt_req = dm_halt_req | (script_halt_req && (!bnd_mode_i || last_bnd_q)) | stop_i;
    // ... and so are the interrupt pins: a level this side already sees could otherwise be taken after a retirement
    // inside one of the other side's groups (one that became enabled, or was held off by a halt, at the boundary
    // before), where the other side cannot sample
    logic        irq_mtip, irq_meip, irq_seip, irq_msip;
    assign i_mtip = irq_mtip && (!bnd_mode_i || last_bnd_q);
    assign i_meip = irq_meip && (!bnd_mode_i || last_bnd_q);
    assign i_seip = irq_seip && (!bnd_mode_i || last_bnd_q);
    assign i_msip = irq_msip && (!bnd_mode_i || last_bnd_q);
    logic        rvfi_frd_wvalid;
    logic [4:0]  rvfi_frd_addr;
    logic [63:0] rvfi_frd_wdata;

    // The core's RVFI channels (the pipelined core retires QV_PIPE_COMMIT_W a cycle, ref_core one), packed as the
    // core has them: channel 0, the oldest, in the low bits
`ifndef QV_PIPE_COMMIT_W
`define QV_PIPE_COMMIT_W 3                // the core's default (design/pipe/core.sv)
`endif
    localparam int NRET = CORE_PIPE ? `QV_PIPE_COMMIT_W : 1;
    logic [NRET-1:0]    p_valid, p_trap, p_halt, p_intr, p_frd_wvalid;
    logic [NRET*64-1:0] p_order, p_rs1_rdata, p_rs2_rdata, p_rd_wdata, p_pc_rdata, p_pc_wdata;
    logic [NRET*64-1:0] p_mem_addr, p_mem_rdata, p_mem_wdata, p_frd_wdata;
    logic [NRET*32-1:0] p_insn;
    logic [NRET*2-1:0]  p_mode, p_ixl;
    logic [NRET*5-1:0]  p_rs1_addr, p_rs2_addr, p_rd_addr, p_frd_addr;
    logic [NRET*8-1:0]  p_mem_rmask, p_mem_wmask;
    logic [NRET*64-1:0] p_csr_mepc_rmask, p_csr_mepc_wmask, p_csr_mepc_rdata, p_csr_mepc_wdata;
    logic [NRET*64-1:0] p_csr_mcause_rmask, p_csr_mcause_wmask, p_csr_mcause_rdata, p_csr_mcause_wdata;
    logic [NRET*64-1:0] p_csr_sepc_rmask, p_csr_sepc_wmask, p_csr_sepc_rdata, p_csr_sepc_wdata;
    logic [NRET*64-1:0] p_csr_scause_rmask, p_csr_scause_wmask, p_csr_scause_rdata, p_csr_scause_wdata;
    logic [NRET*64-1:0] p_csr_pmpcfg0_rmask, p_csr_pmpcfg0_wmask, p_csr_pmpcfg0_rdata, p_csr_pmpcfg0_wdata;
    logic [NRET*64-1:0] p_csr_pmpaddr0_rmask, p_csr_pmpaddr0_wmask, p_csr_pmpaddr0_rdata, p_csr_pmpaddr0_wdata;
    logic [NRET*64-1:0] p_csr_medeleg_rmask, p_csr_medeleg_wmask, p_csr_medeleg_rdata, p_csr_medeleg_wdata;
    logic [1:0]         fs1;        // (channel 1) mstatus.FS and fflags as channel 0 left them
    logic [4:0]         fflags1;
    logic [1:0]         fs2;        // (channel 2) ... as channels 0 and 1 left them
    logic [4:0]         fflags2;

    // Zicntr: time on this side counts this side's own retirements (the value before this cycle's). Both cores read
    // a CSR in the cycle it retires, so a time read returns the same number on both sides at the same retirement;
    // the real mtime counts clock cycles, which the two cores spend differently.
    logic [63:0] time_q;
    always_ff @(posedge clk) time_q <= rst ? 64'b0 : time_q + {63'b0, rvfi_valid} + {63'b0, rvfi1_valid}
                                                            + {63'b0, rvfi2_valid};

    // the port list both branches share
`define LS_CORE_PORTS \
        .clk(clk), .rst(rst), \
        .wb_fetch_addr_o(wb_fetch_addr), .wb_fetch_cyc_o(wb_fetch_cyc), .wb_fetch_stb_o(wb_fetch_stb), \
        .wb_fetch_dat_i(wb_fetch_dat), .wb_fetch_ack_i(wb_fetch_ack), .wb_fetch_err_i(wb_fetch_err), \
        .wb_mem_addr_o(wb_mem_addr), .wb_mem_dat_o(wb_mem_dat_o), .wb_mem_dat_i(wb_mem_dat_i), \
        .wb_mem_sel_o(wb_mem_sel), .wb_mem_we_o(wb_mem_we), \
        .wb_mem_cyc_o(wb_mem_cyc), .wb_mem_stb_o(wb_mem_stb), \
        .wb_mem_ack_i(wb_mem_ack), .wb_mem_err_i(wb_mem_err), .wb_mem_lock_o(wb_mem_lock), \
        .icache_flush_o(icache_flush), \
        .i_mtip(i_mtip), .i_meip(i_meip), .i_seip(i_seip), .i_msip(i_msip), .i_time(time_q), \
        .rvfi_valid(p_valid), .rvfi_order(p_order), .rvfi_insn(p_insn), \
        .rvfi_trap(p_trap), .rvfi_halt(p_halt), .rvfi_intr(p_intr), \
        .rvfi_mode(p_mode), .rvfi_ixl(p_ixl), \
        .rvfi_rs1_addr(p_rs1_addr), .rvfi_rs2_addr(p_rs2_addr), \
        .rvfi_rs1_rdata(p_rs1_rdata), .rvfi_rs2_rdata(p_rs2_rdata), \
        .rvfi_rd_addr(p_rd_addr), .rvfi_rd_wdata(p_rd_wdata), \
        .rvfi_pc_rdata(p_pc_rdata), .rvfi_pc_wdata(p_pc_wdata), \
        .rvfi_mem_addr(p_mem_addr), .rvfi_mem_rmask(p_mem_rmask), \
        .rvfi_mem_wmask(p_mem_wmask), .rvfi_mem_rdata(p_mem_rdata), \
        .rvfi_mem_wdata(p_mem_wdata), \
        .rvfi_csr_mepc_rmask(p_csr_mepc_rmask), .rvfi_csr_mepc_wmask(p_csr_mepc_wmask), \
        .rvfi_csr_mepc_rdata(p_csr_mepc_rdata), .rvfi_csr_mepc_wdata(p_csr_mepc_wdata), \
        .rvfi_csr_mcause_rmask(p_csr_mcause_rmask), .rvfi_csr_mcause_wmask(p_csr_mcause_wmask), \
        .rvfi_csr_mcause_rdata(p_csr_mcause_rdata), .rvfi_csr_mcause_wdata(p_csr_mcause_wdata), \
        .rvfi_csr_sepc_rmask(p_csr_sepc_rmask), .rvfi_csr_sepc_wmask(p_csr_sepc_wmask), \
        .rvfi_csr_sepc_rdata(p_csr_sepc_rdata), .rvfi_csr_sepc_wdata(p_csr_sepc_wdata), \
        .rvfi_csr_scause_rmask(p_csr_scause_rmask), .rvfi_csr_scause_wmask(p_csr_scause_wmask), \
        .rvfi_csr_scause_rdata(p_csr_scause_rdata), .rvfi_csr_scause_wdata(p_csr_scause_wdata), \
        .rvfi_csr_pmpcfg0_rmask(p_csr_pmpcfg0_rmask), .rvfi_csr_pmpcfg0_wmask(p_csr_pmpcfg0_wmask), \
        .rvfi_csr_pmpcfg0_rdata(p_csr_pmpcfg0_rdata), .rvfi_csr_pmpcfg0_wdata(p_csr_pmpcfg0_wdata), \
        .rvfi_csr_pmpaddr0_rmask(p_csr_pmpaddr0_rmask), .rvfi_csr_pmpaddr0_wmask(p_csr_pmpaddr0_wmask), \
        .rvfi_csr_pmpaddr0_rdata(p_csr_pmpaddr0_rdata), .rvfi_csr_pmpaddr0_wdata(p_csr_pmpaddr0_wdata), \
        .rvfi_csr_medeleg_rmask(p_csr_medeleg_rmask), .rvfi_csr_medeleg_wmask(p_csr_medeleg_wmask), \
        .rvfi_csr_medeleg_rdata(p_csr_medeleg_rdata), .rvfi_csr_medeleg_wdata(p_csr_medeleg_wdata), \
        .rvfi_csr_satp_rmask(rvfi_csr_satp_rmask), .rvfi_csr_satp_wmask(rvfi_csr_satp_wmask), \
        .rvfi_csr_satp_rdata(rvfi_csr_satp_rdata), .rvfi_csr_satp_wdata(rvfi_csr_satp_wdata), \
        .rvfi_any_trap_taken(rvfi_any_trap_taken), .rvfi_any_debug_entry(rvfi_any_debug_entry), \
        .rvfi_frd_wvalid(p_frd_wvalid), .rvfi_frd_addr(p_frd_addr), .rvfi_frd_wdata(p_frd_wdata), \
        .o_debug_mode(dbg_halted), .i_debug_halt_req(core_halt_req), .i_debug_resume_req(dm_resume_req), \
        .i_dm_gpr_we(dm_gpr_we), .i_dm_gpr_sel(dm_gpr_sel), .i_dm_gpr_wdata(dm_gpr_wdata), .o_dm_gpr_rdata(dm_gpr_rdata), \
        .i_dm_csr_we(dm_csr_we), .i_dm_csr_addr(dm_csr_addr), .i_dm_csr_wdata(dm_csr_wdata), .o_dm_csr_rdata(dm_csr_rdata), \
        .i_dm_fpr_we(dm_fpr_we), .i_dm_fpr_sel(dm_fpr_sel), .i_dm_fpr_wdata(dm_fpr_wdata), .o_dm_fpr_rdata(dm_fpr_rdata), \
        .i_progbuf_start(progbuf_start), .o_progbuf_pc(progbuf_pc), .i_progbuf_data(progbuf_data), \
        .o_progbuf_done(progbuf_done), .o_progbuf_abort(progbuf_abort)

    /* verilator lint_off PINCONNECTEMPTY */
    generate
        if (CORE_PIPE) begin : g_core
            // RAM is the 1 MiB flat image: its stores are posted by the store buffer. On the flat SRAM fetch and the
            // memory port share one slave through an arbiter, so the fetch stream gives way to the memory port; with the
            // caches fetch has the instruction cache to itself.
            core #(.PMA_RAM_SIZE(64'(`QV_LOCKSTEP_RAM_WORDS) * 64'd8), .FETCH_YIELD(!MEMCFG_CACHE), .FETCH16(LS_FETCH16))
                core0 (`LS_CORE_PORTS, .wb_fetch_dat_hi_i(wb_fetch_dat_hi));
`ifdef LS_HAVE_PIPE
            // (O4) a pair writes FP state at most once: when channel 0 did, FS and fflags as csr_file0 is about to
            // update them, else as they are
            wire ch0_fp = core0.commit0.h_fpw;
            // (W3b) responses that filled two fetch-buffer entries (printed at the end: a gate of the feature needs some)
            logic [31:0] fb2_n;
            always_ff @(posedge clk) if (rst) fb2_n <= '0; else if (core0.fetch0.fb_push2) fb2_n <= fb2_n + 1;
            final if (LS_FETCH16) $display("LOCKSTEP_FB2 %0d", fb2_n);
            assign fs1     = (ch0_fp && core0.csr_file0.fs_dirty) ? 2'b11 : core0.mstatus_fs_w;
            assign fflags1 = ch0_fp ? (core0.fflags_w | core0.c_fp_accrue) : core0.fflags_w;
            // (W3) channel 2's, as channels 0 and 1 left them: a group writes FP state at most once, so when one of
            // those two did, FS and fflags as csr_file0 is about to update them (for that one), else as they are
            wire ch01_fp = core0.commit0.s_fpw[0] || (core0.commit0.ret[1] && core0.commit0.s_fpw[1]);
            assign fs2     = (ch01_fp && core0.csr_file0.fs_dirty) ? 2'b11 : core0.mstatus_fs_w;
            assign fflags2 = ch01_fp ? (core0.fflags_w | core0.c_fp_accrue) : core0.fflags_w;
`else
            assign fs1     = 2'b0;
            assign fflags1 = 5'b0;
            assign fs2     = 2'b0;
            assign fflags2 = 5'b0;
`endif
`ifdef LS_HAVE_PIPE
            // the pipelined core takes an interrupt, a halt or an EBREAK/trigger entry without waiting for the LSU, which is
            // only safe because nothing can be on the data bus then (it asserts that too, but an assertion only
            // prints): make it fatal here. (Only when the pipelined core is in the build: Verilator checks the names even
            // in a branch that is not taken.)
            always @(posedge clk) begin
                if (!rst && (core0.interrupt_taken || core0.debug_halt_req_entry || core0.debug_ebreak_entry
                             || core0.trigger_debug_entry) && core0.lsu_head_started) begin
                    $display("LOCKSTEP_RESULT: FAIL (the pipelined core entered an interrupt or Debug Mode with a data access started)");
                    $finish;
                end
            end
            // (O7) how far the window filled: the largest ROB occupancy, recoveries at execute that kept or removed
            // more than half the ROB, and cycles with the memory queue full (the engine busy, without a queue);
            // printed at the end, where the gate script sums it per size and requires each to be reached
            int unsigned w_rob_max = 0, w_kills = 0, w_kill_keep = 0, w_kill_drop = 0, w_lsq_full = 0;
            always @(posedge clk)
                if (!rst) begin
                    if (32'(core0.rob0.count) > w_rob_max) w_rob_max <= 32'(core0.rob0.count);
                    if (core0.xr_kill) begin
                        w_kills <= w_kills + 1;
                        if (32'(core0.rob0.n_surv) > core0.ROB_DEPTH / 2) w_kill_keep <= w_kill_keep + 1;
                        if ($countones(core0.kill_vec) > core0.ROB_DEPTH / 2) w_kill_drop <= w_kill_drop + 1;
                    end
                    if (!core0.lsu_free) w_lsq_full <= w_lsq_full + 1;
                end
            final $display("LS_WIN: rob=%0d rob_max=%0d kills=%0d kill_keep=%0d kill_drop=%0d lsq_full=%0d",
                           core0.ROB_DEPTH, w_rob_max, w_kills, w_kill_keep, w_kill_drop, w_lsq_full);
`endif
`ifdef LS_HAVE_DC
            // (O5a) the D$ inside the core, audited whenever the core shows halted (the end of a test, every halt of the
            // debug script): the store buffer is empty and no refill or early load is in flight, so every valid dword
            // must equal RAM -- a missed update or invalidation that no later load happened to read shows here
            longint dc_a;
            always @(posedge clk) begin
                if (!rst && core0.o_debug_mode)
                    for (int i = 0; i < core0.DC_LINES; i++)
                        if (core0.g_dc.dc0.valid_q[i])
                            for (int w = 0; w < core0.DC_WORDS; w++) begin
                                dc_a = ((longint'(core0.g_dc.dc0.tag_q[i]) << $clog2(core0.DC_LINES)) + i) * core0.DC_WORDS + w;
                                if (core0.g_dc.dc0.data_q[i][w] !== mem0.sram0.memory[dc_a]) begin
                                    $display("LOCKSTEP_DIVERGENCE: D$ line %0d dword %0d (RAM[%0h]) holds %016h, RAM %016h",
                                             i, w, dc_a * 8, core0.g_dc.dc0.data_q[i][w], mem0.sram0.memory[dc_a]);
                                    $display("LOCKSTEP_RESULT: FAIL (the D$ differs from RAM at a halt)");
                                    $finish;
                                end
                            end
            end
`endif
        end else begin : g_core
            ref_core #(.QV_MUTANT(QV_MUTANT)) core0 (`LS_CORE_PORTS);
            assign fs1     = 2'b0;                   // one channel
            assign fflags1 = 5'b0;
            assign fs2     = 2'b0;
            assign fflags2 = 5'b0;
        end
    endgenerate
    `undef LS_CORE_PORTS
    /* verilator lint_on PINCONNECTEMPTY */

    // channel 0: this side's retirement stream as before
    assign rvfi_valid = p_valid[0];
    assign rvfi_order = p_order[63:0];
    assign rvfi_insn = p_insn[31:0];
    assign rvfi_trap = p_trap[0];
    assign rvfi_halt = p_halt[0];
    assign rvfi_intr = p_intr[0];
    assign rvfi_mode = p_mode[1:0];
    assign rvfi_ixl = p_ixl[1:0];
    assign rvfi_rs1_addr = p_rs1_addr[4:0];
    assign rvfi_rs2_addr = p_rs2_addr[4:0];
    assign rvfi_rs1_rdata = p_rs1_rdata[63:0];
    assign rvfi_rs2_rdata = p_rs2_rdata[63:0];
    assign rvfi_rd_addr = p_rd_addr[4:0];
    assign rvfi_rd_wdata = p_rd_wdata[63:0];
    assign rvfi_pc_rdata = p_pc_rdata[63:0];
    assign rvfi_pc_wdata = p_pc_wdata[63:0];
    assign rvfi_mem_addr = p_mem_addr[63:0];
    assign rvfi_mem_rmask = p_mem_rmask[7:0];
    assign rvfi_mem_wmask = p_mem_wmask[7:0];
    assign rvfi_mem_rdata = p_mem_rdata[63:0];
    assign rvfi_mem_wdata = p_mem_wdata[63:0];
    assign rvfi_frd_wvalid = p_frd_wvalid[0];
    assign rvfi_frd_addr = p_frd_addr[4:0];
    assign rvfi_frd_wdata = p_frd_wdata[63:0];
    assign rvfi_csr_mepc_rmask = p_csr_mepc_rmask[63:0];
    assign rvfi_csr_mepc_wmask = p_csr_mepc_wmask[63:0];
    assign rvfi_csr_mepc_rdata = p_csr_mepc_rdata[63:0];
    assign rvfi_csr_mepc_wdata = p_csr_mepc_wdata[63:0];
    assign rvfi_csr_mcause_rmask = p_csr_mcause_rmask[63:0];
    assign rvfi_csr_mcause_wmask = p_csr_mcause_wmask[63:0];
    assign rvfi_csr_mcause_rdata = p_csr_mcause_rdata[63:0];
    assign rvfi_csr_mcause_wdata = p_csr_mcause_wdata[63:0];
    assign rvfi_csr_sepc_rmask = p_csr_sepc_rmask[63:0];
    assign rvfi_csr_sepc_wmask = p_csr_sepc_wmask[63:0];
    assign rvfi_csr_sepc_rdata = p_csr_sepc_rdata[63:0];
    assign rvfi_csr_sepc_wdata = p_csr_sepc_wdata[63:0];
    assign rvfi_csr_scause_rmask = p_csr_scause_rmask[63:0];
    assign rvfi_csr_scause_wmask = p_csr_scause_wmask[63:0];
    assign rvfi_csr_scause_rdata = p_csr_scause_rdata[63:0];
    assign rvfi_csr_scause_wdata = p_csr_scause_wdata[63:0];
    assign rvfi_csr_pmpcfg0_rmask = p_csr_pmpcfg0_rmask[63:0];
    assign rvfi_csr_pmpcfg0_wmask = p_csr_pmpcfg0_wmask[63:0];
    assign rvfi_csr_pmpcfg0_rdata = p_csr_pmpcfg0_rdata[63:0];
    assign rvfi_csr_pmpcfg0_wdata = p_csr_pmpcfg0_wdata[63:0];
    assign rvfi_csr_pmpaddr0_rmask = p_csr_pmpaddr0_rmask[63:0];
    assign rvfi_csr_pmpaddr0_wmask = p_csr_pmpaddr0_wmask[63:0];
    assign rvfi_csr_pmpaddr0_rdata = p_csr_pmpaddr0_rdata[63:0];
    assign rvfi_csr_pmpaddr0_wdata = p_csr_pmpaddr0_wdata[63:0];
    assign rvfi_csr_medeleg_rmask = p_csr_medeleg_rmask[63:0];
    assign rvfi_csr_medeleg_wmask = p_csr_medeleg_wmask[63:0];
    assign rvfi_csr_medeleg_rdata = p_csr_medeleg_rdata[63:0];
    assign rvfi_csr_medeleg_wdata = p_csr_medeleg_wdata[63:0];

    // channel 1 (O4): the second retirement of a pair, and its snapshot fields (minstret counts channel 0)
    generate
        if (NRET > 1) begin : g_ch1
            assign rvfi1_valid = p_valid[1];
            assign rvfi1_order = p_order[127:64];
            assign rvfi1_insn = p_insn[63:32];
            assign rvfi1_trap = p_trap[1];
            assign rvfi1_intr = p_intr[1];
            assign rvfi1_mode = p_mode[3:2];
            assign rvfi1_rs1_addr = p_rs1_addr[9:5];
            assign rvfi1_rs2_addr = p_rs2_addr[9:5];
            assign rvfi1_rd_addr = p_rd_addr[9:5];
            assign rvfi1_rs1_rdata = p_rs1_rdata[127:64];
            assign rvfi1_rs2_rdata = p_rs2_rdata[127:64];
            assign rvfi1_rd_wdata = p_rd_wdata[127:64];
            assign rvfi1_pc_rdata = p_pc_rdata[127:64];
            assign rvfi1_pc_wdata = p_pc_wdata[127:64];
            assign rvfi1_mem_addr = p_mem_addr[127:64];
            assign rvfi1_mem_rdata = p_mem_rdata[127:64];
            assign rvfi1_mem_wdata = p_mem_wdata[127:64];
            assign rvfi1_mem_rmask = p_mem_rmask[15:8];
            assign rvfi1_mem_wmask = p_mem_wmask[15:8];
            assign o1_fp_wdata = p_frd_wdata[127:64];
            assign o1_fp_word  = {p_frd_wvalid[1], p_frd_addr[9:5], fs1, g_core.core0.frm_w, fflags1};
            assign o1_minstret = g_core.core0.csr_file0.minstret_q + 64'd1;
        end else begin : g_noch1
            assign rvfi1_valid = '0;
            assign rvfi1_order = '0;
            assign rvfi1_insn = '0;
            assign rvfi1_trap = '0;
            assign rvfi1_intr = '0;
            assign rvfi1_mode = '0;
            assign rvfi1_rs1_addr = '0;
            assign rvfi1_rs2_addr = '0;
            assign rvfi1_rd_addr = '0;
            assign rvfi1_rs1_rdata = '0;
            assign rvfi1_rs2_rdata = '0;
            assign rvfi1_rd_wdata = '0;
            assign rvfi1_pc_rdata = '0;
            assign rvfi1_pc_wdata = '0;
            assign rvfi1_mem_addr = '0;
            assign rvfi1_mem_rdata = '0;
            assign rvfi1_mem_wdata = '0;
            assign rvfi1_mem_rmask = '0;
            assign rvfi1_mem_wmask = '0;
            assign o1_fp_wdata = 64'b0;
            assign o1_fp_word  = 16'b0;
            assign o1_minstret = 64'b0;
            /* verilator lint_off UNUSEDSIGNAL */
            wire   fs1_unused  = |{fs1, fflags1};
            /* verilator lint_on UNUSEDSIGNAL */
        end
    endgenerate

    // channel 2 (W3): the third retirement of a group, likewise (minstret counts channels 0 and 1)
    generate
        if (NRET > 2) begin : g_ch2
            assign rvfi2_valid = p_valid[2];
            assign rvfi2_order = p_order[191:128];
            assign rvfi2_insn = p_insn[95:64];
            assign rvfi2_trap = p_trap[2];
            assign rvfi2_intr = p_intr[2];
            assign rvfi2_mode = p_mode[5:4];
            assign rvfi2_rs1_addr = p_rs1_addr[14:10];
            assign rvfi2_rs2_addr = p_rs2_addr[14:10];
            assign rvfi2_rd_addr = p_rd_addr[14:10];
            assign rvfi2_rs1_rdata = p_rs1_rdata[191:128];
            assign rvfi2_rs2_rdata = p_rs2_rdata[191:128];
            assign rvfi2_rd_wdata = p_rd_wdata[191:128];
            assign rvfi2_pc_rdata = p_pc_rdata[191:128];
            assign rvfi2_pc_wdata = p_pc_wdata[191:128];
            assign rvfi2_mem_addr = p_mem_addr[191:128];
            assign rvfi2_mem_rdata = p_mem_rdata[191:128];
            assign rvfi2_mem_wdata = p_mem_wdata[191:128];
            assign rvfi2_mem_rmask = p_mem_rmask[23:16];
            assign rvfi2_mem_wmask = p_mem_wmask[23:16];
            assign o2_fp_wdata = p_frd_wdata[191:128];
            assign o2_fp_word  = {p_frd_wvalid[2], p_frd_addr[14:10], fs2, g_core.core0.frm_w, fflags2};
            assign o2_minstret = g_core.core0.csr_file0.minstret_q + 64'd2;
        end else begin : g_noch2
            assign rvfi2_valid = '0;
            assign rvfi2_order = '0;
            assign rvfi2_insn = '0;
            assign rvfi2_trap = '0;
            assign rvfi2_intr = '0;
            assign rvfi2_mode = '0;
            assign rvfi2_rs1_addr = '0;
            assign rvfi2_rs2_addr = '0;
            assign rvfi2_rd_addr = '0;
            assign rvfi2_rs1_rdata = '0;
            assign rvfi2_rs2_rdata = '0;
            assign rvfi2_rd_wdata = '0;
            assign rvfi2_pc_rdata = '0;
            assign rvfi2_pc_wdata = '0;
            assign rvfi2_mem_addr = '0;
            assign rvfi2_mem_rdata = '0;
            assign rvfi2_mem_wdata = '0;
            assign rvfi2_mem_rmask = '0;
            assign rvfi2_mem_wmask = '0;
            assign o2_fp_wdata = 64'b0;
            assign o2_fp_word  = 16'b0;
            assign o2_minstret = 64'b0;
            /* verilator lint_off UNUSEDSIGNAL */
            wire   fs2_unused  = |{fs2, fflags2};
            /* verilator lint_on UNUSEDSIGNAL */
        end
    endgenerate

    logic        magic_set_we, magic_clr_we;
    logic [31:0] magic_set_wdata, magic_clr_wdata;

    // (W3a) the pipelined core's store buffer may drain a beat a cycle: the memory forwards and latches a request
    // presented in a response cycle, and counts those stores (printed at the end: a gate of the feature needs some)
    localparam bit SB_PIPE = CORE_PIPE && (`QV_PIPE_SB_PIPE != 0);
    logic [31:0] b2b_n;
    final if (SB_PIPE) $display("LOCKSTEP_B2B %0d", b2b_n);
    lockstep_mem #(
        .MEMCFG_CACHE(MEMCFG_CACHE),
        .DELAY_MAX(DELAY_MAX),
        .BUS_DC(BUS_DC),
        .SB_PIPE(SB_PIPE),
        .FETCH16(LS_FETCH16)
    ) mem0 (
        .clk(clk), .rst(rst),
        .delay_seed_fetch_i(delay_seed_fetch_i), .delay_seed_mem_i(delay_seed_mem_i),
        .fetch_addr_i(wb_fetch_addr), .fetch_cyc_i(wb_fetch_cyc), .fetch_stb_i(wb_fetch_stb),
        .fetch_dat_o(wb_fetch_dat), .fetch_ack_o(wb_fetch_ack), .fetch_err_o(wb_fetch_err),
        .fetch_dat_hi_o(wb_fetch_dat_hi),
        .mem_addr_i(wb_mem_addr), .mem_dat_i(wb_mem_dat_o), .mem_dat_o(wb_mem_dat_i),
        .mem_sel_i(wb_mem_sel), .mem_we_i(wb_mem_we),
        .mem_cyc_i(wb_mem_cyc), .mem_stb_i(wb_mem_stb),
        .mem_ack_o(wb_mem_ack), .mem_err_o(wb_mem_err), .mem_lock_i(wb_mem_lock),
        .icache_flush_i(icache_flush),
        .o_magic_set_we(magic_set_we), .o_magic_set_wdata(magic_set_wdata),
        .o_magic_clr_we(magic_clr_we), .o_magic_clr_wdata(magic_clr_wdata),
        .o_wr_valid(o_wr_valid), .o_wr_addr(o_wr_addr), .o_wr_sel(o_wr_sel), .o_wr_data(o_wr_data),
        .o_rd_valid(o_mmio_rd_valid), .o_rd_addr(o_mmio_rd_addr), .o_rd_data(o_mmio_rd_data),
        .o_b2b(b2b_n)
    );

    // The levels drop on this side's own RETIRED store to MAGIC_CLR, seen through RVFI, never on the
    // bus write: the pipelined core writes the bus a cycle before the store retires and ref_core in the same
    // cycle, so a bus-keyed drop lands on different sides of a sample point on the two sides. Keyed
    // on retirement the stimulus is a pure function of the retirement stream, as lockstep_irq.sv
    // promises. (The MMIO device's own strobe, magic_clr_we, is no longer used.)
    localparam logic [31:0] MAGIC_DWORD = `QV_LOCKSTEP_MAGIC_SET & ~32'h7;
    wire        ret_clr_we    = rvfi_valid && !rvfi_trap && (rvfi_mem_wmask[7:4] != 4'b0)
                                && (rvfi_mem_addr[31:3] == MAGIC_DWORD[31:3]);
    wire [31:0] ret_clr_wdata = rvfi_mem_wdata[63:32];
    wire        ret_clr_we1    = rvfi1_valid && !rvfi1_trap && (rvfi1_mem_wmask[7:4] != 4'b0)
                                 && (rvfi1_mem_addr[31:3] == MAGIC_DWORD[31:3]);
    wire [31:0] ret_clr_wdata1 = rvfi1_mem_wdata[63:32];
    wire        ret_clr_we2    = rvfi2_valid && !rvfi2_trap && (rvfi2_mem_wmask[7:4] != 4'b0)
                                 && (rvfi2_mem_addr[31:3] == MAGIC_DWORD[31:3]);
    wire [31:0] ret_clr_wdata2 = rvfi2_mem_wdata[63:32];

    lockstep_irq irq0 (
        .clk(clk), .rst(rst),
        .irq_mode_i(irq_mode_i), .seed_i(irq_seed_i), .density_i(irq_density_i), .late_i(irq_late_i),
        .bnd_mode_i(bnd_mode_i), .bnd_i(bnd_i),
        .rvfi_valid(rvfi_valid),
        .magic_clr_we(ret_clr_we), .magic_clr_wdata(ret_clr_wdata),
        .rvfi_valid2(rvfi1_valid), .magic_clr_we2(ret_clr_we1), .magic_clr_wdata2(ret_clr_wdata1),
        .rvfi_valid3(rvfi2_valid), .magic_clr_we3(ret_clr_we2), .magic_clr_wdata3(ret_clr_wdata2),
        .o_mtip(irq_mtip), .o_meip(irq_meip), .o_seip(irq_seip), .o_msip(irq_msip)
    );

    // The Debug Module itself (its System Bus Access port is unused here) and the scripted debugger in
    // front of it. With dbg_mode_i == 0 the script never acts and nothing on these wires moves.
    /* verilator lint_off PINCONNECTEMPTY */
    dm #(.HAS_FPR(`QV_FPU_EN != 0)) dm0 (
        .clk(clk), .rst(rst),
        .i_reg_addr(dmi_addr), .i_reg_wdata(dmi_wdata), .i_reg_we(dmi_we && !stop_i), .i_reg_re(1'b0),
        .o_reg_rdata(dmi_rdata),
        .i_hart_halted(dbg_halted),
        .o_debug_halt_req(dm_halt_req), .o_debug_resume_req(dm_resume_req),
        .o_dm_gpr_we(dm_gpr_we), .o_dm_gpr_sel(dm_gpr_sel),
        .o_dm_gpr_wdata(dm_gpr_wdata), .i_dm_gpr_rdata(dm_gpr_rdata),
        .o_dm_csr_we(dm_csr_we), .o_dm_csr_addr(dm_csr_addr),
        .o_dm_csr_wdata(dm_csr_wdata), .i_dm_csr_rdata(dm_csr_rdata),
        .o_dm_fpr_we(dm_fpr_we), .o_dm_fpr_sel(dm_fpr_sel),
        .o_dm_fpr_wdata(dm_fpr_wdata), .i_dm_fpr_rdata(dm_fpr_rdata),
        .o_progbuf_start(progbuf_start), .i_progbuf_pc(progbuf_pc),
        .o_progbuf_data(progbuf_data), .i_progbuf_done(progbuf_done),
        .i_progbuf_abort(progbuf_abort),
        .o_sba_addr(), .o_sba_dat(), .i_sba_dat(64'b0),
        .o_sba_sel(), .o_sba_we(), .o_sba_cyc(), .o_sba_stb(),
        .i_sba_ack(1'b0), .i_sba_err(1'b0)
    );
    /* verilator lint_on PINCONNECTEMPTY */

    logic ev_valid_raw;
    assign o_ev_valid = ev_valid_raw && !stop_i;

    lockstep_dbg dbg0 (
        .clk(clk), .rst(rst),
        .mode_i(dbg_mode_i), .seed_i(dbg_seed_i), .density_i(dbg_density_i), .feat_i(dbg_feat_i),
        .late_i(dbg_late_i), .max_retire_i(dbg_max_retire_i),
        .rvfi_valid(rvfi_valid), .rvfi_valid2(rvfi1_valid), .rvfi_valid3(rvfi2_valid),
        .debug_mode_i(dbg_halted), .bnd_mode_i(bnd_mode_i), .last_bnd_i(last_bnd_q),
        .o_reg_addr(dmi_addr), .o_reg_wdata(dmi_wdata), .o_reg_we(dmi_we), .i_reg_rdata(dmi_rdata),
        .o_halt_req(script_halt_req),
        .o_ev_valid(ev_valid_raw), .o_ev_kind(o_ev_kind), .o_ev_order(o_ev_order),
        .o_ev_a(o_ev_a), .o_ev_b(o_ev_b)
    );

    // magic_set_we/wdata are captured for symmetry with the plan's "set"
    // register but nothing drives real behavior off it yet -- no
    // generated program writes it today (see gen/qvgen.py's own
    // MAGIC_IRQ_CLR-only convention). Silence the unused-signal warning
    // rather than pretend a consumer exists.
    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_magic_set = magic_set_we & (|magic_set_wdata) & magic_clr_we & (|magic_clr_wdata);
    /* verilator lint_on UNUSEDSIGNAL */

    // Derived cause/tval -- identical technique to testbench/rvfi_tracer.sv.
    // rvfi_csr_{m,s}cause_wdata is architecturally don't-care whenever its
    // own wmask is 0 (RVFI CSR trace port convention) -- testbench/
    // rvfi_tracer.sv's identical derivation never hit this because it
    // only ever ran one core instance at a time, with nothing to compare
    // the resulting garbage against. Here it produced a real false
    // divergence: two identical ref_core instances, running the same
    // program under different bus delay, disagreeing on `cause` for a
    // retirement that (per its matching mcause_w/scause_w snapshot on
    // both sides) never actually wrote either CSR -- caught by an actual
    // REF-vs-REF run with perturbed timing, not by inspection. Gating on
    // the relevant wmask makes both sides deterministically settle on 0
    // instead of reading whatever stale value happened to be sitting on
    // that wire.
    wire cause_wmask_relevant = g_core.core0.route_to_s ? (|rvfi_csr_scause_wmask) : (|rvfi_csr_mcause_wmask);
    assign o_cause = (rvfi_trap && cause_wmask_relevant) ? (g_core.core0.route_to_s ? rvfi_csr_scause_wdata : rvfi_csr_mcause_wdata) : 64'b0;
    assign o_tval  = rvfi_trap ? g_core.core0.trap_val : 64'b0;

    // Full CSR/privilege snapshot. Most of these are already exposed as
    // ref_core.sv's own internal top-level nets (see its csr_file0
    // instantiation); only current_priv and the 5 CSRs csr_file.sv never
    // re-exports need a peek past csr_file0 itself.
    assign o_current_priv = g_core.core0.current_priv;
    assign o_mtvec    = g_core.core0.mtvec_w;
    assign o_stvec     = g_core.core0.stvec_w;
    assign o_mepc      = g_core.core0.mepc_w;
    assign o_sepc      = g_core.core0.sepc_w;
    assign o_mcause    = g_core.core0.mcause_w;
    assign o_scause    = g_core.core0.scause_w;
    assign o_satp      = g_core.core0.satp_w;
    assign o_medeleg   = g_core.core0.medeleg_w;
    assign o_mideleg   = g_core.core0.mideleg_w;
    assign o_mie       = g_core.core0.mie_w;
    assign o_mip       = g_core.core0.mip_w;
    assign o_dcsr      = g_core.core0.dcsr_w;
    assign o_dpc       = g_core.core0.dpc_w;
    assign o_pmpcfg0   = g_core.core0.pmpcfg0_w;
    assign o_pmpaddr0  = g_core.core0.pmpaddr0_w;
    assign o_pmpaddr1  = g_core.core0.pmpaddr1_w;
    assign o_pmpaddr2  = g_core.core0.pmpaddr2_w;
    assign o_pmpaddr3  = g_core.core0.pmpaddr3_w;
    assign o_mstatus_mpp  = g_core.core0.mstatus_mpp_w;
    assign o_mstatus_spp  = g_core.core0.mstatus_spp_w;
    assign o_mstatus_tsr  = g_core.core0.mstatus_tsr_w;
    assign o_mstatus_mie  = g_core.core0.mstatus_mie_w;
    assign o_mstatus_sie  = g_core.core0.mstatus_sie_w;
    assign o_mstatus_mprv = g_core.core0.mstatus_mprv_w;
    assign o_mstatus_sum  = g_core.core0.mstatus_sum_w;
    assign o_mstatus_mxr  = g_core.core0.mstatus_mxr_w;
    assign o_mstatus_tvm  = g_core.core0.mstatus_tvm_w;
    // F/D: the same names in both cores (csr_file0's exports)
    assign o_fp_word  = {rvfi_frd_wvalid, rvfi_frd_addr, g_core.core0.mstatus_fs_w, g_core.core0.frm_w,
                         g_core.core0.fflags_w};
    assign o_fp_wdata = rvfi_frd_wdata;

    // Not re-exported anywhere in csr_file0's own port list -- a true
    // peek past it.
    assign o_mtval    = g_core.core0.csr_file0.mtval_q;
    assign o_stval     = g_core.core0.csr_file0.stval_q;
    assign o_mscratch  = g_core.core0.csr_file0.mscratch_q;
    assign o_sscratch  = g_core.core0.csr_file0.sscratch_q;
    assign o_minstret  = g_core.core0.csr_file0.minstret_q;
endmodule
