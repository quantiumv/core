// SPDX-License-Identifier: MIT

/* ------------------------------------------------------------------------- */


/*
 * Module: soc
 *
 * Top-level integration: {core0's mem port, dm0} (two Wishbone masters,
 * Milestone 8) <-> wb_arbiter2 <-> wb_addr_decoder <-> {cache_complex's
 * data port -> wb4_sram, uart16550, clint0, plic0}, plus core0's fetch
 * port straight into cache_complex's fetch port (see below). Exactly
 * the wiring already proven in
 * testbench/core_wb_tb.sv (for core<->decoder<->{ram,uart}),
 * testbench/core_cache_harness.sv (for core<->cache_complex<->sram), and
 * testbench/decoder_clint_harness.sv (for decoder<->{ram,uart,clint} at
 * the bus level, see that harness's own header for exactly what it does
 * and doesn't cover) -- this file adds no new logic of its own, only the
 * connections between already-independently-verified pieces.
 *
 * core0.wb_fetch_* (Pipelining P2 step 3b prerequisite) wires DIRECTLY
 * to cache0.fetch_* -- bypassing arb0/decoder0 entirely, not routed
 * through them the way wb_mem_* is. Code is only ever executed from
 * RAM, so fetch traffic has no address decode to need. This IS a
 * deliberate behavior change for a stray fetch to a non-RAM address
 * (UART/CLINT/PLIC/DRAM windows): it used to reach the peripheral via
 * decoder0 and typically trapped as an illegal instruction (cause 2)
 * on whatever register bits came back; it now misses in icache0, the
 * refill hits wb4_sram's own out-of-range check (addr[31:26] != 0 ->
 * err_o, no aliasing into RAM), and it traps cleanly as an instruction
 * access fault (cause 1, mtval = the address) -- the spec's answer for
 * fetching from non-executable memory. It also retires the old
 * cache_ifetch gating (wb_ifetch && !arb_grant): with two structurally
 * independent core-facing ports on cache_complex, there is no shared
 * request stream left for a System Bus Access to misclassify against
 * the wrong sub-cache.
 *
 * clint0 (design/clint.sv, Milestone 3, already independently verified)
 * hangs off the decoder's third slave port exactly like uart0 hangs off
 * its second -- see wb_addr_decoder.sv's own header for the 3-way
 * address map this now routes. clint0's mtip_o (this milestone) wires
 * directly to core0.i_mtip -- see clint_mtip below -- feeding core.sv's
 * machine-timer-interrupt-taking logic (design/core.sv's own Interrupts
 * section, near csr_file0's instantiation).
 *
 * cache_complex sits AFTER wb_addr_decoder, between it and wb4_sram --
 * not before the decoder. This is deliberate, not incidental ordering:
 * uart16550.sv is a real side-effecting MMIO peripheral (THR triggers a
 * genuine $write on every store; LSR is a poll register explicitly
 * structured to grow real serial timing later), and placing the cache
 * downstream of the decoder makes UART load/store traffic structurally
 * uncacheable -- cache_complex's data port simply never sees it (a
 * stray FETCH to a UART address is the one exception, and it faults
 * rather than being cached -- see core0.wb_fetch_* above) -- rather than requiring
 * the cache to duplicate the decoder's own addr_i[15] test internally,
 * with the real risk of getting it wrong (e.g. a cached LSR poll
 * silently breaking once real timing lands there). See the cache
 * hierarchy's own design notes (project memory: cache-hierarchy-plan) for
 * the full reasoning.
 *
 * clint0 sits outside cache_complex for the SAME structural reason, not
 * a separate one worth re-deriving: mtime free-runs every cycle and the
 * CPU never writes it, so a cached read would freeze at whatever value
 * it first saw, with nothing to ever invalidate it -- permanently
 * breaking any `while (mtime < deadline);` poll loop. Placing clint0
 * downstream of the decoder, alongside uart0, makes it structurally
 * uncacheable the same way -- not an incidental side effect of where it
 * happened to get wired, and NOT something a future refactor should
 * "simplify" by routing it through cache_complex alongside RAM.
 *
 * wb4_sram is instantiated here with an explicit num_words=8388608 (64MB)
 * override -- NOT the module's own default of 4096 (32KB), which every
 * other instantiation (core_wb_tb.sv's deliberately small test instance,
 * core_wb4_sram_harness.sv, and every other harness/testbench that wires
 * wb4_sram directly with its own explicit override) keeps using unchanged.
 * 64MB is sized for eventual Linux boot readiness -- tens of MB is the
 * practical floor for a Linux kernel + initramfs, and 32KB was never going
 * to get there. This is the real memory map wb_addr_decoder.sv's address
 * split (addr_i[26], sel_periph) is derived from; see that module's own
 * header comment for why the two aren't independent. wb4_sram.sv's own
 * module-level default parameter is deliberately left at 4096 -- changing
 * it would silently shrink or grow every OTHER test that instantiates the
 * module without its own override, which is explicitly out of scope here.
 * cache_complex's own cache size defaults (64 lines x
 * 4 words = 2KB per cache, 4KB combined) are likewise this module's
 * choice to keep, not something wb_addr_decoder.sv or wb4_sram.sv need to
 * know about -- the cache is fully transparent to both.
 *
 * I$/D$ coherence for self-modifying code (Zifencei, FENCE.I): closed
 * 2026-08-17, no longer a gap. core0.icache_flush_o (pulses one cycle on
 * FENCE.I's own retirement) wires straight to cache0.flush_i, which
 * cache_complex.sv passes through unconditionally to icache0 -- software
 * that stores new instruction bytes then executes FENCE.I before jumping
 * to them gets a correctly-invalidated I$, matching the RISC-V spec's
 * own Zifencei contract. D$ never needed an equivalent flush path --
 * write-through already keeps a store hit's cached copy and SRAM in
 * lockstep. See design/core.sv's icache_flush_o port comment and
 * design/icache.sv's flush_i port comment for the full timing proof.
 *
 * uart0 (design/uart16550.sv, CLINT/UART standards-compliance plan
 * Milestone 4) is now a SINGLE real 16550-register-compatible instance,
 * not two separate uart_tx/uart_rx halves -- this milestone RETIRES the
 * addr_i[4] TX/RX sub-decode that used to live in THIS file (soc.sv's
 * own first-ever address-decode logic, now gone again) along with
 * design/uart_tx.sv/design/uart_rx.sv themselves. The decoder's own
 * single uart_* port group now hangs directly off ONE uart16550
 * instance, exactly like clint0/plic0 already do off their own ports --
 * see design/uart16550.sv's own header for the real register map this
 * produces, and design/wb_addr_decoder.sv's header for why UART's own
 * base address (0x0400_8000) didn't need to move for this. The
 * instance is still named `uart0` (not a new name) -- several
 * testbenches hierarchically reference `dut.uart0.tx_history`/
 * `tx_history_count`, unchanged by this rewrite; only the RX-specific
 * `uart_rx0.push_byte`/`rx_count` references (2 files) needed renaming
 * to `uart0.*`, since uart_rx0 no longer exists as a separate instance.
 *
 * plic0 (design/plic.sv, Milestone 4 of the PMP+PLIC staged plan) hangs
 * off the decoder's fifth slave port, addr_i[22]'s own 4MB window (see
 * wb_addr_decoder.sv's own header). uart0.o_irq -> plic0.i_uart_rx_irq
 * (renamed from uart_rx0.o_rx_irq by this milestone's own uart16550.sv
 * rewrite, same LEVEL contract preserved), and plic0.o_meip/o_seip ->
 * core0.i_meip/i_seip, unchanged from the PMP+PLIC plan's own Milestone
 * 6 wiring.
 *
 * No UART pin exists at this level (or anywhere in this design) -- see
 * uart16550.sv's header for why: this milestone's UART "transmits" via
 * $write in simulation, not real serial timing, so there is nothing for
 * a top-level pin to carry.
 *
 * jtag_tck/jtag_tms/jtag_tdi/jtag_tdo/jtag_trst_n (Milestone 6 of the
 * EBREAK/JTAG staged plan) are this project's first-ever real top-level
 * pins -- everything else so far (UART, the debug ports below) has been
 * simulation-only or internal. jtag_tap0 (design/jtag_tap.sv) is a real
 * IEEE 1149.1 TAP FSM clocked on jtag_tck, genuinely asynchronous to
 * clk; it instantiates dm_dmi0 (design/dm_dmi.sv) internally, which owns
 * the DMI transport's own busy/sticky-error protocol and the clock
 * domain crossing back into dm0's plain register interface -- see both
 * files' own headers for the full CDC design. dm0 (design/dm.sv,
 * Milestone 5) is instantiated here for the first time; its Access
 * Register ports, previously left deliberately, explicitly unconnected
 * on core0 (no Debug Module instance existed at this level yet), are now
 * wired for real.
 */
`ifndef QV_FPU_EN
`define QV_FPU_EN 1
`endif
module soc (
    input logic clk,
    input logic rst,

    /*
     * ANSI defaults matter here, not just as a formality: ~10 existing
     * testbenches instantiate `soc dut (.clk(clk), .rst(rst));` with no
     * idea these pins exist. jtag_trst_n defaults to 1'b0 (ASSERTED --
     * jtag_tap0 stays cleanly, deterministically held in
     * Test-Logic-Reset, never X) specifically so those testbenches stay
     * compile/simulation-clean with no JTAG probe connected at all --
     * same reasoning this project already established for i_mtip/
     * i_debug_halt_req/etc.'s own ANSI defaults. jtag_tck defaults to
     * 1'b0 (idle low, never toggles without an explicit driver, so
     * jtag_tap0's FSM never advances past reset regardless). jtag_tms
     * defaults to 1'b1 (the safe idle level per JTAG convention -- if
     * TCK ever DID spuriously toggle, TMS=1 drives toward
     * Test-Logic-Reset, not deeper into a live scan). jtag_tdi's default
     * is arbitrary (1'b0) since it's only sampled while shifting, which
     * requires TCK to toggle in the first place.
     */
    input  logic jtag_tck = 1'b0,
    input  logic jtag_tms = 1'b1,
    input  logic jtag_tdi = 1'b0,
    output logic jtag_tdo,
    input  logic jtag_trst_n = 1'b0
);

    // core0's fetch-side port -- wired straight to cache0.fetch_* below,
    // never through arb0/decoder0 (see this file's own header comment).
    logic [31:0] core_wb_fetch_addr;
    logic [63:0] core_wb_fetch_dat;
    logic        core_wb_fetch_cyc, core_wb_fetch_stb, core_wb_fetch_ack, core_wb_fetch_err;

    // core0's mem-side port -- feeds arb0.m0_*, unchanged in shape from
    // the old single wb_* port, just renamed to distinguish it from the
    // fetch-side port above.
    logic [31:0] core_wb_mem_addr;
    logic [63:0] core_wb_mem_dat_m2s, core_wb_mem_dat_s2m;
    logic [7:0]  core_wb_mem_sel;
    logic        core_wb_mem_we, core_wb_mem_cyc, core_wb_mem_stb, core_wb_mem_ack, core_wb_mem_err;
    logic [31:0] wb_addr;
    logic [63:0] wb_dat_m2s, wb_dat_s2m;
    logic [7:0]  wb_sel;
    logic        wb_we, wb_cyc, wb_stb, wb_ack, wb_err;
    logic        wb_mem_lock;
    logic        icache_flush;
    logic        clint_mtip, clint_msip;
    logic [63:0] clint_mtime;      // Zicntr: the core's time CSR
    // plic_meip/plic_seip: forward-declared here (not near plic0's own
    // instantiation further down) -- core0's own instantiation, right
    // below, needs them at i_meip/i_seip, but plic0 itself (which drives
    // them) is only instantiated much later in this file. Same
    // "declare early, drive late" split this codebase already uses
    // throughout core.sv for the identical Icarus declared-before-used
    // reason.
    logic        plic_meip, plic_seip;

    /*
     * Debug Module wiring (Milestone 6) -- dm0's Access Register ports
     * are declared here, ahead of core0's own instantiation, since
     * core0 is the FIRST thing this file instantiates but dm0/jtag_tap0
     * (further down) are what actually drive/consume these wires.
     */
    logic debug_mode;
    logic debug_halt_req, debug_resume_req;
    logic dm_gpr_we, dm_csr_we;
    logic [4:0]  dm_gpr_sel;
    logic [11:0] dm_csr_addr;
    logic [63:0] dm_gpr_wdata, dm_csr_wdata, dm_gpr_rdata, dm_csr_rdata;
    logic        dm_fpr_we;                 // F/D: Access Register to the FP registers (dm0's HAS_FPR)
    logic [4:0]  dm_fpr_sel;
    logic [63:0] dm_fpr_wdata, dm_fpr_rdata;
    logic        progbuf_start, progbuf_done, progbuf_abort;
    logic [3:0]  progbuf_pc;
    logic [31:0] progbuf_data;
    logic [31:0] sba_addr;
    logic [63:0] sba_dat_m2s, sba_dat_s2m;
    logic [7:0]  sba_sel;
    logic        sba_we, sba_cyc, sba_stb, sba_ack, sba_err;

    // RAM is addr[26] == 0 (wb_addr_decoder.sv): the 64 MB the store buffer may post stores into. (The reference
    // build has no such parameter: its `core` is ref_core.)
`ifdef QV_REF_AS_CORE
`define QV_SOC_CORE_PARAMS
`else
`define QV_SOC_CORE_PARAMS #(.PMA_RAM_SIZE(64'h0400_0000), .FETCH16(SOC_FETCH16))
`endif
    // (W3b) the pipelined core fetches 16-byte blocks (QV_PIPE_FETCH16, default 1 since W3h): the I$ answers both
    // dwords of a block (cache_complex's FETCH_PAIR) and the core takes the upper one on wb_fetch_dat_hi_i
`ifndef QV_PIPE_FETCH16
`define QV_PIPE_FETCH16 1
`endif
`ifdef QV_REF_AS_CORE
    localparam bit SOC_FETCH16 = 1'b0;
`else
    localparam bit SOC_FETCH16 = (`QV_PIPE_FETCH16 != 0);
`endif
    /* verilator lint_off UNUSEDSIGNAL */
    logic [63:0] core_wb_fetch_dat_hi;      // (the reference core has no upper fetch dword)
    /* verilator lint_on UNUSEDSIGNAL */
    // (O5a) the pipelined core with its own D$ (QV_PIPE_DCACHE, the same default as design/pipe/core.sv): the D$ on
    // the bus is then left out (cache0's data port goes straight to memory, as the D$ would forward a miss), and the
    // Debug Module's writes to RAM empty their line from the core's D$
`ifndef QV_PIPE_DCACHE
`define QV_PIPE_DCACHE 1
`endif
`ifdef QV_REF_AS_CORE
    localparam bit SOC_BUS_DC = 1'b1;
`else
    localparam bit SOC_BUS_DC = (`QV_PIPE_DCACHE == 0);
`endif
    // (W3a) the pipelined core's store buffer drains a beat a cycle (QV_PIPE_SB_PIPE, the same default as
    // design/pipe/core.sv): its next beat is on the bus in the previous one's response cycle, which arb0 then forwards
    // for the core (PIPE_M0) while still dropping the Debug Module's held request
`ifndef QV_PIPE_SB_PIPE
`define QV_PIPE_SB_PIPE 1
`endif
`ifdef QV_REF_AS_CORE
    localparam bit SOC_SB_PIPE = 1'b0;
`else
    localparam bit SOC_SB_PIPE = (`QV_PIPE_SB_PIPE != 0);
`endif
    core `QV_SOC_CORE_PARAMS core0 (
        .clk(clk), .rst(rst),
        .wb_fetch_addr_o(core_wb_fetch_addr), .wb_fetch_cyc_o(core_wb_fetch_cyc),
        .wb_fetch_stb_o(core_wb_fetch_stb), .wb_fetch_dat_i(core_wb_fetch_dat),
        .wb_fetch_ack_i(core_wb_fetch_ack), .wb_fetch_err_i(core_wb_fetch_err),
        .wb_mem_addr_o(core_wb_mem_addr), .wb_mem_dat_o(core_wb_mem_dat_m2s), .wb_mem_dat_i(core_wb_mem_dat_s2m),
        .wb_mem_sel_o(core_wb_mem_sel), .wb_mem_we_o(core_wb_mem_we), .wb_mem_cyc_o(core_wb_mem_cyc),
        .wb_mem_stb_o(core_wb_mem_stb), .wb_mem_ack_i(core_wb_mem_ack), .wb_mem_err_i(core_wb_mem_err),
        .wb_mem_lock_o(wb_mem_lock),
        .icache_flush_o(icache_flush), .i_mtip(clint_mtip), .i_time(clint_mtime),
        .i_meip(plic_meip), .i_seip(plic_seip), .i_msip(clint_msip),
`ifndef QV_REF_AS_CORE
        .i_snoop_valid(sba_we && sba_ack && !sba_err && !sba_addr[26]), .i_snoop_addr(sba_addr[31:3]),
        .wb_fetch_dat_hi_i(core_wb_fetch_dat_hi),
`endif

        /*
         * Milestone 4 (core.sv halt/resume FSM) added real
         * i_debug_halt_req/i_debug_resume_req/o_debug_mode ports;
         * Milestone 5 (design/dm.sv) added the Access Register
         * i_dm_.../o_dm_... ports. Both were left deliberately
         * unconnected through Milestone 5 (no Debug Module instance
         * existed at this level yet) -- Milestone 6 is that
         * instantiation, real for the first time: dm0 (further down)
         * drives every one of these. Milestone 7 adds the Program
         * Buffer ports, wired the same way.
         */
        .o_debug_mode(debug_mode),
        .i_debug_halt_req(debug_halt_req), .i_debug_resume_req(debug_resume_req),
        .i_dm_gpr_we(dm_gpr_we), .i_dm_gpr_sel(dm_gpr_sel),
        .i_dm_gpr_wdata(dm_gpr_wdata), .o_dm_gpr_rdata(dm_gpr_rdata),
        .i_dm_csr_we(dm_csr_we), .i_dm_csr_addr(dm_csr_addr),
        .i_dm_csr_wdata(dm_csr_wdata), .o_dm_csr_rdata(dm_csr_rdata),
        .i_progbuf_start(progbuf_start), .o_progbuf_pc(progbuf_pc),
        .i_progbuf_data(progbuf_data), .o_progbuf_done(progbuf_done),
        .o_progbuf_abort(progbuf_abort),
        .i_dm_fpr_we(dm_fpr_we), .i_dm_fpr_sel(dm_fpr_sel),
        .i_dm_fpr_wdata(dm_fpr_wdata), .o_dm_fpr_rdata(dm_fpr_rdata)
    );

    /*
     * Milestone 8 (System Bus Access): arbitrates core0's own ordinary
     * bus traffic (m0, lower priority) against dm0's new SBA master port
     * (m1, higher priority -- see design/wb_arbiter2.sv's own header for
     * the policy) before either ever reaches decoder0, which needs no
     * changes at all -- it only ever sees ONE arbitrated master port
     * regardless of how many real masters sit upstream of it.
     *
     * DROP_REQ_ON_RESP: dm0's SBA holds cyc through its own ack cycle,
     * which every slave behind decoder0 would otherwise re-fire on -- see
     * design/wb_arbiter2.sv's own header.
     */
    wb_arbiter2 #(.DROP_REQ_ON_RESP(1'b1), .PIPE_M0(SOC_SB_PIPE)) arb0 (
        .clk(clk), .rst(rst),
        .m0_addr_i(core_wb_mem_addr), .m0_dat_i(core_wb_mem_dat_m2s), .m0_dat_o(core_wb_mem_dat_s2m),
        .m0_sel_i(core_wb_mem_sel), .m0_we_i(core_wb_mem_we), .m0_cyc_i(core_wb_mem_cyc), .m0_stb_i(core_wb_mem_stb),
        .m0_ack_o(core_wb_mem_ack), .m0_err_o(core_wb_mem_err), .m0_lock_i(wb_mem_lock),
        .m1_addr_i(sba_addr), .m1_dat_i(sba_dat_m2s), .m1_dat_o(sba_dat_s2m),
        .m1_sel_i(sba_sel), .m1_we_i(sba_we), .m1_cyc_i(sba_cyc), .m1_stb_i(sba_stb),
        .m1_ack_o(sba_ack), .m1_err_o(sba_err), .m1_lock_i(1'b0),
        .addr_o(wb_addr), .dat_o(wb_dat_m2s), .dat_i(wb_dat_s2m),
        .sel_o(wb_sel), .we_o(wb_we), .cyc_o(wb_cyc), .stb_o(wb_stb),
        .ack_i(wb_ack), .err_i(wb_err),
        /* verilator lint_off PINCONNECTEMPTY */
        .o_grant()
        /* verilator lint_on PINCONNECTEMPTY */
    );

    logic [31:0] ram_addr, uart_addr, clint_addr, plic_addr;
    logic [63:0] ram_dat_o, ram_dat_i, uart_dat_o, uart_dat_i, clint_dat_o, clint_dat_i, plic_dat_o, plic_dat_i;
    logic [7:0]  ram_sel, uart_sel, clint_sel, plic_sel;
    logic        ram_we, ram_cyc, ram_stb, ram_ack, ram_err;
    logic        uart_we, uart_cyc, uart_stb, uart_ack, uart_err;
    logic        clint_we, clint_cyc, clint_stb, clint_ack, clint_err;
    logic        plic_we, plic_cyc, plic_stb, plic_ack, plic_err;
    logic        uart_rx_irq;

    // See decoder0's own dram_* port comment below for the full reasoning.
    // Declared ahead of decoder0's instantiation -- Icarus requires a
    // plain net used in a port connection to already be declared, unlike
    // module-level ordering in general.
    logic dram_stub_cyc, dram_stub_stb;
    logic dram_stub_err_q;

    wb_addr_decoder decoder0 (
        .clk(clk), .rst(rst),
        .addr_i(wb_addr), .dat_i(wb_dat_m2s), .dat_o(wb_dat_s2m), .sel_i(wb_sel),
        .we_i(wb_we), .cyc_i(wb_cyc), .stb_i(wb_stb), .ack_o(wb_ack), .err_o(wb_err),
        .ram_addr_o(ram_addr), .ram_dat_o(ram_dat_o), .ram_dat_i(ram_dat_i),
        .ram_sel_o(ram_sel), .ram_we_o(ram_we), .ram_cyc_o(ram_cyc),
        .ram_stb_o(ram_stb), .ram_ack_i(ram_ack), .ram_err_i(ram_err),
        .uart_addr_o(uart_addr), .uart_dat_o(uart_dat_o), .uart_dat_i(uart_dat_i),
        .uart_sel_o(uart_sel), .uart_we_o(uart_we), .uart_cyc_o(uart_cyc),
        .uart_stb_o(uart_stb), .uart_ack_i(uart_ack), .uart_err_i(uart_err),
        .clint_addr_o(clint_addr), .clint_dat_o(clint_dat_o), .clint_dat_i(clint_dat_i),
        .clint_sel_o(clint_sel), .clint_we_o(clint_we), .clint_cyc_o(clint_cyc),
        .clint_stb_o(clint_stb), .clint_ack_i(clint_ack), .clint_err_i(clint_err),
        .plic_addr_o(plic_addr), .plic_dat_o(plic_dat_o), .plic_dat_i(plic_dat_i),
        .plic_sel_o(plic_sel), .plic_we_o(plic_we), .plic_cyc_o(plic_cyc),
        .plic_stb_o(plic_stb), .plic_ack_i(plic_ack), .plic_err_i(plic_err),

        /*
         * dram_addr_o/dram_dat_o/dram_sel_o/dram_we_o left explicitly,
         * deliberately unconnected -- design/wb_addr_decoder.sv's DRAM
         * slave (verification/taxi/rtl/dram_model.sv) instantiates a
         * SystemVerilog `interface` internally, so it can only be built
         * via Verilator, never iverilog (see verification/taxi/README.md).
         * This file must stay 100% iverilog-compatible -- it's compiled by
         * testbench/soc_tb.sv, testbench/soc_interrupt_tb.sv,
         * testbench/soc_c_regression_tb.sv, and others -- so it can never
         * instantiate dram_model.sv directly. Empty parens rather than
         * omitting the lines, so lint tools see this as deliberate, not a
         * forgotten connection -- same precedent core0's own
         * .o_instruction_address() already uses in design/core.sv.
         *
         * dram_cyc_o/dram_stb_o/dram_dat_i/dram_ack_i/dram_err_i, by
         * contrast, are wired to a tiny real stub below (dram_stub_err_q),
         * NOT left floating and NOT tied to bare constants -- a Milestone 8
         * review-fix, in two parts:
         *
         * (1) A floating dram_ack_i/dram_err_i reads as X in simulation,
         * and an `if (i_sba_ack || i_sba_err)` condition on an X operand
         * evaluates as false per IEEE 1800 -- so dm.sv's own SBA busy FSM
         * would NEVER see its access complete, hanging sba_busy_q forever.
         * Before System Bus Access existed, this window was reachable only
         * by software deliberately constructing such an address, which no
         * real firmware/testbench ever did -- an accepted gap. A debugger
         * driving SBA can target ANY address, including this one, making
         * the gap newly, involuntarily reachable.
         *
         * (2) The first fix attempt tied dram_err_i to a bare constant
         * 1'b1 -- WRONG, caught by jtag_dmi_e2e_tb.sv's own new SBA test
         * (see below) failing the very next resume: wb_addr_decoder.sv's
         * target_q latches which slave's ack/err to route ONE CYCLE AFTER
         * a request starts, so on the FIRST cycle of a brand new request,
         * err_o still reflects the PREVIOUS target's response. Every real
         * slave's err_i naturally decays back to 0 once idle (a registered
         * echo of its own cyc_i&&stb_i), so this staleness window is
         * harmless for RAM/UART/CLINT -- but a bare constant 1'b1 NEVER
         * decays, so the cycle right after an SBA-to-DRAM access, target_q
         * is still stale (==TARGET_DRAM) for one cycle while core0's own
         * unrelated fresh request lands, and that request spuriously
         * inherits a DRAM bus error it never asked for (concretely: a
         * post-resume instruction fetch got spuriously fault-trapped to
         * mtvec, PC landing at 0 instead of the real fetch address).
         * dram_stub_err_q fixes this by being a REAL registered echo of
         * cyc_i&&stb_i, mirroring wb4_sram.sv's own out-of-range
         * convention exactly (`if (cyc_i&&stb_i) err_o<=1; else
         * err_o<=0;`) -- it decays to 0 the very next idle cycle, just
         * like every other slave here, so it cannot leak into a later,
         * unrelated transaction the way the bare constant did.
         *
         * A real consumer exists only under
         * verification/taxi/rtl/decoder_dram_harness.sv; wiring
         * dram_model.sv into THIS file for real would need a separate
         * Verilator-only top-level, not a change here -- see
         * verification/taxi/README.md's Status section.
         */
        /* verilator lint_off PINCONNECTEMPTY */
        .dram_addr_o(), .dram_dat_o(), .dram_sel_o(), .dram_we_o(),
        /* verilator lint_on PINCONNECTEMPTY */
        .dram_cyc_o(dram_stub_cyc), .dram_stb_o(dram_stub_stb),
        .dram_dat_i('0), .dram_ack_i(1'b0), .dram_err_i(dram_stub_err_q)
    );

    always_ff @(posedge clk) begin
        if (rst) dram_stub_err_q <= 1'b0;
        else     dram_stub_err_q <= dram_stub_cyc && dram_stub_stb;
    end

    logic [31:0] mem_addr;
    logic [63:0] mem_dat_m2s, mem_dat_s2m;
    logic [7:0]  mem_sel;
    logic        mem_we, mem_cyc, mem_stb, mem_ack, mem_err;

    // cache0.fetch_* wired directly to core0's own fetch-side port -- see
    // this file's own header comment for why fetch traffic bypasses
    // arb0/decoder0 entirely. cache0.data_* stays behind decoder0 exactly
    // like the old single port did, fed by ram_* (core0's mem-side
    // traffic AND any System Bus Access targeting a RAM address, both
    // already correctly arbitrated/decoded upstream by arb0/decoder0
    // before either ever reaches here).
    cache_complex #(.DC_EN(SOC_BUS_DC), .FETCH_PAIR(SOC_FETCH16)) cache0 (
        .clk(clk), .rst(rst),
        .fetch_addr_i(core_wb_fetch_addr), .fetch_cyc_i(core_wb_fetch_cyc), .fetch_stb_i(core_wb_fetch_stb),
        .fetch_dat_o(core_wb_fetch_dat), .fetch_ack_o(core_wb_fetch_ack), .fetch_err_o(core_wb_fetch_err),
        .fetch_dat_hi_o(core_wb_fetch_dat_hi),
        .data_addr_i(ram_addr), .data_dat_i(ram_dat_o), .data_dat_o(ram_dat_i), .data_sel_i(ram_sel),
        .data_we_i(ram_we), .data_cyc_i(ram_cyc), .data_stb_i(ram_stb),
        .data_ack_o(ram_ack), .data_err_o(ram_err), .flush_i(icache_flush),
        .mem_addr_o(mem_addr), .mem_dat_o(mem_dat_m2s), .mem_dat_i(mem_dat_s2m),
        .mem_sel_o(mem_sel), .mem_we_o(mem_we), .mem_cyc_o(mem_cyc), .mem_stb_o(mem_stb),
        .mem_ack_i(mem_ack), .mem_err_i(mem_err)
    );

    // num_words=8388608 (x 8 bytes/word = 64MB) -- an explicit override of
    // wb4_sram.sv's own 4096/32KB module default, sized for Linux-boot
    // readiness; see this file's own header for the full reasoning, and
    // wb_addr_decoder.sv's header for the address-map split this drives
    // (addr_i[26]/sel_periph). wb4_sram.sv itself is NOT modified -- every
    // other instantiation (testbenches, harnesses) keeps the small default.
    wb4_sram #(
        .num_words(8388608)
    ) sram0 (
        .clk(clk), .rst(rst),
        .addr_i(mem_addr), .dat_i(mem_dat_m2s), .dat_o(mem_dat_s2m), .sel_i(mem_sel),
        .ack_o(mem_ack), .err_o(mem_err), .cyc_i(mem_cyc), .stb_i(mem_stb), .we_i(mem_we)
    );

    /*
     * uart0 (design/uart16550.sv): ONE real 16550-register-compatible
     * instance hanging directly off the decoder's single uart_* port
     * group -- the addr_i[4] TX/RX sub-decode this file used to do
     * itself is RETIRED by this milestone (see this file's own header),
     * since a real 16550 is architecturally one device with all 8
     * registers packed into ONE dword, addressed purely via sel_i
     * inside uart16550.sv itself (see that module's own header) -- no
     * decode of any kind is needed here any more.
     */
    uart16550 uart0 (
        .clk(clk), .rst(rst),
        .addr_i(uart_addr), .dat_i(uart_dat_o), .dat_o(uart_dat_i), .sel_i(uart_sel),
        .ack_o(uart_ack), .err_o(uart_err), .cyc_i(uart_cyc), .stb_i(uart_stb), .we_i(uart_we),
        .o_irq(uart_rx_irq)
    );

    clint clint0 (
        .clk(clk), .rst(rst),
        .addr_i(clint_addr), .dat_i(clint_dat_o), .dat_o(clint_dat_i), .sel_i(clint_sel),
        .ack_o(clint_ack), .err_o(clint_err), .cyc_i(clint_cyc), .stb_i(clint_stb), .we_i(clint_we),
        .mtip_o(clint_mtip),
        .msip_o(clint_msip),
        .mtime_o(clint_mtime)
    );

    plic plic0 (
        .clk(clk), .rst(rst),
        .addr_i(plic_addr), .dat_i(plic_dat_o), .dat_o(plic_dat_i), .sel_i(plic_sel),
        .ack_o(plic_ack), .err_o(plic_err), .cyc_i(plic_cyc), .stb_i(plic_stb), .we_i(plic_we),
        .i_uart_rx_irq(uart_rx_irq), .o_meip(plic_meip), .o_seip(plic_seip)
    );

    /*
     * Debug Module (Milestone 6): jtag_tap0's own plain register
     * interface output (o_reg_addr/o_reg_wdata/o_reg_we/i_reg_rdata,
     * see design/jtag_tap.sv's header) is wired directly to dm0's
     * matching input side -- this is a plain, same-clock-domain
     * register bus (jtag_tap0 already did the TCK->clk CDC bridging
     * internally via its own dm_dmi0 instance), not a new bus master on
     * the Wishbone fabric above.
     */
    logic [6:0]  dmi_reg_addr;
    logic [31:0] dmi_reg_wdata;
    logic        dmi_reg_we;
    logic        dmi_reg_re;
    logic [31:0] dmi_reg_rdata;

    jtag_tap jtag_tap0 (
        .tck(jtag_tck), .tms(jtag_tms), .tdi(jtag_tdi), .tdo(jtag_tdo), .trst_n(jtag_trst_n),
        .clk(clk), .rst(rst),
        .o_reg_addr(dmi_reg_addr), .o_reg_wdata(dmi_reg_wdata), .o_reg_we(dmi_reg_we),
        .o_reg_re(dmi_reg_re),
        .i_reg_rdata(dmi_reg_rdata)
    );

    dm #(.HAS_FPR(`QV_FPU_EN != 0)) dm0 (
        .clk(clk), .rst(rst),
        .i_reg_addr(dmi_reg_addr), .i_reg_wdata(dmi_reg_wdata), .i_reg_we(dmi_reg_we),
        .i_reg_re(dmi_reg_re),
        .o_reg_rdata(dmi_reg_rdata),
        .i_hart_halted(debug_mode),
        .o_debug_halt_req(debug_halt_req), .o_debug_resume_req(debug_resume_req),
        .o_dm_gpr_we(dm_gpr_we), .o_dm_gpr_sel(dm_gpr_sel),
        .o_dm_gpr_wdata(dm_gpr_wdata), .i_dm_gpr_rdata(dm_gpr_rdata),
        .o_dm_csr_we(dm_csr_we), .o_dm_csr_addr(dm_csr_addr),
        .o_dm_csr_wdata(dm_csr_wdata), .i_dm_csr_rdata(dm_csr_rdata),
        .o_dm_fpr_we(dm_fpr_we), .o_dm_fpr_sel(dm_fpr_sel),
        .o_dm_fpr_wdata(dm_fpr_wdata), .i_dm_fpr_rdata(dm_fpr_rdata),
        .o_progbuf_start(progbuf_start), .i_progbuf_pc(progbuf_pc),
        .o_progbuf_data(progbuf_data), .i_progbuf_done(progbuf_done),
        .i_progbuf_abort(progbuf_abort),
        .o_sba_addr(sba_addr), .o_sba_dat(sba_dat_m2s), .i_sba_dat(sba_dat_s2m),
        .o_sba_sel(sba_sel), .o_sba_we(sba_we), .o_sba_cyc(sba_cyc), .o_sba_stb(sba_stb),
        .i_sba_ack(sba_ack), .i_sba_err(sba_err)
    );

endmodule
