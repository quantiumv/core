// SPDX-License-Identifier: MIT

/*
 * qv_lsu -- the load/store unit: one memory op at a time, performed only
 * once it is the ROB head (so it is no longer speculative, and an MMIO
 * access happens exactly once). Loads, stores and the A extension.
 *
 *   IDLE       slot free (o_free); issue may dispatch a memory uop
 *   WAIT_HEAD  holding one; the address and everything derived from it
 *              were computed at dispatch. A flush drops it.
 *   BUS        Wishbone request in flight (an AMO's read, then its write)
 *   DRAIN      flushed while in flight: the request is never abandoned
 *              (dropping cyc early would let wb_arbiter2 hand the late ack
 *              to the other master), so wait for its ack/err and discard
 *
 * When the uop becomes the head: a misaligned access (natural alignment
 * per size; bytes never are) completes at once with cause 4/6 and never
 * touches the bus; so does one the PMP denies (cause 5 for a load, 7 for
 * everything that writes -- LR and the AMOs too -- see below); otherwise
 * the request goes out that same cycle. On
 * ack/err the uop completes on the slow writeback port and the slot is
 * free from the next cycle -- freeing it any later would let it re-issue
 * the access while the uop sits completed at the head. err is checked
 * before ack (the caches raise both): cause 5/7. tval is the exact access
 * address. cyc/stb drop combinationally in the ack/err cycle, as ref_core.sv
 * does, so a slave that re-samples requests in its response cycle never
 * sees a second one.
 *
 * Everything commit needs beyond the value -- the exception and the RVFI
 * memory fields -- is held in o_res until the next memory op completes;
 * only the head ever sits between completion and commit. Formats follow
 * ref_core.sv: bus addr {a[31:3],000} (bits 63:32 dropped), sel = size mask
 * << a[2:0], store data b << a[2:0]*8 unmasked, load data shifted down
 * then sign/zero-extended; RVFI addr {a[63:3],000}, masks = sel, rdata the
 * raw bus word, wdata the shifted b.
 *
 * Request encoding (from issue): op[4] = 0: op[3:0] = {is_store, signed,
 * size}, a = rs1, b = rs2 (store data) or the I-immediate (loads), imm =
 * the S-immediate; the address is a + imm for stores, a + b for loads.
 * op[4] = 1: an atomic, op[3:0] a qv_amo_op_e, is_word for .W (else .D),
 * a = rs1 = the address, b = rs2. Atomics are always sign-extended.
 *
 * Atomics follow ref_core.sv exactly, including its choices:
 *   - LR is a load, SC a store, the AMOs a read then a write; but all of
 *     them are in the store class for faults: misaligned is cause 6 and a
 *     bus error cause 7, whatever the phase (so LR faults like a store).
 *   - SC compares the reservation (held by commit, passed in) with its own
 *     address, a full 64-bit equality, in the cycle it becomes the head:
 *     everything older has committed by then and nothing else can change
 *     it. A match is an ordinary store that writes rd = 0; no match is a
 *     completion with rd = 1 and no bus access at all. A misaligned SC
 *     faults either way.
 *   - an AMO reads, then writes old OP rs2 (the .W forms work on the
 *     sign-extended low halves and sign-extend the result) with wb_mem_lock_o
 *     held from its read request through its write's response cycle, so the
 *     arbiter can't hand the bus to the other master in between. rd gets
 *     the old value. The write data is computed from registers, not from
 *     the bus input, which keeps wb_mem_dat_i out of that path.
 *   - an AMO's RVFI memory fields: both masks set, rdata the extracted old
 *     value, wdata the new value in its lane. A failed SC reports none.
 *
 * PMP (qv_pmp, a literal copy of ref_core.sv's check): the access itself,
 * [addr, addr + size - 1], is checked at the effective privilege -- M runs
 * at MPP while mstatus.MPRV is set -- once it is the head. Loads need R;
 * stores, SC, LR and AMOs need W. Priority: misaligned, then the PMP, then
 * the SC's reservation compare.
 *
 * o_head_started says the head's access is under way. An interrupt never
 * needs to wait for it: it is taken only in the cycle after a retirement,
 * when nothing can be on the bus (the core asserts this).
 *
 * Sv39 (P7c): with satp.MODE = Sv39, a privilege below M (the effective one:
 * MPRV applies) and no Program Buffer run, the head's address is translated
 * after the checks that need no physical address and before the PMP:
 *   misaligned          -> cause 4/6, no walk
 *   a failing SC        -> rd = 1, no walk, no PMP check (in Bare it still meets the PMP first)
 *   the translation     -> page fault: cause 13 for a load or LR, 15 for a store, SC or AMO (kind_wr);
 *                          access fault (PTE read denied or failed): 5/7 like any access fault of the class
 *   the PMP, on the physical address, at the effective privilege
 * The request goes out through o_xl_* to a qv_xlate (a held request, answered combinationally from
 * it), and the answer is registered (pa_q), so no TLB-to-PMP-to-bus path exists. An AMO is translated
 * once and its write phase reuses the address. tval, vaddr and the reservation stay on the virtual
 * address; the bus, the PMP and RVFI's memory address use the physical one. A flush while the
 * translation is pending cancels it (cannot happen in the real core: flushes only come in the cycle
 * after a retirement, when nothing waits, but the formal harness drives it freely).
 * An op can also come translated (i_req_xl, i_req_ppn: the load/store queue looked it up while it waited, O2c); it is
 * taken in with xlated_q set, as if its own lookup had hit.
 * PROBE (P10b): before the op is the head, its translation is looked up already (o_xl_nowalk: the TLB only,
 * never a walk). A hit without a fault is taken into pa_q at once, so the access can start in its first head
 * cycle; a miss or a hit that faults leaves everything to the head, which looks up again (and walks). An SC is
 * not looked up early (its reservation is the head's to judge). The answer stays right until the head: every
 * change of the privilege, MPRV, SUM, MXR or satp, and every SFENCE.VMA, flushes the op first, and only the
 * head's own walk fills this TLB (one op at a time).
 * The walker shares the memory port: i_ptw_beat (a PTE read of its in flight) keeps the LSU off the
 * bus, and o_bus_busy (an access started, or ready to start this cycle) keeps the walker off it.
 *
 * Store buffer (P9d, SB_EN): a plain store to RAM -- its physical address inside the PMA window
 * PMA_RAM_BASE/PMA_RAM_SIZE, not an atomic, not in a Program Buffer run -- does not use the bus at the head.
 * Once its checks pass it completes in that very cycle with the bus fields in o_res and o_res.posted set,
 * and commit pushes them into the store buffer as it retires. Every other access that reaches the bus
 * keeps the head and keeps its order with the buffered stores, which have retired and are older:
 *   - a plain load from RAM waits while the buffer still holds a store to the same dword (the drain is
 *     in order, so it is soon gone), then reads memory as usual -- no data is taken from the buffer, since
 *     the whole raw bus word is what RVFI reports;
 *   - an atomic, a load or store outside the window, a Program Buffer access waits for an empty buffer.
 * The buffer is the third master of the memory port: the LSU takes any ack/err for its own, so start is
 * held off while a drain beat is in flight (i_sb_beat) or decided in this cycle (i_sb_go), just as it is for
 * the walker's. o_load_near tells the buffer that a load that does not wait for it is among the oldest ROB
 * entries, so the drain yields to it.
 *
 * Early (O2, EARLY, with the load/store queue qv_lsq in front): an op that is translated, aligned, allowed by the
 * PMP, inside the PMA window and not part of a Program Buffer run goes before it is the head, when the queue says
 * no barrier is older (i_early): a plain load starts its bus access, a plain store is posted. Both complete like
 * any other access; the queue keeps the result until the op retires. Everything else -- faults (and the order of
 * their causes), atomics, the SC's reservation compare, MMIO, Program Buffer accesses, page walks -- still waits
 * for the head. Ops still go through here one at a time and in order, so loads are performed in program order. A
 * younger load waits for an older posted store to its dword exactly as for a buffered one: the queue's own match
 * is part of i_sb_match. o_head_started stays "an access the head started": an early load that is in flight when
 * an interrupt or a halt is taken is drained and done again later (it reads RAM, which has no side effects).
 *
 * The D$ inside the core (O5a, DC_EN, qv_dc beside this unit): a plain load from RAM that could start its access (at
 * the head or early, translated, aligned, allowed, no store-buffer match) does not use the bus. When the D$ holds its
 * dword it completes in that very cycle with the D$'s dword (done_dc); otherwise it asks the D$ for a refill
 * (o_dc_fill_req) and waits in BUS (fill_q) for the D$'s answer (i_dc_fill), driving nothing on the bus itself. A flush
 * or a kill during a refill drains it (the D$ finishes the line either way). A refill is a read of RAM, so it is not
 * "an access the head started" (o_head_started). The unit's own writes to RAM that do not go through the store
 * buffer (an SC, an AMO's write, a Program Buffer store, any store without the buffer) invalidate their line in the
 * D$ in their response cycle (o_dc_inv); the buffer's writes update it (the core wires that).
 *
 * Handoff (O2b, HANDOFF): the next op is taken (o_take) in the cycle the last one completes on the bus or is posted,
 * not a cycle later from IDLE, so a stream of loads keeps the bus busy. The completing op's result is written in that
 * same cycle as always, from its own registers. A completion without the bus (a fault, a failed SC) does not hand
 * off: it is the head's, and it either traps, which flushes everything younger, or retires next.
 */
module qv_lsu #(
    parameter bit          SB_EN        = 1'b0,
    parameter logic [63:0] PMA_RAM_BASE = 64'h0,
    parameter logic [63:0] PMA_RAM_SIZE = 64'h0,     // 0: nothing is RAM, nothing is posted
    parameter bit          PROBE        = 1'b0,      // the translation is looked up before the head (P10b)
    parameter bit          EARLY        = 1'b0,      // a plain RAM load or store goes before the head (O2)
    parameter bit          EARLY_ST     = 1'b1,      // ... the stores too (EARLY 1, this 0: only the loads)
    parameter bit          HANDOFF      = 1'b0,      // the next op is taken in the cycle the last one completes (O2b)
    parameter bit          DC_EN        = 1'b0,      // a plain RAM load is answered by the D$ in the core (O5a)
    parameter int          ROB_DEPTH    = qv_pkg::QV_ROB_DEPTH     // the ROB's size (its tags' wrap bit)
) (
    input  logic [(1<<qv_pkg::QV_ROB_TAG_W)-1:0] i_kill_vec = '0,   // (O3) tags killed by a recovery at execute
    input  logic                             clk,
    input  logic                             rst,
    input  logic                             i_flush,

    // pc, rvc, imm (atomics) and pred_next don't apply
    /* verilator lint_off UNUSEDSIGNAL */
    input  qv_pkg::fu_req_t                  i_req,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic                             o_free,

    input  logic                             i_head_valid,
    input  logic [qv_pkg::QV_ROB_TAG_W-1:0]  i_head_tag,
    input  logic                             i_early = 1'b0,      // (EARLY) no barrier is older than the held op
    input  logic                             i_req_xl = 1'b0,     // (O2c) i_req comes translated (the queue looked it up) ...
    input  logic [43:0]                      i_req_ppn = '0,      // ... to this physical page

    // LR/SC reservation, kept by commit
    input  logic                             i_res_valid,
    input  logic [63:0]                      i_res_addr,

    // PMP: the privilege commit keeps, mstatus.MPRV/MPP (data accesses only: an M-mode access runs
    // at MPP when MPRV is set) and csr_file0's PMP exports; the defaults are the reset state
    input  logic [1:0]                       i_priv = 2'b11,
    input  logic                             i_mprv = 1'b0,
    input  logic [1:0]                       i_mpp  = 2'b11,
    // a Program Buffer run is trusted: no PMP check on its data accesses
    input  logic                             i_pmp_bypass = 1'b0,
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [63:0]                      i_pmpcfg0  = 64'h0000_0000_0000_001F,
    input  logic [63:0]                      i_pmpaddr0 = 64'h003F_FFFF_FFFF_FFFF,
    input  logic [63:0]                      i_pmpaddr1 = 64'b0,
    input  logic [63:0]                      i_pmpaddr2 = 64'b0,
    input  logic [63:0]                      i_pmpaddr3 = 64'b0,
    /* verilator lint_on UNUSEDSIGNAL */

    output logic [31:0]                      wb_mem_addr_o,
    output logic [63:0]                      wb_mem_dat_o,
    output logic [7:0]                       wb_mem_sel_o,
    output logic                             wb_mem_we_o,
    output logic                             wb_mem_cyc_o,
    output logic                             wb_mem_stb_o,
    output logic                             wb_mem_lock_o,
    input  logic [63:0]                      wb_mem_dat_i,
    input  logic                             wb_mem_ack_i,
    input  logic                             wb_mem_err_i,

    output qv_pkg::wb_t                      o_wb,
    output qv_pkg::lsu_res_t                 o_res,
    output logic                             o_head_started,

    // Sv39: satp.MODE is Sv39 (csr_file0's satp[63:60] == 8)
    input  logic                             i_satp_on = 1'b0,
    // the translation request (see the header); o_xl_active and o_xl_priv are the context it is judged in
    output logic                             o_xl_req,
    output logic [63:0]                      o_xl_va,
    output logic                             o_xl_wr,
    output logic                             o_xl_active,
    output logic [1:0]                       o_xl_priv,
    output logic                             o_xl_cancel,
    output logic                             o_xl_nowalk,          // the request is a lookup only (before the head)
    input  logic                             i_xl_done = 1'b0,
    input  logic                             i_xl_pf = 1'b0,
    input  logic                             i_xl_af = 1'b0,
    input  logic [43:0]                      i_xl_ppn = 44'b0,
    // sharing the memory port with the walker
    input  logic                             i_ptw_beat = 1'b0,
    output logic                             o_bus_busy,
    // the store buffer
    input  logic                             i_sb_empty = 1'b1,
    input  logic                             i_sb_match = 1'b0,     // a buffered store to the dword o_sb_addr names
    input  logic                             i_sb_beat  = 1'b0,     // a drain beat is in flight
    input  logic                             i_sb_go    = 1'b0,     // ... is decided in this cycle (by an idle drain: i_sb_beat covers the rest)
    input  logic                             i_fetch_start = 1'b0,  // fetch's translated request starts its bus beat in this cycle: give way
    output logic [31:3]                      o_sb_addr,
    output logic                             o_load_near,
    output logic                             o_in_bus,     // an access is on the bus (registered state: no path to start)
    output logic                             o_take,       // i_req is taken in this cycle
    // (DC_EN) the D$ in the core: its lookup of o_sb_addr, its refill, and the unit's own writes past the buffer
    input  logic                             i_dc_hit = 1'b0,
    input  logic [63:0]                      i_dc_dat = 64'b0,
    input  logic                             i_dc_busy = 1'b0,      // a refill holds the memory port
    output logic                             o_dc_fill_req,
    input  logic                             i_dc_fill = 1'b0,
    input  logic [63:0]                      i_dc_fill_dat = 64'b0,
    input  logic                             i_dc_fill_err = 1'b0,
    output logic                             o_dc_inv,
    // (W3c) for a second engine and its queue (see below)
    output logic                             o_avail,
    output logic                             o_pa_plain,
    output logic                             o_port_want,
    output logic                             o_drive
);
    import qv_pkg::*;

    typedef enum logic [1:0] { S_IDLE, S_WAIT_HEAD, S_BUS, S_DRAIN } state_e;
    state_e state_q;

    logic [QV_ROB_TAG_W-1:0] tag_q;
    logic [63:0]             addr_q, wdata_q, old_q;
    logic [7:0]              sel_q;
    logic [1:0]              size_q;
    logic                    store_q, signed_q, misaligned_q;
    logic                    fp_q;              // F/D: an FP load: FLW is NaN-boxed
    logic                    atomic_q, phase_wr_q;      // phase_wr_q: an AMO's write has begun
    qv_amo_op_e              aop_q;

    // ---------------- at dispatch ----------------
    wire        req_atomic  = i_req.op[4];
    wire        req_is_sc   = req_atomic && (qv_amo_op_e'(i_req.op[3:0]) == QV_AMO_SC);
    wire        req_plain_store = !req_atomic && i_req.op[3];
    wire        req_store   = req_plain_store || req_is_sc;       // a bus write (SC: if it holds)
    wire [1:0]  req_size    = req_atomic ? (i_req.is_word ? 2'd2 : 2'd3) : i_req.op[1:0];
    wire        req_signed  = req_atomic || i_req.op[2];
    wire [63:0] req_addr    = req_atomic ? i_req.a : i_req.a + (req_plain_store ? i_req.imm : i_req.b);
    wire [7:0]  size_mask   = (req_size == 2'd0) ? 8'h01 : (req_size == 2'd1) ? 8'h03
                            : (req_size == 2'd2) ? 8'h0F : 8'hFF;
    wire        req_misaligned = (req_size == 2'd1) ? req_addr[0]
                               : (req_size == 2'd2) ? (req_addr[1:0] != 2'd0)
                               : (req_size == 2'd3) ? (req_addr[2:0] != 3'd0) : 1'b0;
    // (HANDOFF) the next op is taken in the cycle the last one completes on the bus or is posted (never after a
    // completion without the bus: a fault or a failed SC is the head's, and a younger op is flushed with it)
    wire        handoff;
    wire        accept      = ((state_q == S_IDLE) || handoff) && i_req.valid && !i_flush;

    // ---------------- what the held op is ----------------
    wire lr_q      = atomic_q && (aop_q == QV_AMO_LR);
    wire sc_q      = atomic_q && (aop_q == QV_AMO_SC);
    wire amo_q     = atomic_q && !lr_q && !sc_q;                  // read-modify-write
    wire word_q    = (size_q == 2'd2);
    wire kind_rd   = atomic_q ? !sc_q : !store_q;                 // reads memory: loads, LR, AMOs
    wire kind_wr   = atomic_q ? !lr_q : store_q;                  // writes it: stores, SC, AMOs
    wire fault_st  = store_q || atomic_q;                         // faults like a store: cause 6/7

    // ---------------- at the head ----------------
    wire at_head  = (state_q == S_WAIT_HEAD) && i_head_valid && (i_head_tag == tag_q) && !i_flush;
    wire sc_fail  = sc_q && !(i_res_valid && i_res_addr == addr_q);      // the reservation is a virtual address

    // ---------------- translation ----------------
    // On for a privilege below M (the effective one: M runs at MPP while MPRV is set), a Program Buffer
    // run excepted, when satp says Sv39. Constant while the op waits: every change of any of it
    // flushes. A misaligned access and a failing SC (under translation) complete without it.
    wire [1:0]  eff_priv = (i_mprv && i_priv == 2'b11) ? i_mpp : i_priv;
    wire        xl_on    = i_satp_on && !i_pmp_bypass && (eff_priv != 2'b11);
    logic       xlated_q;                  // the translation is in: pa_q holds the physical address
    logic [63:0] pa_q;
    wire        pa_valid = !xl_on || xlated_q;
    wire [63:0] pa       = xl_on ? pa_q : addr_q;

    wire x_req   = at_head && xl_on && !misaligned_q && !sc_fail && !xlated_q;
    // (PROBE) the same request before the head: a lookup only, and only its clean hit is taken
    wire x_probe = PROBE && (state_q == S_WAIT_HEAD) && !at_head && !i_flush && xl_on && !misaligned_q && !sc_q && !xlated_q;
    wire x_fault = x_req && i_xl_done && (i_xl_pf || i_xl_af);
    wire x_ok    = (x_req || x_probe) && i_xl_done && !i_xl_pf && !i_xl_af;
    assign o_xl_req    = x_req || x_probe;
    assign o_xl_nowalk = !x_req;
    assign o_xl_va     = addr_q;
    assign o_xl_wr     = kind_wr;           // a store, SC or AMO needs W and D; a load or LR does not
    assign o_xl_active = xl_on;
    assign o_xl_priv   = eff_priv;
    assign o_xl_cancel = (state_q == S_WAIT_HEAD) && i_flush && xl_on && !xlated_q;

    // ---------------- PMP ----------------
    // checked against the access itself, [pa, pa + size - 1], once it is the head and (under
    // translation) translated; loads need R, everything that writes (stores, SC, and LR and AMOs
    // too, as ref_core.sv has it) needs W; a misaligned access traps first, and a PMP fault comes before
    // the SC's reservation compare -- but under translation a failing SC never meets the PMP
    wire [63:0] end_addr = pa + (64'd1 << size_q) - 64'd1;
    logic       pmp_r_ok, pmp_w_ok;
    /* verilator lint_off PINCONNECTEMPTY */
    qv_pmp pmp0 (
        .i_pmpcfg0(i_pmpcfg0), .i_pmpaddr0(i_pmpaddr0), .i_pmpaddr1(i_pmpaddr1),
        .i_pmpaddr2(i_pmpaddr2), .i_pmpaddr3(i_pmpaddr3),
        .i_addr(pa), .i_end(end_addr), .i_priv(eff_priv),
        .o_read_ok(pmp_r_ok), .o_write_ok(pmp_w_ok), .o_exec_ok()
    );
    /* verilator lint_on PINCONNECTEMPTY */
    wire pmp_deny = !misaligned_q && !i_pmp_bypass && pa_valid && !(xl_on && sc_fail)
                    && !(fault_st ? pmp_w_ok : pmp_r_ok);

    // ---------------- the store buffer ----------------
    // what the access is, by its physical address (registered: addr_q or pa_q), for the buffer's rules
    /* verilator lint_off UNSIGNED */
    wire pa_in_window = (PMA_RAM_SIZE != 64'd0) && (pa[63:32] == 32'b0) && (pa >= PMA_RAM_BASE)
                        && ((pa - PMA_RAM_BASE) < PMA_RAM_SIZE);
    /* verilator lint_on UNSIGNED */
    wire is_ram       = SB_EN && pa_in_window;
    wire postable     = is_ram && store_q && !atomic_q && !i_pmp_bypass;      // a plain store to RAM
    wire match_case   = is_ram && !store_q && !atomic_q && !i_pmp_bypass;     // a plain load from RAM
    wire sb_wait      = match_case ? i_sb_match : (!postable && !i_sb_empty);
    assign o_sb_addr  = pa[31:3];

    // (EARLY) a plain load from RAM, or a postable store, before the head: one that faults waits for the head
    wire ram_ld    = pa_in_window && !store_q && !atomic_q && !i_pmp_bypass;
    wire early     = EARLY && i_early && (state_q == S_WAIT_HEAD) && !at_head && !i_flush
                     && (ram_ld || (EARLY_ST && postable));
    // (O3) the held op is killed by a recovery at execute: never the head (that is older than the branch), so it
    // waits or is an early load on the bus; it starts nothing (an access presented now could not be dropped), writes
    // nothing back, leaves WAIT_HEAD, and a bus access drains
    wire killed = ((state_q == S_WAIT_HEAD) || (state_q == S_BUS)) && i_kill_vec[tag_q];
    wire go        = at_head || (early && !killed);
    logic early_q;                         // the access on the bus was started early

    wire post_done = go && !misaligned_q && !pmp_deny && pa_valid && postable;
    // (DC_EN) a plain RAM load the D$ answers: a hit completes now, a miss asks for a refill (when the port is free)
    wire dc_ld     = DC_EN && ram_ld;
    wire dc_go     = go && dc_ld && !misaligned_q && !pmp_deny && pa_valid && !sb_wait;
    wire done_dc   = dc_go && i_dc_hit && !i_dc_busy;
    wire dc_miss   = dc_go && !i_dc_hit && !i_dc_busy && !i_ptw_beat && !i_sb_beat && !i_sb_go && !i_fetch_start;
    logic fill_q;                          // (DC_EN) the op in BUS waits for the D$'s refill, not for the bus
    wire start_raw = go && !misaligned_q && !pmp_deny && !sc_fail && pa_valid && !postable && !sb_wait && !dc_ld;
    wire start     = start_raw && !i_ptw_beat && !i_sb_beat && !i_sb_go && !i_fetch_start && !i_dc_busy;
    assign o_dc_fill_req = dc_miss;

    // a load that does not wait for the buffer, among the three oldest ROB entries (the tags carry a wrap bit,
    // so the difference modulo the ROB's pointer width is the distance): the drain yields to it
    wire [QV_ROB_TAG_W-1:0] head_dist = qv_rob_dist(tag_q, i_head_tag, $clog2(ROB_DEPTH) + 1);
    assign o_load_near = (state_q == S_WAIT_HEAD) && i_head_valid && match_case && pa_valid && !i_sb_match
                         && !misaligned_q && !pmp_deny && (head_dist <= QV_ROB_TAG_W'(2))
                         && (!EARLY || i_early || head_dist == '0)        // (EARLY) one that may start now
                         && !(dc_ld && i_dc_hit);                          // (DC_EN) a hit needs no port
    wire bus_resp = wb_mem_ack_i || wb_mem_err_i;
    wire resp     = fill_q ? i_dc_fill : bus_resp;               // (DC_EN) a refill's answer, else the bus's
    wire rsp_err  = fill_q ? i_dc_fill_err : wb_mem_err_i;
    wire in_bus   = (state_q == S_BUS) || (state_q == S_DRAIN);

    assign wb_mem_cyc_o  = (start || (in_bus && !fill_q)) && !bus_resp;
    assign wb_mem_stb_o  = wb_mem_cyc_o;
    assign wb_mem_addr_o = {pa[31:3], 3'b000};
    assign wb_mem_sel_o  = sel_q;
    assign wb_mem_we_o   = store_q || phase_wr_q;
    assign wb_mem_lock_o = amo_q && (start || in_bus);

    // an AMO's write data: old OP rs2, computed from registers
    wire [63:0] b_amo     = wdata_q >> {addr_q[2:0], 3'b000};
    wire [63:0] amo_wdata = amo_result(aop_q, word_q, old_q, b_amo) << {addr_q[2:0], 3'b000};
    assign wb_mem_dat_o   = phase_wr_q ? amo_wdata : wdata_q;

    assign o_free         = (state_q == S_IDLE);
    assign o_take         = accept;
    assign o_head_started = (start && !early) || (in_bus && !early_q && !fill_q);   // a refill reads RAM: not one
    assign o_in_bus       = in_bus;
    assign o_bus_busy     = start_raw || dc_miss || in_bus;    // the walker waits while this is high
    // (W3c) for the queue and the other engine: this engine could take an op now; it holds a plain RAM access whose
    // physical address is known (o_sb_addr); it would use the port now, before any hold-off (so the other engine's
    // hold reads no hold of this one's: no loop); it drives the port now (ack-free, for the port mux)
    assign o_avail        = ((state_q == S_IDLE) || handoff) && !i_flush;
    assign o_pa_plain     = ((state_q == S_WAIT_HEAD) || (state_q == S_BUS)) && pa_valid && pa_in_window && !atomic_q
                            && !misaligned_q && !i_pmp_bypass;
    assign o_port_want    = start_raw || (dc_go && !i_dc_hit && !i_dc_busy);
    assign o_drive        = start || (in_bus && !fill_q);

    // A response in the start cycle can't happen (every slave answers a
    // cycle later at the earliest), so bus completion is only from BUS.
    // An AMO's first (read) response doesn't complete it: the write follows.
    wire amo_read_ack = (state_q == S_BUS) && amo_q && !phase_wr_q && wb_mem_ack_i && !wb_mem_err_i && !i_flush;
    wire done_bus     = (state_q == S_BUS) && resp && !amo_read_ack;
    // (DC_EN) the unit's own write to RAM in its response cycle: the line goes from the D$
    assign o_dc_inv   = DC_EN && done_bus && !fill_q && kind_wr && pa_in_window && !wb_mem_err_i;
    wire done_nobus   = at_head && (misaligned_q || pmp_deny || sc_fail || x_fault);   // trapped before the bus, or SC without its reservation
    assign handoff    = HANDOFF && (done_bus || post_done || done_dc);

    // load data: shift the addressed bytes down, then extend
    wire [63:0] rsp_dat = fill_q ? i_dc_fill_dat : done_dc ? i_dc_dat : wb_mem_dat_i;   // (DC_EN) the D$'s dword
    wire [63:0] shifted = rsp_dat >> {addr_q[2:0], 3'b000};
    logic [63:0] load_value;
    always_comb begin
        case (size_q)
            2'd0:    load_value = signed_q ? {{56{shifted[7]}},  shifted[7:0]}  : {56'b0, shifted[7:0]};
            2'd1:    load_value = signed_q ? {{48{shifted[15]}}, shifted[15:0]} : {48'b0, shifted[15:0]};
            2'd2:    load_value = fp_q     ? {32'hFFFF_FFFF, shifted[31:0]}
                                  : signed_q ? {{32{shifted[31]}}, shifted[31:0]} : {32'b0, shifted[31:0]};
            default: load_value = shifted;
        endcase
    end

    // old OP rs2, as the ALU does it in ref_core.sv: SWAP passes rs2, the .W
    // forms use the sign-extended low halves and extend the result back
    function automatic logic [63:0] amo_result(input qv_amo_op_e op, input logic word,
                                               input logic [63:0] old, input logic [63:0] rs2);
        logic [63:0] b, r;
        b = word ? {{32{rs2[31]}}, rs2[31:0]} : rs2;
        case (op)
            QV_AMO_SWAP: r = b;
            QV_AMO_ADD:  r = old + b;
            QV_AMO_XOR:  r = old ^ b;
            QV_AMO_AND:  r = old & b;
            QV_AMO_OR:   r = old | b;
            QV_AMO_MIN:  r = ($signed(old) < $signed(b)) ? old : b;
            QV_AMO_MAX:  r = ($signed(old) < $signed(b)) ? b : old;
            QV_AMO_MINU: r = (old < b) ? old : b;
            QV_AMO_MAXU: r = (old < b) ? b : old;
            default:     r = b;
        endcase
        return word ? {{32{r[31]}}, r[31:0]} : r;
    endfunction

    wire sc_fail_done = at_head && sc_fail && !misaligned_q && !pmp_deny; // SC without its reservation: rd = 1
    always_comb begin
        o_wb       = '0;
        o_wb.valid = done_bus || done_nobus || post_done || done_dc;
        if (killed) o_wb.valid = 1'b0;
        o_wb.tag   = tag_q;
        if (sc_fail_done)                             o_wb.value = 64'd1;
        else if (done_bus && !rsp_err && amo_q)  o_wb.value = old_q;
        else if ((done_dc || (done_bus && !rsp_err)) && kind_rd && !sc_q) o_wb.value = load_value;
        else                                          o_wb.value = 64'b0;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state_q    <= S_IDLE;
            phase_wr_q <= 1'b0;
            xlated_q   <= 1'b0;
            early_q    <= 1'b0;
            fill_q     <= 1'b0;
            o_res      <= '0;
        end else begin
            // a handoff takes the IDLE arm (the new op), in place of the arm that would end the old one in IDLE
            case ((handoff && accept) ? S_IDLE : state_q)
                S_IDLE: if (accept) begin
                    state_q      <= S_WAIT_HEAD;
                    tag_q        <= i_req.tag;
                    addr_q       <= req_addr;
                    wdata_q      <= i_req.b << {req_addr[2:0], 3'b000};
                    sel_q        <= size_mask << req_addr[2:0];
                    size_q       <= req_size;
                    store_q      <= req_store;
                    signed_q     <= req_signed;
                    fp_q         <= i_req.fp;
                    misaligned_q <= req_misaligned;
                    atomic_q     <= req_atomic;
                    aop_q        <= qv_amo_op_e'(i_req.op[3:0]);
                    phase_wr_q   <= 1'b0;
                    xlated_q     <= i_req_xl;
                    if (i_req_xl) pa_q <= {8'b0, i_req_ppn, req_addr[11:0]};
                    early_q      <= 1'b0;
                    fill_q       <= 1'b0;
                end
                S_WAIT_HEAD: begin
                    if (i_flush)         state_q <= S_IDLE;
                    else if (start)      begin state_q <= S_BUS; early_q <= early; end
                    else if (dc_miss)    begin state_q <= S_BUS; early_q <= early; fill_q <= 1'b1; end
                    else if (done_nobus || post_done || done_dc) state_q <= S_IDLE;
                    else if (x_ok) begin                      // translated: the physical address, checked and used from the next cycle
                        pa_q     <= {8'b0, i_xl_ppn, addr_q[11:0]};
                        xlated_q <= 1'b1;
                    end
                end
                S_BUS: begin
                    if (amo_read_ack) begin
                        phase_wr_q <= 1'b1;               // stay in BUS: the write request follows
                        old_q      <= load_value;
                    end else if (resp) begin
                        state_q <= S_IDLE;
                        fill_q  <= 1'b0;
                    end else if (i_flush) begin
                        state_q <= S_DRAIN;
                    end
                end
                S_DRAIN: if (resp) begin state_q <= S_IDLE; fill_q <= 1'b0; end
                default: state_q <= S_IDLE;
            endcase
            if (killed && !(handoff && accept)) begin
                if (state_q == S_WAIT_HEAD)  state_q <= S_IDLE;
                else if (!resp)              state_q <= S_DRAIN;
            end

            if (done_bus || done_nobus || post_done || done_dc) begin
                o_res        <= '0;
                // an SC without its reservation did nothing: no fields at all
                if (!sc_fail_done) begin
                    o_res.xcpt      <= done_nobus || (done_bus && rsp_err);
                    o_res.posted    <= post_done;
                    // misaligned: 4/6; a page fault from the translation: 13 (load, LR) or 15 (store, SC, AMO); a PMP
                    // denial, a failed PTE read or a bus error: 5/7 (stores, SC, LR, AMOs: the odd ones)
                    o_res.cause     <= (done_nobus && misaligned_q) ? (fault_st ? 4'd6 : 4'd4)
                                     : (x_fault && i_xl_pf)         ? (kind_wr ? 4'd15 : 4'd13)
                                     :                                (fault_st ? 4'd7 : 4'd5);
                    o_res.tval      <= addr_q;
                    o_res.vaddr     <= addr_q;
                    o_res.mem_addr  <= {(pa_valid ? pa[63:3] : addr_q[63:3]), 3'b000};
                    o_res.mem_rmask <= kind_rd ? sel_q : 8'b0;
                    o_res.mem_wmask <= kind_wr ? sel_q : 8'b0;
                    o_res.mem_rdata <= (done_bus && amo_q && phase_wr_q) ? old_q
                                     : (done_bus || done_dc) ? rsp_dat : 64'b0;
                    o_res.mem_wdata <= (amo_q && phase_wr_q) ? amo_wdata : wdata_q;
                end
            end
        end
    end
endmodule
