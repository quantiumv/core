/*
 * swint_test.s -- the software and supervisor-timer interrupts (QV_SWINT_EN), on the running core: MSI (the CLINT's
 * msip line), SSI and STI (set by software in mip), where each goes and which one is taken when several are pending.
 * The rules are Sail's (verification/reference/probes/irq_table.txt): an interrupt that goes to M is taken before one
 * that goes to S, and within each the order is MEI > MSI > MTI > SEI > SSI > STI.
 *
 * Each check stores (actual, expected) at RES + 8 + 16 * i; RES gets the number of checks at the end.
 * testbench/core_swint_tb.sv compares them. It drives i_mtip while the word at MAGIC is 1 or 4, i_seip while it is 2
 * and i_msip while it is 3 or 4.
 *
 * Interrupts and traps into M go to mtrap: it records mcause and the privilege it came from (mstatus.MPP), switches
 * every source off and returns to M at s11. Those into S go to strap: it records scause and calls M (ECALL, which is
 * never delegated here).
 */
    .equ RES,   0x6000
    .equ LT,    0x6F00          # +0 mcause, +8 MPP, +16 scause, +24 count of M entries
    .equ MAGIC, 0x6F80
    .equ INT,   0x8000000000000000

    .macro CHECK act, exp
    sd      \act, 0(s0)
    sd      \exp, 8(s0)
    addi    s0, s0, 16
    .endm
    .macro CLEAR_LT
    li      t5, LT
    sd      x0, 0(t5)
    sd      x0, 8(t5)
    sd      x0, 16(t5)
    sd      x0, 24(t5)
    .endm
    # PIN v: the testbench's lines (0 none, 1 MTIP, 2 SEIP, 3 MSIP, 4 MSIP and MTIP); the load waits for the store
    .macro PIN v
    li      t6, MAGIC
    li      a7, \v
    sd      a7, 0(t6)
    ld      a7, 0(t6)
    .endm
    # a run of the code at \target at privilege \mpp (1 S, 0 U) with mstatus.SIE = \sie; M comes back at label 1
    .macro RUN target, mpp, sie
    la      s11, 1f
    la      a5, \target
    csrw    mepc, a5
    li      a5, 0x188A          # MPP, MPIE, SIE, MIE
    csrc    mstatus, a5
    li      a5, (\mpp << 11) | (\sie << 1)
    csrs    mstatus, a5
    mret
1:
    .endm
    # M-mode: enable MIE, then give the core a few instructions to take what is pending; mtrap comes back at label 1
    .macro TAKE_M
    la      s11, 1f
    csrsi   mstatus, 8
    nop
    nop
    nop
    nop
    csrci   mstatus, 8
1:
    .endm
    # the result of a case: mcause, MPP and scause as recorded
    .macro RESULT mcause, mpp, scause
    li      t5, LT
    ld      a2, 0(t5)
    li      a3, \mcause
    CHECK   a2, a3
    ld      a2, 8(t5)
    li      a3, \mpp
    CHECK   a2, a3
    ld      a2, 16(t5)
    li      a3, \scause
    CHECK   a2, a3
    .endm

    .section .text
    .globl main
main:
    li      s0, RES + 8
    la      a1, mtrap
    csrw    mtvec, a1
    la      a1, strap
    csrw    stvec, a1
    li      a1, -1
    csrw    pmpaddr0, a1        # S and U may run everything
    li      a1, 0x1F
    csrw    pmpcfg0, a1
    PIN     0
    csrw    mideleg, x0
    csrw    mie, x0
    csrw    mip, x0

    # 1-3: SSI, then STI, set by M's software, taken in M
    CLEAR_LT
    li      a1, 0x2
    csrw    mie, a1
    csrs    mip, a1
    TAKE_M
    RESULT  INT|1, 3, 0
    CLEAR_LT
    li      a1, 0x20
    csrw    mie, a1
    csrs    mip, a1
    TAKE_M
    RESULT  INT|5, 3, 0
    # 7-9: MSI, the CLINT's line
    CLEAR_LT
    li      a1, 0x8
    csrw    mie, a1
    PIN     3
    csrr    a2, mip
    li      a3, 0x8
    CHECK   a2, a3              # 7: mip.MSIP reads the line
    TAKE_M
    RESULT  INT|3, 3, 0
    # 11-13: in M, SEI (software) > SSI > STI
    CLEAR_LT
    li      a1, 0x222
    csrw    mie, a1
    csrs    mip, a1
    TAKE_M
    RESULT  INT|9, 3, 0
    # 14-16: MSI beats MTI
    CLEAR_LT
    li      a1, 0x88
    csrw    mie, a1
    PIN     4
    TAKE_M
    RESULT  INT|3, 3, 0
    # 17-19: SSI beats STI
    CLEAR_LT
    li      a1, 0x22
    csrw    mie, a1
    csrs    mip, a1
    TAKE_M
    RESULT  INT|1, 3, 0

    # 20-22: STI delegated, taken in S (scause 5), and S calls M (ECALL from S, cause 9)
    CLEAR_LT
    li      a1, 0x222
    csrw    mideleg, a1
    li      a1, 0x20
    csrw    mie, a1
    csrs    mip, a1
    RUN     s_spin, 1, 1
    RESULT  9, 1, INT|5
    # 23-25: only SEI delegated: SSI (to M) is taken before SEI (to S), from S
    CLEAR_LT
    li      a1, 0x200
    csrw    mideleg, a1
    li      a1, 0x202
    csrw    mie, a1
    csrs    mip, a1
    RUN     s_spin, 1, 1
    RESULT  INT|1, 1, 0
    # 26-28: all three delegated, SSI and STI pending: SSI first, in S
    CLEAR_LT
    li      a1, 0x222
    csrw    mideleg, a1
    li      a1, 0x22
    csrw    mie, a1
    csrs    mip, a1
    RUN     s_spin, 1, 1
    RESULT  9, 1, INT|1
    # 29-31: S sets sip.SSIP itself and takes it
    CLEAR_LT
    li      a1, 0x2
    csrw    mideleg, a1
    csrw    mie, a1
    RUN     s_sip, 1, 1
    RESULT  9, 1, INT|1
    # 32-34: from U, a delegated STI is taken whatever SIE says
    CLEAR_LT
    li      a1, 0x20
    csrw    mideleg, a1
    csrw    mie, a1
    csrs    mip, a1
    RUN     s_spin, 0, 0
    RESULT  9, 1, INT|5
    # 35-37: in S with SIE = 0 a delegated STI waits: S's own ECALL comes first, from S
    CLEAR_LT
    li      a1, 0x20
    csrw    mideleg, a1
    csrw    mie, a1
    csrs    mip, a1
    RUN     s_spin, 1, 0
    RESULT  9, 1, 0
    # 38-40: from S, a pending MSI (never delegable) goes to M even with SIE = 0
    CLEAR_LT
    csrw    mideleg, x0
    li      a1, 0x8
    csrw    mie, a1
    PIN     3
    RUN     s_spin, 1, 0
    RESULT  INT|3, 1, 0
    # 41: OpenSBI's timer sequence, as Linux sees it: M takes MTI, sets STIP and masks MTIE; S takes STI; S asks M for
    #   the next tick (ECALL), and M clears STIP. Two rounds; the counter at LT+24 counts M's entries (4).
    CLEAR_LT
    li      a1, 0x20
    csrw    mideleg, a1
    li      a1, 0x80
    csrw    mie, a1
    la      a1, sbi_mtrap
    csrw    mtvec, a1
    li      s9, 2               # rounds
    PIN     1
    RUN     s_tick, 1, 1
    la      a1, mtrap
    csrw    mtvec, a1
    li      t5, LT
    ld      a2, 24(t5)
    li      a3, 4               # 2 MTI + 2 SBI calls
    CHECK   a2, a3              # 41

    # ---------------- the end ----------------
    csrw    mideleg, x0
    csrw    mie, x0
    csrw    mip, x0
    PIN     0
    li      a0, RES + 8
    sub     a0, s0, a0
    srli    a0, a0, 4
    li      a1, RES
    sd      a0, 0(a1)
    ebreak

    # ---------------- S and U code ----------------
    .balign 4
s_spin:
    nop
    nop
    nop
    nop
    ecall
s_sip:
    csrsi   sip, 2
    nop
    nop
    nop
    ecall
    # S's side of the timer sequence: wait for a tick; strap_tick counts them in s9
s_tick:
    la      a1, strap_tick
    csrw    stvec, a1
    li      a1, 0x20
    csrs    sie, a1
2:  bnez    s9, 2b
    la      a1, strap
    csrw    stvec, a1
    ecall

    # ---------------- handlers ----------------
    .balign 4
mtrap:
    li      t5, LT
    csrr    t6, mcause
    sd      t6, 0(t5)
    csrr    t6, mstatus
    srli    t6, t6, 11
    andi    t6, t6, 3
    sd      t6, 8(t5)
    ld      t6, 24(t5)
    addi    t6, t6, 1
    sd      t6, 24(t5)
    csrw    mie, x0             # everything off: a source must not come again
    csrw    mip, x0
    li      t6, MAGIC
    sd      x0, 0(t6)
    ld      t6, 0(t6)
    li      t6, 0x1800          # back to M, at s11, with MIE off (MPIE 0)
    csrs    mstatus, t6
    li      t6, 0x80
    csrc    mstatus, t6
    csrw    mepc, s11
    mret
    .balign 4
strap:
    li      t5, LT
    csrr    t6, scause
    sd      t6, 16(t5)
    csrw    sie, x0
    ecall
    # the timer sequence: S takes STI, counts it, asks M for the next one (or to stop) with an ECALL
    .balign 4
strap_tick:
    addi    s9, s9, -1
    ecall                       # SBI set_timer: M clears STIP and arms MTI again
    sret
    .balign 4
sbi_mtrap:
    li      t5, LT
    ld      t6, 24(t5)
    addi    t6, t6, 1
    sd      t6, 24(t5)
    csrr    t6, mcause
    bltz    t6, 3f
    # an ECALL from S: SBI set_timer while ticks remain, else the end of the sequence
    csrr    t6, mepc
    addi    t6, t6, 4
    csrw    mepc, t6
    li      t6, 0x20
    csrc    mip, t6             # STIP off
    beqz    s9, 4f
    PIN     1                   # the next timer interrupt
    li      t6, 0x80
    csrs    mie, t6             # MTIE on again
    mret
4:  csrw    mie, x0
    PIN     0
    li      t6, 0x1800
    csrs    mstatus, t6
    li      t6, 0x80
    csrc    mstatus, t6
    csrw    mepc, s11
    mret
    # MTI: forward it to S as STI, and mask MTI until S asks for the next one
3:  PIN     0
    li      t6, 0x80
    csrc    mie, t6
    li      t6, 0x20
    csrs    mip, t6
    mret
