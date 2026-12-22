/*
 * linux_timer_test.s -- the timer tick Linux gets under OpenSBI, on the full SoC (testbench/soc_swint_tb.sv): the
 * CLINT's machine timer interrupt goes to M, M forwards it to S by setting mip.STIP and masking MTIE, S takes the
 * supervisor timer interrupt (cause 5), and asks M for the next tick with an ECALL (SBI set_timer), which clears STIP
 * and arms mtimecmp again. Three ticks. Then a machine software interrupt through the CLINT's msip register, as an IPI
 * to this hart would arrive. Needs QV_SWINT_EN.
 *
 * Each check stores (actual, expected) at RES + 8 + 16 * i; RES gets the number of checks at the end.
 */
    .equ RES,      0x6000
    .equ CLINT,    0x04010000
    .equ MTIMECMP, 0x04014000
    .equ MTIME,    0x0401BFF8
    .equ TICK,     400          # cycles between ticks
    .equ INT,      0x8000000000000000

    .macro CHECK act, exp
    sd      \act, 0(s0)
    sd      \exp, 8(s0)
    addi    s0, s0, 16
    .endm
    # mtimecmp = mtime + TICK
    .macro ARM
    li      t5, MTIME
    ld      t6, 0(t5)
    addi    t6, t6, TICK
    li      t5, MTIMECMP
    sd      t6, 0(t5)
    .endm

    .section .text
    .globl main
main:
    li      s0, RES + 8
    li      a1, -1
    csrw    pmpaddr0, a1        # S may run everything
    li      a1, 0x1F
    csrw    pmpcfg0, a1
    la      a1, sbi
    csrw    mtvec, a1
    la      a1, s_tick
    csrw    stvec, a1
    li      a1, 0x20
    csrw    mideleg, a1         # STI to S, as OpenSBI delegates it
    li      s9, 3               # ticks to take
    li      s8, 0               # STI taken in S
    li      s7, 0               # MTI taken in M
    li      s6, 0               # SBI calls
    ARM
    li      a1, 0x80
    csrw    mie, a1             # MTIE
    # into S with SIE set; M comes back at 1 after the last tick
    la      s11, 1f
    la      a1, s_body
    csrw    mepc, a1
    li      a1, 0x188A
    csrc    mstatus, a1
    li      a1, 0x0802          # MPP = S, SIE
    csrs    mstatus, a1
    mret
1:  li      a3, 3
    CHECK   s7, a3              # 1: three machine timer interrupts in M
    CHECK   s8, a3              # 2: three supervisor timer interrupts in S
    CHECK   s6, a3              # 3: three SBI calls
    csrr    a2, mip
    andi    a2, a2, 0x20
    CHECK   a2, x0              # 4: STIP is clear at the end

    # ---------------- an IPI: the CLINT's msip ----------------
    la      a1, mtrap
    csrw    mtvec, a1
    li      a1, 0x8
    csrw    mie, a1             # MSIE only
    li      t5, CLINT
    li      a1, 1
    sw      a1, 0(t5)           # msip = 1
    csrr    a2, mip
    andi    a2, a2, 0x8
    li      a3, 0x8
    CHECK   a2, a3              # 5: mip.MSIP reads the CLINT's msip
    li      s5, 0
    la      s11, 2f
    csrsi   mstatus, 8          # MIE: taken here
    nop
    nop
    nop
    nop
2:  csrci   mstatus, 8
    li      a3, INT|3
    CHECK   s5, a3              # 6: mcause = machine software interrupt
    csrr    a2, mip
    andi    a2, a2, 0x8
    CHECK   a2, x0              # 7: and the handler's msip = 0 cleared it

    # ---------------- the end ----------------
    csrw    mie, x0
    csrw    mideleg, x0
    li      a0, RES + 8
    sub     a0, s0, a0
    srli    a0, a0, 4
    li      a1, RES
    sd      a0, 0(a1)
    ebreak

    # ---------------- S: wait for the ticks ----------------
    .balign 4
s_body:
    li      a1, 0x20
    csrs    sie, a1             # STIE
3:  bnez    s9, 3b
    j       3b                  # (the last tick returns to M from the SBI call, not here)
    .balign 4
s_tick:
    addi    s8, s8, 1
    addi    s9, s9, -1
    ecall                       # SBI set_timer
    sret

    # ---------------- M: OpenSBI's part ----------------
    .balign 4
sbi:
    csrr    t6, mcause
    bltz    t6, 4f
    # an ECALL from S: set_timer
    addi    s6, s6, 1
    csrr    t6, mepc
    addi    t6, t6, 4
    csrw    mepc, t6
    li      t6, 0x20
    csrc    mip, t6             # STIP off
    beqz    s9, 5f
    ARM
    li      t6, 0x80
    csrs    mie, t6             # MTIE on again
    mret
5:  csrw    mie, x0             # the last tick: back to M at s11, MIE off
    li      t6, 0x1800
    csrs    mstatus, t6
    li      t6, 0x80
    csrc    mstatus, t6
    csrw    mepc, s11
    mret
    # MTI: forward it to S as STIP, and mask MTI until S asks for the next tick
4:  addi    s7, s7, 1
    li      t6, 0x80
    csrc    mie, t6
    li      t6, 0x20
    csrs    mip, t6
    mret
    .balign 4
mtrap:
    csrr    s5, mcause
    li      t5, CLINT
    sw      x0, 0(t5)           # msip = 0
    csrw    mie, x0
    li      t6, 0x1800
    csrs    mstatus, t6
    li      t6, 0x80
    csrc    mstatus, t6
    csrw    mepc, s11
    mret
