

# -mno-relax on both the assembler and gcc: disables linker relaxation
#   of small-data accesses into gp-relative instructions, so crt0.s
#   doesn't need to set up gp at all -- see that file's own header.
ASFLAGS = -march=rv64i -mabi=lp64 -mno-relax
CFLAGS  = -march=rv64i -mabi=lp64 -mno-relax -ffreestanding -nostdlib -O0 -Wall

# csr_test.s uses real CSR mnemonics (csrwi/csrrw/csrrc/csrrs/...), which
#   plain rv64i rejects ("extension zicsr required") -- crt0.s itself has
#   no CSR instructions, so it stays plain -march=rv64i (ASFLAGS above)
#   even when linked into this program.
CSR_ASFLAGS = -march=rv64i_zicsr -mabi=lp64 -mno-relax

# m_test.s uses real M-extension mnemonics (mul/mulh/.../div/rem/...),
#   which plain rv64i rejects ("unrecognized opcode") -- crt0.s itself has
#   no M-extension instructions, so it stays plain -march=rv64i (ASFLAGS
#   above) even when linked into this program.
M_ASFLAGS = -march=rv64im -mabi=lp64 -mno-relax

# priv_test.s uses real CSR mnemonics (csrw/csrr) AND privileged-mode
#   mnemonics (mret/sret/ecall) -- confirmed empirically (a standalone
#   assemble-and-objdump check, not assumed) that riscv64-unknown-elf-as
#   accepts mret/sret/ecall/wfi/sfence.vma under the SAME -march=rv64i_zicsr
#   flag CSR_ASFLAGS above already uses for plain CSR instructions; no
#   separate "privileged" extension letter is needed by this toolchain.
#   Same value as CSR_ASFLAGS, kept as its own named variable anyway
#   (matching M_ASFLAGS's own precedent of a distinctly-named flag set per
#   program) so this target's requirements are self-documenting and don't
#   silently start diverging from CSR_ASFLAGS's if that ever changes for
#   Zicsr-only reasons.
PRIV_ASFLAGS = -march=rv64i_zicsr -mabi=lp64 -mno-relax

# a_test.s uses real A-extension mnemonics (lr.w/sc.w/amoadd.d/...), which
#   plain rv64i rejects ("unrecognized opcode") -- crt0.s itself has no
#   A-extension instructions, so it stays plain -march=rv64i (ASFLAGS
#   above) even when linked into this program.
A_ASFLAGS = -march=rv64ima -mabi=lp64 -mno-relax

# c_test.s is deliberately ORDINARY RISC-V assembly (no c.xxx mnemonics
#   at all) -- under -march=rv64imac the real assembler automatically
#   compresses any eligible plain instruction, which is the entire point
#   of this target (see c_test.s's own header). crt0.s itself stays
#   plain -march=rv64i (ASFLAGS above), same reasoning as every other
#   *_ASFLAGS variable here -- it never uses C-extension mnemonics
#   directly, only whatever real auto-compression Pillar 5's separate
#   hello_c target later applies to it.
C_ASFLAGS = -march=rv64imac -mabi=lp64 -mno-relax
CFLAGS_C  = -march=rv64imac -mabi=lp64 -mno-relax -ffreestanding -nostdlib -O0 -Wall

# interrupt_test.s uses real CSR mnemonics (csrw), mret, and plain ld/sd
#   memory-access mnemonics against the CLINT MMIO window -- CSR_ASFLAGS'
#   rv64i_zicsr already covers all of it (mret/etc. need no separate
#   "privileged" march string either, per PRIV_ASFLAGS's own comment
#   above), kept as its own named variable anyway for the same
#   self-documenting reason PRIV_ASFLAGS is.
INTERRUPT_ASFLAGS = -march=rv64i_zicsr -mabi=lp64 -mno-relax

# uart_plic_meip_test.s/uart_plic_seip_test.s (PMP+PLIC plan Milestone 6)
#   use real CSR mnemonics (csrw), mret/sret, and plain lw/sw against the
#   PLIC/UART MMIO windows -- same rv64i_zicsr requirement as
#   INTERRUPT_ASFLAGS/PRIV_ASFLAGS above (sret needs no separate
#   "privileged" march string either), kept as its own named variable for
#   the same self-documenting reason.
UART_PLIC_ASFLAGS = -march=rv64i_zicsr -mabi=lp64 -mno-relax

all:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-gcc $(CFLAGS) -c hello.c -o hello.o
	riscv64-unknown-elf-ld -T link.ld -o crt0.elf crt0.o hello.o
	riscv64-unknown-elf-objdump -d crt0.elf
	# -j .text -j .rodata -j .data: only convert sections holding real
	#   runtime content -- excludes .riscv.attributes (toolchain metadata,
	#   not something we want loaded into memory) and .bss (zero-
	#   initialized, holds no file content to begin with; crt0.s zeros it
	#   at runtime instead -- see link.ld's comment on that section).
	# --verilog-data-width=8: one 64-bit $$readmemh element per line, matching
	#   wb4_sram.sv's memory[] (widened to 64 bits -- see that file's own header).
	# NO --reverse-bytes: verified by hand against a real build (objdump -d
	#   plus the raw hex output) that objcopy's verilog writer already emits
	#   bytes in the order $$readmemh needs for this design's convention --
	#   memory[i][7:0] == byte@lowest_address -- with no extra flag. Adding
	#   --reverse-bytes=8, which an earlier untested assumption here called
	#   for, actually produces the WRONG order; don't re-add it without
	#   re-deriving this by hand against real objdump output first.
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 crt0.elf crt0.hex

# Pillar 1 of the Zicsr verification-strengthening plan: a real-toolchain-
#   encoded end-to-end CSR test (firmware/csr_test.s), linked against the
#   SAME crt0.o/link.ld as the "all" target above -- rebuilt here (plain
#   -march=rv64i, unchanged) rather than assumed to already exist, so this
#   target works standalone. Produces a DISTINCT csr_test.hex -- crt0.hex
#   and the "all" target's hello-world pipeline are untouched either way.
csr_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(CSR_ASFLAGS) csr_test.s -o csr_test.o
	riscv64-unknown-elf-ld -T link.ld -o csr_test.elf crt0.o csr_test.o
	riscv64-unknown-elf-objdump -d csr_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 csr_test.elf csr_test.hex

# Pillar C of the M-extension verification-strengthening plan: a real-
#   toolchain-encoded end-to-end M-extension test (firmware/m_test.s),
#   linked against the SAME crt0.o/link.ld as the "all"/csr_test targets
#   above -- rebuilt here (plain -march=rv64i, unchanged) rather than
#   assumed to already exist, so this target works standalone. Produces a
#   DISTINCT m_test.hex -- crt0.hex/csr_test.hex and the "all" target's
#   hello-world pipeline are untouched either way.
m_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(M_ASFLAGS) m_test.s -o m_test.o
	riscv64-unknown-elf-ld -T link.ld -o m_test.elf crt0.o m_test.o
	riscv64-unknown-elf-objdump -d m_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 m_test.elf m_test.hex

# Pillar C of the U/S/M privilege-mode verification-strengthening plan: a
#   real-toolchain-encoded end-to-end privilege-mode test
#   (firmware/priv_test.s), linked against the SAME crt0.o/link.ld as the
#   "all"/csr_test/m_test targets above -- rebuilt here (plain
#   -march=rv64i, unchanged) rather than assumed to already exist, so this
#   target works standalone. Produces a DISTINCT priv_test.hex --
#   crt0.hex/csr_test.hex/m_test.hex and the "all" target's hello-world
#   pipeline are untouched either way.
priv_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(PRIV_ASFLAGS) priv_test.s -o priv_test.o
	riscv64-unknown-elf-ld -T link.ld -o priv_test.elf crt0.o priv_test.o
	riscv64-unknown-elf-objdump -d priv_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 priv_test.elf priv_test.hex

# Pillar C of the A-extension verification plan: a real-toolchain-encoded
#   end-to-end A-extension (atomics) test (firmware/a_test.s), linked
#   against the SAME crt0.o/link.ld as the "all"/csr_test/m_test/priv_test
#   targets above -- rebuilt here (plain -march=rv64i, unchanged) rather
#   than assumed to already exist, so this target works standalone.
#   Produces a DISTINCT a_test.hex -- every other target's hex output is
#   untouched either way. Unlike m_test/priv_test, a_test.s genuinely
#   needs memory (LR/SC/AMO all operate on a real address) -- it uses
#   link.ld's existing .data section, so -j .data (already present below)
#   carries real, non-zero initialized content for the first time among
#   these targets, rather than just reserving space .bss-style.
a_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(A_ASFLAGS) a_test.s -o a_test.o
	riscv64-unknown-elf-ld -T link.ld -o a_test.elf crt0.o a_test.o
	riscv64-unknown-elf-objdump -d a_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 a_test.elf a_test.hex

# Pillar 4 of the C-extension plan: a real-toolchain-encoded end-to-end
#   C-extension (compressed instructions) test (firmware/c_test.s),
#   linked against the SAME crt0.o/link.ld as every other target above --
#   rebuilt here (plain -march=rv64i, unchanged) rather than assumed to
#   already exist, so this target works standalone. Produces a DISTINCT
#   c_test.hex -- every other target's hex output is untouched either
#   way. Like a_test.s, c_test.s genuinely needs memory (a real store/
#   load round trip) -- reuses link.ld's existing .data section.
c_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(C_ASFLAGS) c_test.s -o c_test.o
	riscv64-unknown-elf-ld -T link.ld -o c_test.elf crt0.o c_test.o
	riscv64-unknown-elf-objdump -d c_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 c_test.elf c_test.hex

# Pillar 5 of the C-extension plan: recompile the EXISTING, already-
#   trusted hello-world firmware (crt0.s + hello.c, unmodified, zero new
#   source files) under real -march=rv64imac -- no C.xxx mnemonics
#   anywhere in either source, so any compression that happens here is
#   the real assembler/compiler's own automatic instruction selection,
#   not anything hand-picked. This is the strongest available proof that
#   GENERAL compressed-code density (not just c_test.s's own curated
#   subset) works end to end. Produces crt0_c.o/hello_c.o/hello_c.elf/
#   hello_c.hex -- deliberately DISTINCT names from the "all" target's
#   own crt0.o/hello.o/crt0.elf/crt0.hex, so the canonical hello-world
#   image every other regression in this repo depends on is completely
#   untouched by this target.
hello_c:
	riscv64-unknown-elf-as $(C_ASFLAGS) crt0.s -o crt0_c.o
	riscv64-unknown-elf-gcc $(CFLAGS_C) -c hello.c -o hello_c.o
	riscv64-unknown-elf-ld -T link.ld -o hello_c.elf crt0_c.o hello_c.o
	riscv64-unknown-elf-objdump -d hello_c.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 hello_c.elf hello_c.hex

# Milestone 6 (interrupt-taking): a real-toolchain-encoded end-to-end
#   machine-timer-interrupt test (firmware/interrupt_test.s), linked
#   against the SAME crt0.o/link.ld as every other target above --
#   rebuilt here (plain -march=rv64i, unchanged) rather than assumed to
#   already exist, so this target works standalone. Produces a DISTINCT
#   interrupt_test.hex -- every other target's hex output is untouched
#   either way.
interrupt_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(INTERRUPT_ASFLAGS) interrupt_test.s -o interrupt_test.o
	riscv64-unknown-elf-ld -T link.ld -o interrupt_test.elf crt0.o interrupt_test.o
	riscv64-unknown-elf-objdump -d interrupt_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 interrupt_test.elf interrupt_test.hex

# PMP+PLIC plan Milestone 6 (final): real-toolchain-encoded end-to-end
#   UART-RX-through-PLIC tests, linked against the SAME crt0.o/link.ld as
#   every other target above -- rebuilt here rather than assumed to
#   already exist, so each target works standalone. Produce DISTINCT
#   uart_plic_meip_test.hex/uart_plic_seip_test.hex -- every other
#   target's hex output is untouched either way.
uart_plic_meip_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(UART_PLIC_ASFLAGS) uart_plic_meip_test.s -o uart_plic_meip_test.o
	riscv64-unknown-elf-ld -T link.ld -o uart_plic_meip_test.elf crt0.o uart_plic_meip_test.o
	riscv64-unknown-elf-objdump -d uart_plic_meip_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 uart_plic_meip_test.elf uart_plic_meip_test.hex

uart_plic_seip_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(UART_PLIC_ASFLAGS) uart_plic_seip_test.s -o uart_plic_seip_test.o
	riscv64-unknown-elf-ld -T link.ld -o uart_plic_seip_test.elf crt0.o uart_plic_seip_test.o
	riscv64-unknown-elf-objdump -d uart_plic_seip_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 uart_plic_seip_test.elf uart_plic_seip_test.hex

# First real-toolchain-compiled Sv39 test (firmware/sv39_real_test.s),
#   linked against the SAME crt0.o/link.ld as every other target above --
#   rebuilt here (plain -march=rv64i, unchanged) rather than assumed to
#   already exist, so this target works standalone. Produces a DISTINCT
#   sv39_real_test.hex -- every other target's hex output is untouched
#   either way. sv39_real_test.s itself confirmed empirically (see that
#   file's own header) that mret/csrw/csrr/sfence.vma and the CSR name
#   "satp" all assemble under the SAME rv64i_zicsr requirement every
#   other CSR/privileged-mode target above already uses -- no separate
#   "Sv39" march string is needed by this toolchain, so this reuses that
#   same value rather than introducing a new one.
SV39_ASFLAGS = -march=rv64i_zicsr -mabi=lp64 -mno-relax
sv39_real_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(SV39_ASFLAGS) sv39_real_test.s -o sv39_real_test.o
	riscv64-unknown-elf-ld -T link.ld -o sv39_real_test.elf crt0.o sv39_real_test.o
	riscv64-unknown-elf-objdump -d sv39_real_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 sv39_real_test.elf sv39_real_test.hex

# Milestone 10b (EBREAK/JTAG staged plan, full-stack OpenOCD integration):
#   the acceptance-test program (firmware/m10_debug_test.s), linked
#   against the SAME crt0.o/link.ld as every other target above --
#   rebuilt here (plain -march=rv64i, unchanged) rather than assumed to
#   already exist, so this target works standalone. Produces a DISTINCT
#   m10_debug_test.hex -- every other target's hex output is untouched
#   either way. verification/openocd/sim_soc_top.sv reads THIS hex file
#   directly (not crt0.hex).
m10_debug_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(ASFLAGS) m10_debug_test.s -o m10_debug_test.o
	riscv64-unknown-elf-ld -T link.ld -o m10_debug_test.elf crt0.o m10_debug_test.o
	riscv64-unknown-elf-objdump -d m10_debug_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 m10_debug_test.elf m10_debug_test.hex

# Errata E4-E10 (E4-E9 from the ACT refresh that declared PMP and Sv39): firmware/pmp_spec_test.s checks the
#   PMP CSR existence rule, xtvec MODE (WARL and vectored interrupts), PMP partial overlap, per-parcel fetch PMP,
#   the bits mcounteren/scounteren and menvcfg/senvcfg keep, and that a CSR that does not exist is illegal;
#   testbench/core_pmp_spec_tb.sv runs it on either core.
pmp_spec_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(PRIV_ASFLAGS) pmp_spec_test.s -o pmp_spec_test.o
	riscv64-unknown-elf-ld -T link.ld -o pmp_spec_test.elf crt0.o pmp_spec_test.o
	riscv64-unknown-elf-objdump -d pmp_spec_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 pmp_spec_test.elf pmp_spec_test.hex

# The software and supervisor-timer interrupts (QV_SWINT_EN): firmware/swint_test.s checks MSI, SSI and STI, where
#   each goes, which one is taken first, and OpenSBI's timer sequence; testbench/core_swint_tb.sv runs it on either core.
swint_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(PRIV_ASFLAGS) swint_test.s -o swint_test.o
	riscv64-unknown-elf-ld -T link.ld -o swint_test.elf crt0.o swint_test.o
	riscv64-unknown-elf-objdump -d swint_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 swint_test.elf swint_test.hex

# OpenSBI's timer sequence and an IPI on the full SoC (QV_SWINT_EN): testbench/soc_swint_tb.sv runs it on either core.
linux_timer_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as $(PRIV_ASFLAGS) linux_timer_test.s -o linux_timer_test.o
	riscv64-unknown-elf-ld -T link.ld -o linux_timer_test.elf crt0.o linux_timer_test.o
	riscv64-unknown-elf-objdump -d linux_timer_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 linux_timer_test.elf linux_timer_test.hex

# Zicntr: firmware/zicntr_test.s reads cycle, time and instret at every privilege under the counter enables;
#   testbench/core_zicntr_tb.sv runs it on either core.
zicntr_test:
	riscv64-unknown-elf-as $(ASFLAGS) crt0.s -o crt0.o
	riscv64-unknown-elf-as -march=rv64i_zicsr_zicntr -mabi=lp64 -mno-relax zicntr_test.s -o zicntr_test.o
	riscv64-unknown-elf-ld -T link.ld -o zicntr_test.elf crt0.o zicntr_test.o
	riscv64-unknown-elf-objdump -d zicntr_test.elf
	riscv64-unknown-elf-objcopy -O verilog -j .text -j .rodata -j .data --verilog-data-width=8 zicntr_test.elf zicntr_test.hex

# Every program above, for verification/regress/run_regress.sh: its testbenches $readmemh these hex files, which
#   .gitignore keeps out of a clone. None of the targets is a file target, so each run rebuilds every image from
#   its current source. "all" stays crt0.hex only, for its other callers.
regress: all csr_test m_test priv_test a_test c_test hello_c interrupt_test uart_plic_meip_test \
         uart_plic_seip_test sv39_real_test m10_debug_test pmp_spec_test zicntr_test swint_test linux_timer_test

# every target rewrites the shared crt0.o, so a -j build would race on it
.NOTPARALLEL:
