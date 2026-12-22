// SPDX-License-Identifier: MIT
/* ------------------------------------------------------------------------- */
/*
 * soc_swint_tb -- OpenSBI's timer sequence and an IPI on the full SoC (soc.sv: the real CLINT, its mtimecmp and msip),
 * through firmware/linux_timer_test.s (see its header). The program stores (actual, expected) pairs at RES + 8 + 16 * i
 * and their number at RES; this bench compares them. Needs QV_SWINT_EN.
 *
 * Run from design/ (the hex is ../firmware/linux_timer_test.hex; `make -C firmware linux_timer_test` builds it).
 */
/* ------------------------------------------------------------------------- */
module soc_swint_tb;
    logic clk = 0;
    always #5 clk = ~clk;
    logic rst = 1;

    localparam int RES = 32'h6000, N_CHECKS = 7;
    // the check names, in the program's order
    function automatic string name_of(input int i);
        case (i)
            0: return "MTI taken 3 times in M";
            1: return "STI taken 3 times in S";
            2: return "3 SBI calls";
            3: return "STIP clear at the end";
            4: return "mip.MSIP reads the CLINT's msip";
            5: return "MSI: mcause 3";
            6: return "msip = 0 clears MSIP";
            default: return "?";
        endcase
    endfunction

    soc dut (.clk(clk), .rst(rst));

    int pass_count = 0;
    int fail_count = 0;
    logic quiet_on_pass = 1'b0;
    `include "check_lib.sv"
    logic halted = 1'b0;
    always @(posedge clk) if (dut.core0.trap_taken && dut.core0.is_ebreak) halted <= 1'b1;
    `include "halt_wait.sv"
    // +TRACE_PC: the pc every 5,000 cycles (where a core that never reaches the EBREAK spins)
    int cyc = 0;
    always @(posedge clk) begin
        cyc <= cyc + 1;
        if ($test$plusargs("TRACE_PC") && cyc % 5000 == 0)
            $display("cycle %0d: pc %h priv %0d mcause %h", cyc, dut.core0.pc, dut.core0.current_priv,
                     dut.core0.csr_file0.mcause_q);
    end
    // +TRACE_TRAP: every trap and interrupt entry (mcause, mepc, mtval at the next cycle)
    logic trap_d = 1'b0;
    always @(posedge clk) begin
        trap_d <= dut.core0.trap_taken || dut.core0.interrupt_taken;
        if ($test$plusargs("TRACE_TRAP") && trap_d)
            $display("cycle %0d: trap mcause %h mepc %h mtval %h scause %h sepc %h", cyc, dut.core0.csr_file0.mcause_q,
                     dut.core0.csr_file0.mepc_q, dut.core0.csr_file0.mtval_q, dut.core0.csr_file0.scause_q,
                     dut.core0.csr_file0.sepc_q);
    end

    initial begin
        #1; // after wb4_sram's own time-0 load of crt0.hex
        for (int i = 0; i < 8192; i++) dut.sram0.memory[i] = 64'b0;
        $readmemh("../firmware/linux_timer_test.hex", dut.sram0.memory);
        @(posedge clk); #1;
        rst = 0;
        wait_halted_or_timeout(200000, "EBREAK never came -- is firmware/linux_timer_test.hex built?");
        repeat (20) @(posedge clk);   // posted stores reach the SRAM
        check("number of checks the program made", dut.sram0.memory[RES / 8], 64'(N_CHECKS));
        for (int i = 0; i < N_CHECKS; i++)
            check($sformatf("%0d %s", i + 1, name_of(i)), dut.sram0.memory[(RES + 8 + 16 * i) / 8],
                  dut.sram0.memory[(RES + 16 + 16 * i) / 8]);
        $display("");
        $display("soc_swint_tb: %0d passed, %0d failed", pass_count, fail_count);
        if (fail_count > 0) $display("soc_swint_tb: FAILURES PRESENT");
        $finish;
    end
endmodule
