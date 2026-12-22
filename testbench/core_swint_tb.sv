// SPDX-License-Identifier: MIT
/* ------------------------------------------------------------------------- */
/*
 * core_swint_tb -- the software and supervisor-timer interrupts (QV_SWINT_EN) on the running core (either build),
 * through firmware/swint_test.s (see its header). The program stores (actual, expected) pairs at RES + 8 + 16 * i and
 * their number at RES; this bench compares them. It drives i_mtip while the word at MAGIC is 1 or 4, i_seip while it is
 * 2 and i_msip while it is 3 or 4.
 *
 * Run from design/ (the hex is ../firmware/swint_test.hex; `make -C firmware swint_test` builds it).
 */
/* ------------------------------------------------------------------------- */
module core_swint_tb;
    logic clk = 0;
    always #5 clk = ~clk;
    logic rst = 1;

    localparam int RES = 32'h6000, MAGIC = 32'h6F80, N_CHECKS = 41;
    // the check names, in the program's order
    function automatic string name_of(input int i);
        case (i)
            0: return "SSI in M: mcause";
            1: return "SSI in M: from M";
            2: return "SSI in M: no S entry";
            3: return "STI in M: mcause";
            4: return "STI in M: from M";
            5: return "STI in M: no S entry";
            6: return "mip.MSIP reads the line";
            7: return "MSI in M: mcause";
            8: return "MSI in M: from M";
            9: return "MSI in M: no S entry";
            10: return "SEI > SSI > STI in M: mcause";
            11: return "SEI > SSI > STI: from M";
            12: return "SEI > SSI > STI: no S entry";
            13: return "MSI > MTI: mcause";
            14: return "MSI > MTI: from M";
            15: return "MSI > MTI: no S entry";
            16: return "SSI > STI in M: mcause";
            17: return "SSI > STI: from M";
            18: return "SSI > STI: no S entry";
            19: return "delegated STI in S: then S's ECALL";
            20: return "delegated STI: from S";
            21: return "delegated STI: scause 5";
            22: return "SSI to M before SEI to S: mcause 1";
            23: return "SSI to M: from S";
            24: return "SSI to M: no S entry";
            25: return "SSI > STI in S: then S's ECALL";
            26: return "SSI > STI in S: from S";
            27: return "SSI > STI in S: scause 1";
            28: return "S sets sip.SSIP: then S's ECALL";
            29: return "S sets sip.SSIP: from S";
            30: return "S sets sip.SSIP: scause 1";
            31: return "from U, delegated STI: ECALL from S";
            32: return "from U: from S";
            33: return "from U: scause 5";
            34: return "S, SIE 0, delegated STI waits: ECALL";
            35: return "SIE 0: from S";
            36: return "SIE 0: no S entry";
            37: return "MSI from S, SIE 0: mcause 3";
            38: return "MSI from S: from S";
            39: return "MSI from S: no S entry";
            40: return "OpenSBI timer sequence: 4 M entries";
            default: return "?";
        endcase
    endfunction

    logic mtip, seip, msip;
    /* verilator lint_off PINCONNECTEMPTY */
    core_wb4_sram_harness #(.NUM_WORDS(4096)) dut (.clk(clk), .rst(rst), .i_mtip(mtip), .i_seip(seip), .i_msip(msip), .o_debug_mode());
    /* verilator lint_on PINCONNECTEMPTY */
    assign mtip = (dut.sram0.memory[MAGIC / 8] == 64'd1) || (dut.sram0.memory[MAGIC / 8] == 64'd4);
    assign msip = (dut.sram0.memory[MAGIC / 8] == 64'd3) || (dut.sram0.memory[MAGIC / 8] == 64'd4);
    assign seip = (dut.sram0.memory[MAGIC / 8] == 64'd2);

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
        for (int i = 0; i < 4096; i++) dut.sram0.memory[i] = 64'b0;
        $readmemh("../firmware/swint_test.hex", dut.sram0.memory);
        @(posedge clk); #1;
        rst = 0;
        wait_halted_or_timeout(200000, "EBREAK never came -- is firmware/swint_test.hex built?");
        repeat (20) @(posedge clk);   // posted stores reach the SRAM
        check("number of checks the program made", dut.sram0.memory[RES / 8], 64'(N_CHECKS));
        for (int i = 0; i < N_CHECKS; i++)
            check($sformatf("%0d %s", i + 1, name_of(i)), dut.sram0.memory[(RES + 8 + 16 * i) / 8],
                  dut.sram0.memory[(RES + 16 + 16 * i) / 8]);
        $display("");
        $display("core_swint_tb: %0d passed, %0d failed", pass_count, fail_count);
        if (fail_count > 0) $display("core_swint_tb: FAILURES PRESENT");
        $finish;
    end
endmodule
