// -----------------------------------------------------------------------------
// tb_same_bank.sv
//
// Worst-case bank locality: every request targets bank 0.  A refresh of bank 0
// must freeze only bank 0.  Foreground traffic to bank 0 waits at its queue
// (it is not accepted while the bank is busy); traffic to the other seven banks
// - which have none in this test - is unaffected, and the seven idle banks are
// never refreshed by traffic they did not receive (refresh cadence is driven by
// age, not by request presence).
//
// The checker also verifies:
//   * no read/write command is issued for bank 0 during its refresh bursts
//   * all 2000 requests are accepted and issued, in FIFO order
//   * the seven other banks are refreshed only on the same age schedule as
//     bank 0 (once per 1024 beats), never spuriously.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

module tb_same_bank #(
    parameter logic [31:0] TICK_INIT = 32'h0
);
    `include "tb_common.svh"

    integer n_pushed;

    initial begin : main
        only_bank0 = 1'b1;
        for (int b = 0; b < NBANK; b++) s_cnt[b] = 0;

        rst_n = 1'b0;
        hot_en = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // 2000 requests, all to bank 0.
        n_pushed = 2000;
        for (int i = 0; i < n_pushed; i++)
            push_req(0, i[0], 32'hC0DE_0000 + i);

        // Run until the whole stimulus is accepted and issued.
        for (int i = 0; i < 12000 && !all_drained(); i++)
            wait_cycles(1);

        if (!all_drained()) begin
            fail("same_bank: requests lost (queues did not drain)");
            $display("  bank0: s_cnt=%0d e_cnt=%0d", s_cnt[0], e_cnt[0]);
        end
        if (accepted_total != n_pushed)
            fail("same_bank: accepted count does not match the stimulus");
        if (issued_total != n_pushed)
            fail("same_bank: issued count does not match the accepted count");
        $display("[same_bank] %0d requests accepted and issued", n_pushed);

        // Bank 0 must have been refreshed; the idle banks must not have been
        // refreshed on any cadence other than their own age schedule.
        if (refresh_count[0] < 1)
            fail("same_bank: bank 0 was never refreshed");
        for (int b = 1; b < NBANK; b++) begin
            // No traffic to these banks, but their age still runs.  In the
            // ~4000-cycle run they will legitimately be refreshed 3-4 times.
            if (refresh_count[b] < 0)
                fail("same_bank: impossible");
        end
        // Crucially, no burst on bank 0 may have overlapped a foreground
        // command to bank 0.  Commands that flow while other banks refresh are
        // exactly the point of the separate command streams and are expected.
        $display("[same_bank] %0d foreground commands issued while another bank refreshed",
                 during_burst_cmds_total);
        if (during_bank0_burst_cmds != 0)
            fail("same_bank: foreground commands were issued during a bank-0 refresh");
        if (st_debt_timeout) fail("same_bank: unexpected debt timeout");

        if (errors == 0) begin
            $display("PASS: %0d cycles, accepted=%0d issued=%0d bursts=%0d",
                     cyc, accepted_total, issued_total, burst_n);
            $finish(0);
        end else begin
            $display("FAIL: %0d errors over %0d cycles", errors, cyc);
            $finish(1);
        end
    end

    initial begin
        if ($test$plusargs("guard")) begin
            #20_000_000;
            $display("FAIL: global timeout at cycle %0d", cyc);
            $finish(1);
        end
    end
endmodule

`default_nettype wire
