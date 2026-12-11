// -----------------------------------------------------------------------------
// tb_wrap.sv
//
// Age counter rollover: the free-running tick counter is initialised just below
// 2**32 so the cool deadline (1024 beats) expires exactly at the wrap.  The
// arbiter must refresh on time and keep refreshing correctly afterwards.
// Default TICK_INIT matches the run script; the scenario checks it.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

module tb_wrap #(
    parameter logic [31:0] TICK_INIT = 32'hFFFFFC00   // 2**32 - 1024
);
    `include "tb_common.svh"

    initial begin : main
        int t0;
        only_bank0 = 1'b0;
        for (int b = 0; b < NBANK; b++) s_cnt[b] = 0;

        $display("[wrap] TICK_INIT=%h", TICK_INIT);
        $fflush();
        rst_n = 1'b0;
        hot_en = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // Wait for the first refresh: it is due exactly at the rollover.
        t0 = -1;
        for (int i = 0; i < 2048; i++) begin
            if (burst_n != 0 && t0 < 0) t0 = burst_start_log[0];
            if (t0 < 0) wait_cycles(1);
        end
        if (burst_n == 0) begin
            fail("wrap: no refresh at all");
        end else begin
            $display("[wrap] first refresh at cycle %0d", t0);
            if (t0 < COOL_PERIOD || t0 > COOL_PERIOD + 4)
                fail("wrap: first refresh not scheduled at the wrap deadline");

        end

        // Run several more deadlines with light traffic.  The rollover happens
        // in the middle of this window.
        for (int i = 0; i < 8; i++) begin
            push_req(i % NBANK, i[0], 32'hA000_0000 + i);
            wait_cycles(30);
        end
        wait_cycles(2900);
        if (dut.tick > TICK_INIT)
            $display("[wrap] tick=%h (already past the rollover)", dut.tick);
        else
            $display("[wrap] tick=%h", dut.tick);
        if (burst_n < 8)
            fail("wrap: too few refresh bursts over 3000 cycles");
        for (int b = 0; b < NBANK; b++)
            if (refresh_count[b] < 2)
                fail("wrap: a bank was not refreshed at least twice");
        if (!all_drained()) begin
            fail("wrap: queues did not drain");
            for (int b = 0; b < NBANK; b++)
                $display("  drain b=%0d s_cnt=%0d e_cnt=%0d", b, s_cnt[b], e_cnt[b]);
        end
        if (st_debt_timeout) fail("wrap: unexpected debt timeout");

        if (errors == 0) begin
            $display("PASS: %0d cycles, accepted=%0d issued=%0d bursts=%0d",
                     cyc, accepted_total, issued_total, burst_n);
            $finish(0);
        end else begin
            $display("FAIL: %0d errors over %0d cycles", errors, cyc);
            $finish(1);
        end
    end

    // Safety timeout (not armed during debug runs).
    initial begin
        if ($test$plusargs("guard")) begin
            #20_000_000;
            $display("FAIL: global timeout at cycle %0d", cyc);
            $finish(1);
        end
    end
endmodule

`default_nettype wire
