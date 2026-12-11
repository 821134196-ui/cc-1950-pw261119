// -----------------------------------------------------------------------------
// tb_all_due.sv
//
// Eight banks reach the cool deadline on the same beat.  The arbiter must
// service them oldest-first with the rotating tie-break: eight back-to-back
// eight-beat refresh bursts, with foreground traffic to the other seven banks
// continuing throughout.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

module tb_all_due #(
    parameter logic [31:0] TICK_INIT = 32'h0
);
    `include "tb_common.svh"

    integer seen_all_due_cyc;
    integer n_checked;

    initial begin : main
        only_bank0 = 1'b0;
        for (int b = 0; b < NBANK; b++) s_cnt[b] = 0;

        rst_n = 1'b0;
        hot_en = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // Keep a steady stream of requests queued on every bank.
        for (int b = 0; b < NBANK; b++)
            for (int i = 0; i < QDEPTH; i++)
                push_req(b, i[0], {b[7:0], 8'h00, i[15:0]});

        // The banks become due at the same beat (age 1024).
        seen_all_due_cyc = -1;
        for (int i = 0; i < COOL_PERIOD + 256; i++) begin
            if (c_due == 8'hFF && seen_all_due_cyc < 0)
                seen_all_due_cyc = cyc;
            wait_cycles(1);
            // Replenish so the foreground never goes idle.
            for (int b = 0; b < NBANK; b++)
                if (s_cnt[b] < 2)
                    push_req(b, cyc[0], {b[7:0], 8'h00, cyc[15:0]});
        end

        if (seen_all_due_cyc < 0)
            fail("all_due: never saw all eight banks due on the same beat");
        else
            $display("[all_due] all eight due from cycle %0d", seen_all_due_cyc);

        // Refresh #8 must have started within 8 bursts x 8 beats of the first.
        if (burst_n < 8) begin
            fail("all_due: fewer than eight refresh bursts");
        end else begin
            n_checked = 0;
            for (int i = 0; i < 8; i++) begin
                if (burst_len_log[i] != REFRESH_TICKS)
                    fail("all_due: burst is not exactly eight beats");
                if (burst_bank_log[i] != i)
                    fail("all_due: bursts are not in rotating bank order");
                if (burst_cmd_log[i] == 0)
                    fail("all_due: no read/write serviced during a burst");
                n_checked++;
            end
            $display("[all_due] 8 bursts, span %0d beats, %0d foreground commands interleaved",
                     burst_start_log[7] - burst_start_log[0],
                     during_burst_cmds_total);
            if (burst_start_log[7] - burst_start_log[0] > 64 + 8)
                fail("all_due: eight refreshes took longer than the 64-beat budget");
        end

        // Zero age after each refresh and no debt (still cool).
        for (int b = 0; b < NBANK; b++)
            if (refresh_count[b] != 1)
                fail("all_due: a bank was not refreshed exactly once");
        if (st_debt || st_hot)
            fail("all_due: hot/debt state changed while cool");

        // Let the rest of the traffic drain.
        for (int i = 0; i < 4000 && !all_drained(); i++) wait_cycles(1);
        if (!all_drained()) fail("all_due: queues did not drain");
        if (st_debt_timeout) fail("all_due: unexpected debt timeout");

        if (errors == 0) begin
            $display("PASS: %0d cycles, accepted=%0d issued=%0d bursts=%0d",
                     cyc, accepted_total, issued_total, burst_n);
            $finish(0);
        end else begin
            $display("FAIL: %0d errors over %0d cycles", errors, cyc);
            $finish(1);
        end
    end

    // Safety timeout, only with +guard.
    initial begin
        if ($test$plusargs("guard")) begin
            #20_000_000;
            $display("FAIL: global timeout at cycle %0d", cyc);
            $finish(1);
        end
    end
endmodule

`default_nettype wire
