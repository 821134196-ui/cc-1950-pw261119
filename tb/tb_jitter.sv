// -----------------------------------------------------------------------------
// tb_jitter.sv
//
// Hot-mode entry with outstanding refresh debt, then threshold chatter.
//
//   1. Run cool until every bank's age is between HOT_PERIOD and COOL_PERIOD.
//   2. Raise hot_en.  On that beat the arbiter must report the owed set
//      (st_owed, st_owed_num, st_debt) while still advertising the cool period
//      (st_hot = 0, st_period = COOL_PERIOD).
//   3. As the owed banks are refreshed, st_owed shrinks.  The hot period may
//      only be advertised once the last owed bank has completed, and no later
//      than the 64-beat budget measured from the entry beat.  With eight owed
//      banks that is exactly 8 x 8 = 64 burst beats, plus the one cycle needed
//      to register the publication: 65 beats from entry to observation.
//   4. Drop the threshold: the cool period is advertised again and no debt is
//      reported.  Raise it again at low age: no debt, immediate announcement.
//   5. Chatter the threshold.  The arbiter must never advertise the hot period
//      while the level is low, must never report debt while low, and must
//      settle into a well-defined state.
//   6. Settle hot and check the 512-beat refresh cadence.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

module tb_jitter #(
    parameter logic [31:0] TICK_INIT = 32'h0
);
    `include "tb_common.svh"

    integer hot_start_cyc;
    integer announced_delta;
    integer hist [NBANK];
    integer owed_peak;
    integer owed_shrank_while_announced;

    // Track the largest reported debt and whether it ever shrank monotonically
    // before the announcement.
    always @(negedge clk) begin
        if (rst_n) begin
            if (c_debt && !c_hot && c_owed_num > owed_peak)
                owed_peak = c_owed_num;
        end
    end

    initial begin : main
        only_bank0 = 1'b0;
        for (int b = 0; b < NBANK; b++) s_cnt[b] = 0;
        owed_peak = 0;
        owed_shrank_while_announced = 0;

        rst_n = 1'b0;
        hot_en = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // Age every bank past the hot deadline but below the cool one.
        wait_cycles(600);
        if (c_due != '0) fail("jitter: a bank was due while still cool");
        for (int b = 0; b < NBANK; b++) begin
            if (c_age[b] < HOT_PERIOD + 8 || c_age[b] > COOL_PERIOD - 8)
                fail("jitter: bank age not in the intended window");
        end

        // --- hot entry ---
        // Drive the threshold, then let one negedge pass so that the c_*
        // captured values describe the entry beat itself.  hot_start_cyc is the
        // cycle number of that beat; the 64-beat budget is measured from it.
        hot_en = 1'b1;
        wait_cycles(1);
        hot_start_cyc = cyc;
        if (c_owed != 8'hFF)
            fail("jitter: owed set not reported on the entry beat");
        if (c_owed_num != 4'd8)
            fail("jitter: owed count not reported on the entry beat");
        if (c_debt != 1'b1)
            fail("jitter: debt not flagged on the entry beat");
        if (c_hot != 1'b0)
            fail("jitter: hot period advertised before the debt was paid");
        if (c_period != COOL_PERIOD)
            fail("jitter: advertised period was already hot on entry");

        // --- debt payment and announcement ---
        announced_delta = -1;
        for (int i = 0; i < 200; i++) begin
            if (c_hot && announced_delta < 0) begin
                announced_delta = cyc - hot_start_cyc;
                if (c_owed != '0)
                    fail("jitter: hot period announced with debt still owed");
            end
            if (!c_hot && !c_debt && announced_delta < 0 && i > 8)
                fail("jitter: debt cleared but the hot period was not announced");
            wait_cycles(1);
        end
        if (announced_delta < 0) begin
            fail("jitter: hot period never announced");
        end else begin
            $display("[jitter] hot period announced %0d beats after entry", announced_delta);
            if (announced_delta > 65)
                fail("jitter: announcement later than the 64-beat budget");
            if (announced_delta < 64)
                fail("jitter: announcement before all eight owed banks were paid");
        end
        for (int b = 0; b < NBANK; b++)
            if (refresh_count[b] != 1)
                fail("jitter: an owed bank was not refreshed exactly once");
        if (st_debt_timeout)
            fail("jitter: deadline timeout on a debt that was servable in time");
        if (owed_peak != 8)
            $display("[jitter] peak reported debt = %0d (expected 8)", owed_peak);

        // --- drop: back to cool ---
        hot_en = 1'b0;
        wait_cycles(3);
        if (c_hot)   fail("jitter: hot period still advertised after the drop");
        if (c_debt)  fail("jitter: debt still reported after the drop");
        if (c_owed != '0) fail("jitter: owed bits remain after the drop");
        if (c_period != COOL_PERIOD)
            fail("jitter: period is not COOL_PERIOD after the drop");

        // --- raise at low age: no debt, immediate announcement ---
        hot_en = 1'b1;
        wait_cycles(2);
        if (c_owed != '0) fail("jitter: spurious debt at low age");
        if (!c_hot) fail("jitter: hot period not announced when nothing was owed");

        // --- chatter ---
        for (int i = 0; i < 30; i++) begin
            hot_en = ~hot_en;
            wait_cycles(3);
            if (!hot_en && c_hot)
                fail("jitter: hot period advertised while the threshold was low");
            if (!hot_en && c_debt)
                fail("jitter: debt reported while the threshold was low");
            if (!hot_en && (c_owed != '0))
                fail("jitter: owed bits retained while the threshold was low");
        end
        hot_en = 1'b0;
        wait_cycles(4);
        if (c_hot || c_debt || (c_owed != '0))
            fail("jitter: state not fully cool after chatter");

        // --- settle hot and verify the 512-beat cadence ---
        hot_en = 1'b1;
        wait_cycles(5);
        if (!c_hot) fail("jitter: hot period not re-announced after chatter");
        if (c_period != HOT_PERIOD)
            fail("jitter: period is not HOT_PERIOD after settling hot");
        for (int b = 0; b < NBANK; b++) hist[b] = refresh_count[b];
        wait_cycles(1300);
        for (int b = 0; b < NBANK; b++) begin
            if (refresh_count[b] - hist[b] < 2)
                fail("jitter: a bank was refreshed fewer than twice in 1300 hot beats");
            if (refresh_count[b] - hist[b] > 4)
                fail("jitter: a bank was refreshed more than four times in 1300 hot beats");
        end
        $display("[jitter] hot refresh counts %0d %0d %0d %0d %0d %0d %0d %0d",
                 refresh_count[0], refresh_count[1], refresh_count[2],
                 refresh_count[3], refresh_count[4], refresh_count[5],
                 refresh_count[6], refresh_count[7]);
        if (st_debt_timeout) fail("jitter: unexpected debt timeout");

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
