// -----------------------------------------------------------------------------
// refresh_bank_arbiter.sv
//
// Synthesizable age-ordered refresh scheduler and read/write arbiter for eight
// banks of on-package volatile storage.
//
// Device model
// ------------
// The device exposes two command streams, both with no back-pressure (a beat is
// consumed every cycle it is presented):
//
//   cmd_* : front-end read/write stream, at most one command per cycle.
//   rf_*  : refresh stream.  One refresh occupies exactly REFRESH_TICKS = 8
//           consecutive beats on this stream, all carrying the same bank.
//
// Keeping the refresh engine on its own stream is what lets a refresh of bank b
// freeze only bank b: during every one of the eight refresh beats the read/write
// stream can still issue a command, and any request addressed to banks other
// than b is served normally.  A request waiting on b remains queued; it is not
// dropped and it does not stall the other seven banks.
//
// Refresh policy
// --------------
//   * Each bank keeps an age counter = (free-running tick) - (tick at which its
//     previous refresh completed).  A bank is due when its age reaches the
//     currently enforced refresh deadline: 1024 beats cool, 512 beats hot.
//   * Due banks are refreshed oldest-age-first.  Equal ages are resolved by a
//     rotating priority, so eight banks that expire on the same beat are served
//     by eight back-to-back refresh bursts in a deterministic order.
//     Because any bank that is already older than the hot deadline is older than
//     any bank that crosses that deadline later, oldest-first also guarantees
//     that the hot-mode debt is paid before any newly due bank.
//   * Only one refresh burst is in flight at a time.  A bank is not eligible to
//     start a new refresh while its own burst is in flight, and the read/write
//     queue of that bank is held during the burst.  A burst decision is taken
//     on the final beat of the burst in flight, so consecutive bursts hand over
//     with no idle cycle: eight simultaneously owed banks are serviced in
//     exactly 8 x 8 = 64 burst beats.
//
// Hot-mode debt reporting
// -----------------------
//   * hot_en is a synchronous level input (temperature threshold).
//   * On a rising edge the arbiter snapshots every bank whose age already
//     exceeds HOT_PERIOD (and which is not currently being refreshed) as owed.
//     The owed set is reported immediately, on the entry beat, through st_owed /
//     st_owed_num / st_debt while the advertised deadline is still the cool one
//     (st_hot = 0, st_period = 1024).  Refreshing of the owed banks starts on
//     that same beat, oldest first.
//   * After the last owed bank has completed, the new (hot) deadline is
//     published: st_hot = 1, st_period = 512.  Bursts hand over without an
//     idle beat, so eight owed banks occupy exactly 8 x 8 = 64 beats: the
//     last refresh completes on beat 64 after entry and st_hot rises on the
//     following cycle.  The debt is therefore cleared within the 64-beat
//     budget and only then is the new deadline published.
//   * A 64-beat deadline counter bounds the wait.  If the deadline ever expires
//     while debt is still owed (it cannot with a non-back-pressured refresh
//     stream; the counter is there for defensive integration), st_debt_timeout
//     becomes sticky for that hot episode and the hot deadline is published
//     anyway.  The still-owed banks keep their refresh priority and are paid
//     afterwards.
//   * If hot_en falls, the current debt episode is abandoned, the cool deadline
//     is advertised again and no stale owed bits are reported.  A later rising
//     edge takes a fresh snapshot, so a chattering threshold cannot publish the
//     hot deadline early or leave the arbiter stuck.
//
// Storage
// -------
// The per-bank queue entry is {data[DATA_W], write, stamp[AGE_W]}.
// Defaults: 8 banks x QDEPTH=8 x (32+1+32) = 4160 bits = 520 bytes.  With the
// per-bank ages, pointers, counters and debt state the queues plus tables stay
// far below the 4 KiB (4096-byte) budget.  A QDEPTH of 8 also covers the worst
// case used by the directed tests: eight back-to-back arrivals to one bank while
// that bank is frozen for exactly eight refresh beats.
//
// Age wrap-around
// ---------------
// Ages are unsigned differences computed modulo 2**AGE_W.  They are exact while
// a single deadline interval is smaller than 2**(AGE_W-1) (always true for the
// 512/1024-beat deadlines with AGE_W=32).  The deadline comparison is therefore
// correct across the tick-counter rollover; TICK_INIT lets a test start the
// counter just below the wrap point.
// -----------------------------------------------------------------------------
`timescale 1ns / 1ps
`default_nettype none

module refresh_bank_arbiter #(
    parameter int   NBANK         = 8,
    parameter int   QDEPTH        = 8,
    parameter int   DATA_W        = 32,
    parameter int   AGE_W         = 32,
    parameter int   COOL_PERIOD   = 1024,
    parameter int   HOT_PERIOD    = 512,
    parameter int   REFRESH_TICKS = 8,
    parameter int   DEBT_LIMIT    = 64,
    parameter logic [AGE_W-1:0] TICK_INIT = '0
) (
    input  logic                          clk,
    input  logic                          rst_n,

    // Temperature threshold (synchronous level).
    input  logic                          hot_en,

    // Front-end request interface: one handshake per bank.  req_valid stays
    // high until req_ready is sampled high; at most one request is accepted
    // per cycle across all banks.
    input  logic [NBANK-1:0]              req_valid,
    input  logic [NBANK-1:0]              req_write,
    input  logic [NBANK-1:0][DATA_W-1:0]  req_data,
    output logic [NBANK-1:0]              req_ready,

    // Front-end read/write command stream (one command per cycle, no stall).
    output logic                          cmd_valid,
    output logic [1:0]                    cmd_kind,
    output logic [NBANK-1:0]              cmd_bank,
    output logic [DATA_W-1:0]             cmd_data,

    // Refresh command stream (exactly REFRESH_TICKS beats per refresh, no
    // stall).  rf_valid is high for the whole burst and rf_bank is held.
    output logic                          rf_valid,
    output logic [NBANK-1:0]              rf_bank,

    // Status for cycle-by-cycle checking.
    output logic [NBANK-1:0]              st_refreshing,
    output logic [NBANK-1:0]              st_due,
    output logic [NBANK-1:0][AGE_W-1:0] st_age,
    output logic                          st_hot,
    output logic [AGE_W-1:0]              st_period,
    output logic [NBANK-1:0]              st_owed,
    output logic [3:0]                    st_owed_num,
    output logic                          st_debt,
    output logic                          st_debt_timeout
);

    localparam logic [1:0] CMD_NONE  = 2'd0;
    localparam logic [1:0] CMD_READ  = 2'd1;
    localparam logic [1:0] CMD_WRITE = 2'd2;

    localparam int PTR_W = (QDEPTH  > 1) ? $clog2(QDEPTH)        : 1;
    localparam int CNT_W = PTR_W + 1;
    localparam int BIW   = (NBANK   > 1) ? $clog2(NBANK)         : 1;
    localparam int RMW   = (REFRESH_TICKS > 1) ? $clog2(REFRESH_TICKS) : 1;
    localparam int DWW   = (DEBT_LIMIT   > 1) ? $clog2(DEBT_LIMIT + 1) : 1;

    localparam logic [AGE_W-1:0] COOL_P = AGE_W'(COOL_PERIOD);
    localparam logic [AGE_W-1:0] HOT_P  = AGE_W'(HOT_PERIOD);

    // Remaining full beats after the start beat of a burst.  The start beat is
    // beat 1 of REFRESH_TICKS, so with this value the burst engine sees
    // START_REM, START_REM-1, ... 1, 0: exactly REFRESH_TICKS beats.
    localparam int START_REM = (REFRESH_TICKS > 1) ? (REFRESH_TICKS - 1) : 0;

    // Queue storage audit (compile-time constant, kept for reviewers):
    //   NBANK * QDEPTH * (DATA_W + 1 + AGE_W) = 4160 bits = 520 bytes by default.
    localparam int QUEUE_BITS = NBANK * QDEPTH * (DATA_W + 1 + AGE_W);

    // -------------------------------------------------------------------------
    // Per-bank request queues.
    // -------------------------------------------------------------------------
    logic [DATA_W-1:0] q_data [NBANK][QDEPTH];
    logic             q_write [NBANK][QDEPTH];
    logic [AGE_W-1:0]  q_stamp [NBANK][QDEPTH];
    logic [PTR_W-1:0]              q_head [NBANK];
    logic [PTR_W-1:0]              q_tail [NBANK];
    logic [CNT_W-1:0]              q_count [NBANK];

    // -------------------------------------------------------------------------
    // Time base and per-bank refresh ages.
    // -------------------------------------------------------------------------
    logic [AGE_W-1:0]            tick;
    logic [AGE_W-1:0] last_done [NBANK];
    logic [AGE_W-1:0] age [NBANK];

    // -------------------------------------------------------------------------
    // Refresh burst engine state.
    // -------------------------------------------------------------------------
    logic                   rf_active;    // burst in progress
    logic [NBANK-1:0]       rf_bank_r;    // bank of the burst in progress
    logic [RMW-1:0]         rf_rem;       // remaining beats after this one

    logic                   ref_start;    // a refresh starts this cycle
    logic [NBANK-1:0]       ref_sel;      // selected bank (one-hot)
    integer                 ref_idx;
    logic [BIW-1:0]         ref_rr;       // rotating tie-break start

    logic [NBANK-1:0]       busy;         // = rf_bank while a burst is active
    logic [NBANK-1:0]       done_now;     // final beat of a burst this cycle
    logic [NBANK-1:0]       due;          // deadline expired this cycle

    // -------------------------------------------------------------------------
    // Hot / debt state.
    // -------------------------------------------------------------------------
    logic             hot_d;
    logic             hot_rise;
    logic             hot_r;              // hot deadline advertised
    logic [NBANK-1:0] owed_r;
    logic [DWW-1:0]   wait_cnt;
    logic             timeout_r;
    logic [NBANK-1:0] entry_mask;
    logic [NBANK-1:0] owed_rep;           // owed set as reported this cycle

    // =========================================================================
    // Time base.
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) tick <= TICK_INIT;
        else        tick <= tick + 1'b1;
    end

    always_comb begin
        for (int b = 0; b < NBANK; b++)
            age[b] = tick - last_done[b];
    end

    // =========================================================================
    // Refresh burst engine.
    //
    // The start decision is combinational, but the burst itself is registered:
    // the cycle ref_start is high is the decision cycle, and beat 1 plays on
    // the following cycle.  rf_rem counts the beats still to play after the
    // current one, so rf_rem == 0 marks the final beat.  Because a decision is
    // taken on the final beat of the burst in flight, consecutive bursts hand
    // over with no idle cycle: every bank costs exactly REFRESH_TICKS beats and
    // eight simultaneously owed banks are serviced in 8 x 8 = 64 beats.
    // =========================================================================
    assign rf_valid = rf_active;
    assign rf_bank  = rf_bank_r;

    always_comb begin
        for (int b = 0; b < NBANK; b++)
            busy[b] = rf_active & rf_bank_r[b];
    end

    assign st_refreshing = busy;

    always_comb begin
        for (int b = 0; b < NBANK; b++)
            done_now[b] = rf_active & rf_bank_r[b] & (rf_rem == '0);
    end

    // Due banks under the currently enforced deadline.  The enforced deadline
    // follows the threshold immediately; st_period reports the advertised one.
    logic [AGE_W-1:0] enforced_period;
    assign enforced_period = hot_en ? HOT_P : COOL_P;

    always_comb begin
        for (int b = 0; b < NBANK; b++)
            due[b] = (age[b] >= enforced_period);
    end
    assign st_due = due;

    // Oldest due bank wins; rotating priority resolves equal ages.
    //
    // A burst is launched when the engine is idle or on the last beat of the
    // burst in flight (start_win), so bursts hand over gap-free: n owed banks
    // take exactly n x REFRESH_TICKS beats.  The bank that is finishing is
    // excluded from the candidate set; it is re-armed by its own last_done.
    logic start_win;
    assign start_win = !rf_active | (rf_rem == '0);

    always_comb begin
        logic             found;
        logic [AGE_W-1:0] best_age;
        logic [NBANK-1:0] cand;
        logic [NBANK-1:0] mask;
        found     = 1'b0;
        best_age  = '0;
        ref_start = 1'b0;
        ref_sel   = '0;
        ref_idx   = 0;
        for (int b = 0; b < NBANK; b++)
            cand[b] = due[b] & start_win & ~(rf_active & rf_bank_r[b]);
        // Two passes: banks still owed from the hot entry go first, then the
        // rest.  Owed-first matters only at a tie: without it a bank that
        // crosses the deadline during the debt episode could steal a burst
        // slot and push the debt past the 64-beat deadline.
        for (int pass = 0; pass < 2 && !found; pass++) begin
            mask = (pass == 0) ? (cand & owed_r) : (cand & ~owed_r);
            for (int i = 0; i < NBANK; i++) begin
                int idx;
                idx = (int'(ref_rr) + i) % NBANK;
                if (mask[idx] && (!found || (age[idx] > best_age))) begin
                    found     = 1'b1;
                    best_age  = age[idx];
                    ref_start = 1'b1;
                    ref_sel   = {{(NBANK-1){1'b0}}, 1'b1} << idx;
                    ref_idx   = idx;
                end
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rf_active <= 1'b0;
            rf_bank_r <= '0;
            rf_rem    <= '0;
            ref_rr    <= '0;
            for (int b = 0; b < NBANK; b++)
                last_done[b] <= TICK_INIT;
        end else begin
            // Retire the last_done stamp of the bank whose burst ends on this
            // beat, whether or not another burst is started on the same edge.
            if (rf_active && (rf_rem == '0)) begin
                for (int b = 0; b < NBANK; b++)
                    if (rf_bank_r[b])
                        last_done[b] <= tick + 1'b1;
            end

            if (ref_start) begin
                // Start (or hand over to) a burst on this beat.
                rf_active <= 1'b1;
                rf_bank_r <= ref_sel;
                rf_rem    <= RMW'(START_REM);
                ref_rr    <= BIW'((ref_idx + 1) % NBANK);
            end else if (rf_active) begin
                if (rf_rem == '0) begin
                    rf_active <= 1'b0;
                    rf_bank_r <= '0;
                end else begin
                    rf_rem <= rf_rem - 1'b1;
                end
            end
        end
    end

    // =========================================================================
    // Hot-mode debt reporting and deadline publication.
    // =========================================================================
    assign hot_rise = hot_en & ~hot_d;

    always_comb begin
        for (int b = 0; b < NBANK; b++)
            entry_mask[b] = (age[b] >= HOT_P) & ~busy[b];
    end

    // On the entry beat the snapshot is reported directly; afterwards the
    // registered owed set is reported.  Nothing is reported while cool.
    always_comb begin
        if (!hot_en)
            owed_rep = '0;
        else if (hot_rise)
            owed_rep = entry_mask;
        else
            owed_rep = owed_r;
    end

    assign st_owed         = owed_rep;
    assign st_hot          = hot_r;
    assign st_period       = hot_r ? HOT_P : COOL_P;
    assign st_debt         = hot_en & (|owed_rep);
    assign st_debt_timeout = timeout_r;

    always_comb begin
        logic [3:0] n;
        n = 4'd0;
        for (int b = 0; b < NBANK; b++)
            if (owed_rep[b]) n = n + 4'd1;
        st_owed_num = n;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hot_d     <= 1'b0;
            hot_r     <= 1'b0;
            owed_r    <= '0;
            wait_cnt  <= '0;
            timeout_r <= 1'b0;
        end else begin
            hot_d <= hot_en;

            if (!hot_en) begin
                // Threshold gone: abandon this debt episode, advertise cool.
                owed_r    <= '0;
                hot_r     <= 1'b0;
                wait_cnt  <= '0;
                timeout_r <= 1'b0;
            end else if (hot_rise) begin
                // New hot-mode entry: report what is still owed on this beat,
                // then fill the debt before publishing the hot deadline.
                owed_r    <= entry_mask;
                timeout_r <= 1'b0;
                if (entry_mask == '0) begin
                    hot_r    <= 1'b1;
                    wait_cnt <= '0;
                end else begin
                    hot_r    <= 1'b0;
                    wait_cnt <= DWW'(DEBT_LIMIT);
                end
            end else if (owed_r != '0) begin
                logic [NBANK-1:0] next_owed;
                next_owed = owed_r & ~done_now;
                owed_r <= next_owed;
                if (next_owed == '0) begin
                    // Debt fully paid: publish the hot deadline.
                    hot_r    <= 1'b1;
                    wait_cnt <= '0;
                end else if (wait_cnt <= DWW'(1)) begin
                    // Defensive deadline: publish anyway, remember the event.
                    hot_r     <= 1'b1;
                    wait_cnt  <= '0;
                    timeout_r <= 1'b1;
                end else begin
                    wait_cnt <= wait_cnt - 1'b1;
                end
            end else begin
                hot_r    <= 1'b1;
                wait_cnt <= '0;
            end
        end
    end

    // =========================================================================
    // Front-end scheduling: oldest queued request across non-refreshing banks.
    //
    // A bank is excluded while its refresh burst is in flight (busy) and also
    // on the cycle its refresh is being started (ref_sel): the device must not
    // be handed a read/write for the bank whose refresh command is issued on
    // that same beat.  Requests to all other banks remain eligible, so the
    // front-end stream never stalls because of a refresh.
    // =========================================================================
    logic [NBANK-1:0] fg_excl;
    always_comb begin
        for (int b = 0; b < NBANK; b++)
            fg_excl[b] = busy[b] | ref_sel[b];
    end

    logic              fg_valid;
    logic [NBANK-1:0]  fg_onehot;
    logic [DATA_W-1:0] fg_data;
    logic              fg_write;
    logic              fg_found;
    logic [AGE_W-1:0]  fg_best_age;
    logic [AGE_W-1:0]  fg_cand_age;

    always_comb begin
        fg_found    = 1'b0;
        fg_best_age = '0;
        fg_cand_age = '0;
        fg_valid    = 1'b0;
        fg_onehot   = '0;
        fg_data     = '0;
        fg_write    = 1'b0;
        for (int b = 0; b < NBANK; b++) begin
            fg_cand_age = tick - q_stamp[b][q_head[b]];
            if ((q_count[b] != 0) && !fg_excl[b] &&
                (!fg_found || (fg_cand_age > fg_best_age))) begin
                fg_found    = 1'b1;
                fg_best_age = fg_cand_age;
                fg_valid    = 1'b1;
                fg_onehot   = {{(NBANK-1){1'b0}}, 1'b1} << b;
                fg_data     = q_data[b][q_head[b]];
                fg_write    = q_write[b][q_head[b]];
            end
        end
    end

    assign cmd_valid = fg_valid;
    assign cmd_kind  = fg_valid ? (fg_write ? CMD_WRITE : CMD_READ) : CMD_NONE;
    assign cmd_bank  = fg_onehot;
    assign cmd_data  = fg_data;

    // =========================================================================
    // Front-end acceptance: one bank per cycle, round-robin among banks that
    // have a request and can take it.  The refreshing bank is not ready; its
    // request waits at the client until its burst ends.
    // =========================================================================
    logic [BIW-1:0]   acc_rr;
    logic [NBANK-1:0] acc_onehot;
    logic             acc_valid;

    always_comb begin
        logic found;
        found      = 1'b0;
        acc_valid  = 1'b0;
        acc_onehot = '0;
        for (int i = 0; i < NBANK; i++) begin
            int idx;
            idx = (int'(acc_rr) + i) % NBANK;
            if (!found && req_valid[idx] && !fg_excl[idx] &&
                ((q_count[idx] < CNT_W'(QDEPTH)) || fg_fire[idx])) begin
                found      = 1'b1;
                acc_valid  = 1'b1;
                acc_onehot = {{(NBANK-1){1'b0}}, 1'b1} << idx;
            end
        end
    end

    always_comb begin
        for (int b = 0; b < NBANK; b++)
            req_ready[b] = acc_onehot[b];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) acc_rr <= '0;
        else if (acc_valid) acc_rr <= BIW'((int'(acc_rr) + 1) % NBANK);
    end

    // =========================================================================
    // Queue updates.
    // =========================================================================
    logic [NBANK-1:0] fg_fire;  // per-bank dequeue this cycle

    always_comb begin
        for (int b = 0; b < NBANK; b++)
            fg_fire[b] = fg_valid & fg_onehot[b];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int b = 0; b < NBANK; b++) begin
                q_head[b]  <= '0;
                q_tail[b]  <= '0;
                q_count[b] <= '0;
            end
        end else begin
            for (int b = 0; b < NBANK; b++) begin
                logic do_enq;
                logic do_deq;
                do_enq = acc_onehot[b];
                do_deq = fg_fire[b];

                if (do_enq) begin
                    q_data[b][q_tail[b]]  <= req_data[b];
                    q_write[b][q_tail[b]] <= req_write[b];
                    q_stamp[b][q_tail[b]] <= tick;
                    q_tail[b] <= (q_tail[b] == PTR_W'(QDEPTH-1))
                                 ? '0 : q_tail[b] + 1'b1;
                end
                if (do_deq)
                    q_head[b] <= (q_head[b] == PTR_W'(QDEPTH-1))
                                 ? '0 : q_head[b] + 1'b1;

                if (do_enq && !do_deq)
                    q_count[b] <= q_count[b] + 1'b1;
                else if (!do_enq && do_deq)
                    q_count[b] <= q_count[b] - 1'b1;
            end
        end
    end

    // Ages are exposed for the checker (packed so the port is measurable and
    // portable across simulators; element select is a plain dynamic slice).
    genvar gb;
    generate
        for (gb = 0; gb < NBANK; gb++) begin : g_age_out
            assign st_age[gb] = age[gb];
        end
    endgenerate

endmodule

`default_nettype wire
