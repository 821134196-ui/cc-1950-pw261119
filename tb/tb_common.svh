// -----------------------------------------------------------------------------
// tb_common.svh
//
// Shared scaffolding for the directed testbenches: clock, DUT instance,
// stimulus holding model, accepted-request scoreboard, and the invariant
// checker that runs every cycle.
//
// Include from a testbench module that defines the scenario, then call
//   `TB_INIT(plusarg-name)
// and drive the scenario with push_req() / wait_cycles() / set_hot().
//
// Timing convention
// -----------------
// DUT-facing signals are sampled at posedge (pre-edge values, exactly what the
// DUT registers); all checking and stimulus advancement happens at the
// following negedge.  req_valid is a held valid derived combinationally from
// the per-bank stimulus queue, and the queue head advances at the negedge after
// an accept, so the handshake is stable for the whole cycle.
// -----------------------------------------------------------------------------

localparam int NBANK         = 8;
localparam int DATA_W        = 32;
localparam int QDEPTH        = 8;
localparam int COOL_PERIOD   = 1024;
localparam int HOT_PERIOD    = 512;
localparam int REFRESH_TICKS = 8;
localparam int SQMAX         = 4096;    // stimulus ring, per bank
localparam int EQMAX         = 4096;    // scoreboard ring, per bank
localparam int MARGIN        = 96;      // scheduling slack, beats

localparam logic [1:0] CMD_READ  = 2'd1;
localparam logic [1:0] CMD_WRITE = 2'd2;

logic                    clk = 1'b0;
logic                    rst_n = 1'b0;
logic                    hot_en = 1'b0;

logic [NBANK-1:0]        req_valid;
logic [NBANK-1:0]        req_write;
logic [NBANK-1:0][DATA_W-1:0] req_data;
logic [NBANK-1:0]        req_ready;

logic                    cmd_valid;
logic [1:0]              cmd_kind;
logic [NBANK-1:0]        cmd_bank;
logic [DATA_W-1:0]       cmd_data;

logic                    rf_valid;
logic [NBANK-1:0]        rf_bank;

logic [NBANK-1:0]        st_refreshing;
logic [NBANK-1:0]        st_due;
logic [NBANK-1:0][DATA_W-1:0] st_age;
logic                    st_hot;
logic [DATA_W-1:0]       st_period;
logic [NBANK-1:0]        st_owed;
logic [3:0]              st_owed_num;
logic                    st_debt;
logic                    st_debt_timeout;

refresh_bank_arbiter #(
    .NBANK         (NBANK),
    .QDEPTH        (QDEPTH),
    .DATA_W        (DATA_W),
    .AGE_W         (32),
    .COOL_PERIOD   (COOL_PERIOD),
    .HOT_PERIOD    (HOT_PERIOD),
    .REFRESH_TICKS (REFRESH_TICKS),
    .DEBT_LIMIT    (64),
    .TICK_INIT     (TICK_INIT)
) dut (
    .clk             (clk),
    .rst_n           (rst_n),
    .hot_en          (hot_en),
    .req_valid       (req_valid),
    .req_write       (req_write),
    .req_data        (req_data),
    .req_ready       (req_ready),
    .cmd_valid       (cmd_valid),
    .cmd_kind        (cmd_kind),
    .cmd_bank        (cmd_bank),
    .cmd_data        (cmd_data),
    .rf_valid        (rf_valid),
    .rf_bank         (rf_bank),
    .st_refreshing   (st_refreshing),
    .st_due          (st_due),
    .st_age          (st_age),
    .st_hot          (st_hot),
    .st_period       (st_period),
    .st_owed         (st_owed),
    .st_owed_num     (st_owed_num),
    .st_debt         (st_debt),
    .st_debt_timeout (st_debt_timeout)
);

always #2.5 clk = ~clk;   // 200 MHz

// -----------------------------------------------------------------------------
// Stimulus and scoreboard storage.
// -----------------------------------------------------------------------------
logic [DATA_W-1:0] s_data [NBANK*SQMAX];
logic              s_wr   [NBANK*SQMAX];
integer                s_head [NBANK];
integer                s_cnt  [NBANK];

logic [DATA_W-1:0] e_data [NBANK*EQMAX];
logic              e_wr   [NBANK*EQMAX];
integer                e_head [NBANK];
integer                e_cnt  [NBANK];

// Combinational drive.  The stimulus queue advances at the negedge after an
// accept, so req_valid is a stable held valid over the whole cycle the DUT
// samples, and drops in time for the next cycle's sample after an accept.
always @(*) begin
    for (int b = 0; b < NBANK; b++) begin
        req_valid[b] = (s_cnt[b] > 0);
        req_write[b] = s_wr  [b*SQMAX + (s_head[b] % SQMAX)];
        req_data[b]  = s_data[b*SQMAX + (s_head[b] % SQMAX)];
    end
end

task automatic push_req(input int b, input logic wr, input logic [DATA_W-1:0] d);
    int pos;
    pos = b*SQMAX + ((s_head[b] + s_cnt[b]) % SQMAX);
    s_data[pos] = d;
    s_wr[pos]   = wr;
    s_cnt[b]    = s_cnt[b] + 1;
endtask

// -----------------------------------------------------------------------------
// Posedge capture.
// -----------------------------------------------------------------------------
logic [NBANK-1:0]        c_req_valid, c_req_ready;
logic [NBANK-1:0][DATA_W-1:0] c_req_data;
logic [NBANK-1:0]        c_req_write;
logic                    c_cmd_valid;
logic [1:0]              c_cmd_kind;
logic [NBANK-1:0]        c_cmd_bank;
logic [DATA_W-1:0]       c_cmd_data;
logic                    c_rf_valid;
logic [NBANK-1:0]        c_rf_bank;
logic [NBANK-1:0]        c_refreshing;
logic [NBANK-1:0]        c_due;
logic                    c_hot;
logic [DATA_W-1:0]       c_period;
logic [NBANK-1:0]        c_owed;
logic [3:0]              c_owed_num;
logic                    c_debt;
logic [NBANK-1:0][DATA_W-1:0] c_age;

always @(posedge clk) begin
    c_req_valid  <= req_valid;
    c_req_ready  <= req_ready;
    c_req_write  <= req_write;
    c_req_data   <= req_data;
    c_cmd_valid  <= cmd_valid;
    c_cmd_kind   <= cmd_kind;
    c_cmd_bank   <= cmd_bank;
    c_cmd_data   <= cmd_data;
    c_rf_valid   <= rf_valid;
    c_rf_bank    <= rf_bank;
    c_refreshing <= st_refreshing;
    c_due        <= st_due;
    c_hot        <= st_hot;
    c_period     <= st_period;
    c_owed       <= st_owed;
    c_owed_num   <= st_owed_num;
    c_debt       <= st_debt;
    c_age        <= st_age;
end

// -----------------------------------------------------------------------------
// Helpers.
// -----------------------------------------------------------------------------
function automatic int idx_of(input logic [NBANK-1:0] m);
    int r;
    r = -1;
    for (int i = 0; i < NBANK; i++)
        if (m[i]) r = i;
    return r;
endfunction

function automatic int popcount(input logic [NBANK-1:0] m);
    int r;
    r = 0;
    for (int i = 0; i < NBANK; i++)
        if (m[i]) r = r + 1;
    return r;
endfunction

function automatic logic [31:0] lfsr(input logic [31:0] s);
    lfsr = {s[30:0], s[31] ^ s[21] ^ s[1] ^ s[0]};
endfunction

// -----------------------------------------------------------------------------
// Bookkeeping and checker state.
// -----------------------------------------------------------------------------
int  cyc;
int  errors;
int  accepted_total;
int  issued_total;

logic prev_rf_v;
int   cur_burst_bank;
int   cur_burst_beats;
int   cur_burst_start;
int   cur_burst_cmds;

int   burst_n;
integer   burst_bank_log  [0:1023];
integer   burst_start_log [0:1023];
integer   burst_len_log   [0:1023];
integer   burst_cmd_log   [0:1023];
integer   refresh_count   [NBANK];
int   during_burst_cmds_total;
int   during_bank0_burst_cmds;   // commands issued while bank 0 is refreshing

logic only_bank0;      // same-bank scenario: bank 0's burst must carry no cmd

task automatic fail(input [2047:0] msg);
    errors = errors + 1;
    if (errors <= 40)
        $display("ERROR @cyc %0d: %0s", cyc, msg);
endtask

function automatic logic all_drained();
    logic r;
    r = 1'b1;
    for (int b = 0; b < NBANK; b++)
        if (s_cnt[b] != 0 || e_cnt[b] != 0) r = 1'b0;
    return r;
endfunction

task automatic wait_cycles(input int n);
    repeat (n) @(negedge clk);
endtask

task automatic set_hot(input logic v);
    hot_en = v;
endtask

// -----------------------------------------------------------------------------
// Cycle checker (negedge, using posedge-captured values).
// -----------------------------------------------------------------------------
always @(negedge clk) begin
    int cb;
    int epos;
    int nacc;
    int prev_burst_bank;
    int prev_burst_beats;
    int prev_burst_start;
    int prev_burst_cmds;
    logic burst_switch;
    if (!rst_n) begin
        cyc             = 0;
        prev_rf_v       = 1'b0;
        cur_burst_bank  = -1;
        cur_burst_beats = 0;
        cur_burst_start = 0;
        cur_burst_cmds  = 0;
        burst_n         = 0;
        accepted_total  = 0;
        issued_total    = 0;
        during_burst_cmds_total = 0;
        during_bank0_burst_cmds = 0;
        for (int b = 0; b < NBANK; b++) begin
            refresh_count[b] = 0;
            s_head[b] = 0;
            s_cnt[b]  = 0;
            e_head[b] = 0;
            e_cnt[b]  = 0;
        end
    end else begin
        cyc = cyc + 1;

        // ---- handshakes ----
        nacc = popcount(c_req_valid & c_req_ready);
        if (nacc > 1)
            fail("more than one request accepted in a cycle");
        for (int b = 0; b < NBANK; b++) begin
            if (c_req_valid[b] && c_req_ready[b] && c_refreshing[b])
                fail("request accepted by a bank that is refreshing");
            if (c_refreshing[b] && c_req_ready[b])
                fail("refreshing bank reports req_ready");
        end

        // ---- command stream ----
        if (c_cmd_valid) begin
            if (popcount(c_cmd_bank) != 1)
                fail("cmd_bank is not one-hot");
            if (c_cmd_kind != CMD_READ && c_cmd_kind != CMD_WRITE)
                fail("illegal cmd_kind with cmd_valid");
            if (c_rf_valid && (|(c_cmd_bank & c_rf_bank)))
                fail("read/write issued to the bank being refreshed");
            cb = idx_of(c_cmd_bank);
            if (cb >= 0) begin
                if (e_cnt[cb] == 0) begin
                    fail("command issued for a bank with no pending request");
                end else begin
                    epos = cb*EQMAX + (e_head[cb] % EQMAX);
                    if (c_cmd_kind != (e_wr[epos] ? CMD_WRITE : CMD_READ))
                        fail("command kind does not match the accepted request");
                    if (c_cmd_data !== e_data[epos])
                        fail("command data mismatch (loss/reorder/corruption)");
                    e_head[cb] = e_head[cb] + 1;
                    e_cnt[cb]  = e_cnt[cb] - 1;
                    issued_total = issued_total + 1;
                end
            end
        end

        // ---- accept new requests into the scoreboard ----
        for (int b = 0; b < NBANK; b++) begin
            if (c_req_valid[b] && c_req_ready[b]) begin
                epos = b*EQMAX + ((e_head[b] + e_cnt[b]) % EQMAX);
                e_data[epos] = c_req_data[b];
                e_wr[epos]   = c_req_write[b];
                e_cnt[b]     = e_cnt[b] + 1;
                s_head[b]    = s_head[b] + 1;
                s_cnt[b]     = s_cnt[b] - 1;
                accepted_total = accepted_total + 1;
            end
        end

        // ---- refresh stream ----
        // A burst is REFRESH_TICKS beats on one bank.  Bursts are allowed to be
        // back-to-back (rf_valid stays high while rf_bank changes at the
        // boundary), so a change of bank also terminates the previous burst.
        // The bank which just finished is captured before a new one is opened.
        prev_burst_bank  = cur_burst_bank;
        prev_burst_beats = cur_burst_beats;
        prev_burst_start = cur_burst_start;
        prev_burst_cmds  = cur_burst_cmds;
        burst_switch = prev_rf_v &&
                       (!c_rf_valid || (idx_of(c_rf_bank) != prev_burst_bank));

        if (c_rf_valid) begin
            if (popcount(c_rf_bank) != 1)
                fail("rf_bank is not one-hot");
            if (!prev_rf_v || (idx_of(c_rf_bank) != prev_burst_bank)) begin
                cur_burst_start = cyc;
                cur_burst_bank  = idx_of(c_rf_bank);
                cur_burst_beats = 0;
                cur_burst_cmds  = 0;
                if (cur_burst_bank >= 0) begin
                    if (c_age[cur_burst_bank] < HOT_PERIOD)
                        fail("refresh started before the hot deadline");
                    if (c_age[cur_burst_bank] > COOL_PERIOD + MARGIN)
                        fail("refresh started far too late (starvation)");
                end
            end
            cur_burst_beats = cur_burst_beats + 1;
            if (|(c_refreshing & ~c_rf_bank))
                fail("a bank other than the refreshed one is frozen");
            if (c_refreshing != c_rf_bank)
                fail("st_refreshing does not match the refresh burst");
            if (c_cmd_valid && c_cmd_bank[cur_burst_bank])
                fail("command to the refreshing bank");
            if (c_cmd_valid) begin
                cur_burst_cmds = cur_burst_cmds + 1;
                during_burst_cmds_total = during_burst_cmds_total + 1;
            end
        end else begin
            if (c_refreshing != '0)
                fail("st_refreshing set outside a refresh burst");
        end

        // End of the previous burst: rf_valid dropped, or the bank changed.
        if (burst_switch) begin
            if (prev_burst_beats != REFRESH_TICKS)
                fail("refresh burst is not exactly REFRESH_TICKS beats");
            if (prev_burst_bank >= 0) begin
                if (c_age[prev_burst_bank] != 0)
                    fail("refreshed bank age did not return to zero");
                refresh_count[prev_burst_bank] =
                    refresh_count[prev_burst_bank] + 1;
            end
            if (burst_n < 1024) begin
                burst_bank_log [burst_n] = prev_burst_bank;
                burst_start_log[burst_n] = prev_burst_start;
                burst_len_log  [burst_n] = prev_burst_beats;
                burst_cmd_log  [burst_n] = prev_burst_cmds;
            end
            burst_n = burst_n + 1;
        end
        prev_rf_v = c_rf_valid;

        // Bank-0 locality: the same-bank scenario only feeds bank 0, so the
        // only thing that must never happen is a bank-0 command inside a bank-0
        // refresh.  Commands flowing while *other* banks refresh are expected.
        if (only_bank0 && c_rf_valid && (cur_burst_bank == 0) && c_cmd_valid)
            during_bank0_burst_cmds = during_bank0_burst_cmds + 1;

        // ---- status consistency ----
        if (c_hot && (|c_owed))
            fail("hot period advertised while debt is still owed");
        if (c_debt && !hot_en)
            fail("debt reported while the threshold is low");
        if (c_hot && c_period != HOT_PERIOD)
            fail("st_period is not HOT_PERIOD while st_hot is set");
        if (!c_hot && c_period != COOL_PERIOD)
            fail("st_period is not COOL_PERIOD while st_hot is clear");
        if (c_owed_num != 4'(popcount(c_owed)))
            fail("st_owed_num does not match st_owed");

        // No bank may exceed the cool deadline by more than the margin.
        for (int b = 0; b < NBANK; b++)
            if (!c_refreshing[b] && c_age[b] > COOL_PERIOD + MARGIN)
                fail("a bank exceeded the cool deadline by more than the margin");
    end
end
