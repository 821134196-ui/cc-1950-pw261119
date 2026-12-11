# Eight-bank refresh arbiter

Synthesizable SystemVerilog arbiter for eight banks of on-package volatile
storage. Refresh deadline is 1,024 beats cool and 512 beats hot (as the
temperature threshold rises). Scheduling is by each bank's age since its last
*completed* refresh; a refresh freezes only the bank being refreshed.

## Files

| Path | Contents |
| --- | --- |
| `rtl/refresh_bank_arbiter.sv` | The DUT (synthesizable, `-g2012`). |
| `tb/tb_common.svh` | Shared clock, DUT instance, stimulus/scoreboard model and the per-cycle invariant checker. |
| `tb/tb_wrap.sv` | Acceptance: age counter across the 32-bit tick rollover. |
| `tb/tb_all_due.sv` | Acceptance: all eight banks due on the same beat. |
| `tb/tb_jitter.sv` | Acceptance: hot-mode entry with debt, threshold chatter. |
| `tb/tb_same_bank.sv` | Acceptance: every request on one bank. |
| `scripts/run_tests.sh` | Compile and run the directed tests. |

## Interface

Two independent command streams, both consumed every cycle they are presented
(the device command port has no back-pressure):

* `cmd_*` — foreground read/write, at most one command per cycle.
* `rf_*` — refresh, exactly `REFRESH_TICKS` = 8 consecutive beats on one bank.

Keeping refresh on its own stream is what makes a refresh freeze only its own
bank: during all eight refresh beats the read/write stream still issues one
command per cycle, so requests to the other seven banks proceed normally.
Requests to the refreshing bank wait in their per-bank queue and are served as
soon as the burst ends.

Front-end accept is one request per conflict-free cycle at 200 MHz
(`req_valid/req_ready`, one-hot `req_ready`, rotating priority).

## Policy

* `age[b] = tick - last_done[b]` (unsigned modulo 2^AGE_W, wrap-safe).
* `due[b] = age[b] >= (hot_en ? 512 : 1024)`.
* Due banks are serviced oldest-age-first; equal ages use a rotating
  tie-break. A burst decision is taken on the last beat of the burst in flight,
  so bursts hand over with no idle beat: eight simultaneously owed banks cost
  exactly 8 x 8 = 64 burst beats.
* Hot-mode entry snapshots every bank already older than 512 beats (and not
  currently refreshing) and reports that set on the entry beat through
  `st_owed` / `st_owed_num` / `st_debt`, while `st_hot = 0` and
  `st_period = 1024`. Owed banks get refresh priority. `st_hot` rises and
  `st_period` becomes 512 only after the last owed bank has completed — on beat
  64 after entry for a full debt. A defensive 64-beat counter raises
  `st_debt_timeout` if a non-back-pressured device ever failed to clear the
  debt in time.
* If the threshold falls, the debt episode is abandoned and the cool deadline
  is advertised again; a later rising edge takes a fresh snapshot, so a
  chattering threshold can neither publish hot early nor wedge the arbiter.

## Storage

Per-bank queue entry = `{data[32], write, stamp[32]}`.

* Queues: 8 banks x 8 entries x 65 bits = 4,160 bits = 520 bytes.
* Ages + last-done stamps: 2 x 8 x 32 = 512 bits.
* Pointers/counters/tick/debt state: well under 200 bits.

Total queue + table storage is about 610 bytes, far inside the 4 KiB limit.

## Running the tests

```sh
scripts/run_tests.sh                 # all four directed tests
scripts/run_tests.sh jitter          # one scenario
```

`IVERILOG`, `VVP`, `IVFLAGS` and `OUT` can be overridden from the environment
(e.g. `IVFLAGS=-B/path/to/ivl` when using a locally extracted iverilog).
Each test is self-checking and finishes with `PASS`/`FAIL`; cycle-by-cycle
invariants (one accept per cycle, no command to the refreshing bank, 8-beat
bursts, no bank past the deadline by more than the margin, hot/period/debt
consistency) are checked on every cycle.
