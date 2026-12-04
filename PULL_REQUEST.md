# Improve testbench: logging, repeated cycles, safety checks, reset while running

Branch: `feature/partner-testbench` -> `main`  |  Closes: #<issue number>

## What changed
Only `tb/tb_traffic_light_controller.v` (rewritten) and README section 6 (describes the new checks). **The RTL is untouched.**

| Issue item | What the testbench now does |
|---|---|
| Transition logging | Every state change and reset is logged with time (ns), cycle number, state names, measured vs expected duration and `[OK]`/`[FAIL]`. A summary table (visits, min/max duration per state, error counts) is printed at the end. |
| Repeated cycles | `NUM_CYCLES = 5` full cycles. Checks every state is visited 5 times with identical duration, and each full cycle lasts 260 cycles. |
| Safety checks | On every falling clock edge: no X/Z, never both green, A green => B red, B green => A red, exactly one lamp per road, only the 4 legal patterns, and each road only steps Red -> Green -> Yellow -> Red. |
| Reset while running | Reset is applied in each of S1-S4 at the first cycle, the middle and the last cycle (the edge where the state would change), with 1-cycle and 4-cycle pulses. Checks outputs = S1 during reset and that the S1 timer restarts (S1 must then last exactly 100 cycles). A final phase checks one clean full cycle after the last reset. |

Also: the watchdog now prints `TESTS FAILED` (it previously only printed `TIMEOUT`), and the monitor no longer has a `monitoring` on/off flag, so nothing is unchecked.

## Finding for review: reset in S3 skips yellow on Road B
A reset during S3 (A red, B green) sends the controller straight to S1 (A green, B red), so Road B goes **green -> red with no yellow**. This breaks requirement 3 ("Green always goes to Yellow before Red") for that one case. Both-green never happens. The testbench prints this as a `WARNING` (3 of them, one per S3 reset scenario) and still passes. Set `STRICT_RESET_ORDER = 1` to make it an error. We should decide whether to (a) document reset as an exception in the README, or (b) change the RTL so reset is safe (e.g. go through yellow or all-red first). I did not change the RTL.

## How I tested
- [ ] Ran on EDA Playground (Icarus Verilog, RTL in `design.sv`, testbench in `testbench.sv`): <paste result / link>
- [ ] Fault injection (below): each change should end in `TESTS FAILED`

| Edit to the RTL (one at a time) | Expected failure |
|---|---|
| `GREEN_CYCLES = GREEN_SEC * CLK_FREQ + 1` | TIMING errors, REPEAT error |
| delete `count <= 32'd0;` from the reset branch | TIMING error on the first S1 after a reset |
| `S_A_GREEN : next_state = S_B_GREEN;` | SEQUENCE and ORDER errors |
| S_B_GREEN output `6'b101_001` | SAFETY errors (both green, one-hot) |

## Still to do before merge
- Regenerate `docs/simulation_log.txt` and `docs/waveform.png` from the new run (the old ones are from the old testbench).
