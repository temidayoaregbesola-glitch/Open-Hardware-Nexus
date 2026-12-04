`timescale 1ns/1ps
//==============================================================================
// Self-checking testbench for traffic_light_controller   (v2)
//
// What it does
//   Phase 0  power-up reset
//   Phase 1  repeated-cycle test: NUM_CYCLES complete S1->S2->S3->S4->S1 cycles
//   Phase 2  reset-while-running test: reset is applied in every state (S1..S4)
//            at three points (first cycle, middle, last cycle of the state),
//            with 1-cycle and multi-cycle reset pulses
//   Phase 3  recovery: one full clean cycle after the last reset
//
// What it checks (a monitor samples the lamps on EVERY falling clock edge)
//   Safety   : no X/Z on outputs, never both roads green, A green => B red,
//              B green => A red, exactly one lamp lit per road,
//              only the four legal lamp patterns appear
//   Order    : each road only steps RED->GREEN->YELLOW->RED
//              (green never goes straight to red during normal operation)
//   Timing   : every state lasts exactly GREEN_CYC / YELLOW_CYC clock cycles,
//              state sequence is S1->S2->S3->S4->S1, one full cycle lasts
//              2*(GREEN_CYC+YELLOW_CYC) cycles
//   Repeat   : every state is visited NUM_CYCLES times with identical duration
//   Reset    : outputs are S1 (A green, B red) while reset is applied, and the
//              S1 timer restarts from zero (S1 must then last GREEN_CYC cycles)
//
// Every state change and every reset is logged with time, cycle number, state
// names and measured duration.
//
// 1 simulated "second" = CLK_FREQ (10) clock cycles to keep simulation short.
//==============================================================================
module tb_traffic_light_controller;

    //--------------------------------------------------------------------------
    // Configuration
    //--------------------------------------------------------------------------
    localparam integer CLK_FREQ   = 10;
    localparam integer GREEN_SEC  = 10;
    localparam integer YELLOW_SEC = 3;
    localparam integer NUM_CYCLES = 5;     // full cycles in the repeated-cycle test
    localparam integer CLK_PERIOD = 10;    // ns

    // 0: green->red caused by a reset is only reported as a WARNING
    // 1: green->red caused by a reset is counted as an ERROR
    localparam integer STRICT_RESET_ORDER = 0;

    localparam integer GREEN_CYC  = GREEN_SEC  * CLK_FREQ;
    localparam integer YELLOW_CYC = YELLOW_SEC * CLK_FREQ;
    localparam integer CYCLE_CYC  = 2 * (GREEN_CYC + YELLOW_CYC);
    localparam integer WATCHDOG_NS = (NUM_CYCLES + 60) * CYCLE_CYC * CLK_PERIOD;

    //--------------------------------------------------------------------------
    // DUT and clock
    //--------------------------------------------------------------------------
    reg  clk = 1'b0;
    reg  rst = 1'b1;
    wire a_red, a_yellow, a_green, b_red, b_yellow, b_green;
    wire [5:0] lamp_bus = {a_red, a_yellow, a_green, b_red, b_yellow, b_green};

    traffic_light_controller #(
        .CLK_FREQ(CLK_FREQ), .GREEN_SEC(GREEN_SEC), .YELLOW_SEC(YELLOW_SEC)
    ) dut (.clk(clk), .rst(rst),
           .a_red(a_red), .a_yellow(a_yellow), .a_green(a_green),
           .b_red(b_red), .b_yellow(b_yellow), .b_green(b_green));

    always #(CLK_PERIOD/2) clk = ~clk;

    //--------------------------------------------------------------------------
    // Helper functions
    //--------------------------------------------------------------------------
    // Lamp pattern -> state number (1..4), 0 if not a legal pattern
    function integer lamp_state;
        input [5:0] lamps; // {a_r,a_y,a_g,b_r,b_y,b_g}
        begin
            case (lamps)
                6'b001_100 : lamp_state = 1;
                6'b010_100 : lamp_state = 2;
                6'b100_001 : lamp_state = 3;
                6'b100_010 : lamp_state = 4;
                default    : lamp_state = 0;
            endcase
        end
    endfunction

    function integer expected_len;
        input integer st;
        begin
            expected_len = (st == 1 || st == 3) ? GREEN_CYC : YELLOW_CYC;
        end
    endfunction

    // 8-character state names (all the same width so %s prints cleanly)
    function [8*8-1:0] sname;
        input integer st;
        begin
            case (st)
                1       : sname = "A_GREEN ";
                2       : sname = "A_YELLOW";
                3       : sname = "B_GREEN ";
                4       : sname = "B_YELLOW";
                default : sname = "ILLEGAL ";
            endcase
        end
    endfunction

    // One road's lamps -> 0 = RED, 1 = YELLOW, 2 = GREEN, 3 = illegal
    function [1:0] road_code;
        input r, y, g;
        begin
            case ({r, y, g})
                3'b100  : road_code = 2'd0;
                3'b010  : road_code = 2'd1;
                3'b001  : road_code = 2'd2;
                default : road_code = 2'd3;
            endcase
        end
    endfunction

    function [8*7-1:0] cname;
        input [1:0] c;
        begin
            case (c)
                2'd0    : cname = "RED    ";
                2'd1    : cname = "YELLOW ";
                2'd2    : cname = "GREEN  ";
                default : cname = "ILLEGAL";
            endcase
        end
    endfunction

    // Allowed lamp step for one road between two consecutive samples:
    // stay, RED->GREEN, GREEN->YELLOW, YELLOW->RED
    function legal_step;
        input [1:0] p, c;
        begin
            legal_step = (p != 2'd3) && (c != 2'd3) &&
                         ( (p == c) ||
                           (p == 2'd0 && c == 2'd2) ||
                           (p == 2'd2 && c == 2'd1) ||
                           (p == 2'd1 && c == 2'd0) );
        end
    endfunction

    //--------------------------------------------------------------------------
    // Counters / bookkeeping
    //--------------------------------------------------------------------------
    integer err_timing = 0;   // state duration, stuck state, full-cycle length
    integer err_seq    = 0;   // wrong state order
    integer err_safety = 0;   // X/Z, both green, A/B rules, one-hot, bad pattern
    integer err_order  = 0;   // green -> red without yellow (normal operation)
    integer err_reset  = 0;   // reset behaviour
    integer err_repeat = 0;   // repeated-cycle consistency
    integer warn_reset = 0;   // reset forced green -> red (see STRICT_RESET_ORDER)
    integer err_total;

    integer cyc              = 0;   // clock cycles sampled so far
    integer samples_checked  = 0;
    integer cur              = 0;   // state the monitor is currently in (1..4)
    integer run              = 0;   // cycles spent in `cur` so far
    integer transitions      = 0;   // natural (timer-driven) state changes
    integer resets_seen      = 0;   // distinct reset events
    integer full_cycles      = 0;   // complete cycles, whole run
    integer cycles_since_rst = 0;   // complete cycles since last reset
    integer cycle_acc        = 0;   // cycles accumulated in the cycle in progress
    reg     in_reset         = 1'b0;// previous sample was taken under reset
    reg     rst_q            = 1'b0;// value of rst seen by the DUT at last posedge
    reg     wait_ok;

    integer visits [1:4];
    integer dmin   [1:4];
    integer dmax   [1:4];

    // monitor temporaries
    integer s;
    reg [1:0] ca, cb, prev_a, prev_b;
    reg       cv, prev_valid;
    reg       dur_ok, seq_ok;

    event sample_done;   // pulsed at the end of every monitor sample

    initial begin
        prev_a = 2'd3; prev_b = 2'd3; prev_valid = 1'b0;
    end

    // What the DUT saw on rst at the last rising edge
    always @(posedge clk) rst_q <= rst;

    //--------------------------------------------------------------------------
    // Monitor: samples on the falling edge (half a period away from the active
    // edge, so there is no race with the DUT or with the stimulus)
    //--------------------------------------------------------------------------
    always @(negedge clk) begin
        cyc             = cyc + 1;
        samples_checked = samples_checked + 1;
        s               = lamp_state(lamp_bus);

        //---------------- safety checks, every sample ----------------
        if ((^lamp_bus) === 1'bx) begin
            $display("ERROR [%0t] cycle %0d: X/Z on lamp outputs (a=%b%b%b b=%b%b%b)",
                     $time, cyc, a_red, a_yellow, a_green, b_red, b_yellow, b_green);
            err_safety = err_safety + 1;
        end else begin
            if (a_green && b_green) begin
                $display("ERROR [%0t] cycle %0d: SAFETY both roads GREEN", $time, cyc);
                err_safety = err_safety + 1;
            end
            if (a_green && !b_red) begin
                $display("ERROR [%0t] cycle %0d: SAFETY road A green but road B not red", $time, cyc);
                err_safety = err_safety + 1;
            end
            if (b_green && !a_red) begin
                $display("ERROR [%0t] cycle %0d: SAFETY road B green but road A not red", $time, cyc);
                err_safety = err_safety + 1;
            end
            if ((a_red + a_yellow + a_green) != 1) begin
                $display("ERROR [%0t] cycle %0d: SAFETY road A does not have exactly one lamp lit", $time, cyc);
                err_safety = err_safety + 1;
            end
            if ((b_red + b_yellow + b_green) != 1) begin
                $display("ERROR [%0t] cycle %0d: SAFETY road B does not have exactly one lamp lit", $time, cyc);
                err_safety = err_safety + 1;
            end
            if (s == 0) begin
                $display("ERROR [%0t] cycle %0d: SAFETY lamp pattern %b is not one of the 4 legal states",
                         $time, cyc, lamp_bus);
                err_safety = err_safety + 1;
            end
        end

        //---------------- lamp order per road ----------------
        ca = road_code(a_red, a_yellow, a_green);
        cb = road_code(b_red, b_yellow, b_green);
        cv = (ca != 2'd3) && (cb != 2'd3);
        if (prev_valid && cv) begin
            if (!rst_q) begin
                // normal operation: strict RED->GREEN->YELLOW->RED
                if (!legal_step(prev_a, ca)) begin
                    $display("ERROR [%0t] cycle %0d: ORDER road A went %0s -> %0s",
                             $time, cyc, cname(prev_a), cname(ca));
                    err_order = err_order + 1;
                end
                if (!legal_step(prev_b, cb)) begin
                    $display("ERROR [%0t] cycle %0d: ORDER road B went %0s -> %0s",
                             $time, cyc, cname(prev_b), cname(cb));
                    err_order = err_order + 1;
                end
            end else begin
                // reset forced the lamps: only green -> red (no yellow) matters
                if (prev_a == 2'd2 && ca == 2'd0) begin
                    if (STRICT_RESET_ORDER != 0) begin
                        $display("ERROR [%0t] cycle %0d: RESET forced road A GREEN -> RED with no yellow", $time, cyc);
                        err_reset = err_reset + 1;
                    end else begin
                        $display("WARNING [%0t] cycle %0d: reset forced road A GREEN -> RED with no yellow", $time, cyc);
                        warn_reset = warn_reset + 1;
                    end
                end
                if (prev_b == 2'd2 && cb == 2'd0) begin
                    if (STRICT_RESET_ORDER != 0) begin
                        $display("ERROR [%0t] cycle %0d: RESET forced road B GREEN -> RED with no yellow", $time, cyc);
                        err_reset = err_reset + 1;
                    end else begin
                        $display("WARNING [%0t] cycle %0d: reset forced road B GREEN -> RED with no yellow", $time, cyc);
                        warn_reset = warn_reset + 1;
                    end
                end
            end
        end
        prev_a = ca; prev_b = cb; prev_valid = cv;

        //---------------- state tracking, timing, reset ----------------
        if (rst_q) begin
            // The DUT saw reset at the last rising edge: it must be in S1
            if (s != 1) begin
                $display("ERROR [%0t] cycle %0d: RESET outputs are not S1 (A green, B red) while reset applied",
                         $time, cyc);
                err_reset = err_reset + 1;
            end
            if (!in_reset) begin
                resets_seen = resets_seen + 1;
                if (cur == 0)
                    $display("[%0t] cycle %4d | RESET     power-up reset -> S1 %0s  [%0s]",
                             $time, cyc, sname(s), (s == 1) ? "OK  " : "FAIL");
                else
                    $display("[%0t] cycle %4d | RESET     S%0d %0s aborted after %0d of %0d cycles -> S1 %0s  [%0s]",
                             $time, cyc, cur, sname(cur), run, expected_len(cur), sname(s),
                             (s == 1) ? "OK  " : "FAIL");
            end
            // Timer restarts: this sample is cycle 1 of S1
            cur = 1; run = 1; cycle_acc = 0; cycles_since_rst = 0; in_reset = 1'b1;
        end else begin
            in_reset = 1'b0;
            if (cur == 0) begin
                // first sample and no reset seen (should not happen)
                cur = s; run = 1;
                if (s != 1) begin
                    $display("ERROR [%0t] cycle %0d: not in S1 at start", $time, cyc);
                    err_seq = err_seq + 1;
                end
            end else if (s == 0) begin
                // illegal pattern already reported above; do not track it
            end else if (s == cur) begin
                run = run + 1;
                if (run == expected_len(cur) + 1) begin
                    $display("ERROR [%0t] cycle %0d: TIMING S%0d %0s is lasting longer than the expected %0d cycles",
                             $time, cyc, cur, sname(cur), expected_len(cur));
                    err_timing = err_timing + 1;
                end
            end else begin
                // natural state change
                dur_ok = (run == expected_len(cur));
                seq_ok = (s == (cur % 4) + 1);
                if (!dur_ok) begin
                    $display("ERROR [%0t] cycle %0d: TIMING S%0d %0s lasted %0d cycles, expected %0d",
                             $time, cyc, cur, sname(cur), run, expected_len(cur));
                    err_timing = err_timing + 1;
                end
                if (!seq_ok) begin
                    $display("ERROR [%0t] cycle %0d: SEQUENCE bad transition S%0d -> S%0d (expected S%0d)",
                             $time, cyc, cur, s, (cur % 4) + 1);
                    err_seq = err_seq + 1;
                end
                transitions = transitions + 1;
                visits[cur] = visits[cur] + 1;
                if (run < dmin[cur]) dmin[cur] = run;
                if (run > dmax[cur]) dmax[cur] = run;
                cycle_acc = cycle_acc + run;
                if (cur == 4 && s == 1) begin
                    full_cycles      = full_cycles + 1;
                    cycles_since_rst = cycles_since_rst + 1;
                    if (cycle_acc != CYCLE_CYC) begin
                        $display("ERROR [%0t] cycle %0d: TIMING full cycle lasted %0d cycles, expected %0d",
                                 $time, cyc, cycle_acc, CYCLE_CYC);
                        err_timing = err_timing + 1;
                    end
                    cycle_acc = 0;
                end
                $display("[%0t] cycle %4d | S%0d %0s -> S%0d %0s | previous state lasted %0d cycles (%0d s), expected %0d  [%0s]",
                         $time, cyc, cur, sname(cur), s, sname(s), run, run / CLK_FREQ,
                         expected_len(cur), (dur_ok && seq_ok) ? "OK  " : "FAIL");
                cur = s; run = 1;
            end
        end

        -> sample_done;   // keep this the last statement of the monitor
    end

    //--------------------------------------------------------------------------
    // Stimulus helpers
    //--------------------------------------------------------------------------
    // Wait until the monitor has seen cycle k_w of state st_w in normal
    // operation (not a reset sample). Gives up after 3 full cycles.
    task wait_state_cycle;
        input integer st_w;
        input integer k_w;
        integer guard;
        begin
            guard   = 0;
            wait_ok = 1'b1;
            while (wait_ok && !(cur == st_w && run == k_w && !in_reset)) begin
                @(sample_done);
                guard = guard + 1;
                if (guard > 3 * CYCLE_CYC) begin
                    wait_ok = 1'b0;
                    $display("ERROR [%0t]: could not reach cycle %0d of S%0d (state sequence broken?)",
                             $time, k_w, st_w);
                    err_reset = err_reset + 1;
                end
            end
        end
    endtask

    // Assert reset right after cycle k_r of state st_r, hold it for hold_r
    // clock edges, release it, and wait for the first post-reset sample.
    // The monitor does the actual checking.
    task reset_scenario;
        input integer st_r;
        input integer k_r;
        input integer hold_r;
        begin
            wait_state_cycle(st_r, k_r);
            $display("--- reset test: assert reset after cycle %0d of S%0d (%0s), hold %0d clock edge(s)",
                     k_r, st_r, sname(st_r), hold_r);
            #1 rst = 1'b1;                 // seen by the DUT at the next rising edge
            repeat (hold_r) @(posedge clk);
            #1 rst = 1'b0;
            @(sample_done);                // first sample after the last reset edge
        end
    endtask

    task check_repeat_results;
        integer i;
        begin
            for (i = 1; i <= 4; i = i + 1) begin
                if (visits[i] != NUM_CYCLES || dmin[i] != expected_len(i) || dmax[i] != expected_len(i)) begin
                    $display("ERROR: REPEAT S%0d %0s visited %0d times (expected %0d), duration min/max %0d/%0d (expected %0d)",
                             i, sname(i), visits[i], NUM_CYCLES, dmin[i], dmax[i], expected_len(i));
                    err_repeat = err_repeat + 1;
                end
            end
            $display("Phase 1 done: %0d full cycles, every state repeated with identical timing: %0s",
                     cycles_since_rst, (err_repeat == 0) ? "YES" : "NO ");
        end
    endtask

    task final_report;
        integer i;
        begin
            err_total = err_timing + err_seq + err_safety + err_order + err_reset + err_repeat;
            $display("");
            $display("======================== SUMMARY ========================");
            $display("clock cycles simulated        : %0d", cyc);
            $display("lamp samples safety-checked   : %0d", samples_checked);
            $display("timer-driven transitions      : %0d", transitions);
            $display("full S1..S4 cycles completed  : %0d", full_cycles);
            $display("reset events                  : %0d (1 power-up + %0d while running)", resets_seen, resets_seen - 1);
            $display("state              visits  min/max cycles  expected");
            for (i = 1; i <= 4; i = i + 1)
                $display("S%0d %0s    %4d    %4d / %-4d      %4d",
                         i, sname(i), visits[i], dmin[i], dmax[i], expected_len(i));
            $display("errors   : timing %0d, sequence %0d, safety %0d, lamp-order %0d, reset %0d, repeat %0d",
                     err_timing, err_seq, err_safety, err_order, err_reset, err_repeat);
            $display("warnings : %0d (reset forced a road from green straight to red)", warn_reset);
            if (err_total == 0)
                $display("\n*** ALL TESTS PASSED (%0d transitions, %0d full cycles, %0d resets) ***",
                         transitions, full_cycles, resets_seen);
            else
                $display("\n*** TESTS FAILED: %0d error(s) ***", err_total);
        end
    endtask

    //--------------------------------------------------------------------------
    // Main test sequence
    //--------------------------------------------------------------------------
    integer si;

    initial begin
        $timeformat(-9, 0, " ns", 8);
        $dumpfile("traffic_light.vcd");
        $dumpvars(0, tb_traffic_light_controller);

        for (si = 1; si <= 4; si = si + 1) begin
            visits[si] = 0;
            dmin[si]   = 32'h7fff_ffff;
            dmax[si]   = 0;
        end

        $display("Traffic light controller testbench: CLK_FREQ=%0d, green=%0d cycles, yellow=%0d cycles, full cycle=%0d cycles",
                 CLK_FREQ, GREEN_CYC, YELLOW_CYC, CYCLE_CYC);

        // ---- Phase 0: power-up reset ----
        $display("=== Phase 0: power-up reset ===");
        rst = 1'b1;
        repeat (3) @(posedge clk);
        #1 rst = 1'b0;

        // ---- Phase 1: repeated cycles ----
        $display("=== Phase 1: %0d complete cycles ===", NUM_CYCLES);
        while (cycles_since_rst < NUM_CYCLES) @(sample_done);
        check_repeat_results;

        // ---- Phase 2: reset while the controller is running ----
        $display("=== Phase 2: reset applied in every state ===");
        for (si = 1; si <= 4; si = si + 1) begin
            reset_scenario(si, 1,                  1);  // first cycle of the state
            reset_scenario(si, expected_len(si)/2, 4);  // middle, multi-cycle reset
            reset_scenario(si, expected_len(si),   1);  // same edge the state would change
        end

        // ---- Phase 3: recovery ----
        $display("=== Phase 3: one clean full cycle after the last reset ===");
        while (cycles_since_rst < 1) @(sample_done);

        final_report;
        $finish;
    end

    // Watchdog: a hung test must fail, not pass
    initial begin
        #(WATCHDOG_NS);
        $display("ERROR: watchdog timeout after %0d ns", WATCHDOG_NS);
        $display("\n*** TESTS FAILED: TIMEOUT ***");
        $finish;
    end

endmodule
