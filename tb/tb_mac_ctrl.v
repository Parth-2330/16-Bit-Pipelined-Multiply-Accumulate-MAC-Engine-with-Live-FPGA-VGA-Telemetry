// ============================================================================
// Testbench: tb_mac_ctrl
// Description: Tests mac_ctrl together with the REAL MAC
//              (pipelined_mac_16bit_sys + booth_multiplier_16bit).
//   Part 1: directed examiner-style sequence (5x2, 5x2, 5x-2, clear, repeat)
//   Part 2: MUL does not touch the accumulator; READ changes nothing
//   Part 3: signed corner cases (-32768 x -32768, etc.) and a dot product
//   Part 4: a packet arriving while busy is ignored
//   Part 5: 2000 random commands checked against a software reference model
//   Monitors: mac_en lasts exactly 3 cycles per operation, accum_en pulses
//             exactly once per MAC and never overlaps mac_en.
// ============================================================================
`timescale 1ns / 1ps

module tb_mac_ctrl;

    localparam CLK_PERIOD = 10;
    localparam MULT_LATENCY = 3;

    reg         clk = 1'b0;
    reg         rst = 1'b1;
    reg         pkt_valid = 1'b0;
    reg  [7:0]  pkt_cmd   = 8'd0;
    reg  [15:0] pkt_a     = 16'd0;
    reg  [15:0] pkt_b     = 16'd0;

    wire signed [15:0] mac_a, mac_b;
    wire        mac_en, accum_en, clr_acc, reply_start, busy;
    wire signed [31:0] mult_product;
    wire signed [39:0] acc_out;

    mac_ctrl #(.MULT_LATENCY(MULT_LATENCY)) u_ctrl (
        .clk(clk), .rst(rst),
        .pkt_valid(pkt_valid), .pkt_cmd(pkt_cmd), .pkt_a(pkt_a), .pkt_b(pkt_b),
        .mac_a(mac_a), .mac_b(mac_b),
        .mac_en(mac_en), .accum_en(accum_en), .clr_acc(clr_acc),
        .reply_start(reply_start), .busy(busy)
    );

    pipelined_mac_16bit_sys u_mac (
        .clk(clk), .rst(rst),
        .mac_en(mac_en), .accum_en(accum_en), .clr_acc(clr_acc),
        .a(mac_a), .b(mac_b),
        .mult_product(mult_product), .acc_out(acc_out)
    );

    always #(CLK_PERIOD / 2) clk = ~clk;

    localparam [7:0] CMD_MAC = 8'h01, CMD_CLEAR = 8'h02, CMD_MUL = 8'h03, CMD_READ = 8'h04;

    // ------------------------------------------------------------------------
    // Reference model and counters
    // ------------------------------------------------------------------------
    reg signed [31:0] ref_prod = 32'sd0;
    reg signed [39:0] ref_acc  = 40'sd0;
    integer pass = 0, fail = 0;
    integer n_mac = 0, n_mul = 0, n_clear = 0;
    integer cnt_macen = 0, cnt_accpulse = 0, cnt_clrpulse = 0;
    reg     verbose = 1'b1;

    // Monitors
    reg prev_accum = 1'b0;
    always @(posedge clk) begin
        if (mac_en)   cnt_macen   = cnt_macen + 1;
        if (accum_en && !prev_accum) cnt_accpulse = cnt_accpulse + 1;
        if (clr_acc)  cnt_clrpulse = cnt_clrpulse + 1;
        prev_accum = accum_en;
        if (accum_en && mac_en) begin
            fail = fail + 1;
            $display("[%0t] FAIL: accum_en and mac_en overlap", $time);
        end
    end

    // ------------------------------------------------------------------------
    // Send one packet, wait for the reply pulse, compare with the reference
    // ------------------------------------------------------------------------
    task run_cmd(input [7:0] cmd, input signed [15:0] a, input signed [15:0] b);
        reg signed [31:0] p;
        begin
            @(posedge clk);
            pkt_cmd <= cmd;  pkt_a <= a;  pkt_b <= b;  pkt_valid <= 1'b1;
            @(posedge clk);
            pkt_valid <= 1'b0;

            case (cmd)
                CMD_MAC:   begin p = a * b; ref_prod = p; ref_acc = ref_acc + p; n_mac = n_mac + 1; end
                CMD_MUL:   begin p = a * b; ref_prod = p;                        n_mul = n_mul + 1; end
                CMD_CLEAR: begin ref_acc = 40'sd0;                               n_clear = n_clear + 1; end
                default: ;
            endcase

            @(posedge reply_start);
            #1;                                   // let outputs settle
            if (mult_product === ref_prod && acc_out === ref_acc) begin
                pass = pass + 1;
                if (verbose)
                    $display("   cmd %02h A=%0d B=%0d -> Product=%0d  Accumulator=%0d   PASS",
                             cmd, a, b, mult_product, acc_out);
            end else begin
                fail = fail + 1;
                $display("   FAIL: cmd %02h A=%0d B=%0d -> got P=%0d ACC=%0d, expected P=%0d ACC=%0d",
                         cmd, a, b, mult_product, acc_out, ref_prod, ref_acc);
            end
            @(posedge clk);
            repeat (3) @(posedge clk);                // idle gap
        end
    endtask

    // ------------------------------------------------------------------------
    // Random helpers
    // ------------------------------------------------------------------------
    integer seed = 32'h1234ABCD;
    integer r, i;
    reg signed [15:0] ra, rb;

    function signed [15:0] rand_val(input integer dummy);
        integer pick;
        begin
            pick = $random(seed) & 15;
            case (pick)
                0: rand_val = 16'sd0;
                1: rand_val = -16'sd32768;
                2: rand_val = 16'sd32767;
                3: rand_val = -16'sd1;
                4: rand_val = 16'sd1;
                default: rand_val = $random(seed);
            endcase
        end
    endfunction

    // ------------------------------------------------------------------------
    // Test sequence
    // ------------------------------------------------------------------------
    initial begin
        $timeformat(-9, 0, " ns", 10);
        #100 rst = 1'b0;
        repeat (5) @(posedge clk);

        $display("--- Part 1: examiner sequence (accumulate, then clear, then repeat) ---");
        run_cmd(CMD_MAC, 16'sd5, 16'sd2);
        run_cmd(CMD_MAC, 16'sd5, 16'sd2);
        run_cmd(CMD_MAC, 16'sd5, -16'sd2);
        run_cmd(CMD_CLEAR, 16'sd0, 16'sd0);
        run_cmd(CMD_MAC, 16'sd5, 16'sd2);
        run_cmd(CMD_MAC, 16'sd5, 16'sd2);
        run_cmd(CMD_MAC, 16'sd5, -16'sd2);

        $display("--- Part 2: MUL leaves the accumulator alone, READ changes nothing ---");
        run_cmd(CMD_MUL, -16'sd5, 16'sd10);
        run_cmd(CMD_READ, 16'sd0, 16'sd0);
        run_cmd(CMD_MUL, 16'sd100, -16'sd200);
        run_cmd(CMD_READ, 16'sd0, 16'sd0);

        $display("--- Part 3: corner cases and a dot product ---");
        run_cmd(CMD_CLEAR, 16'sd0, 16'sd0);
        run_cmd(CMD_MAC, -16'sd32768, -16'sd32768);
        run_cmd(CMD_CLEAR, 16'sd0, 16'sd0);
        run_cmd(CMD_MAC, 16'sd32767, 16'sd32767);
        run_cmd(CMD_MAC, -16'sd32768, 16'sd32767);
        run_cmd(CMD_CLEAR, 16'sd0, 16'sd0);
        // dot product [3,-2,5] . [4,7,-1] = -7
        run_cmd(CMD_MAC, 16'sd3, 16'sd4);
        run_cmd(CMD_MAC, -16'sd2, 16'sd7);
        run_cmd(CMD_MAC, 16'sd5, -16'sd1);

        $display("--- Part 4: a packet arriving while busy is ignored ---");
        begin : busy_test
            integer acc_before;
            @(posedge clk);
            pkt_cmd <= CMD_MAC; pkt_a <= 16'sd11; pkt_b <= 16'sd3; pkt_valid <= 1'b1;
            ref_prod = 11 * 3;  ref_acc = ref_acc + 33;  n_mac = n_mac + 1;
            @(posedge clk);
            pkt_valid <= 1'b0;
            repeat (2) @(posedge clk);
            pkt_cmd <= CMD_MAC; pkt_a <= 16'sd99; pkt_b <= 16'sd99; pkt_valid <= 1'b1;  // should be ignored
            @(posedge clk);
            pkt_valid <= 1'b0;
            @(posedge reply_start);
            #1;
            if (mult_product === ref_prod && acc_out === ref_acc) begin
                pass = pass + 1;
                $display("   busy packet ignored -> Product=%0d  Accumulator=%0d   PASS", mult_product, acc_out);
            end else begin
                fail = fail + 1;
                $display("   FAIL: busy packet changed the result (P=%0d ACC=%0d)", mult_product, acc_out);
            end
            repeat (5) @(posedge clk);
        end

        $display("--- Part 5: 2000 random commands vs reference model ---");
        verbose = 1'b0;
        run_cmd(CMD_CLEAR, 16'sd0, 16'sd0);
        for (i = 0; i < 2000; i = i + 1) begin
            r  = $random(seed) & 31;
            ra = rand_val(0);
            rb = rand_val(0);
            if (r < 19)       run_cmd(CMD_MAC,   ra, rb);
            else if (r < 24)  run_cmd(CMD_MUL,   ra, rb);
            else if (r < 28)  run_cmd(CMD_READ,  ra, rb);
            else              run_cmd(CMD_CLEAR, ra, rb);
        end

        // ---- final structural checks
        if (cnt_macen === MULT_LATENCY * (n_mac + n_mul)) pass = pass + 1;
        else begin fail = fail + 1;
            $display("FAIL: mac_en high %0d cycles, expected %0d", cnt_macen, MULT_LATENCY * (n_mac + n_mul)); end
        if (cnt_accpulse === n_mac) pass = pass + 1;
        else begin fail = fail + 1;
            $display("FAIL: accum_en pulses = %0d, expected %0d", cnt_accpulse, n_mac); end
        if (cnt_clrpulse === n_clear) pass = pass + 1;
        else begin fail = fail + 1;
            $display("FAIL: clr_acc pulses = %0d, expected %0d", cnt_clrpulse, n_clear); end

        $display("==============================================");
        $display(" MAC_CTRL TEST RESULT: %0d checks passed, %0d failed", pass, fail);
        $display("   (MAC cmds: %0d, MUL: %0d, CLEAR: %0d | mac_en cycles: %0d, accum pulses: %0d)",
                 n_mac, n_mul, n_clear, cnt_macen, cnt_accpulse);
        if (fail == 0) $display(" STATUS: ALL TESTS PASSED");
        else           $display(" STATUS: TEST FAILED");
        $display("==============================================");
        $finish;
    end

endmodule
