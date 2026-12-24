// ============================================================================
// Testbench: tb_mac_stress
// Description: Heavy verification of the MAC core, streaming ONE new operand
//              pair EVERY clock (mac_en held high), exactly how the pipeline is
//              meant to run. Product (3-cycle latency) and accumulator are both
//              checked every clock against a software reference.
//   Phase A: every 16-bit A value x SPECIAL_COUNT special B values (65,536 each)
//   Phase B: every 16-bit B value x SPECIAL_COUNT special A values (65,536 each)
//   Phase C: random pairs                                 (RANDOM_PAIRS)
//   Phase D: accumulator overflow: 600 x (-32768 x -32768), past the 40-bit limit
// ============================================================================
`timescale 1ns / 1ps

module tb_mac_stress;

    localparam RANDOM_PAIRS  = 200000;   // raise for a longer run
    localparam SPECIAL_COUNT = 6;        // 1..16 special operand values per phase

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg  rst = 1'b1, mac_en = 1'b0, accum_en = 1'b0, clr_acc = 1'b0;
    reg  signed [15:0] a = 16'sd0, b = 16'sd0;
    wire signed [31:0] mult_product;
    wire signed [39:0] acc_out;

    pipelined_mac_16bit_sys dut (
        .clk(clk), .rst(rst), .mac_en(mac_en), .accum_en(accum_en), .clr_acc(clr_acc),
        .a(a), .b(b), .mult_product(mult_product), .acc_out(acc_out)
    );

    reg signed [31:0] expq [0:3];
    reg signed [39:0] ref_acc;
    integer n;
    integer pass = 0, fail = 0, shown = 0;
    integer seed = 32'h0BADF00D;
    integer total_pairs = 0;

    reg signed [15:0] special [0:15];

    // One clock of streaming: check, then apply the next operand pair
    task step(input signed [15:0] pa, input signed [15:0] pb);
        reg signed [31:0] p;
        begin
            @(negedge clk);
            clr_acc = 1'b0;
            if (n >= 3) begin                                   // product from 3 clocks ago
                if (mult_product === expq[(n - 3) % 4]) pass = pass + 1;
                else begin
                    fail = fail + 1;
                    if (shown < 10) begin shown = shown + 1;
                        $display("FAIL product: got %0d expected %0d", mult_product, expq[(n-3)%4]); end
                end
            end
            if (n >= 4) begin                                   // accumulator after previous add
                if (acc_out === ref_acc) pass = pass + 1;
                else begin
                    fail = fail + 1;
                    if (shown < 10) begin shown = shown + 1;
                        $display("FAIL accumulator: got %0d expected %0d", acc_out, ref_acc); end
                end
            end
            accum_en = (n >= 3);                                // valid-aligned accumulate
            if (n >= 3) ref_acc = ref_acc + expq[(n - 3) % 4];
            a = pa;  b = pb;
            p = pa * pb;
            expq[n % 4] = p;
            n = n + 1;
            total_pairs = total_pairs + 1;
        end
    endtask

    task start_phase;
        begin
            @(negedge clk);
            accum_en = 1'b0;  clr_acc = 1'b1;  ref_acc = 40'sd0;  n = 0;
        end
    endtask

    task drain;                                                 // push the last products through
        integer d;
        begin
            for (d = 0; d < 6; d = d + 1) step(16'sd0, 16'sd0);
        end
    endtask

    integer i, j;
    reg signed [15:0] va;

    initial begin
        special[0]  = -16'sd32768; special[1]  = 16'sd32767;   special[2]  = -16'sd1;
        special[3]  = 16'sd1;      special[4]  = 16'sh5555;    special[5]  = 16'shAAAA;
        special[6]  = 16'sd0;      special[7]  = 16'sd3;       special[8]  = -16'sd3;
        special[9]  = 16'sd255;    special[10] = -16'sd256;    special[11] = 16'sd4096;
        special[12] = -16'sd4096;  special[13] = 16'sd12345;   special[14] = -16'sd12345;
        special[15] = 16'sh7FFE;

        #100 rst = 1'b0;
        repeat (3) @(posedge clk);
        mac_en = 1'b1;                                          // stays HIGH: pipeline streams

        // Warm-up with non-zero operands (not checked). In simulation, the Booth
        // encoders use 'always @(*)' and keep X outputs until an input changes,
        // so an all-zero start would show X. Real hardware has no such X state.
        n = 0;  ref_acc = 40'sd0;
        for (i = 0; i < 8; i = i + 1) step(16'sd1234 + i, -16'sd777 - i);

        $display("Phase A: every A value x %0d special B values ...", SPECIAL_COUNT);
        for (j = 0; j < SPECIAL_COUNT; j = j + 1) begin
            start_phase;
            for (i = -32768; i < 32768; i = i + 1) step(i[15:0], special[j]);
            drain;
        end

        $display("Phase B: every B value x %0d special A values ...", SPECIAL_COUNT);
        for (j = 0; j < SPECIAL_COUNT; j = j + 1) begin
            start_phase;
            for (i = -32768; i < 32768; i = i + 1) step(special[j], i[15:0]);
            drain;
        end

        $display("Phase C: %0d random pairs ...", RANDOM_PAIRS);
        start_phase;
        for (i = 0; i < RANDOM_PAIRS; i = i + 1) step($random(seed), $random(seed));
        drain;

        $display("Phase D: 600 x (-32768 x -32768), passes the 40-bit accumulator limit ...");
        start_phase;
        for (i = 0; i < 600; i = i + 1) step(-16'sd32768, -16'sd32768);
        drain;
        $display("   accumulator after 600 additions of 2^30 = %0d (40-bit wrap)", acc_out);

        $display("==============================================");
        $display(" MAC STRESS RESULT: %0d checks passed, %0d failed", pass, fail);
        $display("   operand pairs streamed: %0d (one per clock)", total_pairs);
        if (fail == 0) $display(" STATUS: ALL TESTS PASSED");
        else           $display(" STATUS: TEST FAILED");
        $display("==============================================");
        $finish;
    end

endmodule
