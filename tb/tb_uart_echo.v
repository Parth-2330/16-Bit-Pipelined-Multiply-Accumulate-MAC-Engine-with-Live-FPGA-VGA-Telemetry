// ============================================================================
// Testbench: tb_uart_echo
// Description: Loopback test of uart_rx + uart_tx (inside uart_echo).
//   The testbench plays the PC:
//     Part A: sends 6 bytes with gaps between them
//     Part B: sends 8 bytes back-to-back (no gap), like a PC streaming data
//   An independent monitor watches the echoed bytes on the tx wire and
//   checks them against what was sent, in order.
// ============================================================================
`timescale 1ns / 1ps

module tb_uart_echo;

    localparam CLKS_PER_BIT = 868;
    localparam USE_HOLD     = 1;                          // try 0 to see byte loss
    localparam CLK_PERIOD   = 10;
    localparam BIT_PERIOD   = CLKS_PER_BIT * CLK_PERIOD;  // 8680 ns
    localparam NUM_A        = 6;
    localparam NUM_B        = 8;
    localparam NUM_TOTAL    = NUM_A + NUM_B;
    localparam EXPECTED     = 2 * NUM_TOTAL;              // data + stop check per byte

    reg  clk = 1'b0;
    reg  rst = 1'b1;
    reg  rx  = 1'b1;                                      // PC -> FPGA line
    wire tx;                                              // FPGA -> PC line

    uart_echo #(.CLKS_PER_BIT(CLKS_PER_BIT), .USE_HOLD(USE_HOLD)) dut (
        .clk(clk), .rst(rst), .rx(rx), .tx(tx)
    );

    always #(CLK_PERIOD / 2) clk = ~clk;

    reg [7:0] test_bytes [0:NUM_TOTAL-1];
    integer   pass = 0;
    integer   fail = 0;

    // ------------------------------------------------------------------------
    // PC model: send one byte on rx (8N1)
    // ------------------------------------------------------------------------
    task send_byte(input [7:0] data);
        integer n;
        begin
            rx = 1'b0;  #(BIT_PERIOD);
            for (n = 0; n < 8; n = n + 1) begin
                rx = data[n];  #(BIT_PERIOD);
            end
            rx = 1'b1;  #(BIT_PERIOD);
        end
    endtask

    // ------------------------------------------------------------------------
    // Independent monitor: rebuilds each echoed byte from the tx wire
    // ------------------------------------------------------------------------
    integer   i;
    integer   idx = 0;
    reg [7:0] captured;

    always @(negedge tx) begin
        #(BIT_PERIOD / 2);                                // middle of start bit
        for (i = 0; i < 8; i = i + 1) begin
            #(BIT_PERIOD);
            captured[i] = tx;
        end

        if (idx < NUM_TOTAL && captured === test_bytes[idx]) begin
            pass = pass + 1;
            $display("[%0t] PASS: echo %0d = 0x%h", $time, idx, captured);
        end else begin
            fail = fail + 1;
            $display("[%0t] FAIL: echo %0d got 0x%h, expected 0x%h", $time, idx,
                     captured, (idx < NUM_TOTAL) ? test_bytes[idx] : 8'hxx);
        end

        #(BIT_PERIOD);                                    // middle of stop bit
        if (tx === 1'b1) pass = pass + 1;
        else begin
            fail = fail + 1;
            $display("[%0t] FAIL: echo %0d stop bit not HIGH", $time, idx);
        end
        idx = idx + 1;
    end

    // ------------------------------------------------------------------------
    // Stimulus
    // ------------------------------------------------------------------------
    integer k;
    initial begin
        $timeformat(-9, 0, " ns", 10);

        // Part A (with gaps)
        test_bytes[0]  = 8'h55;  test_bytes[1]  = 8'hAA;  test_bytes[2] = 8'h00;
        test_bytes[3]  = 8'hFF;  test_bytes[4]  = 8'hA3;  test_bytes[5] = 8'h7E;
        // Part B (back-to-back)
        test_bytes[6]  = 8'h01;  test_bytes[7]  = 8'h80;  test_bytes[8] = 8'h5A;
        test_bytes[9]  = 8'hC3;  test_bytes[10] = 8'h3C;  test_bytes[11] = 8'hFE;
        test_bytes[12] = 8'h7F;  test_bytes[13] = 8'h99;

        #100 rst = 1'b0;
        #1000;

        $display("--- Part A: bytes with gaps ---");
        for (k = 0; k < NUM_A; k = k + 1) begin
            send_byte(test_bytes[k]);
            #(BIT_PERIOD * 3);
        end

        #(BIT_PERIOD * 12);                               // let echoes finish

        $display("--- Part B: bytes back-to-back ---");
        for (k = NUM_A; k < NUM_TOTAL; k = k + 1)
            send_byte(test_bytes[k]);

        #(BIT_PERIOD * 25);                               // let last echoes finish

        if (idx != NUM_TOTAL) begin
            fail = fail + 1;
            $display("FAIL: %0d bytes echoed, expected %0d", idx, NUM_TOTAL);
        end

        $display("==============================================");
        $display(" UART ECHO TEST RESULT: %0d checks passed, %0d failed", pass, fail);
        if (fail == 0 && pass == EXPECTED)
            $display(" STATUS: ALL TESTS PASSED");
        else
            $display(" STATUS: TEST FAILED (expected %0d passing checks)", EXPECTED);
        $display("==============================================");
        $finish;
    end

endmodule
