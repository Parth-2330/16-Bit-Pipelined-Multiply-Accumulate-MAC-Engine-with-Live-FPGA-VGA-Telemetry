// ============================================================================
// Testbench: tb_uart_tx
// Description: Self-checking testbench for uart_tx.
//   - A stimulus block asks the transmitter to send bytes.
//   - An INDEPENDENT monitor watches the tx wire like a PC would (it samples
//     in the middle of each bit) and rebuilds each byte.
//   - Checks: idle level, tx_busy behaviour, start bit, data bits, stop bit,
//     and total frame length (10 bit periods).
// ============================================================================
`timescale 1ns / 1ps

module tb_uart_tx;

    localparam CLKS_PER_BIT = 868;
    localparam CLK_PERIOD   = 10;                         // 100 MHz
    localparam BIT_PERIOD   = CLKS_PER_BIT * CLK_PERIOD;  // 8680 ns
    localparam NUM_BYTES    = 6;
    localparam EXPECTED     = 6 * NUM_BYTES + 1;          // checks that must pass

    reg        clk      = 1'b0;
    reg        rst      = 1'b1;
    reg        tx_start = 1'b0;
    reg  [7:0] tx_data  = 8'd0;
    wire       tx;
    wire       tx_busy;
    wire       tx_done;

    // Device Under Test
    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) dut (
        .clk      (clk),
        .rst      (rst),
        .tx_start (tx_start),
        .tx_data  (tx_data),
        .tx       (tx),
        .tx_busy  (tx_busy),
        .tx_done  (tx_done)
    );

    always #(CLK_PERIOD / 2) clk = ~clk;

    integer pass = 0;
    integer fail = 0;

    reg [7:0] test_bytes [0:NUM_BYTES-1];

    // ------------------------------------------------------------------------
    // Independent monitor: behaves like a PC receiving from the FPGA
    // ------------------------------------------------------------------------
    integer   i;
    integer   idx    = 0;
    integer   t_fall = 0;
    reg [7:0] captured;

    always @(negedge tx) begin
        t_fall = $time;                       // Start bit begins
        #(BIT_PERIOD / 2);                    // Middle of the start bit
        if (tx === 1'b0) pass = pass + 1;
        else begin
            fail = fail + 1;
            $display("[%0t] FAIL: byte %0d start bit is not LOW", $time, idx);
        end

        for (i = 0; i < 8; i = i + 1) begin
            #(BIT_PERIOD);                    // Middle of each data bit
            captured[i] = tx;                 // LSB first
        end

        if (captured === test_bytes[idx]) begin
            pass = pass + 1;
            $display("[%0t] PASS: byte %0d on the wire = 0x%h", $time, idx, captured);
        end else begin
            fail = fail + 1;
            $display("[%0t] FAIL: byte %0d expected 0x%h, saw 0x%h",
                     $time, idx, test_bytes[idx], captured);
        end

        #(BIT_PERIOD);                        // Middle of the stop bit
        if (tx === 1'b1) pass = pass + 1;
        else begin
            fail = fail + 1;
            $display("[%0t] FAIL: byte %0d stop bit is not HIGH", $time, idx);
        end

        idx = idx + 1;
    end

    // ------------------------------------------------------------------------
    // Frame length check: start of start bit -> tx_done must be 10 bit periods
    // (small tolerance for the registered output)
    // ------------------------------------------------------------------------
    integer frame_ns;

    always @(posedge tx_done) begin
        frame_ns = $time - t_fall;
        if (frame_ns >= 10 * BIT_PERIOD - 2 * CLK_PERIOD &&
            frame_ns <= 10 * BIT_PERIOD + 2 * CLK_PERIOD) begin
            pass = pass + 1;
        end else begin
            fail = fail + 1;
            $display("[%0t] FAIL: frame took %0d ns, expected about %0d ns",
                     $time, frame_ns, 10 * BIT_PERIOD);
        end
    end

    // ------------------------------------------------------------------------
    // Stimulus: send one byte and check the tx_busy handshake
    // ------------------------------------------------------------------------
    task send_byte(input [7:0] data);
        begin
            @(posedge clk);
            tx_data  <= data;
            tx_start <= 1'b1;                 // 1-cycle start pulse
            @(posedge clk);
            tx_start <= 1'b0;
            @(posedge clk);                   // Give busy time to rise
            if (tx_busy === 1'b1) pass = pass + 1;
            else begin
                fail = fail + 1;
                $display("[%0t] FAIL: tx_busy did not go HIGH", $time);
            end

            @(posedge tx_done);               // Wait until the byte is finished
            #1;
            if (tx_busy === 1'b0) pass = pass + 1;
            else begin
                fail = fail + 1;
                $display("[%0t] FAIL: tx_busy did not go LOW after tx_done", $time);
            end

            #(BIT_PERIOD);                    // Idle gap between bytes
        end
    endtask

    integer k;
    initial begin
        $timeformat(-9, 0, " ns", 10);

        test_bytes[0] = 8'h55;   // alternating bits
        test_bytes[1] = 8'hAA;   // alternating, opposite phase
        test_bytes[2] = 8'h00;   // all zeros
        test_bytes[3] = 8'hFF;   // all ones
        test_bytes[4] = 8'hA3;   // random-looking
        test_bytes[5] = 8'h7E;   // another pattern

        #100 rst = 1'b0;
        #200;

        // Line must idle HIGH
        if (tx === 1'b1) pass = pass + 1;
        else begin
            fail = fail + 1;
            $display("[%0t] FAIL: tx is not HIGH while idle", $time);
        end

        for (k = 0; k < NUM_BYTES; k = k + 1)
            send_byte(test_bytes[k]);

        #(BIT_PERIOD * 2);

        $display("==============================================");
        $display(" UART TX TEST RESULT: %0d checks passed, %0d failed", pass, fail);
        if (fail == 0 && pass == EXPECTED)
            $display(" STATUS: ALL TESTS PASSED");
        else
            $display(" STATUS: TEST FAILED (expected %0d passing checks)", EXPECTED);
        $display("==============================================");
        $finish;
    end

endmodule
