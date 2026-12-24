// ============================================================================
// Testbench: tb_uart_rx
// Description: Self-checking testbench for uart_rx.
//              Acts like the PC: sends bytes serially, then checks that the
//              receiver outputs exactly the same bytes. Prints PASS/FAIL.
// ============================================================================
`timescale 1ns / 1ps

module tb_uart_rx;

    localparam CLKS_PER_BIT = 868;
    localparam CLK_PERIOD   = 10;                         // 100 MHz -> 10 ns
    localparam BIT_PERIOD   = CLKS_PER_BIT * CLK_PERIOD;  // 8680 ns per bit
    localparam NUM_BYTES    = 6;

    reg        clk = 1'b0;
    reg        rst = 1'b1;
    reg        rx  = 1'b1;          // UART line idles HIGH
    wire [7:0] rx_data;
    wire       rx_valid;

    // Device Under Test
    uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) dut (
        .clk      (clk),
        .rst      (rst),
        .rx       (rx),
        .rx_data  (rx_data),
        .rx_valid (rx_valid)
    );

    // 100 MHz clock
    always #(CLK_PERIOD / 2) clk = ~clk;

    // ------------------------------------------------------------------------
    // Task: behave like the PC and transmit one byte in 8N1 format
    // ------------------------------------------------------------------------
    task send_byte(input [7:0] data);
        integer i;
        begin
            rx = 1'b0;                      // Start bit
            #(BIT_PERIOD);
            for (i = 0; i < 8; i = i + 1) begin
                rx = data[i];               // Data bits, LSB first
                #(BIT_PERIOD);
            end
            rx = 1'b1;                      // Stop bit
            #(BIT_PERIOD);
        end
    endtask

    // ------------------------------------------------------------------------
    // Test vectors: chosen to cover alternating bits, all 0s, all 1s, etc.
    // ------------------------------------------------------------------------
    reg [7:0] expected [0:NUM_BYTES-1];
    initial begin
        expected[0] = 8'h55;   // 0101_0101 : alternating bits
        expected[1] = 8'hAA;   // 1010_1010 : alternating, opposite phase
        expected[2] = 8'h00;   // all zeros
        expected[3] = 8'hFF;   // all ones
        expected[4] = 8'hA3;   // random-looking value
        expected[5] = 8'h7E;   // another pattern
    end

    // ------------------------------------------------------------------------
    // Automatic checker: compares every received byte with the expected one
    // ------------------------------------------------------------------------
    integer idx  = 0;
    integer pass = 0;
    integer fail = 0;

    always @(posedge clk) begin
        if (rx_valid) begin
            if (rx_data == expected[idx]) begin
                pass = pass + 1;
                $display("[%0t] PASS: byte %0d received 0x%h", $time, idx, rx_data);
            end else begin
                fail = fail + 1;
                $display("[%0t] FAIL: byte %0d expected 0x%h, got 0x%h",
                         $time, idx, expected[idx], rx_data);
            end
            idx = idx + 1;
        end
    end

    // ------------------------------------------------------------------------
    // Stimulus
    // ------------------------------------------------------------------------
    integer k;
    initial begin
        $timeformat(-9, 0, " ns", 10);      // Print %t values in nanoseconds
        #100  rst = 1'b0;                   // Release reset
        #1000;                              // Idle time on the line

        for (k = 0; k < NUM_BYTES; k = k + 1)
            send_byte(expected[k]);

        #(BIT_PERIOD * 2);                  // Let the last byte finish

        $display("==============================================");
        $display(" UART RX TEST RESULT: %0d PASSED, %0d FAILED", pass, fail);
        if (pass == NUM_BYTES && fail == 0)
            $display(" STATUS: ALL TESTS PASSED");
        else
            $display(" STATUS: TEST FAILED");
        $display("==============================================");
        $finish;
    end

endmodule