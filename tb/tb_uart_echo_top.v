// ============================================================================
// Testbench: tb_uart_echo_top
// Description: Sends bytes to uart_echo_top like the PC would, checks that the
//              same bytes come back and that the LEDs show the last byte and
//              toggle once per byte.
// ============================================================================
`timescale 1ns / 1ps

module tb_uart_echo_top;

    localparam CLKS_PER_BIT = 868;
    localparam CLK_PERIOD   = 10;
    localparam BIT_PERIOD   = CLKS_PER_BIT * CLK_PERIOD;
    localparam NUM          = 8;

    reg  CLK100MHZ = 1'b0, CPU_RESETN = 1'b0, UART_TXD_IN = 1'b1;
    wire UART_RXD_OUT;
    wire [15:0] LED;

    uart_echo_top #(.CLKS_PER_BIT(CLKS_PER_BIT)) dut (
        .CLK100MHZ(CLK100MHZ), .CPU_RESETN(CPU_RESETN),
        .UART_TXD_IN(UART_TXD_IN), .UART_RXD_OUT(UART_RXD_OUT), .LED(LED)
    );

    always #(CLK_PERIOD / 2) CLK100MHZ = ~CLK100MHZ;

    task send_byte(input [7:0] data);
        integer n;
        begin
            UART_TXD_IN = 1'b0;  #(BIT_PERIOD);
            for (n = 0; n < 8; n = n + 1) begin UART_TXD_IN = data[n];  #(BIT_PERIOD); end
            UART_TXD_IN = 1'b1;  #(BIT_PERIOD);
        end
    endtask

    reg [7:0] test_bytes [0:NUM-1];
    reg [7:0] got [0:NUM-1];
    integer   n_got = 0, mi;
    reg [7:0] mcap;
    integer   pass = 0, fail = 0;

    always @(negedge UART_RXD_OUT) begin
        #(BIT_PERIOD / 2);
        for (mi = 0; mi < 8; mi = mi + 1) begin #(BIT_PERIOD); mcap[mi] = UART_RXD_OUT; end
        #(BIT_PERIOD);
        if (n_got < NUM) got[n_got] = mcap;
        n_got = n_got + 1;
    end

    integer k;
    reg prev_toggle;
    initial begin
        $timeformat(-9, 0, " ns", 10);
        test_bytes[0] = 8'h41;  test_bytes[1] = 8'h48;  test_bytes[2] = 8'h65;  test_bytes[3] = 8'h6C;
        test_bytes[4] = 8'h6C;  test_bytes[5] = 8'h6F;  test_bytes[6] = 8'h00;  test_bytes[7] = 8'hFF;

        #200 CPU_RESETN = 1'b1;
        #2000;

        for (k = 0; k < NUM; k = k + 1) begin
            prev_toggle = LED[14];
            send_byte(test_bytes[k]);                       // back-to-back, no gap
            #(BIT_PERIOD * 0);                              // (echo overlaps the next byte)
            if (LED[7:0] === test_bytes[k] && LED[14] !== prev_toggle) pass = pass + 1;
            else begin fail = fail + 1;
                $display("FAIL: LEDs %b toggle=%b after byte %02h", LED[7:0], LED[14], test_bytes[k]); end
        end

        #(BIT_PERIOD * 25);

        for (k = 0; k < NUM; k = k + 1)
            if (got[k] === test_bytes[k]) pass = pass + 1;
            else begin fail = fail + 1; $display("FAIL: echo %0d got %02h expected %02h", k, got[k], test_bytes[k]); end

        if (n_got === NUM) pass = pass + 1;
        else begin fail = fail + 1; $display("FAIL: %0d bytes echoed, expected %0d", n_got, NUM); end

        $display("==============================================");
        $display(" ECHO TOP TEST RESULT: %0d checks passed, %0d failed", pass, fail);
        if (fail == 0) $display(" STATUS: ALL TESTS PASSED");
        else           $display(" STATUS: TEST FAILED");
        $display("==============================================");
        $finish;
    end

endmodule
