// ============================================================================
// Testbench: tb_pkt_rx
// Description: Self-checking test of the packet assembler.
//   Bytes are injected directly (no UART), so the test runs fast.
//   Cases: normal packets for all 4 commands, signed corner values, garbage
//   before a header, 0xAA inside the data, back-to-back packets, a slow packet
//   (long gap but under the timeout), an unknown command, and a timeout.
// ============================================================================
`timescale 1ns / 1ps

module tb_pkt_rx;

    localparam TIMEOUT_CLKS = 2000;           // short, to keep simulation quick
    localparam CLK_PERIOD   = 10;

    reg         clk = 1'b0;
    reg         rst = 1'b1;
    reg  [7:0]  rx_data  = 8'd0;
    reg         rx_valid = 1'b0;
    wire        pkt_valid;
    wire [7:0]  pkt_cmd;
    wire [15:0] pkt_a, pkt_b;
    wire        err_cmd, err_timeout;

    pkt_rx #(.TIMEOUT_CLKS(TIMEOUT_CLKS)) dut (
        .clk(clk), .rst(rst), .rx_data(rx_data), .rx_valid(rx_valid),
        .pkt_valid(pkt_valid), .pkt_cmd(pkt_cmd), .pkt_a(pkt_a), .pkt_b(pkt_b),
        .err_cmd(err_cmd), .err_timeout(err_timeout)
    );

    always #(CLK_PERIOD / 2) clk = ~clk;

    // ------------------------------------------------------------------------
    // Scoreboard: expected packets are queued, the monitor checks each one
    // ------------------------------------------------------------------------
    reg [7:0]  exp_cmd [0:31];
    reg [15:0] exp_a   [0:31];
    reg [15:0] exp_b   [0:31];
    integer n_exp = 0;
    integer n_got = 0;
    integer n_err_cmd = 0;
    integer n_err_to  = 0;
    integer pass = 0;
    integer fail = 0;

    always @(posedge clk) begin
        if (err_cmd)     n_err_cmd = n_err_cmd + 1;
        if (err_timeout) n_err_to  = n_err_to + 1;

        if (pkt_valid) begin
            if (n_got < n_exp &&
                pkt_cmd === exp_cmd[n_got] &&
                pkt_a   === exp_a[n_got]   &&
                pkt_b   === exp_b[n_got]) begin
                pass = pass + 1;
                $display("[%0t] PASS: packet %0d cmd=%02h A=%0d B=%0d",
                         $time, n_got, pkt_cmd, $signed(pkt_a), $signed(pkt_b));
            end else begin
                fail = fail + 1;
                $display("[%0t] FAIL: packet %0d got cmd=%02h A=%04h B=%04h", $time,
                         n_got, pkt_cmd, pkt_a, pkt_b);
            end
            n_got = n_got + 1;
        end
    end

    // ------------------------------------------------------------------------
    // Byte injection helpers
    // ------------------------------------------------------------------------
    task push_byte(input [7:0] b);
        begin
            @(posedge clk);
            rx_data  <= b;
            rx_valid <= 1'b1;
            @(posedge clk);
            rx_valid <= 1'b0;
            repeat (5) @(posedge clk);        // short gap between bytes
        end
    endtask

    task wait_clks(input integer n);
        begin
            repeat (n) @(posedge clk);
        end
    endtask

    task expect_packet(input [7:0] c, input [15:0] a, input [15:0] b);
        begin
            exp_cmd[n_exp] = c;  exp_a[n_exp] = a;  exp_b[n_exp] = b;
            n_exp = n_exp + 1;
        end
    endtask

    task send_packet(input [7:0] c, input [15:0] a, input [15:0] b);
        begin
            expect_packet(c, a, b);
            push_byte(8'hAA);
            push_byte(c);
            push_byte(a[15:8]);  push_byte(a[7:0]);
            push_byte(b[15:8]);  push_byte(b[7:0]);
        end
    endtask

    // ------------------------------------------------------------------------
    // Test sequence
    // ------------------------------------------------------------------------
    initial begin
        $timeformat(-9, 0, " ns", 10);
        #100 rst = 1'b0;
        wait_clks(20);

        // 1. Normal MAC: 1200 x (-35)   (bytes 04 B0 / FF DD)
        send_packet(8'h01, 16'd1200, -16'sd35);
        wait_clks(50);

        // 2. CLEAR and 4. READ (A and B are sent but ignored later)
        send_packet(8'h02, 16'd0, 16'd0);
        wait_clks(50);

        // 3. MUL with signed corner values: 32767 and -32768
        send_packet(8'h03, 16'h7FFF, 16'h8000);
        wait_clks(50);

        send_packet(8'h04, 16'd0, 16'd0);
        wait_clks(50);

        // 5. Garbage bytes before the header are ignored
        push_byte(8'h12); push_byte(8'h34); push_byte(8'h55);
        send_packet(8'h01, 16'd10, 16'd20);
        wait_clks(50);

        // 6. Header value (0xAA) appearing inside the data must not confuse it
        send_packet(8'h01, 16'hAAAA, 16'hAAAA);
        wait_clks(50);

        // 7. Two packets back-to-back, no gap
        send_packet(8'h01, 16'd1, 16'd2);
        send_packet(8'h01, -16'sd3, 16'd4);
        wait_clks(50);

        // 8. Slow packet: 1500-clock pause inside the packet (below the timeout)
        expect_packet(8'h01, 16'd100, -16'sd100);
        push_byte(8'hAA); push_byte(8'h01);
        push_byte(8'h00); push_byte(8'h64);
        wait_clks(1500);
        push_byte(8'hFF); push_byte(8'h9C);
        wait_clks(50);

        // 9. Unknown command (0x77): dropped, err_cmd pulses, next packet works
        push_byte(8'hAA); push_byte(8'h77);
        push_byte(8'h00); push_byte(8'h01); push_byte(8'h00); push_byte(8'h02);
        wait_clks(50);
        send_packet(8'h03, 16'd7, 16'd8);
        wait_clks(50);

        // 10. Timeout: packet stops after 3 bytes, assembler abandons it,
        //     the next full packet is not corrupted by the leftover bytes
        push_byte(8'hAA); push_byte(8'h01); push_byte(8'h12);
        wait_clks(TIMEOUT_CLKS + 200);
        send_packet(8'h01, 16'd5, 16'd6);
        wait_clks(100);

        // ---- final checks
        if (n_got === n_exp) pass = pass + 1;
        else begin fail = fail + 1;
            $display("FAIL: %0d packets received, expected %0d", n_got, n_exp); end
        if (n_err_cmd === 1) pass = pass + 1;
        else begin fail = fail + 1;
            $display("FAIL: err_cmd pulses = %0d, expected 1", n_err_cmd); end
        if (n_err_to === 1) pass = pass + 1;
        else begin fail = fail + 1;
            $display("FAIL: err_timeout pulses = %0d, expected 1", n_err_to); end

        $display("==============================================");
        $display(" PKT_RX TEST RESULT: %0d checks passed, %0d failed", pass, fail);
        if (fail == 0 && pass == n_exp + 3)
            $display(" STATUS: ALL TESTS PASSED");
        else
            $display(" STATUS: TEST FAILED");
        $display("==============================================");
        $finish;
    end

endmodule
