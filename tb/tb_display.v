// ============================================================================
// Testbench: tb_display
// Description: Tests display_ctrl + seg7_driver together at the PIN level.
//   A monitor watches the real anode/segment wires, decodes which hex digit is
//   shown in each position (using its own table of classic active-high codes),
//   and compares the 8 digits and the LEDs with what should appear.
//   Covers: all 16 hex digits, negative values, the 32-bit boundary cases for
//   the overflow LEDs, MUL vs MAC display choice, CLEAR, READ, and a packet
//   that arrives while busy (must not change what is displayed).
// ============================================================================
`timescale 1ns / 1ps

module tb_display;

    localparam TICK_CYCLES = 16;                 // fast scan for simulation
    localparam CLK_PERIOD  = 10;

    reg         clk = 1'b0;
    reg         rst = 1'b1;
    reg         pkt_valid = 1'b0;
    reg  [7:0]  pkt_cmd   = 8'd0;
    reg         busy = 1'b0;
    reg         reply_start = 1'b0;
    reg  [31:0] product = 32'd0;
    reg  [39:0] acc     = 40'd0;

    wire [31:0] disp_value;
    wire        disp_ovf;
    wire [15:0] led;
    wire [6:0]  seg;
    wire        dp;
    wire [7:0]  an;

    display_ctrl u_ctrl (
        .clk(clk), .rst(rst), .pkt_valid(pkt_valid), .pkt_cmd(pkt_cmd), .busy(busy),
        .reply_start(reply_start), .product(product), .acc(acc),
        .disp_value(disp_value), .disp_ovf(disp_ovf), .led(led)
    );

    seg7_driver #(.TICK_CYCLES(TICK_CYCLES)) u_seg (
        .clk(clk), .rst(rst), .value(disp_value), .seg(seg), .dp(dp), .an(an)
    );

    always #(CLK_PERIOD / 2) clk = ~clk;

    localparam [7:0] CMD_MAC = 8'h01, CMD_CLEAR = 8'h02, CMD_MUL = 8'h03, CMD_READ = 8'h04;

    integer pass = 0, fail = 0;

    // ------------------------------------------------------------------------
    // Independent decoder: classic ACTIVE-HIGH codes {g,f,e,d,c,b,a}
    // ------------------------------------------------------------------------
    function [4:0] seg_to_nibble(input [6:0] s_low);   // returns 5'h10 if unknown
        reg [6:0] h;
        begin
            h = ~s_low;                                  // convert to active-high
            case (h)
                7'b0111111: seg_to_nibble = 5'h0;
                7'b0000110: seg_to_nibble = 5'h1;
                7'b1011011: seg_to_nibble = 5'h2;
                7'b1001111: seg_to_nibble = 5'h3;
                7'b1100110: seg_to_nibble = 5'h4;
                7'b1101101: seg_to_nibble = 5'h5;
                7'b1111101: seg_to_nibble = 5'h6;
                7'b0000111: seg_to_nibble = 5'h7;
                7'b1111111: seg_to_nibble = 5'h8;
                7'b1101111: seg_to_nibble = 5'h9;
                7'b1110111: seg_to_nibble = 5'hA;
                7'b1111100: seg_to_nibble = 5'hB;
                7'b0111001: seg_to_nibble = 5'hC;
                7'b1011110: seg_to_nibble = 5'hD;
                7'b1111001: seg_to_nibble = 5'hE;
                7'b1110001: seg_to_nibble = 5'hF;
                default:    seg_to_nibble = 5'h10;
            endcase
        end
    endfunction

    // ------------------------------------------------------------------------
    // Monitor: rebuild the 8 displayed digits from the pins
    // ------------------------------------------------------------------------
    reg [4:0] shown [0:7];
    integer   k, active_count, active_idx;
    integer   scan_errors = 0;
    reg       scan_check_en = 1'b0;      // enabled once the display is running

    always @(posedge clk) begin
        if (!rst && scan_check_en) begin
            active_count = 0;  active_idx = 0;
            for (k = 0; k < 8; k = k + 1)
                if (an[k] === 1'b0) begin active_count = active_count + 1; active_idx = k; end
            if (active_count != 1 || dp !== 1'b1) scan_errors = scan_errors + 1;
            else shown[active_idx] = seg_to_nibble(seg);
        end
    end

    function [31:0] shown_value(input integer dummy);
        integer d;
        begin
            shown_value = 32'd0;
            for (d = 0; d < 8; d = d + 1)
                shown_value[4*d +: 4] = shown[d][3:0];
        end
    endfunction

    function shown_valid(input integer dummy);
        integer d;
        begin
            shown_valid = 1'b1;
            for (d = 0; d < 8; d = d + 1)
                if (shown[d] > 5'hF) shown_valid = 1'b0;
        end
    endfunction

    // ------------------------------------------------------------------------
    // Run one command and check the pins
    // ------------------------------------------------------------------------
    task check_pins(input [31:0] exp_v, input exp_o, input [255:0] label_unused);
        begin
            if (shown_valid(0) && shown_value(0) === exp_v) pass = pass + 1;
            else begin
                fail = fail + 1;
                $display("[%0t] FAIL: display shows %08h, expected %08h", $time, shown_value(0), exp_v);
            end
            if (led === {16{exp_o}}) pass = pass + 1;
            else begin
                fail = fail + 1;
                $display("[%0t] FAIL: LEDs = %04h, expected %04h", $time, led, {16{exp_o}});
            end
        end
    endtask

    task show(input [7:0] cmd, input [31:0] p, input [39:0] a, input [31:0] exp_v, input exp_o);
        begin
            @(posedge clk);
            pkt_cmd <= cmd;  pkt_valid <= 1'b1;  busy <= 1'b0;
            @(posedge clk);
            pkt_valid <= 1'b0;  busy <= 1'b1;               // controller now busy
            repeat (5) @(posedge clk);
            product <= p;  acc <= a;  reply_start <= 1'b1;
            @(posedge clk);
            reply_start <= 1'b0;  busy <= 1'b0;
            repeat (400) @(posedge clk);                    // several full scans
            check_pins(exp_v, exp_o, 0);
            $display("[%0t] cmd %02h -> display %08h  LEDs %s", $time, cmd, shown_value(0),
                     (led === 16'hFFFF) ? "ALL ON " : "off");
        end
    endtask

    initial begin
        $timeformat(-9, 0, " ns", 10);
        #100 rst = 1'b0;
        repeat (400) @(posedge clk);
        scan_check_en = 1'b1;
        repeat (200) @(posedge clk);                       // at least one full scan of 8 digits
        check_pins(32'h0, 1'b0, 0);                         // after reset
        $display("after reset -> display %08h", shown_value(0));

        // All 16 hex digits and every digit position (MUL shows the product)
        show(CMD_MUL, 32'h01234567, 40'd0,  32'h01234567, 1'b0);
        show(CMD_MUL, 32'h89ABCDEF, 40'd0,  32'h89ABCDEF, 1'b0);
        show(CMD_MUL, -32'sd50,     40'd10, 32'hFFFFFFCE, 1'b0);   // -50, accumulator 10

        // MAC shows the accumulator (lower 32 bits)
        show(CMD_MAC, 32'd10,  40'd10,            32'h0000000A, 1'b0);
        show(CMD_MAC, 32'd0,  -40'sd10,           32'hFFFFFFF6, 1'b0);   // small negative fits
        // 32-bit boundary cases for the overflow LEDs
        show(CMD_MAC, 32'd0,   40'h00_7FFF_FFFF,  32'h7FFFFFFF, 1'b0);  // +2^31-1 fits
        show(CMD_MAC, 32'd0,   40'h00_8000_0000,  32'h80000000, 1'b1);  // +2^31 does NOT fit
        show(CMD_MAC, 32'd0,   40'hFF_8000_0000,  32'h80000000, 1'b0);  // -2^31 fits exactly
        show(CMD_MAC, 32'd0,   40'hFF_7FFF_FFFF,  32'h7FFFFFFF, 1'b1);  // -2^31-1 does NOT fit
        show(CMD_MAC, 32'd0,   40'h11_2233_4455,  32'h22334455, 1'b1);  // large value

        // MUL while the accumulator is large: shows the product, LEDs off
        show(CMD_MUL, 32'h40000000, 40'h11_2233_4455, 32'h40000000, 1'b0);
        // READ shows the (large) accumulator again
        show(CMD_READ, 32'h40000000, 40'h11_2233_4455, 32'h22334455, 1'b1);
        // CLEAR shows zero
        show(CMD_CLEAR, 32'h40000000, 40'd0,  32'h00000000, 1'b0);

        // A packet arriving while busy must not change the display choice
        begin : busy_case
            @(posedge clk);
            pkt_cmd <= CMD_MAC;  pkt_valid <= 1'b1;  busy <= 1'b0;
            @(posedge clk);
            pkt_valid <= 1'b0;  busy <= 1'b1;
            repeat (3) @(posedge clk);
            pkt_cmd <= CMD_MUL;  pkt_valid <= 1'b1;            // ignored: controller busy
            @(posedge clk);
            pkt_valid <= 1'b0;
            repeat (2) @(posedge clk);
            product <= 32'h12345678;  acc <= 40'h00_0000_00AB;  reply_start <= 1'b1;
            @(posedge clk);
            reply_start <= 1'b0;  busy <= 1'b0;
            repeat (400) @(posedge clk);
            check_pins(32'h000000AB, 1'b0, 0);
            $display("[%0t] busy-packet case -> display %08h (accumulator, as the MAC command)", $time, shown_value(0));
        end

        // The scan itself: exactly one anode low every clock, decimal point off
        if (scan_errors == 0) pass = pass + 1;
        else begin fail = fail + 1; $display("FAIL: %0d scan errors (anode count or dp)", scan_errors); end

        $display("==============================================");
        $display(" DISPLAY TEST RESULT: %0d checks passed, %0d failed", pass, fail);
        if (fail == 0) $display(" STATUS: ALL TESTS PASSED");
        else           $display(" STATUS: TEST FAILED");
        $display("==============================================");
        $finish;
    end

endmodule
