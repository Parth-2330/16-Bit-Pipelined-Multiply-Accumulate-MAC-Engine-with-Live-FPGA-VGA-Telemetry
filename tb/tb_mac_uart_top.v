// ============================================================================
// Testbench: tb_mac_uart_top  (system-level test)
// Description: The testbench plays the PC (like the Python script will):
//   it sends real 6-byte packets over the UART pin at 115200 baud, reads the
//   9-byte reply from the UART output pin, and compares it with a software
//   reference model. It also decodes the 7-segment pins and LEDs and checks
//   what the board would show.
//   Scenarios: examiner sequence, MUL/READ, corner values, dot product, display
//   overflow LEDs, junk bytes before a packet, unknown command (no reply),
//   packet that stops half-way (timeout), a packet sent while a reply is still
//   being transmitted (must be ignored), reset button, and random commands.
// ============================================================================
`timescale 1ns / 1ps

module tb_mac_uart_top;

    localparam CLKS_PER_BIT = 868;                     // real 115200 baud at 100 MHz
    localparam CLK_PERIOD   = 10;
    localparam BIT_PERIOD   = CLKS_PER_BIT * CLK_PERIOD;
    localparam SEG_TICK     = 16;                      // fast display scan (simulation only)
    localparam PKT_TIMEOUT  = 300_000;                 // 3 ms watchdog (simulation only)
    localparam RANDOM_CMDS  = 15;

    reg  CLK100MHZ  = 1'b0;
    reg  CPU_RESETN = 1'b0;
    reg  UART_TXD_IN = 1'b1;                           // PC -> FPGA
    wire UART_RXD_OUT;                                 // FPGA -> PC
    wire CA, CB, CC, CD, CE, CF, CG, DP;
    wire [7:0]  AN;
    wire [15:0] LED;

    mac_uart_top #(.CLKS_PER_BIT(CLKS_PER_BIT), .SEG_TICK(SEG_TICK), .PKT_TIMEOUT(PKT_TIMEOUT)) dut (
        .CLK100MHZ(CLK100MHZ), .CPU_RESETN(CPU_RESETN),
        .UART_TXD_IN(UART_TXD_IN), .UART_RXD_OUT(UART_RXD_OUT),
        .CA(CA), .CB(CB), .CC(CC), .CD(CD), .CE(CE), .CF(CF), .CG(CG), .DP(DP),
        .AN(AN), .LED(LED)
    );

    always #(CLK_PERIOD / 2) CLK100MHZ = ~CLK100MHZ;

    localparam [7:0] CMD_MAC = 8'h01, CMD_CLEAR = 8'h02, CMD_MUL = 8'h03, CMD_READ = 8'h04;

    integer pass = 0, fail = 0;

    // ------------------------------------------------------------------------
    // PC -> FPGA: one byte, 8N1
    // ------------------------------------------------------------------------
    task send_byte(input [7:0] data);
        integer n;
        begin
            UART_TXD_IN = 1'b0;  #(BIT_PERIOD);
            for (n = 0; n < 8; n = n + 1) begin
                UART_TXD_IN = data[n];  #(BIT_PERIOD);
            end
            UART_TXD_IN = 1'b1;  #(BIT_PERIOD);
        end
    endtask

    task send_packet(input [7:0] cmd, input [15:0] a, input [15:0] b);
        begin
            send_byte(8'hAA);  send_byte(cmd);
            send_byte(a[15:8]);  send_byte(a[7:0]);
            send_byte(b[15:8]);  send_byte(b[7:0]);
        end
    endtask

    // ------------------------------------------------------------------------
    // FPGA -> PC: independent monitor rebuilds reply bytes from the wire
    // ------------------------------------------------------------------------
    reg [7:0] rx_buf [0:8191];
    integer   rx_n = 0;
    integer   mi;
    reg [7:0] mcap;

    always @(negedge UART_RXD_OUT) begin
        #(BIT_PERIOD / 2);
        for (mi = 0; mi < 8; mi = mi + 1) begin
            #(BIT_PERIOD);
            mcap[mi] = UART_RXD_OUT;
        end
        #(BIT_PERIOD);
        if (UART_RXD_OUT !== 1'b1) begin
            fail = fail + 1;
            $display("[%0t] FAIL: reply byte has a bad stop bit", $time);
        end
        rx_buf[rx_n] = mcap;
        rx_n = rx_n + 1;
    end

    // ------------------------------------------------------------------------
    // Display decoder: classic active-high codes {g,f,e,d,c,b,a}
    // ------------------------------------------------------------------------
    function [4:0] seg_to_nibble(input [6:0] s_low);
        reg [6:0] h;
        begin
            h = ~s_low;
            case (h)
                7'b0111111: seg_to_nibble = 5'h0;  7'b0000110: seg_to_nibble = 5'h1;
                7'b1011011: seg_to_nibble = 5'h2;  7'b1001111: seg_to_nibble = 5'h3;
                7'b1100110: seg_to_nibble = 5'h4;  7'b1101101: seg_to_nibble = 5'h5;
                7'b1111101: seg_to_nibble = 5'h6;  7'b0000111: seg_to_nibble = 5'h7;
                7'b1111111: seg_to_nibble = 5'h8;  7'b1101111: seg_to_nibble = 5'h9;
                7'b1110111: seg_to_nibble = 5'hA;  7'b1111100: seg_to_nibble = 5'hB;
                7'b0111001: seg_to_nibble = 5'hC;  7'b1011110: seg_to_nibble = 5'hD;
                7'b1111001: seg_to_nibble = 5'hE;  7'b1110001: seg_to_nibble = 5'hF;
                default:    seg_to_nibble = 5'h10;
            endcase
        end
    endfunction

    reg [4:0] shown [0:7];
    integer   k, act_cnt, act_idx;
    integer   scan_errors = 0;
    reg       scan_en = 1'b0;

    // the display is intentionally blank while (and just after) reset is active
    reg [3:0] rst_hist = 4'hF;
    always @(posedge CLK100MHZ) rst_hist <= {rst_hist[2:0], dut.rst};

    always @(posedge CLK100MHZ) begin
        if (scan_en && rst_hist == 4'h0 && !dut.rst) begin
            act_cnt = 0;  act_idx = 0;
            for (k = 0; k < 8; k = k + 1)
                if (AN[k] === 1'b0) begin act_cnt = act_cnt + 1; act_idx = k; end
            if (act_cnt != 1 || DP !== 1'b1) scan_errors = scan_errors + 1;
            else shown[act_idx] = seg_to_nibble({CG, CF, CE, CD, CC, CB, CA});
        end
    end

    function [31:0] shown_value(input integer dummy);
        integer d;
        begin
            shown_value = 32'd0;
            for (d = 0; d < 8; d = d + 1) shown_value[4*d +: 4] = shown[d][3:0];
        end
    endfunction

    function shown_ok(input integer dummy);
        integer d;
        begin
            shown_ok = 1'b1;
            for (d = 0; d < 8; d = d + 1) if (shown[d] > 5'hF) shown_ok = 1'b0;
        end
    endfunction

    task check_display(input [31:0] exp_v, input exp_led);
        begin
            repeat (300) @(posedge CLK100MHZ);              // a couple of full scans
            if (shown_ok(0) && shown_value(0) === exp_v) pass = pass + 1;
            else begin fail = fail + 1;
                $display("[%0t] FAIL: display shows %08h, expected %08h", $time, shown_value(0), exp_v); end
            if (LED === {16{exp_led}}) pass = pass + 1;
            else begin fail = fail + 1;
                $display("[%0t] FAIL: LEDs %04h, expected %04h", $time, LED, {16{exp_led}}); end
        end
    endtask

    // ------------------------------------------------------------------------
    // Reference model
    // ------------------------------------------------------------------------
    reg signed [31:0] ref_prod = 32'sd0;
    reg signed [39:0] ref_acc  = 40'sd0;

    function acc_fits(input signed [39:0] v);
        acc_fits = (&v[39:31]) | ~(|v[39:31]);
    endfunction

    // ------------------------------------------------------------------------
    // One complete PC transaction: send packet, read 9 bytes, check everything
    // ------------------------------------------------------------------------
    task wait_reply(input integer base, output integer got);
        integer waited;
        begin
            waited = 0;
            while (rx_n < base + 9 && waited < 450) begin
                #(BIT_PERIOD);  waited = waited + 1;
            end
            got = rx_n - base;
        end
    endtask

    task pc_cmd(input [7:0] cmd, input signed [15:0] a, input signed [15:0] b);
        integer base, got;
        reg signed [31:0] gp, p;
        reg signed [39:0] ga;
        reg [31:0] exp_disp;
        reg        exp_led;
        reg [39:0] nm;
        begin
            base = rx_n;
            case (cmd)
                CMD_MAC:   begin p = a * b; ref_prod = p; ref_acc = ref_acc + p; nm = "MAC  "; end
                CMD_MUL:   begin p = a * b; ref_prod = p;                        nm = "MUL  "; end
                CMD_CLEAR: begin ref_acc = 40'sd0;                               nm = "CLEAR"; end
                default:   begin                                                 nm = "READ "; end
            endcase

            send_packet(cmd, a, b);
            wait_reply(base, got);

            if (got < 9) begin
                fail = fail + 1;
                $display("[%0t] FAIL: %0s A=%0d B=%0d -> only %0d reply bytes", $time, nm, a, b, got);
            end else begin
                gp = {rx_buf[base+0], rx_buf[base+1], rx_buf[base+2], rx_buf[base+3]};
                ga = {rx_buf[base+4], rx_buf[base+5], rx_buf[base+6], rx_buf[base+7], rx_buf[base+8]};
                if (gp === ref_prod && ga === ref_acc) pass = pass + 1;
                else begin
                    fail = fail + 1;
                    $display("[%0t] FAIL: %0s A=%0d B=%0d -> got P=%0d ACC=%0d, expected P=%0d ACC=%0d",
                             $time, nm, a, b, gp, ga, ref_prod, ref_acc);
                end
                #(BIT_PERIOD * 2);
                if (rx_n === base + 9) pass = pass + 1;
                else begin fail = fail + 1;
                    $display("[%0t] FAIL: %0d reply bytes, expected exactly 9", $time, rx_n - base); end

                exp_disp = (cmd == CMD_MUL) ? ref_prod : ref_acc[31:0];
                exp_led  = (cmd != CMD_MUL) && !acc_fits(ref_acc);
                check_display(exp_disp, exp_led);

                if (verbose)
                    $display("   %0s A=%0d B=%0d -> Product=%0d  Accumulator=%0d | board: %08h %s",
                             nm, a, b, gp, ga, shown_value(0), (LED === 16'hFFFF) ? "LEDs ON" : "LEDs off");
            end
        end
    endtask

    reg verbose = 1'b1;

    // ------------------------------------------------------------------------
    // Random helpers
    // ------------------------------------------------------------------------
    integer seed = 32'h5EED1234;
    integer r, i;
    reg signed [15:0] ra, rb;

    function signed [15:0] rand_val(input integer dummy);
        integer pick;
        begin
            pick = $random(seed) & 15;
            case (pick)
                0: rand_val = 16'sd0;      1: rand_val = -16'sd32768;
                2: rand_val = 16'sd32767;  3: rand_val = -16'sd1;
                4: rand_val = 16'sd1;      default: rand_val = $random(seed);
            endcase
        end
    endfunction

    // ------------------------------------------------------------------------
    // Test sequence
    // ------------------------------------------------------------------------
    integer base_t, got_t;

    initial begin
        $timeformat(-9, 0, " ns", 10);
        #200 CPU_RESETN = 1'b1;
        repeat (50) @(posedge CLK100MHZ);
        scan_en = 1'b1;
        check_display(32'h0, 1'b0);
        $display("after power-up reset: display 00000000");

        $display("--- 1. Examiner sequence ---");
        pc_cmd(CMD_MAC, 16'sd5, 16'sd2);
        pc_cmd(CMD_MAC, 16'sd5, 16'sd2);
        pc_cmd(CMD_MAC, 16'sd5, -16'sd2);
        pc_cmd(CMD_CLEAR, 16'sd0, 16'sd0);
        pc_cmd(CMD_MAC, 16'sd5, 16'sd2);
        pc_cmd(CMD_MAC, 16'sd5, 16'sd2);
        pc_cmd(CMD_MAC, 16'sd5, -16'sd2);

        $display("--- 2. MUL does not touch the accumulator; READ ---");
        pc_cmd(CMD_MUL, -16'sd5, 16'sd10);
        pc_cmd(CMD_READ, 16'sd0, 16'sd0);
        pc_cmd(CMD_MUL, 16'sd100, -16'sd200);
        pc_cmd(CMD_READ, 16'sd0, 16'sd0);

        $display("--- 3. Signed corner values ---");
        pc_cmd(CMD_CLEAR, 16'sd0, 16'sd0);
        pc_cmd(CMD_MAC, -16'sd32768, -16'sd32768);
        pc_cmd(CMD_CLEAR, 16'sd0, 16'sd0);
        pc_cmd(CMD_MAC, 16'sd32767, 16'sd32767);
        pc_cmd(CMD_MAC, -16'sd32768, 16'sd32767);

        $display("--- 4. Dot product [3,-2,5] . [4,7,-1] ---");
        pc_cmd(CMD_CLEAR, 16'sd0, 16'sd0);
        pc_cmd(CMD_MAC, 16'sd3, 16'sd4);
        pc_cmd(CMD_MAC, -16'sd2, 16'sd7);
        pc_cmd(CMD_MAC, 16'sd5, -16'sd1);

        $display("--- 5. Accumulator beyond 32 bits: LEDs must light ---");
        pc_cmd(CMD_CLEAR, 16'sd0, 16'sd0);
        pc_cmd(CMD_MAC, -16'sd32768, -16'sd32768);
        pc_cmd(CMD_MAC, -16'sd32768, -16'sd32768);
        pc_cmd(CMD_MAC, -16'sd32768, -16'sd32768);
        pc_cmd(CMD_MUL, 16'sd12, 16'sd12);                   // product shown, LEDs off
        pc_cmd(CMD_READ, 16'sd0, 16'sd0);                    // accumulator again, LEDs on
        pc_cmd(CMD_CLEAR, 16'sd0, 16'sd0);

        $display("--- 6. Junk bytes before a packet are ignored ---");
        send_byte(8'h12);  send_byte(8'h34);  send_byte(8'h55);
        pc_cmd(CMD_MAC, 16'sd21, 16'sd2);

        $display("--- 7. Unknown command 0x77: no reply, next packet works ---");
        base_t = rx_n;
        send_byte(8'hAA);  send_byte(8'h77);
        send_byte(8'h00);  send_byte(8'h01);  send_byte(8'h00);  send_byte(8'h02);
        #(BIT_PERIOD * 40);
        if (rx_n === base_t) begin pass = pass + 1; $display("   no reply to unknown command   PASS"); end
        else begin fail = fail + 1; $display("   FAIL: reply to an unknown command"); end
        pc_cmd(CMD_MUL, 16'sd7, 16'sd8);

        $display("--- 8. Packet that stops half-way: timeout, then a normal packet ---");
        base_t = rx_n;
        send_byte(8'hAA);  send_byte(8'h01);  send_byte(8'h04);
        #(PKT_TIMEOUT * CLK_PERIOD + 400_000);
        if (rx_n === base_t) begin pass = pass + 1; $display("   half packet abandoned, no reply   PASS"); end
        else begin fail = fail + 1; $display("   FAIL: reply to an incomplete packet"); end
        pc_cmd(CMD_MAC, 16'sd5, 16'sd6);

        $display("--- 9. A packet sent while a reply is still being sent is ignored ---");
        base_t = rx_n;
        ref_prod = 32'sd3 * 32'sd3;  ref_acc = ref_acc + 40'sd9;
        send_packet(CMD_MAC, 16'sd3, 16'sd3);                // first packet: executes
        #(BIT_PERIOD * 17);                                  // reply is now being sent
        send_packet(CMD_MAC, 16'sd99, 16'sd99);              // arrives during the reply: ignored
        wait_reply(base_t, got_t);
        #(BIT_PERIOD * 300);                                 // time for a stray second reply
        if (got_t === 9 && rx_n === base_t + 9 &&
            {rx_buf[base_t+0], rx_buf[base_t+1], rx_buf[base_t+2], rx_buf[base_t+3]} === ref_prod[31:0] &&
            {rx_buf[base_t+4], rx_buf[base_t+5], rx_buf[base_t+6], rx_buf[base_t+7], rx_buf[base_t+8]} === ref_acc) begin
            pass = pass + 1;  $display("   packet during reply ignored, first reply intact   PASS");
        end else begin
            fail = fail + 1;  $display("   FAIL: packet during reply was not ignored (%0d bytes)", rx_n - base_t);
        end
        pc_cmd(CMD_READ, 16'sd0, 16'sd0);                    // accumulator must not contain 99 x 99

        $display("--- 10. Reset button clears everything ---");
        pc_cmd(CMD_MAC, 16'sd7, 16'sd7);
        #1000 CPU_RESETN = 1'b0;
        #300  CPU_RESETN = 1'b1;
        ref_prod = 32'sd0;  ref_acc = 40'sd0;
        check_display(32'h0, 1'b0);
        pc_cmd(CMD_READ, 16'sd0, 16'sd0);

        $display("--- 11. %0d random commands vs reference model ---", RANDOM_CMDS);
        verbose = 1'b0;
        for (i = 0; i < RANDOM_CMDS; i = i + 1) begin
            r  = $random(seed) & 15;
            ra = rand_val(0);
            rb = rand_val(0);
            if (r < 10)      pc_cmd(CMD_MAC,   ra, rb);
            else if (r < 12) pc_cmd(CMD_MUL,   ra, rb);
            else if (r < 14) pc_cmd(CMD_READ,  ra, rb);
            else             pc_cmd(CMD_CLEAR, ra, rb);
        end

        if (scan_errors == 0) pass = pass + 1;
        else begin fail = fail + 1; $display("FAIL: %0d display scan errors", scan_errors); end

        $display("==============================================");
        $display(" SYSTEM TEST RESULT: %0d checks passed, %0d failed", pass, fail);
        $display("   reply bytes received: %0d", rx_n);
        if (fail == 0) $display(" STATUS: ALL TESTS PASSED");
        else           $display(" STATUS: TEST FAILED");
        $display("==============================================");
        $finish;
    end

endmodule
