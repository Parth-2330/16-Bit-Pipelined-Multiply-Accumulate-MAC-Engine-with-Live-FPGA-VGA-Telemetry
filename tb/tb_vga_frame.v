// ============================================================================
// Testbench: tb_vga_frame
// Description: Runs 8 commands through the complete design (UART in, MAC, UART out),
//   then behaves like a VGA MONITOR: it watches only the VGA pins, checks the
//   timing (800 x 525 pixel slots, sync widths), checks that the picture is black
//   outside the visible area, and saves one full 640 x 480 frame to frame.ppm.
//   Python then turns frame.ppm into a PNG and reads the text back from the pixels.
//   (UART runs at 10x speed here only to keep the simulation short; the protocol
//    itself was already tested at 115200 baud.)
// ============================================================================
`timescale 1ns / 1ps

module tb_vga_frame #(parameter SET = 0);

    localparam CLKS_PER_BIT = 87;
    localparam CLK_PERIOD   = 10;
    localparam BIT_PERIOD   = CLKS_PER_BIT * CLK_PERIOD;

    reg  CLK100MHZ = 1'b0, CPU_RESETN = 1'b0, UART_TXD_IN = 1'b1;
    wire UART_RXD_OUT, CA, CB, CC, CD, CE, CF, CG, DP;
    wire [7:0]  AN;
    wire [15:0] LED;
    wire [3:0]  VGA_R, VGA_G, VGA_B;
    wire        VGA_HS, VGA_VS;

    mac_uart_vga_top #(.CLKS_PER_BIT(CLKS_PER_BIT), .SEG_TICK(16)) dut (
        .CLK100MHZ(CLK100MHZ), .CPU_RESETN(CPU_RESETN),
        .UART_TXD_IN(UART_TXD_IN), .UART_RXD_OUT(UART_RXD_OUT),
        .CA(CA), .CB(CB), .CC(CC), .CD(CD), .CE(CE), .CF(CF), .CG(CG), .DP(DP),
        .AN(AN), .LED(LED),
        .VGA_R(VGA_R), .VGA_G(VGA_G), .VGA_B(VGA_B), .VGA_HS(VGA_HS), .VGA_VS(VGA_VS)
    );

    always #(CLK_PERIOD / 2) CLK100MHZ = ~CLK100MHZ;

    // ---------------------------------------------------------------- PC side
    task send_byte(input [7:0] data);
        integer n;
        begin
            UART_TXD_IN = 1'b0;  #(BIT_PERIOD);
            for (n = 0; n < 8; n = n + 1) begin UART_TXD_IN = data[n];  #(BIT_PERIOD); end
            UART_TXD_IN = 1'b1;  #(BIT_PERIOD);
        end
    endtask

    task command(input [7:0] cmd, input [15:0] a, input [15:0] b);
        begin
            send_byte(8'hAA);  send_byte(cmd);
            send_byte(a[15:8]);  send_byte(a[7:0]);
            send_byte(b[15:8]);  send_byte(b[7:0]);
            #(BIT_PERIOD * 100);                     // reply (9 bytes) is sent and the screen redraws
        end
    endtask

    // ---------------------------------------------------------------- VGA monitor
    reg         capture_en = 1'b0;
    reg  [11:0] frame [0:307199];
    integer     fails = 0, passes = 0;

    integer tick_cnt = 0;
    reg     hs_prev = 1'b1, vs_prev = 1'b1, first_sample = 1'b1;
    reg     vs_seen = 1'b0, frame_done = 1'b0;
    integer hs_fall_tick = -1, hs_rise_tick = 0, vs_fall_tick = -1, vs_rise_tick = 0;
    integer hs_falls = 0, px_after_hs = 0;
    integer blank_errors = 0, captured = 0;
    integer idx;

    always @(posedge CLK100MHZ) begin
        if (capture_en && dut.u_vga.pix_en && !frame_done) begin
            tick_cnt = tick_cnt + 1;
            if (first_sample) begin                // start watching in the middle of a pulse: no false edges
                hs_prev = VGA_HS;  vs_prev = VGA_VS;  first_sample = 1'b0;
            end

            // ---- horizontal sync
            if (!VGA_HS && hs_prev) begin
                if (hs_fall_tick >= 0) begin
                    if (tick_cnt - hs_fall_tick == 800) passes = passes + 1;
                    else begin fails = fails + 1; $display("FAIL: line is %0d pixel slots, expected 800", tick_cnt - hs_fall_tick); end
                end
                hs_fall_tick = tick_cnt;
                px_after_hs  = 0;
                if (vs_seen) hs_falls = hs_falls + 1;
            end else begin
                px_after_hs = px_after_hs + 1;
            end
            if (VGA_HS && !hs_prev && hs_fall_tick >= 0) begin
                if (tick_cnt - hs_fall_tick == 96) passes = passes + 1;
                else begin fails = fails + 1; $display("FAIL: hsync is %0d slots wide, expected 96", tick_cnt - hs_fall_tick); end
            end

            // ---- vertical sync
            if (!VGA_VS && vs_prev) begin
                if (vs_seen) begin                     // second vsync: frame complete
                    if (tick_cnt - vs_fall_tick == 420000) passes = passes + 1;
                    else begin fails = fails + 1; $display("FAIL: frame is %0d slots, expected 420000", tick_cnt - vs_fall_tick); end
                    frame_done = 1'b1;
                end
                vs_seen = 1'b1;
                vs_fall_tick = tick_cnt;
                hs_falls = 0;
            end
            if (VGA_VS && !vs_prev && vs_seen && !frame_done) begin
                if (tick_cnt - vs_fall_tick == 1600) passes = passes + 1;
                else begin fails = fails + 1; $display("FAIL: vsync is %0d slots wide, expected 1600", tick_cnt - vs_fall_tick); end
            end

            // ---- picture content
            if (vs_seen && !frame_done) begin
                if (hs_falls >= 35 && hs_falls < 515 && px_after_hs >= 144 && px_after_hs < 784) begin
                    idx = (hs_falls - 35) * 640 + (px_after_hs - 144);
                    frame[idx] = {VGA_R, VGA_G, VGA_B};
                    captured = captured + 1;
                end else if ({VGA_R, VGA_G, VGA_B} != 12'h000 && VGA_HS && VGA_VS) begin
                    blank_errors = blank_errors + 1;   // colour outside the visible area
                end
            end

            hs_prev = VGA_HS;
            vs_prev = VGA_VS;
        end
    end

    // ---------------------------------------------------------------- test sequence
    integer fh, n;
    initial begin
        $timeformat(-9, 0, " ns", 10);
        #200 CPU_RESETN = 1'b1;
        #20000;

        // SET 0: 8 commands, ends beyond 32 bits | SET 1: 5 commands + a rejected packet | SET 2: nothing sent
        if (SET != 2) begin
            command(8'h01, 16'd5,      16'd2);           // MAC  5 x 2
            command(8'h01, 16'd5,      16'd2);           // MAC  5 x 2
            command(8'h01, 16'd5,      -16'sd2);         // MAC  5 x -2
            command(8'h02, 16'd0,      16'd0);           // CLEAR
            command(8'h03, -16'sd5,    16'd10);          // MUL  -5 x 10
        end
        if (SET == 0) begin
            command(8'h01, -16'sd32768, -16'sd32768);    // MAC  3 times: beyond 32 bits
            command(8'h01, -16'sd32768, -16'sd32768);
            command(8'h01, -16'sd32768, -16'sd32768);
        end
        if (SET == 1) begin
            send_byte(8'hAA);  send_byte(8'h77);         // unknown command: must be rejected
            send_byte(8'h00);  send_byte(8'h01);  send_byte(8'h00);  send_byte(8'h02);
            #(BIT_PERIOD * 100);
        end
        #200000;

        capture_en = 1'b1;
        wait (frame_done);

        if (captured == 307200) passes = passes + 1;
        else begin fails = fails + 1; $display("FAIL: captured %0d pixels, expected 307200", captured); end
        if (blank_errors == 0) passes = passes + 1;
        else begin fails = fails + 1; $display("FAIL: %0d non-black pixels outside the visible area", blank_errors); end

        fh = $fopen("frame.ppm", "w");
        $fwrite(fh, "P3\n640 480\n255\n");
        for (n = 0; n < 307200; n = n + 1)
            $fwrite(fh, "%0d %0d %0d\n", frame[n][11:8] * 17, frame[n][7:4] * 17, frame[n][3:0] * 17);
        $fclose(fh);

        $display("==============================================");
        $display(" VGA TIMING TEST: %0d checks passed, %0d failed", passes, fails);
        $display("   frame saved to frame.ppm (%0d pixels)", captured);
        if (fails == 0) $display(" STATUS: TIMING OK");
        else            $display(" STATUS: TIMING FAILED");
        $display("==============================================");
        $finish;
    end

endmodule
