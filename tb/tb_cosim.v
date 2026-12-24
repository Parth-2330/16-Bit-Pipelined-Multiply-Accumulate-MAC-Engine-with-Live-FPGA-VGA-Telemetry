// ============================================================================
// Testbench: tb_cosim  (co-simulation: RTL vs the Python model)
// Description: Reads commands from cmds.txt (one per line: cmd a b, in hex), sends
//              each as a real UART packet to mac_uart_top, and writes the 9-byte
//              reply to replies.txt (product, accumulator in hex).
//              Then compare with:  python mac_host.py --cosim-check cmds.txt replies.txt
//   Create cmds.txt first:        python mac_host.py --cosim-gen cmds.txt 40
//   Both files must be in the simulator's working directory
//   (Vivado: <project>.sim/sim_1/behav/xsim).
// ============================================================================
`timescale 1ns / 1ps

module tb_cosim;

    localparam CLKS_PER_BIT = 868;
    localparam CLK_PERIOD   = 10;
    localparam BIT_PERIOD   = CLKS_PER_BIT * CLK_PERIOD;

    reg  CLK100MHZ = 1'b0, CPU_RESETN = 1'b0, UART_TXD_IN = 1'b1;
    wire UART_RXD_OUT, CA, CB, CC, CD, CE, CF, CG, DP;
    wire [7:0]  AN;
    wire [15:0] LED;

    mac_uart_top #(.CLKS_PER_BIT(CLKS_PER_BIT), .SEG_TICK(16)) dut (
        .CLK100MHZ(CLK100MHZ), .CPU_RESETN(CPU_RESETN),
        .UART_TXD_IN(UART_TXD_IN), .UART_RXD_OUT(UART_RXD_OUT),
        .CA(CA), .CB(CB), .CC(CC), .CD(CD), .CE(CE), .CF(CF), .CG(CG), .DP(DP),
        .AN(AN), .LED(LED)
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

    reg [7:0] rx_buf [0:8191];
    integer   rx_n = 0, mi;
    reg [7:0] mcap;

    always @(negedge UART_RXD_OUT) begin
        #(BIT_PERIOD / 2);
        for (mi = 0; mi < 8; mi = mi + 1) begin #(BIT_PERIOD); mcap[mi] = UART_RXD_OUT; end
        #(BIT_PERIOD);
        rx_buf[rx_n] = mcap;
        rx_n = rx_n + 1;
    end

    integer fc, fr, count, base, waited;
    reg [31:0] cmd, a, b;

    initial begin
        fc = $fopen("cmds.txt", "r");
        fr = $fopen("replies.txt", "w");
        if (fc == 0) begin
            $display("ERROR: cannot open cmds.txt (create it with: python mac_host.py --cosim-gen cmds.txt 40)");
            $finish;
        end
        #200 CPU_RESETN = 1'b1;
        repeat (50) @(posedge CLK100MHZ);

        count = 0;
        while ($fscanf(fc, "%h %h %h\n", cmd, a, b) == 3) begin
            base = rx_n;
            send_byte(8'hAA);  send_byte(cmd[7:0]);
            send_byte(a[15:8]);  send_byte(a[7:0]);
            send_byte(b[15:8]);  send_byte(b[7:0]);
            waited = 0;
            while (rx_n < base + 9 && waited < 450) begin #(BIT_PERIOD); waited = waited + 1; end
            $fdisplay(fr, "%08h %010h",
                      {rx_buf[base+0], rx_buf[base+1], rx_buf[base+2], rx_buf[base+3]},
                      {rx_buf[base+4], rx_buf[base+5], rx_buf[base+6], rx_buf[base+7], rx_buf[base+8]});
            count = count + 1;
            #(BIT_PERIOD * 2);
        end
        $fclose(fr);
        $display("co-simulation finished: %0d commands written to replies.txt", count);
        $finish;
    end

endmodule
