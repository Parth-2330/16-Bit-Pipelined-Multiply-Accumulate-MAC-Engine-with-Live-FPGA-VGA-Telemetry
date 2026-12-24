// ============================================================================
// Module: mac_uart_vga_top  (optional design: mac_uart_top + VGA text screen)
// Description: PC (Python) <-> UART <-> 16-bit pipelined MAC, with a 7-segment
//              and LED display. Port names follow Digilent's master XDC.
//
//   UART_TXD_IN  : serial data FROM the PC (the FPGA's receive pin)
//   UART_RXD_OUT : serial data TO the PC   (the FPGA's transmit pin)
//   (Digilent names these from the USB-UART chip's point of view.)
//
// Data flow:
//   UART_TXD_IN -> uart_rx -> pkt_rx -> mac_ctrl -> MAC -> result_tx -> uart_tx -> UART_RXD_OUT
//                                          \-> display_ctrl -> seg7_driver -> 7-seg, LEDs
// ============================================================================
module mac_uart_vga_top #(
    parameter CLKS_PER_BIT = 868,            // 100 MHz / 115200 baud
    parameter SEG_TICK     = 100_000,        // 1 kHz digit scan
    parameter PKT_TIMEOUT  = 5_000_000       // 50 ms packet watchdog
)(
    input  wire        CLK100MHZ,
    input  wire        CPU_RESETN,           // active-low push button
    input  wire        UART_TXD_IN,          // from PC
    output wire        UART_RXD_OUT,         // to PC

    output wire        CA, CB, CC, CD, CE, CF, CG, DP,
    output wire [7:0]  AN,
    output wire [15:0] LED,

    output wire [3:0]  VGA_R,
    output wire [3:0]  VGA_G,
    output wire [3:0]  VGA_B,
    output wire        VGA_HS,
    output wire        VGA_VS
);

    wire clk = CLK100MHZ;

    // ------------------------------------------------------------------------
    // Reset: asserted immediately by the button, released in step with the clock.
    // The register starts at 11, so the design also resets itself at power-up.
    // ------------------------------------------------------------------------
    reg [1:0] rst_sync = 2'b11;
    always @(posedge clk or negedge CPU_RESETN) begin
        if (!CPU_RESETN) rst_sync <= 2'b11;
        else             rst_sync <= {rst_sync[0], 1'b0};
    end
    wire rst = rst_sync[1];

    // ------------------------------------------------------------------------
    // UART receive path: bytes -> packets
    // ------------------------------------------------------------------------
    wire [7:0]  rx_data;
    wire        rx_valid;

    uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_uart_rx (
        .clk(clk), .rst(rst), .rx(UART_TXD_IN),
        .rx_data(rx_data), .rx_valid(rx_valid)
    );

    wire        pkt_valid;
    wire [7:0]  pkt_cmd;
    wire [15:0] pkt_a, pkt_b;
    wire        err_cmd, err_timeout;        // available for debug; not displayed

    pkt_rx #(.TIMEOUT_CLKS(PKT_TIMEOUT)) u_pkt_rx (
        .clk(clk), .rst(rst), .rx_data(rx_data), .rx_valid(rx_valid),
        .pkt_valid(pkt_valid), .pkt_cmd(pkt_cmd), .pkt_a(pkt_a), .pkt_b(pkt_b),
        .err_cmd(err_cmd), .err_timeout(err_timeout)
    );

    // ------------------------------------------------------------------------
    // Controller + MAC
    // A packet is accepted only when the controller AND the reply sender are
    // both idle. Anything arriving while a reply is being sent is ignored.
    // ------------------------------------------------------------------------
    wire        ctrl_busy, reply_busy;
    wire        sys_busy = ctrl_busy | reply_busy;

    wire signed [15:0] mac_a, mac_b;
    wire        mac_en, accum_en, clr_acc, reply_start;
    wire signed [31:0] mult_product;
    wire signed [39:0] acc_out;

    mac_ctrl u_ctrl (
        .clk(clk), .rst(rst),
        .pkt_valid(pkt_valid & ~reply_busy),
        .pkt_cmd(pkt_cmd), .pkt_a(pkt_a), .pkt_b(pkt_b),
        .mac_a(mac_a), .mac_b(mac_b),
        .mac_en(mac_en), .accum_en(accum_en), .clr_acc(clr_acc),
        .reply_start(reply_start), .busy(ctrl_busy)
    );

    pipelined_mac_16bit_sys u_mac (
        .clk(clk), .rst(rst),
        .mac_en(mac_en), .accum_en(accum_en), .clr_acc(clr_acc),
        .a(mac_a), .b(mac_b),
        .mult_product(mult_product), .acc_out(acc_out)
    );

    // ------------------------------------------------------------------------
    // Reply path: 9 bytes back to the PC
    // ------------------------------------------------------------------------
    wire       tx_start, tx_busy, tx_done;
    wire [7:0] tx_data;

    result_tx u_result_tx (
        .clk(clk), .rst(rst),
        .start(reply_start), .product(mult_product), .acc(acc_out),
        .tx_start(tx_start), .tx_data(tx_data), .tx_busy(tx_busy), .tx_done(tx_done),
        .busy(reply_busy)
    );

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_uart_tx (
        .clk(clk), .rst(rst),
        .tx_start(tx_start), .tx_data(tx_data),
        .tx(UART_RXD_OUT), .tx_busy(tx_busy), .tx_done(tx_done)
    );

    // ------------------------------------------------------------------------
    // Board display: last command's result on the 7-segment, overflow on LEDs
    // ------------------------------------------------------------------------
    wire [31:0] disp_value;
    wire        disp_ovf;
    wire [6:0]  seg;

    display_ctrl u_display_ctrl (
        .clk(clk), .rst(rst),
        .pkt_valid(pkt_valid), .pkt_cmd(pkt_cmd), .busy(sys_busy),
        .reply_start(reply_start), .product(mult_product), .acc(acc_out),
        .disp_value(disp_value), .disp_ovf(disp_ovf), .led(LED)
    );

    seg7_driver #(.TICK_CYCLES(SEG_TICK)) u_seg7 (
        .clk(clk), .rst(rst), .value(disp_value),
        .seg(seg), .dp(DP), .an(AN)
    );

    // seg = {CG, CF, CE, CD, CC, CB, CA}
    assign CA = seg[0];
    assign CB = seg[1];
    assign CC = seg[2];
    assign CD = seg[3];
    assign CE = seg[4];
    assign CF = seg[5];
    assign CG = seg[6];

    // ------------------------------------------------------------------------
    // VGA text screen: history of every command with signed decimal results
    // ------------------------------------------------------------------------
    wire        scr_we;
    wire [11:0] scr_waddr;
    wire [10:0] scr_wdata;

    screen_updater u_screen_updater (
        .clk(clk), .rst(rst),
        .pkt_valid(pkt_valid), .pkt_cmd(pkt_cmd), .busy(sys_busy),
        .reply_start(reply_start),
        .a_in(mac_a), .b_in(mac_b), .prod_in(mult_product), .acc_in(acc_out),
        .err_pulse(err_cmd | err_timeout),
        .we(scr_we), .waddr(scr_waddr), .wdata(scr_wdata)
    );

    vga_screen u_vga (
        .clk(clk), .rst(rst),
        .we(scr_we), .waddr(scr_waddr), .wdata(scr_wdata),
        .vga_r(VGA_R), .vga_g(VGA_G), .vga_b(VGA_B), .vga_hs(VGA_HS), .vga_vs(VGA_VS)
    );

endmodule
