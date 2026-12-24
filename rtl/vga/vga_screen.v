// ============================================================================
// Module: vga_screen
// Description: Turns the character memory into a 640 x 480 VGA picture:
//   pixel position -> character cell (8 x 16) -> font bitmap -> colour.
//   Everything is pipelined inside each 4-clock pixel slot, so one 100 MHz clock
//   is enough. RGB is 4 bits per colour (Nexys A7 VGA connector).
// ============================================================================
module vga_screen (
    input  wire        clk,
    input  wire        rst,
    // write port from screen_updater
    input  wire        we,
    input  wire [11:0] waddr,
    input  wire [10:0] wdata,
    // VGA pins
    output reg  [3:0]  vga_r,
    output reg  [3:0]  vga_g,
    output reg  [3:0]  vga_b,
    output reg         vga_hs,
    output reg         vga_vs
);

    wire        pix_en, hs_n, vs_n, de;
    wire [9:0]  x, y;

    vga_timing u_timing (.clk(clk), .rst(rst), .pix_en(pix_en), .x(x), .y(y),
                         .hs_n(hs_n), .vs_n(vs_n), .de(de));

    // character cell address = row * 80 + column  (row = y/16, column = x/8)
    wire [4:0]  row   = y[8:4];
    wire [6:0]  col   = x[9:3];
    wire [11:0] raddr = de ? ({1'b0, row, 6'd0} + {3'b0, row, 4'd0} + {5'd0, col}) : 12'd0;

    wire [10:0] char_q;
    char_ram u_ram (.clk(clk), .we(we), .waddr(waddr), .wdata(wdata),
                    .raddr(raddr), .rdata(char_q));

    wire [7:0] font_q;
    font_rom u_font (.clk(clk), .addr({char_q[6:0], y[3:0]}), .q(font_q));

    // colour palette (12-bit RGB)
    function [11:0] palette(input [2:0] idx);
        case (idx)
            3'd0:    palette = 12'hAAA;   // gray
            3'd1:    palette = 12'hFFF;   // white
            3'd2:    palette = 12'h5CF;   // cyan
            3'd3:    palette = 12'h5F7;   // green
            3'd4:    palette = 12'hF77;   // red
            3'd5:    palette = 12'hFC3;   // yellow
            default: palette = 12'hFFF;
        endcase
    endfunction

    localparam [11:0] BACKGROUND = 12'h002;

    wire        pixel_on = font_q[3'd7 - x[2:0]];
    wire [11:0] rgb_next = !de ? 12'h000 : (pixel_on ? palette(char_q[10:8]) : BACKGROUND);

    // capture once per pixel slot (hs / vs / colour delayed together by one pixel)
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            vga_r <= 4'd0;  vga_g <= 4'd0;  vga_b <= 4'd0;
            vga_hs <= 1'b1;  vga_vs <= 1'b1;
        end else if (pix_en) begin
            vga_r  <= rgb_next[11:8];
            vga_g  <= rgb_next[7:4];
            vga_b  <= rgb_next[3:0];
            vga_hs <= hs_n;
            vga_vs <= vs_n;
        end
    end

endmodule
