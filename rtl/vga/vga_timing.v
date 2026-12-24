// ============================================================================
// Module: vga_timing
// Description: 640 x 480 @ 60 Hz VGA timing from the 100 MHz clock.
//   The pixel clock is 25 MHz (100 MHz / 4), made with a clock ENABLE (pix_en)
//   and not a second clock, so there is no clock-domain crossing.
//   800 x 525 pixel slots per frame -> 1,680,000 clocks = 59.5 Hz.
//   Horizontal: 640 visible, 16 front porch, 96 sync (low), 48 back porch.
//   Vertical:   480 visible, 10 front porch,  2 sync (low), 33 back porch.
// ============================================================================
module vga_timing (
    input  wire       clk,
    input  wire       rst,
    output wire       pix_en,          // HIGH in the last clock of every pixel slot
    output reg  [9:0] x,               // 0..799
    output reg  [9:0] y,               // 0..524
    output wire       hs_n,            // horizontal sync, active-low
    output wire       vs_n,            // vertical sync, active-low
    output wire       de               // inside the 640 x 480 visible area
);

    reg [1:0] phase;
    assign pix_en = (phase == 2'd3);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            phase <= 2'd0;
            x     <= 10'd0;
            y     <= 10'd0;
        end else begin
            phase <= phase + 1'b1;
            if (phase == 2'd3) begin
                if (x == 10'd799) begin
                    x <= 10'd0;
                    y <= (y == 10'd524) ? 10'd0 : y + 1'b1;
                end else begin
                    x <= x + 1'b1;
                end
            end
        end
    end

    assign hs_n = ~((x >= 10'd656) && (x < 10'd752));
    assign vs_n = ~((y >= 10'd490) && (y < 10'd492));
    assign de   =  (x <  10'd640) && (y < 10'd480);

endmodule
