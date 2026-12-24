// ============================================================================
// Module: bin2dec
// Description: 40-bit unsigned binary -> 12 BCD digits, using the shift-and-add-3
//              ("double dabble") method. Takes 40 clocks. Pulse 'start' for one
//              clock with 'value' stable; 'done' goes HIGH when 'bcd' is valid and
//              stays HIGH until the next start.  bcd[3:0] is the least significant digit.
// ============================================================================
module bin2dec (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,
    input  wire [39:0] value,
    output reg         busy,
    output reg         done,
    output wire [47:0] bcd
);

    reg [87:0] sh;                    // {12 BCD digits, 40-bit binary}
    reg [5:0]  cnt;

    // add 3 to every BCD digit that is 5 or more
    function [47:0] adjust(input [47:0] v);
        integer k;
        begin
            for (k = 0; k < 12; k = k + 1)
                adjust[4*k +: 4] = (v[4*k +: 4] >= 4'd5) ? (v[4*k +: 4] + 4'd3) : v[4*k +: 4];
        end
    endfunction

    assign bcd = sh[87:40];

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            sh   <= 88'd0;
            cnt  <= 6'd0;
            busy <= 1'b0;
            done <= 1'b0;
        end else if (start) begin
            sh   <= {48'd0, value};
            cnt  <= 6'd0;
            busy <= 1'b1;
            done <= 1'b0;
        end else if (busy) begin
            sh  <= {adjust(sh[87:40]), sh[39:0]} << 1;
            cnt <= cnt + 1'b1;
            if (cnt == 6'd39) begin
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end

endmodule
