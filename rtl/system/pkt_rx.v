// ============================================================================
// Module: pkt_rx  (Step 4a: packet assembler)
// Description: Turns the byte stream from uart_rx into one complete packet.
//
// Packet format (6 bytes, PC -> FPGA):
//   byte 0 : 0xAA header      (marks the start of a packet)
//   byte 1 : command          01 MAC, 02 CLEAR, 03 MUL, 04 READ
//   byte 2 : A high byte      byte 3 : A low byte
//   byte 4 : B high byte      byte 5 : B low byte
//
// Protection built in:
//   - Bytes before a header are ignored (resynchronisation).
//   - An unknown command drops the packet and pulses err_cmd.
//   - If the packet stalls part-way for TIMEOUT_CLKS clocks, it is abandoned
//     and err_timeout pulses, so one lost byte cannot shift later packets.
// ============================================================================
module pkt_rx #(
    parameter TIMEOUT_CLKS = 5_000_000        // 50 ms at 100 MHz
)(
    input  wire        clk,
    input  wire        rst,
    input  wire [7:0]  rx_data,               // from uart_rx
    input  wire        rx_valid,              // from uart_rx

    output reg         pkt_valid,             // 1-cycle pulse: packet complete
    output reg  [7:0]  pkt_cmd,
    output reg  [15:0] pkt_a,                 // signed 16-bit multiplicand
    output reg  [15:0] pkt_b,                 // signed 16-bit multiplier
    output reg         err_cmd,               // 1-cycle pulse: unknown command
    output reg         err_timeout            // 1-cycle pulse: packet abandoned
);

    localparam [7:0] HEADER    = 8'hAA;
    localparam [7:0] CMD_MAC   = 8'h01;
    localparam [7:0] CMD_CLEAR = 8'h02;
    localparam [7:0] CMD_MUL   = 8'h03;
    localparam [7:0] CMD_READ  = 8'h04;

    localparam [2:0] S_HDR = 3'd0;            // waiting for 0xAA
    localparam [2:0] S_CMD = 3'd1;
    localparam [2:0] S_AH  = 3'd2;
    localparam [2:0] S_AL  = 3'd3;
    localparam [2:0] S_BH  = 3'd4;
    localparam [2:0] S_BL  = 3'd5;

    reg [2:0] state;
    reg [7:0] a_hi, b_hi;
    reg [$clog2(TIMEOUT_CLKS+1)-1:0] t_cnt;

    wire cmd_ok = (rx_data == CMD_MAC)   || (rx_data == CMD_CLEAR) ||
                  (rx_data == CMD_MUL)   || (rx_data == CMD_READ);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state       <= S_HDR;
            a_hi        <= 8'd0;
            b_hi        <= 8'd0;
            pkt_valid   <= 1'b0;
            pkt_cmd     <= 8'd0;
            pkt_a       <= 16'd0;
            pkt_b       <= 16'd0;
            err_cmd     <= 1'b0;
            err_timeout <= 1'b0;
            t_cnt       <= 0;
        end else begin
            pkt_valid   <= 1'b0;              // defaults: pulses last 1 cycle
            err_cmd     <= 1'b0;
            err_timeout <= 1'b0;

            // ---- timeout watchdog: counts only while a packet is in progress
            if (rx_valid || state == S_HDR) begin
                t_cnt <= 0;
            end else if (t_cnt == TIMEOUT_CLKS - 1) begin
                t_cnt       <= 0;
                state       <= S_HDR;
                err_timeout <= 1'b1;
            end else begin
                t_cnt <= t_cnt + 1'b1;
            end

            // ---- byte-by-byte assembly
            if (rx_valid) begin
                case (state)
                    S_HDR: if (rx_data == HEADER) state <= S_CMD;

                    S_CMD: begin
                        if (cmd_ok) begin
                            pkt_cmd <= rx_data;
                            state   <= S_AH;
                        end else begin
                            err_cmd <= 1'b1;
                            state   <= S_HDR;
                        end
                    end

                    S_AH: begin a_hi <= rx_data;               state <= S_AL; end
                    S_AL: begin pkt_a <= {a_hi, rx_data};      state <= S_BH; end
                    S_BH: begin b_hi <= rx_data;               state <= S_BL; end
                    S_BL: begin
                        pkt_b     <= {b_hi, rx_data};
                        pkt_valid <= 1'b1;                     // packet complete
                        state     <= S_HDR;
                    end

                    default: state <= S_HDR;
                endcase
            end
        end
    end

endmodule
