// ============================================================================
// Module: mac_ctrl  (Step 4b: MAC controller FSM)
// Description: Turns a decoded packet into correctly timed control signals
//              for the pipelined MAC, then asks the result sender to reply.
//
// Commands:
//   01 MAC   : multiply A x B and add the product to the accumulator
//   02 CLEAR : set the accumulator to 0
//   03 MUL   : multiply A x B only (accumulator unchanged)
//   04 READ  : change nothing, just report the current product and accumulator
//
// WHY THIS CONTROLLER EXISTS
//   The multiplier has 3 pipeline stages that all share mac_en, so a single
//   operation needs mac_en HIGH for 3 clock edges while A and B stay stable.
//   The product is then valid, and accum_en must pulse for EXACTLY ONE clock.
//   Holding A/B in registers here and counting the cycles guarantees that
//   accum_en is aligned with a valid product and that no product is added twice.
//
// Timeline for a MAC command (c0 = first cycle of S_RUN):
//   c0..c0+2 : S_RUN  mac_en=1  (edge 1: stage-1 regs, 2: CSA regs, 3: product)
//   c0+3     : S_ACC  accum_en=1 (product is valid; acc updated at end of cycle)
//   c0+4     : S_SNAP reply_start=1 (product and accumulator both valid)
// ============================================================================
module mac_ctrl #(
    parameter MULT_LATENCY = 3            // multiplier pipeline depth (clock edges)
)(
    input  wire        clk,
    input  wire        rst,

    // From pkt_rx
    input  wire        pkt_valid,
    input  wire [7:0]  pkt_cmd,
    input  wire [15:0] pkt_a,
    input  wire [15:0] pkt_b,

    // To the MAC
    output reg  signed [15:0] mac_a,      // held steady while the operation runs
    output reg  signed [15:0] mac_b,
    output wire        mac_en,
    output wire        accum_en,
    output wire        clr_acc,

    // To the result sender
    output wire        reply_start,       // 1-cycle pulse: values are valid now
    output wire        busy               // HIGH while a command is executing
);

    localparam [7:0] CMD_MAC   = 8'h01;
    localparam [7:0] CMD_CLEAR = 8'h02;
    localparam [7:0] CMD_MUL   = 8'h03;
    localparam [7:0] CMD_READ  = 8'h04;

    localparam [2:0] S_IDLE = 3'd0;
    localparam [2:0] S_RUN  = 3'd1;       // multiplier pipeline filling
    localparam [2:0] S_ACC  = 3'd2;       // one-cycle accumulate
    localparam [2:0] S_CLR  = 3'd3;       // one-cycle clear
    localparam [2:0] S_SNAP = 3'd4;       // results valid, start the reply

    reg [2:0] state;
    reg [3:0] cnt;
    reg       do_acc;                     // 1 for MAC, 0 for MUL

    assign mac_en      = (state == S_RUN);
    assign accum_en    = (state == S_ACC);
    assign clr_acc     = (state == S_CLR);
    assign reply_start = (state == S_SNAP);
    assign busy        = (state != S_IDLE);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state  <= S_IDLE;
            cnt    <= 4'd0;
            do_acc <= 1'b0;
            mac_a  <= 16'sd0;
            mac_b  <= 16'sd0;
        end else begin
            case (state)
                S_IDLE: begin
                    cnt <= 4'd0;
                    if (pkt_valid) begin          // packets arriving while busy are ignored
                        case (pkt_cmd)
                            CMD_MAC: begin
                                mac_a  <= pkt_a;
                                mac_b  <= pkt_b;
                                do_acc <= 1'b1;
                                state  <= S_RUN;
                            end
                            CMD_MUL: begin
                                mac_a  <= pkt_a;
                                mac_b  <= pkt_b;
                                do_acc <= 1'b0;
                                state  <= S_RUN;
                            end
                            CMD_CLEAR: state <= S_CLR;
                            CMD_READ:  state <= S_SNAP;
                            default:   state <= S_IDLE;
                        endcase
                    end
                end

                S_RUN: begin
                    if (cnt == MULT_LATENCY - 1) begin
                        cnt   <= 4'd0;
                        state <= do_acc ? S_ACC : S_SNAP;
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end

                S_ACC:   state <= S_SNAP;
                S_CLR:   state <= S_SNAP;
                S_SNAP:  state <= S_IDLE;
                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
