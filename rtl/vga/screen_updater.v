// ============================================================================
// Module: screen_updater
// Description: Keeps the text screen up to date. After every command reply it
//   stores the result in an 8-entry history and rewrites every changing field
//   (numbers in signed decimal, hex values, command names, flags) into the
//   character memory, one character per clock. A full redraw takes well under
//   100 microseconds; a command takes over a millisecond, so redraws never overlap.
//
//   Layout (columns / rows) must match vga_layout.py:
//     top block   : rows 4..12     (newest entry)
//     history     : rows 17..24    (8 entries, newest first)
//     counters    : row 27
//
//   Colours (3 bits): 0 gray, 1 white, 2 cyan, 3 green, 4 red, 5 yellow
// ============================================================================
module screen_updater (
    input  wire               clk,
    input  wire               rst,

    // what happened
    input  wire               pkt_valid,        // a packet was decoded
    input  wire [7:0]         pkt_cmd,
    input  wire               busy,             // system busy: packet is ignored
    input  wire               reply_start,      // 1-cycle pulse: results are valid now
    input  wire signed [15:0] a_in,
    input  wire signed [15:0] b_in,
    input  wire signed [31:0] prod_in,
    input  wire signed [39:0] acc_in,
    input  wire               err_pulse,        // a packet was rejected

    // write port of the character memory
    output reg                we,
    output reg  [11:0]        waddr,
    output reg  [10:0]        wdata
);

    // ---- constants
    localparam [2:0] CMD_MAC = 3'd1, CMD_CLEAR = 3'd2, CMD_MUL = 3'd3, CMD_READ = 3'd4;
    localparam [2:0] C_GRAY = 3'd0, C_WHITE = 3'd1, C_GREEN = 3'd3, C_RED = 3'd4, C_YEL = 3'd5;
    localparam [1:0] K_TEXT = 2'd0, K_NUM = 2'd1, K_HEX = 2'd2;
    // text ids 0..4 equal the command codes (0 = blank)
    localparam [3:0] T_YES = 4'd5, T_NO = 4'd6, T_FLAG = 4'd7;

    localparam [8*20-1:0] S_BLANK = "                    ";
    localparam [8*20-1:0] S_MAC   = "MAC                 ";
    localparam [8*20-1:0] S_CLEAR = "CLEAR               ";
    localparam [8*20-1:0] S_MUL   = "MUL                 ";
    localparam [8*20-1:0] S_READ  = "READ                ";
    localparam [8*20-1:0] S_YES   = "YES                 ";
    localparam [8*20-1:0] S_NO    = "NO  - ALL LEDs ON   ";
    localparam [8*20-1:0] S_FLAG  = "> 32 bit            ";

    function [7:0] text_char(input [3:0] tid, input [4:0] idx);
        reg [8*20-1:0] str;
        begin
            case (tid)
                4'd1:    str = S_MAC;
                4'd2:    str = S_CLEAR;
                4'd3:    str = S_MUL;
                4'd4:    str = S_READ;
                T_YES:   str = S_YES;
                T_NO:    str = S_NO;
                T_FLAG:  str = S_FLAG;
                default: str = S_BLANK;
            endcase
            text_char = str[8*(19 - idx) +: 8];
        end
    endfunction

    // ---- history of the last 8 replies (index 0 = newest)
    reg [2:0]  e_cmd [0:7];
    reg [15:0] e_a   [0:7];
    reg [15:0] e_b   [0:7];
    reg [31:0] e_p   [0:7];
    reg [39:0] e_acc [0:7];
    reg [15:0] e_seq [0:7];
    reg [15:0] n_ok, n_rej;
    reg [2:0]  cmd_r;                      // command being executed
    reg        dirty;                      // screen needs a redraw
    integer    k;

    // ---- field sequencer
    reg [1:0] g;                           // 0 top block, 1 history, 2 counters
    reg [2:0] j;                           // history row
    reg [2:0] s;                           // field within the group
    reg [2:0] state;
    localparam [2:0] S_IDLE = 3'd0, S_DESC = 3'd1, S_CONV = 3'd2, S_WAIT = 3'd3, S_PRINT = 3'd4;

    // ---- descriptor of the current field (combinational)
    reg [1:0]         d_kind;
    reg [4:0]         d_width;
    reg [11:0]        d_dest;
    reg signed [39:0] d_val;
    reg [2:0]         d_color;
    reg               d_blank, d_na;
    reg [3:0]         d_tid;
    reg [3:0]         d_ndig;

    reg [2:0]         e;
    reg [2:0]         c;
    reg               empty, isna, fitsacc, fit_top;
    reg signed [15:0] ea, eb;
    reg signed [31:0] ep;
    reg signed [39:0] eacc;
    reg [15:0]        eseq;
    reg [11:0]        rowbase;

    always @(*) begin
        e       = (g == 2'd0) ? 3'd0 : j;
        c       = e_cmd[e];
        ea      = e_a[e];
        eb      = e_b[e];
        ep      = e_p[e];
        eacc    = e_acc[e];
        eseq    = e_seq[e];
        empty   = (c == 3'd0);
        isna    = (c == CMD_CLEAR) || (c == CMD_READ);
        fitsacc = (&eacc[39:31]) | ~(|eacc[39:31]);
        fit_top = (c == CMD_MUL) ? 1'b1 : fitsacc;
        rowbase = (12'd17 + {9'd0, j}) * 12'd80;

        d_kind = K_TEXT;  d_width = 5'd0;  d_dest = 12'd0;  d_val = 40'sd0;
        d_color = C_WHITE;  d_blank = 1'b0;  d_na = 1'b0;  d_tid = 4'd0;  d_ndig = 4'd0;

        case (g)
            2'd0: begin                                    // ---- top block
                case (s)
                    3'd0: begin d_kind = K_TEXT; d_width = 5'd5;  d_dest = 12'd4*12'd80 + 12'd18;
                                d_tid = {1'b0, c}; end
                    3'd1: begin d_kind = K_NUM;  d_width = 5'd13; d_dest = 12'd5*12'd80 + 12'd18;
                                d_val = {{24{ea[15]}}, ea}; d_blank = empty; d_na = isna; end
                    3'd2: begin d_kind = K_NUM;  d_width = 5'd13; d_dest = 12'd6*12'd80 + 12'd18;
                                d_val = {{24{eb[15]}}, eb}; d_blank = empty; d_na = isna; end
                    3'd3: begin d_kind = K_NUM;  d_width = 5'd13; d_dest = 12'd8*12'd80 + 12'd18;
                                d_val = {{8{ep[31]}}, ep}; d_blank = empty;
                                d_color = ep[31] ? C_RED : C_GREEN; end
                    3'd4: begin d_kind = K_NUM;  d_width = 5'd13; d_dest = 12'd9*12'd80 + 12'd18;
                                d_val = eacc; d_blank = empty;
                                d_color = !fitsacc ? C_YEL : (eacc[39] ? C_RED : C_GREEN); end
                    3'd5: begin d_kind = K_HEX;  d_width = 5'd10; d_dest = 12'd9*12'd80 + 12'd36;
                                d_val = eacc; d_ndig = 4'd10; d_blank = empty; d_color = C_GRAY; end
                    3'd6: begin d_kind = K_HEX;  d_width = 5'd8;  d_dest = 12'd11*12'd80 + 12'd23;
                                d_val = (c == CMD_MUL) ? {8'd0, ep} : {8'd0, eacc[31:0]};
                                d_ndig = 4'd8; d_blank = empty; d_color = C_WHITE; end
                    default: begin d_kind = K_TEXT; d_width = 5'd20; d_dest = 12'd12*12'd80 + 12'd18;
                                d_tid = empty ? 4'd0 : (fit_top ? T_YES : T_NO);
                                d_color = fit_top ? C_GREEN : C_YEL; end
                endcase
            end
            2'd1: begin                                    // ---- history row j
                case (s)
                    3'd0: begin d_kind = K_NUM;  d_width = 5'd5;  d_dest = rowbase + 12'd1;
                                d_val = {24'd0, eseq}; d_blank = empty; d_color = C_GRAY; end
                    3'd1: begin d_kind = K_TEXT; d_width = 5'd5;  d_dest = rowbase + 12'd8;
                                d_tid = {1'b0, c}; end
                    3'd2: begin d_kind = K_NUM;  d_width = 5'd6;  d_dest = rowbase + 12'd13;
                                d_val = {{24{ea[15]}}, ea}; d_blank = empty; d_na = isna; end
                    3'd3: begin d_kind = K_NUM;  d_width = 5'd6;  d_dest = rowbase + 12'd20;
                                d_val = {{24{eb[15]}}, eb}; d_blank = empty; d_na = isna; end
                    3'd4: begin d_kind = K_NUM;  d_width = 5'd11; d_dest = rowbase + 12'd27;
                                d_val = {{8{ep[31]}}, ep}; d_blank = empty;
                                d_color = ep[31] ? C_RED : C_GREEN; end
                    3'd5: begin d_kind = K_NUM;  d_width = 5'd13; d_dest = rowbase + 12'd39;
                                d_val = eacc; d_blank = empty;
                                d_color = !fitsacc ? C_YEL : (eacc[39] ? C_RED : C_GREEN); end
                    default: begin d_kind = K_TEXT; d_width = 5'd8; d_dest = rowbase + 12'd54;
                                d_tid = (!empty && !fitsacc) ? T_FLAG : 4'd0; d_color = C_YEL; end
                endcase
            end
            default: begin                                 // ---- counters, row 27
                d_kind = K_NUM;  d_width = 5'd6;  d_color = C_WHITE;
                if (s == 3'd0) begin d_dest = 12'd27*12'd80 + 12'd14; d_val = {24'd0, n_ok};  end
                else           begin d_dest = 12'd27*12'd80 + 12'd36; d_val = {24'd0, n_rej}; end
            end
        endcase
    end

    // ---- latched copy of the descriptor while the field is being drawn
    reg [1:0]  r_kind;
    reg [4:0]  r_width;
    reg [11:0] r_dest;
    reg [39:0] r_val;
    reg [2:0]  r_color;
    reg        r_blank, r_na, r_neg;
    reg [3:0]  r_tid, r_ndig;
    reg [39:0] r_mag;
    reg [4:0]  i;

    // ---- decimal conversion
    wire        conv_start = (state == S_CONV);
    wire        conv_busy, conv_done;
    wire [47:0] bcd;
    bin2dec u_conv (.clk(clk), .rst(rst), .start(conv_start), .value(r_mag),
                    .busy(conv_busy), .done(conv_done), .bcd(bcd));

    // ---- character to draw at position i of the current field
    reg [7:0] ch;
    reg [3:0] nd;
    integer   q, rpos;
    reg [3:0] nib;
    always @(*) begin
        nd = 4'd1;
        for (q = 0; q < 12; q = q + 1)
            if (bcd[4*q +: 4] != 4'd0) nd = q + 1;
        rpos = r_width - 1 - i;
        nib  = 4'd0;
        ch   = " ";
        case (r_kind)
            K_TEXT: ch = text_char(r_tid, i);
            K_HEX: begin
                if (!r_blank) begin
                    nib = r_val[4*(r_ndig - 1 - i) +: 4];
                    ch  = (nib < 4'd10) ? (8'd48 + nib) : (8'd55 + nib);
                end
            end
            default: begin
                if (r_blank)                      ch = " ";
                else if (r_na)                    ch = (rpos == 0) ? "-" : " ";
                else if (rpos < nd)               ch = 8'd48 + bcd[4*rpos +: 4];
                else if (rpos == nd && r_neg)     ch = "-";
                else                              ch = " ";
            end
        endcase
    end

    // ---- main sequencer
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state <= S_IDLE;  dirty <= 1'b1;  g <= 2'd0;  j <= 3'd0;  s <= 3'd0;
            we <= 1'b0;  waddr <= 12'd0;  wdata <= 11'd0;
            r_kind <= K_TEXT;  r_width <= 5'd0;  r_dest <= 12'd0;  r_val <= 40'd0;
            r_color <= 3'd0;  r_blank <= 1'b0;  r_na <= 1'b0;  r_neg <= 1'b0;
            r_tid <= 4'd0;  r_ndig <= 4'd0;  r_mag <= 40'd0;  i <= 5'd0;
            n_ok <= 16'd0;  n_rej <= 16'd0;  cmd_r <= 3'd0;
            for (k = 0; k < 8; k = k + 1) begin
                e_cmd[k] <= 3'd0;  e_a[k] <= 16'd0;  e_b[k] <= 16'd0;
                e_p[k] <= 32'd0;   e_acc[k] <= 40'd0; e_seq[k] <= 16'd0;
            end
        end else begin
            we <= 1'b0;

            case (state)
                S_IDLE: if (dirty) begin
                    dirty <= 1'b0;  g <= 2'd0;  s <= 3'd0;  j <= 3'd0;  state <= S_DESC;
                end

                S_DESC: begin
                    r_kind <= d_kind;  r_width <= d_width;  r_dest <= d_dest;  r_val <= d_val;
                    r_color <= d_color;  r_blank <= d_blank;  r_na <= d_na;
                    r_tid <= d_tid;  r_ndig <= d_ndig;
                    r_neg <= d_val[39];
                    r_mag <= d_val[39] ? (~d_val + 40'd1) : d_val;
                    i <= 5'd0;
                    state <= (d_kind == K_NUM && !d_blank && !d_na) ? S_CONV : S_PRINT;
                end

                S_CONV: state <= S_WAIT;                       // conv_start is high in this state

                S_WAIT: if (conv_done) state <= S_PRINT;

                S_PRINT: begin
                    we    <= 1'b1;
                    waddr <= r_dest + {7'd0, i};
                    wdata <= {r_color, ch};
                    if (i == r_width - 1) begin
                        state <= S_DESC;                       // default: next field
                        case (g)
                            2'd0: begin
                                if (s == 3'd7) begin g <= 2'd1; s <= 3'd0; j <= 3'd0; end
                                else s <= s + 1'b1;
                            end
                            2'd1: begin
                                if (s == 3'd6) begin
                                    s <= 3'd0;
                                    if (j == 3'd7) g <= 2'd2; else j <= j + 1'b1;
                                end else s <= s + 1'b1;
                            end
                            default: begin
                                if (s == 3'd1) state <= S_IDLE; else s <= s + 1'b1;
                            end
                        endcase
                    end else begin
                        i <= i + 1'b1;
                    end
                end

                default: state <= S_IDLE;
            endcase

            // ---- events (written last so they win over the sequencer)
            if (pkt_valid && !busy)
                cmd_r <= pkt_cmd[2:0];

            if (reply_start) begin
                for (k = 7; k > 0; k = k - 1) begin
                    e_cmd[k] <= e_cmd[k-1];  e_a[k] <= e_a[k-1];  e_b[k] <= e_b[k-1];
                    e_p[k]   <= e_p[k-1];    e_acc[k] <= e_acc[k-1];  e_seq[k] <= e_seq[k-1];
                end
                e_cmd[0] <= cmd_r;  e_a[0] <= a_in;  e_b[0] <= b_in;
                e_p[0]   <= prod_in;  e_acc[0] <= acc_in;  e_seq[0] <= n_ok + 16'd1;
                n_ok  <= n_ok + 16'd1;
                dirty <= 1'b1;
            end

            if (err_pulse) begin
                n_rej <= n_rej + 16'd1;
                dirty <= 1'b1;
            end
        end
    end

endmodule
