// ============================================================================
// Testbench: tb_result_tx
// Description: Tests result_tx connected to uart_tx.
//   An INDEPENDENT monitor watches the tx wire like a PC, rebuilds every byte
//   and compares it with the expected 9-byte reply.
//   Checks: byte order (MSB first), signed values, snapshot stability (the MAC
//   values are changed right after 'start' and must NOT affect the reply),
//   busy flag, back-to-back replies, and that tx_start never fires while
//   uart_tx is busy.
// ============================================================================
`timescale 1ns / 1ps

module tb_result_tx;

    localparam CLKS_PER_BIT = 868;
    localparam CLK_PERIOD   = 10;
    localparam BIT_PERIOD   = CLKS_PER_BIT * CLK_PERIOD;
    localparam NUM_REPLIES  = 7;
    localparam NUM_BYTES    = 9 * NUM_REPLIES;
    localparam EXPECTED     = 2 * NUM_BYTES + NUM_REPLIES + 1;

    reg         clk   = 1'b0;
    reg         rst   = 1'b1;
    reg         start = 1'b0;
    reg  [31:0] product = 32'd0;
    reg  [39:0] acc     = 40'd0;

    wire        tx_start, tx_busy, tx_done, tx, busy;
    wire [7:0]  tx_data;

    result_tx dut (
        .clk(clk), .rst(rst), .start(start), .product(product), .acc(acc),
        .tx_start(tx_start), .tx_data(tx_data), .tx_busy(tx_busy), .tx_done(tx_done),
        .busy(busy)
    );

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk(clk), .rst(rst), .tx_start(tx_start), .tx_data(tx_data),
        .tx(tx), .tx_busy(tx_busy), .tx_done(tx_done)
    );

    always #(CLK_PERIOD / 2) clk = ~clk;

    integer pass = 0, fail = 0;

    // handshake rule: tx_start must never fire while uart_tx is busy
    always @(posedge clk)
        if (tx_start && tx_busy) begin
            fail = fail + 1;
            $display("[%0t] FAIL: tx_start asserted while uart_tx busy", $time);
        end

    // ------------------------------------------------------------------------
    // Expected bytes
    // ------------------------------------------------------------------------
    reg [7:0] exp [0:NUM_BYTES-1];
    integer   n_exp = 0;

    // ------------------------------------------------------------------------
    // Independent monitor: rebuilds bytes from the tx wire
    // ------------------------------------------------------------------------
    integer   i, idx = 0;
    reg [7:0] captured;

    always @(negedge tx) begin
        #(BIT_PERIOD / 2);
        for (i = 0; i < 8; i = i + 1) begin
            #(BIT_PERIOD);
            captured[i] = tx;
        end
        if (idx < NUM_BYTES && captured === exp[idx]) pass = pass + 1;
        else begin
            fail = fail + 1;
            $display("[%0t] FAIL: byte %0d (reply %0d, position %0d) got 0x%h expected 0x%h",
                     $time, idx, idx / 9, idx % 9, captured, (idx < NUM_BYTES) ? exp[idx] : 8'hxx);
        end
        #(BIT_PERIOD);
        if (tx === 1'b1) pass = pass + 1;
        else begin fail = fail + 1; $display("[%0t] FAIL: stop bit low", $time); end
        idx = idx + 1;
    end

    // ------------------------------------------------------------------------
    // Send one reply
    // ------------------------------------------------------------------------
    task send_reply(input [31:0] p, input [39:0] a);
        begin
            exp[n_exp+0] = p[31:24]; exp[n_exp+1] = p[23:16];
            exp[n_exp+2] = p[15:8];  exp[n_exp+3] = p[7:0];
            exp[n_exp+4] = a[39:32]; exp[n_exp+5] = a[31:24];
            exp[n_exp+6] = a[23:16]; exp[n_exp+7] = a[15:8];
            exp[n_exp+8] = a[7:0];
            n_exp = n_exp + 9;

            @(posedge clk);
            product <= p;  acc <= a;  start <= 1'b1;
            @(posedge clk);
            start   <= 1'b0;
            product <= ~p; acc <= ~a;         // MAC values change: reply must not change
            repeat (2) @(posedge clk);
            if (busy === 1'b1) pass = pass + 1;
            else begin fail = fail + 1; $display("[%0t] FAIL: busy not HIGH during reply", $time); end
            wait (busy === 1'b0);              // reply fully sent
            @(posedge clk);
            $display("[%0t] reply %0d sent: product=%0d acc=%0d (%02h %02h %02h %02h | %02h %02h %02h %02h %02h)",
                     $time, (n_exp / 9) - 1, $signed(p), $signed(a),
                     p[31:24], p[23:16], p[15:8], p[7:0], a[39:32], a[31:24], a[23:16], a[15:8], a[7:0]);
        end
    endtask

    initial begin
        $timeformat(-9, 0, " ns", 10);
        #100 rst = 1'b0;
        #200;

        send_reply(-32'sd50,           40'sd10);                 // MUL -5 x 10 after acc = 10
        send_reply(32'sd1073741824,    40'sd1073741824);         // -32768 x -32768
        send_reply(-32'sd1073709056,   -40'sd32767);             // negative product and accumulator
        send_reply(32'sd0,             40'sd0);                  // all zero
        #(BIT_PERIOD * 2);
        send_reply(-32'sd42000,        -40'sd42000);             // 1200 x (-35), worked example
        send_reply(32'hDEADBEEF,       40'h1122334455);          // every byte different: tests order
        #(BIT_PERIOD * 2);
        send_reply(32'sd12,            -40'sd2);                 // dot product step

        #(BIT_PERIOD * 3);

        if (idx === NUM_BYTES) pass = pass + 1;
        else begin fail = fail + 1; $display("FAIL: %0d bytes sent, expected %0d", idx, NUM_BYTES); end

        $display("==============================================");
        $display(" RESULT_TX TEST RESULT: %0d checks passed, %0d failed", pass, fail);
        if (fail == 0 && pass == EXPECTED) $display(" STATUS: ALL TESTS PASSED");
        else $display(" STATUS: TEST FAILED (expected %0d passing checks)", EXPECTED);
        $display("==============================================");
        $finish;
    end

endmodule
