// Testbench: bin2dec against $display of the decimal value (checked in Python via the log)
`timescale 1ns / 1ps
module tb_bin2dec;
    reg clk = 0, rst = 1, start = 0;
    reg [39:0] value = 0;
    wire busy, done;
    wire [47:0] bcd;
    bin2dec dut (.clk(clk), .rst(rst), .start(start), .value(value), .busy(busy), .done(done), .bcd(bcd));
    always #5 clk = ~clk;

    integer pass = 0, fail = 0, k;
    reg [39:0] vals [0:11];
    reg [47:0] expect_bcd;
    integer d;
    reg [39:0] t;

    task convert(input [39:0] v);
        begin
            @(posedge clk); value <= v; start <= 1;
            @(posedge clk); start <= 0;
            repeat (2) @(posedge clk);          // let 'done' clear before waiting for the new one
            wait (done === 1'b1);
            @(posedge clk);
            // build the expected BCD with plain division
            t = v;
            for (d = 0; d < 12; d = d + 1) begin
                expect_bcd[4*d +: 4] = t % 10;
                t = t / 10;
            end
            if (bcd === expect_bcd) pass = pass + 1;
            else begin fail = fail + 1; $display("FAIL: %0d -> %h expected %h", v, bcd, expect_bcd); end
        end
    endtask

    initial begin
        vals[0] = 0; vals[1] = 1; vals[2] = 9; vals[3] = 10; vals[4] = 99; vals[5] = 12345;
        vals[6] = 32768; vals[7] = 1073741824; vals[8] = 3221225472;
        vals[9] = 40'h7FFFFFFFFF; vals[10] = 40'h8000000000; vals[11] = 40'hFFFFFFFFFF;
        #100 rst = 0;
        repeat (3) @(posedge clk);
        for (k = 0; k < 12; k = k + 1) convert(vals[k]);
        for (k = 0; k < 300; k = k + 1) convert({$random, $random} & 40'hFFFFFFFFFF);
        $display("BIN2DEC: %0d passed, %0d failed", pass, fail);
        $finish;
    end
endmodule
