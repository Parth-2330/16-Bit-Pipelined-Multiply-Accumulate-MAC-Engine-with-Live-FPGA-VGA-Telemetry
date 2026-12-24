// ============================================================================
// Testbench: tb_showcase   (presentation testbench)
//
// Purpose : one self-checking testbench to SHOW the design on presentation day,
//           in the Vivado waveform and in the Tcl console.
//
// What it tests (every result is compared with a software reference model):
//   Section 1  Simple cases      5x2, 5x-2, zero, one, minus one, dot product, MUL / CLEAR / READ
//   Section 2  Extreme cases     -32768 x -32768, 32767 x 32767, -32768 x 32767, alternating bits,
//                                and ALL 36 pairs of {-32768,-32767,-1,0,1,32767}
//   Section 3  Accumulator       growth beyond 32 bits, negative sums, 40-bit wrap after 512 products
//   Section 4  Controller        MUL leaves the accumulator alone, product register persists,
//                                packet while busy is ignored, unknown command, reset in mid-operation
//   Section 5  Pipeline          a new operand pair EVERY clock: latency 3 clocks, throughput 1 MAC/clock,
//                                8-term dot product in 8 clocks, 36 extreme pairs streamed
//   Section 6  Random            500 random commands (extreme values mixed in)
//
// Waveform: run   source showcase_wave.tcl   BEFORE   run all   (it adds organised, labelled signals).
//           'section_name' and 'test_name' show in ASCII what is being tested at every moment.
// ============================================================================
`timescale 1ns / 1ps

module tb_showcase;

    localparam CLK_PERIOD = 10;                 // 100 MHz
    localparam GAP        = 4;                  // idle clocks between commands (keeps the waveform readable)
    localparam NW         = 32;                 // characters in a test name

    localparam [7:0] CMD_MAC = 8'h01, CMD_CLEAR = 8'h02, CMD_MUL = 8'h03, CMD_READ = 8'h04;

    // ------------------------------------------------------------------ clock and reset
    reg clk = 1'b0;
    always #(CLK_PERIOD / 2) clk = ~clk;
    reg rst = 1'b1;

    // ------------------------------------------------------------------ labels shown in the waveform
    reg [8*NW-1:0] test_name;
    reg [8*28-1:0] section_name;

    // =================================================================== PART A: command path
    //   packet (cmd, A, B)  ->  mac_ctrl  ->  pipelined MAC      (what the UART path feeds in the real system)
    reg         pkt_valid = 1'b0;
    reg  [7:0]  pkt_cmd   = 8'd0;
    reg  [15:0] pkt_a     = 16'd0;
    reg  [15:0] pkt_b     = 16'd0;

    wire signed [15:0] mac_a, mac_b;
    wire               mac_en, accum_en, clr_acc, reply_start, busy;
    wire signed [31:0] product;
    wire signed [39:0] acc;

    mac_ctrl u_ctrl (
        .clk(clk), .rst(rst),
        .pkt_valid(pkt_valid), .pkt_cmd(pkt_cmd), .pkt_a(pkt_a), .pkt_b(pkt_b),
        .mac_a(mac_a), .mac_b(mac_b),
        .mac_en(mac_en), .accum_en(accum_en), .clr_acc(clr_acc),
        .reply_start(reply_start), .busy(busy)
    );

    pipelined_mac_16bit_sys u_mac (
        .clk(clk), .rst(rst),
        .mac_en(mac_en), .accum_en(accum_en), .clr_acc(clr_acc),
        .a(mac_a), .b(mac_b), .mult_product(product), .acc_out(acc)
    );

    // =================================================================== PART B: streaming core (section 5)
    reg                core_mac_en, core_accum_en, core_clr;          // set to 0 at 1 ns (see the initial block)
    reg  signed [15:0] core_a, core_b;
    wire signed [31:0] core_product;
    wire signed [39:0] core_acc;

    pipelined_mac_16bit_sys u_core (
        .clk(clk), .rst(rst),
        .mac_en(core_mac_en), .accum_en(core_accum_en), .clr_acc(core_clr),
        .a(core_a), .b(core_b), .mult_product(core_product), .acc_out(core_acc)
    );

    // =================================================================== reference model and scoreboard
    reg signed [31:0] exp_product = 32'sd0;     // expected product register
    reg signed [39:0] exp_acc     = 40'sd0;     // expected accumulator
    reg               check_pulse = 1'b0;       // toggles at every check (marker in the waveform)
    reg               last_ok     = 1'b1;

    integer total_pass = 0, total_fail = 0;
    integer sec_pass = 0, sec_fail = 0, sec_no = 0;
    integer sec_p [1:6];
    integer sec_f [1:6];
    integer reply_count = 0;
    integer cmd_no = 0;

    always @(posedge clk) if (reply_start) reply_count = reply_count + 1;

    task record(input ok);
        begin
            last_ok     = ok;
            check_pulse = ~check_pulse;
            if (ok) begin total_pass = total_pass + 1; sec_pass = sec_pass + 1; end
            else    begin total_fail = total_fail + 1; sec_fail = sec_fail + 1; end
        end
    endtask

    function [8*5-1:0] cname(input [7:0] c);
        case (c)
            CMD_MAC:   cname = "MAC  ";
            CMD_CLEAR: cname = "CLEAR";
            CMD_MUL:   cname = "MUL  ";
            CMD_READ:  cname = "READ ";
            default:   cname = "???  ";
        endcase
    endfunction

    // ------------------------------------------------------------------ section banners
    task begin_section(input integer no, input [8*28-1:0] name);
        begin
            sec_no = no;  sec_pass = 0;  sec_fail = 0;  cmd_no = 0;
            section_name = name;
            $display("");
            $display("=====================================================================================================");
            $display(" SECTION %0d : %0s                                          (starts at %0t)", no, name, $time);
            $display("=====================================================================================================");
        end
    endtask

    task table_header;
        begin
            $display("  #  | test                             | cmd   |      A |      B |      PRODUCT |        ACCUMULATOR | result");
            $display(" ----+----------------------------------+-------+--------+--------+--------------+--------------------+-------");
        end
    endtask

    task end_section;
        begin
            sec_p[sec_no] = sec_pass;
            sec_f[sec_no] = sec_fail;
            if (sec_fail == 0) $display("   -> Section %0d: %0d / %0d checks PASSED", sec_no, sec_pass, sec_pass + sec_fail);
            else               $display("   -> Section %0d: %0d FAILED of %0d checks", sec_no, sec_fail, sec_pass + sec_fail);
        end
    endtask

    // ------------------------------------------------------------------ one command through the controller
    //   verbose = 1 prints a table line, 0 checks silently
    task run_cmd(input [8*NW-1:0] name, input [7:0] c, input signed [15:0] a, input signed [15:0] b, input verbose);
        reg signed [31:0] p;
        reg ok;
        begin
            test_name = name;
            case (c)
                CMD_MAC:   begin p = a * b; exp_product = p; exp_acc = exp_acc + p; end
                CMD_MUL:   begin p = a * b; exp_product = p;                         end
                CMD_CLEAR: begin exp_acc = 40'sd0;                                   end
                default:   ;
            endcase

            @(posedge clk);
            pkt_cmd <= c;  pkt_a <= a;  pkt_b <= b;  pkt_valid <= 1'b1;
            @(posedge clk);
            pkt_valid <= 1'b0;
            @(posedge reply_start);
            #1;
            ok = (product === exp_product) && (acc === exp_acc);
            record(ok);
            cmd_no = cmd_no + 1;

            if (verbose) begin
                if (c == CMD_CLEAR || c == CMD_READ)
                    $display(" %3d | %0s | %0s |      - |      - | %12d | %18d | %0s", cmd_no, name, cname(c),
                             product, acc, ok ? "PASS" : "FAIL");
                else
                    $display(" %3d | %0s | %0s | %6d | %6d | %12d | %18d | %0s", cmd_no, name, cname(c), a, b,
                             product, acc, ok ? "PASS" : "FAIL");
            end
            if (!ok)
                $display("      *** MISMATCH: expected product %0d, accumulator %0d", exp_product, exp_acc);

            repeat (GAP) @(posedge clk);
        end
    endtask

    // ------------------------------------------------------------------ random helper
    integer seed = 32'h0C0FFEE5;
    function signed [15:0] rand_val(input integer dummy);
        integer pick;
        begin
            pick = $random(seed) & 15;
            case (pick)
                0: rand_val = 16'sd0;      1: rand_val = -16'sd32768;
                2: rand_val = 16'sd32767;  3: rand_val = -16'sd1;
                4: rand_val = 16'sd1;      5: rand_val = 16'sh5555;
                6: rand_val = 16'shAAAA;   default: rand_val = $random(seed);
            endcase
        end
    endfunction

    // ------------------------------------------------------------------ streaming storage (section 5)
    reg signed [15:0] sa      [0:63];
    reg signed [15:0] sb      [0:63];
    reg signed [31:0] exp_p   [0:63];
    reg signed [31:0] obs_p   [0:63];
    reg signed [39:0] acc_aft [0:63];
    reg signed [39:0] obs_acc [0:63];
    reg signed [39:0] core_ref_acc;
    integer latency_measured;

    // Stream 'count' operand pairs, ONE PER CLOCK, with mac_en held high.
    // The product of pair k appears 3 clocks later; accum_en is raised for exactly that clock.
    task stream_run(input integer count);
        integer m;
        reg signed [31:0] pp;
        begin
            // flush the pipeline with zeros and clear the accumulator
            @(negedge clk);  core_clr = 1'b1;  core_accum_en = 1'b0;  core_mac_en = 1'b1;  core_a = 0;  core_b = 0;
            repeat (4) @(negedge clk);
            core_clr = 1'b0;  core_ref_acc = 40'sd0;
            latency_measured = -1;

            for (m = 0; m < count + 5; m = m + 1) begin
                @(negedge clk);
                // 1) product of pair (m-3) must be visible now
                if (m >= 3 && m - 3 < count) begin
                    obs_p[m-3] = core_product;
                    record(core_product === exp_p[m-3]);
                    if (latency_measured < 0 && core_product === exp_p[0] && exp_p[0] != 0) latency_measured = m;
                end
                // 2) accumulator after the previous addition
                if (m >= 4 && m - 4 < count) begin
                    obs_acc[m-4] = core_acc;
                    record(core_acc === acc_aft[m-4]);
                end
                // 3) add the product that is valid right now
                core_accum_en = (m >= 3 && m - 3 < count);
                if (m >= 3 && m - 3 < count) begin
                    core_ref_acc = core_ref_acc + exp_p[m-3];
                    acc_aft[m-3] = core_ref_acc;
                end
                // 4) apply the next operand pair
                if (m < count) begin
                    core_a = sa[m];  core_b = sb[m];
                    pp = sa[m] * sb[m];  exp_p[m] = pp;
                end else begin
                    core_a = 0;  core_b = 0;
                end
            end
            core_accum_en = 1'b0;
            @(negedge clk);
            core_mac_en = 1'b0;
        end
    endtask

    // =================================================================== the show
    integer i, j, k;
    reg signed [15:0] ext [0:5];
    reg signed [15:0] ra, rb;
    integer r;
    reg [7:0] rc;
    integer rejected_before;
    reg signed [39:0] acc_before;

    initial begin
        $timeformat(-9, 0, " ns", 10);
        test_name = "reset                           ";   section_name = "RESET                       ";
        #1 core_a = 16'sd0;  core_b = 16'sd0;  core_mac_en = 1'b0;  core_accum_en = 1'b0;  core_clr = 1'b0;
                                                   // an X-to-0 change after time 0 makes the simulator evaluate the Booth logic
        #200 rst = 1'b0;
        repeat (10) @(posedge clk);

        $display("");
        $display("#####################################################################################################");
        $display("#   16-BIT PIPELINED MAC  -  PRESENTATION TESTBENCH  (every result is checked against a reference)    #");
        $display("#####################################################################################################");

        // ============================================================== SECTION 1: simple cases
        begin_section(1, "SIMPLE CASES                ");  table_header;
        run_cmd("5 x 2                           ",                        CMD_MAC,   16'sd5,     16'sd2,      1);
        run_cmd("5 x 2 again: sum keeps growing  ",CMD_MAC,  16'sd5,     16'sd2,      1);
        run_cmd("5 x -2: negative product        ",     CMD_MAC,   16'sd5,    -16'sd2,      1);
        run_cmd("CLEAR the accumulator           ",        CMD_CLEAR, 16'sd0,     16'sd0,      1);
        run_cmd("7 x 8, multiply only            ",         CMD_MUL,   16'sd7,     16'sd8,      1);
        run_cmd("READ: nothing changes           ",        CMD_READ,  16'sd0,     16'sd0,      1);
        run_cmd("100 x 100                       ",                    CMD_MAC,   16'sd100,   16'sd100,    1);
        run_cmd("12345 x 0 = 0                   ",                CMD_MAC,   16'sd12345, 16'sd0,      1);
        run_cmd("0 x -777 = 0                    ",                 CMD_MAC,   16'sd0,    -16'sd777,    1);
        run_cmd("1234 x 1: identity              ",           CMD_MAC,   16'sd1234,  16'sd1,      1);
        run_cmd("1234 x -1: sign flip            ",         CMD_MAC,   16'sd1234, -16'sd1,      1);
        run_cmd("-300 x -300: minus x minus      ",   CMD_MAC,  -16'sd300,  -16'sd300,    1);
        run_cmd("CLEAR                           ",                        CMD_CLEAR, 16'sd0,     16'sd0,      1);
        run_cmd("dot product 3 x 4               ",            CMD_MAC,   16'sd3,     16'sd4,      1);
        run_cmd("dot product -2 x 7              ",           CMD_MAC,  -16'sd2,     16'sd7,      1);
        run_cmd("dot product 5 x -1  (sum = -7)  ",CMD_MAC,  16'sd5,    -16'sd1,      1);
        end_section;

        // ============================================================== SECTION 2: extreme cases
        begin_section(2, "EXTREME CASES               ");  table_header;
        run_cmd("CLEAR                           ",                        CMD_CLEAR, 16'sd0,     16'sd0,      1);
        run_cmd("-32768 x -32768 (largest)       ",    CMD_MUL,  -16'sd32768, -16'sd32768, 1);
        run_cmd("32767 x 32767                   ",                CMD_MUL,   16'sd32767,  16'sd32767, 1);
        run_cmd("-32768 x 32767 (most negative)  ",CMD_MUL, -16'sd32768,  16'sd32767, 1);
        run_cmd("-32767 x -32767                 ",              CMD_MUL,  -16'sd32767, -16'sd32767, 1);
        run_cmd("-32768 x 1                      ",                   CMD_MUL,  -16'sd32768,  16'sd1,     1);
        run_cmd("-32768 x -1 = +32768            ",         CMD_MUL,  -16'sd32768, -16'sd1,     1);
        run_cmd("-32768 x 0                      ",                   CMD_MUL,  -16'sd32768,  16'sd0,     1);
        run_cmd("32767 x -1                      ",                   CMD_MUL,   16'sd32767, -16'sd1,     1);
        run_cmd("0x5555 x 0x5555 (bits 0101..)   ",CMD_MUL,   16'sh5555,   16'sh5555,  1);
        run_cmd("0xAAAA x 0xAAAA (bits 1010..)   ",CMD_MUL,   16'shAAAA,   16'shAAAA,  1);
        run_cmd("0x5555 x 0xAAAA                 ",              CMD_MUL,   16'sh5555,   16'shAAAA,  1);
        run_cmd("16384 x 2 = 32768               ",            CMD_MUL,   16'sd16384,  16'sd2,     1);
        run_cmd("0x3333 x 0xCCCC                 ",              CMD_MUL,   16'sh3333,   16'shCCCC,  1);

        // all 36 pairs of the extreme values, checked silently
        ext[0] = -16'sd32768;  ext[1] = -16'sd32767;  ext[2] = -16'sd1;
        ext[3] = 16'sd0;       ext[4] = 16'sd1;       ext[5] = 16'sd32767;
        j = sec_fail;
        for (i = 0; i < 6; i = i + 1)
            for (k = 0; k < 6; k = k + 1)
                run_cmd("extreme pair (silent)           ", CMD_MUL, ext[i], ext[k], 0);
        $display("   all 36 pairs of {-32768, -32767, -1, 0, 1, 32767}: %0s", (sec_fail == j) ? "36 / 36 PASS" : "FAILURES");
        end_section;

        // ============================================================== SECTION 3: accumulator
        begin_section(3, "ACCUMULATOR                 ");  table_header;
        run_cmd("CLEAR                           ",                        CMD_CLEAR, 16'sd0,      16'sd0,      1);
        run_cmd("1st  (-32768)^2 = 2^30          ",       CMD_MAC,  -16'sd32768, -16'sd32768,  1);
        run_cmd("2nd: reaches 2^31, > 32 bits    ", CMD_MAC,  -16'sd32768, -16'sd32768,  1);
        run_cmd("3rd: still correct in 40 bits   ",CMD_MAC,  -16'sd32768, -16'sd32768,  1);
        run_cmd("CLEAR                           ",                        CMD_CLEAR, 16'sd0,      16'sd0,      1);
        run_cmd("negative sum 1                  ",               CMD_MAC,  -16'sd32768,  16'sd32767,  1);
        run_cmd("negative sum 2                  ",               CMD_MAC,  -16'sd32768,  16'sd32767,  1);
        run_cmd("negative sum 3                  ",               CMD_MAC,  -16'sd32768,  16'sd32767,  1);
        run_cmd("positive then back down         ",      CMD_MAC,   16'sd32767,  16'sd32767,  1);
        run_cmd("CLEAR on a non-zero value       ",    CMD_CLEAR, 16'sd0,      16'sd0,      1);
        run_cmd("CLEAR on zero                   ",                CMD_CLEAR, 16'sd0,      16'sd0,      1);
        $display("   40-bit accumulator: 8 guard bits allow 511 products of 2^30. Product 512 wraps to the minimum.");
        for (i = 1; i <= 600; i = i + 1) begin
            if      (i == 1)   run_cmd("product no. 1 of 600            ",             CMD_MAC, -16'sd32768, -16'sd32768, 1);
            else if (i == 511) run_cmd("product no. 511: last safe one  ",   CMD_MAC, -16'sd32768, -16'sd32768, 1);
            else if (i == 512) run_cmd("product no. 512: WRAPS around   ",CMD_MAC, -16'sd32768, -16'sd32768, 1);
            else if (i == 513) run_cmd("product no. 513: keeps counting ",  CMD_MAC, -16'sd32768, -16'sd32768, 1);
            else if (i == 600) run_cmd("product no. 600 of 600          ",           CMD_MAC, -16'sd32768, -16'sd32768, 1);
            else               run_cmd("wrap test (silent)              ",               CMD_MAC, -16'sd32768, -16'sd32768, 0);
        end
        run_cmd("CLEAR                           ",                        CMD_CLEAR, 16'sd0,      16'sd0,      1);
        end_section;

        // ============================================================== SECTION 4: controller behaviour
        begin_section(4, "CONTROLLER BEHAVIOUR        ");  table_header;
        run_cmd("MAC 6 x 7                       ",                    CMD_MAC,   16'sd6,      16'sd7,      1);
        run_cmd("MUL -5 x 10: acc unchanged      ",   CMD_MUL,  -16'sd5,      16'sd10,     1);
        run_cmd("READ: product kept = -50        ",     CMD_READ,  16'sd0,      16'sd0,      1);
        run_cmd("CLEAR: product register kept    ", CMD_CLEAR, 16'sd0,      16'sd0,      1);
        run_cmd("MAC after clear starts at 0     ",  CMD_MAC,   16'sd9,      16'sd9,      1);

        // a second packet arrives while the first is still running: it must be ignored
        test_name = "packet while busy is ignored    ";
        exp_product = 32'sd3 * 32'sd3;  exp_acc = exp_acc + 40'sd9;
        @(posedge clk);  pkt_cmd <= CMD_MAC;  pkt_a <= 16'sd3;  pkt_b <= 16'sd3;  pkt_valid <= 1'b1;
        @(posedge clk);  pkt_valid <= 1'b0;
        repeat (2) @(posedge clk);
        pkt_cmd <= CMD_MAC;  pkt_a <= 16'sd99;  pkt_b <= 16'sd99;  pkt_valid <= 1'b1;     // ignored
        @(posedge clk);  pkt_valid <= 1'b0;
        @(posedge reply_start);  #1;
        record((product === exp_product) && (acc === exp_acc));
        cmd_no = cmd_no + 1;
        $display(" %3d | %0s | MAC   |      3 |      3 | %12d | %18d | %0s   (99 x 99 was ignored)",
                 cmd_no, test_name, product, acc, last_ok ? "PASS" : "FAIL");
        repeat (GAP + 6) @(posedge clk);

        // unknown command: nothing may happen and no reply may be produced
        test_name = "unknown command 0x77: no effect ";
        rejected_before = reply_count;  acc_before = acc;
        @(posedge clk);  pkt_cmd <= 8'h77;  pkt_a <= 16'sd5;  pkt_b <= 16'sd5;  pkt_valid <= 1'b1;
        @(posedge clk);  pkt_valid <= 1'b0;
        repeat (20) @(posedge clk);
        record((reply_count == rejected_before) && (acc === acc_before) && !busy);
        cmd_no = cmd_no + 1;
        $display(" %3d | %0s | 0x77  |      5 |      5 | %12d | %18d | %0s   (no reply produced)",
                 cmd_no, test_name, product, acc, last_ok ? "PASS" : "FAIL");

        // reset in the middle of an operation
        test_name = "RESET during an operation       ";
        @(posedge clk);  pkt_cmd <= CMD_MAC;  pkt_a <= 16'sd1000;  pkt_b <= 16'sd1000;  pkt_valid <= 1'b1;
        @(posedge clk);  pkt_valid <= 1'b0;
        repeat (2) @(posedge clk);
        rst = 1'b1;
        repeat (3) @(posedge clk);
        rst = 1'b0;
        repeat (3) @(posedge clk);
        exp_product = 32'sd0;  exp_acc = 40'sd0;
        record((product === 32'sd0) && (acc === 40'sd0) && !busy);
        cmd_no = cmd_no + 1;
        $display(" %3d | %0s | RESET |      - |      - | %12d | %18d | %0s   (everything back to 0)",
                 cmd_no, test_name, product, acc, last_ok ? "PASS" : "FAIL");
        repeat (GAP) @(posedge clk);
        run_cmd("works normally after reset      ",   CMD_MAC,   16'sd11,     16'sd11,     1);
        end_section;

        // ============================================================== SECTION 5: pipeline streaming
        begin_section(5, "PIPELINE: 1 MAC PER CLOCK   ");
        $display("   A new operand pair is applied on EVERY clock. The product appears 3 clocks later.");
        test_name = "streaming 1 x 8 ... 8 x 1       ";
        for (i = 0; i < 8; i = i + 1) begin sa[i] = i + 1;  sb[i] = 8 - i;  end
        stream_run(8);
        $display("   pipeline latency  = %0d clocks (input to product)", latency_measured);
        record(latency_measured == 3);
        $display("   throughput        = 1 multiply-accumulate per clock (8 pairs in 8 clocks)");
        $display("   clock | A x B   | product (3 clocks later) | running sum");
        for (i = 0; i < 8; i = i + 1)
            $display("   %3d   | %0d x %0d   | %12d             | %12d", i, sa[i], sb[i], obs_p[i], obs_acc[i]);
        record(obs_acc[7] === 40'sd120);
        $display("   dot product [1..8] . [8..1] = %0d  %0s   (8 clocks; one command at a time needs 6 clocks per MAC)", obs_acc[7],
                 (obs_acc[7] === 40'sd120) ? "PASS" : "FAIL");

        test_name = "streaming 36 extreme pairs      ";
        for (i = 0; i < 6; i = i + 1)
            for (k = 0; k < 6; k = k + 1) begin sa[i*6+k] = ext[i];  sb[i*6+k] = ext[k]; end
        j = sec_fail;
        stream_run(36);
        $display("   36 extreme pairs streamed at 1 per clock: %0s   (final sum = %0d)",
                 (sec_fail == j) ? "all products and sums PASS" : "FAILURES", obs_acc[35]);
        end_section;

        // ============================================================== SECTION 6: random
        begin_section(6, "RANDOM REGRESSION           ");
        $display("   500 random commands (MAC / MUL / READ / CLEAR) with extreme values mixed in ...");
        run_cmd("CLEAR                           ", CMD_CLEAR, 16'sd0, 16'sd0, 0);
        for (i = 0; i < 500; i = i + 1) begin
            r  = $random(seed) & 15;
            ra = rand_val(0);
            rb = rand_val(0);
            test_name = "random command                  ";
            if (r < 9)       rc = CMD_MAC;
            else if (r < 12) rc = CMD_MUL;
            else if (r < 14) rc = CMD_READ;
            else             rc = CMD_CLEAR;
            run_cmd("random command                  ", rc, ra, rb, 0);
        end
        end_section;

        // ============================================================== final scoreboard
        test_name = "DONE                            ";  section_name = "DONE                        ";
        $display("");
        $display("#####################################################################################################");
        $display("#   SCOREBOARD");
        $display("#   1 simple cases            : %4d checks passed, %0d failed", sec_p[1], sec_f[1]);
        $display("#   2 extreme cases           : %4d checks passed, %0d failed", sec_p[2], sec_f[2]);
        $display("#   3 accumulator             : %4d checks passed, %0d failed", sec_p[3], sec_f[3]);
        $display("#   4 controller behaviour    : %4d checks passed, %0d failed", sec_p[4], sec_f[4]);
        $display("#   5 pipeline, 1 MAC / clock : %4d checks passed, %0d failed", sec_p[5], sec_f[5]);
        $display("#   6 random regression       : %4d checks passed, %0d failed", sec_p[6], sec_f[6]);
        $display("#   ------------------------------------------------------------------");
        $display("#   TOTAL                     : %4d checks passed, %0d failed", total_pass, total_fail);
        if (total_fail == 0) $display("#   STATUS: ALL TESTS PASSED");
        else                 $display("#   STATUS: TEST FAILED");
        $display("#####################################################################################################");
        $finish;
    end

endmodule
