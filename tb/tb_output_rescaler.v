// tb_output_rescaler.v - Self-checking unit testbench for rtl/output_rescaler.v (Verilog-2005)
//
// Tests:
//   1. Directed edge cases from project.pdf & IMPLEMENTATION_PLAN.pdf:
//      - Handout examples: (1000,77,9)->150, (6,3,2)->5, (4000,77,9)->255
//      - s = 0 bypass (no s-1 underflow, clamping at 255)
//      - s = 31 maximum shift + 33-bit rounding carry boundary (worst-case K=16)
//      - Exact .5 half boundaries (round up vs just below .5 round down)
//      - Saturation boundary (254.5->255, 255.0->255, 255.5->255, large sums)
//      - Zero inputs (acc=0)
//   2. Randomized sweep across full legal ranges (acc, M in 1..255, s in 0..31)
//      with random valid_in bubbles, en=0 stalls, last_in/col_valid_in tokens,
//      and job_clear flush checks.
//
// Compile & run:
//   iverilog -g2005 -Wall -o tb_rescaler.vvp rtl/output_rescaler.v tb/tb_output_rescaler.v
//   vvp -n tb_rescaler.vvp

`timescale 1ns/1ps

module tb_output_rescaler;

  reg         clk          = 1'b0;
  reg         rst_n        = 1'b0;
  reg         en           = 1'b1;
  reg         job_clear    = 1'b0;
  reg         valid_in     = 1'b0;
  reg  [23:0] acc_in       = 24'd0;
  reg  [7:0]  cfg_m        = 8'd1;
  reg  [4:0]  cfg_s        = 5'd0;
  reg         last_in      = 1'b0;
  reg         col_valid_in = 1'b0;

  wire        valid_out;
  wire [7:0]  px_out;
  wire        last_out;
  wire        col_valid_out;

  output_rescaler dut (
    .clk           (clk),
    .rst_n         (rst_n),
    .en            (en),
    .job_clear     (job_clear),
    .valid_in      (valid_in),
    .acc_in        (acc_in),
    .cfg_m         (cfg_m),
    .cfg_s         (cfg_s),
    .last_in       (last_in),
    .col_valid_in  (col_valid_in),
    .valid_out     (valid_out),
    .px_out        (px_out),
    .last_out      (last_out),
    .col_valid_out (col_valid_out)
  );

  always #5 clk = ~clk;

  integer err_cnt = 0;
  integer test_cnt = 0;
  integer seed = 32'hCAFE_BABE;

  // Golden 2-stage behavioral pipeline mirror
  reg [7:0] g_px_s1, g_px_s2;
  reg       g_v_s1, g_v_s2;
  reg       g_l_s1, g_l_s2;
  reg       g_c_s1, g_c_s2;

  function [7:0] gold_rescale;
    input [23:0] acc;
    input [7:0]  m;
    input [4:0]  s;
    reg [63:0] prod;
    reg [63:0] bias;
    reg [63:0] res;
    begin
      prod = acc * m;
      if (s == 5'd0) begin
        res = prod;
      end else begin
        bias = 64'd1 << (s - 1);
        res  = (prod + bias) >> s;
      end
      gold_rescale = (res > 64'd255) ? 8'd255 : res[7:0];
    end
  endfunction

  task step_and_check;
    input [8*32-1:0] label;
    begin
      @(posedge clk);
      #1;
      if (!rst_n || job_clear) begin
        g_v_s1  = 1'b0; g_v_s2  = 1'b0;
        g_l_s1  = 1'b0; g_l_s2  = 1'b0;
        g_c_s1  = 1'b0; g_c_s2  = 1'b0;
        g_px_s1 = 8'd0; g_px_s2 = 8'd0;
      end else if (en) begin
        g_v_s2  = g_v_s1;
        g_l_s2  = g_l_s1;
        g_c_s2  = g_c_s1;
        if (g_v_s1 && g_c_s1) g_px_s2 = g_px_s1;

        g_v_s1  = valid_in;
        g_l_s1  = last_in;
        g_c_s1  = col_valid_in;
        if (valid_in && col_valid_in) g_px_s1 = gold_rescale(acc_in, cfg_m, cfg_s);
      end

      if ((^px_out === 1'bx) ||
          valid_out     !== g_v_s2 ||
          last_out      !== g_l_s2 ||
          col_valid_out !== g_c_s2 ||
          ((g_v_s2 && g_c_s2) && (px_out !== g_px_s2))) begin
        $display("[FAIL] %0s @%0t: got v=%b l=%b c=%b px=%0d | exp v=%b l=%b c=%b px=%0d (acc=%0d M=%0d s=%0d)",
                 label, $time, valid_out, last_out, col_valid_out, px_out,
                 g_v_s2, g_l_s2, g_c_s2, g_px_s2, acc_in, cfg_m, cfg_s);
        err_cnt = err_cnt + 1;
      end
      test_cnt = test_cnt + 1;
    end
  endtask

  task push_directed;
    input [23:0] a;
    input [7:0]  m;
    input [4:0]  s;
    input        l;
    input        c;
    input [8*32-1:0] label;
    begin
      en           = 1'b1;
      job_clear    = 1'b0;
      valid_in     = 1'b1;
      acc_in       = a;
      cfg_m        = m;
      cfg_s        = s;
      last_in      = l;
      col_valid_in = c;
      step_and_check(label);
    end
  endtask

  integer k, r_val;

  initial begin
    g_v_s1 = 1'b0; g_v_s2 = 1'b0;
    g_l_s1 = 1'b0; g_l_s2 = 1'b0;
    g_c_s1 = 1'b0; g_c_s2 = 1'b0;
    g_px_s1 = 8'd0; g_px_s2 = 8'd0;

    // 1. Reset check
    rst_n = 1'b0;
    step_and_check("reset_0");
    step_and_check("reset_1");
    rst_n = 1'b1;

    // 2. Directed tests (matching project.pdf & extreme boundary cases)
    push_directed(24'd1000,     8'd77,  5'd9,  1'b0, 1'b1, "pdf_ex1");          // -> 150
    push_directed(24'd6,        8'd3,   5'd2,  1'b0, 1'b1, "pdf_ex2_half_up");  // 4.5 -> 5
    push_directed(24'd4000,     8'd77,  5'd9,  1'b0, 1'b1, "pdf_ex3_sat");      // 601.56 -> 255

    // s = 0 bypass cases
    push_directed(24'd0,        8'd255, 5'd0,  1'b0, 1'b1, "s0_zero");          // 0 -> 0
    push_directed(24'd255,      8'd1,   5'd0,  1'b0, 1'b1, "s0_255");           // 255 -> 255
    push_directed(24'd256,      8'd1,   5'd0,  1'b0, 1'b1, "s0_256_sat");       // 256 -> 255
    push_directed(24'd16646400, 8'd255, 5'd0,  1'b0, 1'b1, "s0_max_k16");       // -> 255

    // s = 31 extreme cases (33-bit rounding carry)
    push_directed(24'd16646400, 8'd255, 5'd31, 1'b0, 1'b1, "s31_max_k16");      // 16646400*255/2^31 = 1.976 -> 2
    push_directed(24'd16777215, 8'd255, 5'd31, 1'b0, 1'b1, "s31_max_24b");      // 33b carry boundary -> 2
    push_directed(24'd10737418, 8'd100, 5'd31, 1'b0, 1'b1, "s31_near_half");    // 1073741800 / 2^31 = 0.49999998 -> 0
    push_directed(24'd4194304,  8'd255, 5'd31, 1'b0, 1'b1, "s31_check");
    push_directed(24'd8388608,  8'd128, 5'd31, 1'b0, 1'b1, "s31_exact_half");   // 2^30 / 2^31 = 0.5 -> 1

    // Exact .5 and below-.5 rounding checks
    push_directed(24'd1,        8'd1,   5'd1,  1'b0, 1'b1, "half_0p5");         // 0.5 -> 1
    push_directed(24'd3,        8'd1,   5'd1,  1'b0, 1'b1, "half_1p5");         // 1.5 -> 2
    push_directed(24'd509,      8'd1,   5'd1,  1'b0, 1'b1, "half_254p5");       // 254.5 -> 255
    push_directed(24'd1023,     8'd1,   5'd2,  1'b0, 1'b1, "just_under_256");   // 255.75 -> 255
    push_directed(24'd511,      8'd1,   5'd10, 1'b1, 1'b0, "just_under_0p5");   // 511/1024 -> 0, oob=0, last=1

    // OOB GLS X-propagation block check (valid_in=1, col_valid_in=0, acc_in=X, last_in=1)
    push_directed(24'hXX_XXXX, 8'd77,  5'd9,  1'b1, 1'b0, "oob_x_block");

    // Drain pipeline
    valid_in = 1'b0; last_in = 1'b0; col_valid_in = 1'b0; acc_in = 24'd0;
    step_and_check("drain_0");
    step_and_check("drain_1");

    // 3. Stall (en = 0) mid-pipeline test
    push_directed(24'd12345,    8'd77,  5'd9,  1'b0, 1'b1, "stall_pre0");
    push_directed(24'd54321,    8'd33,  5'd11, 1'b1, 1'b1, "stall_pre1");
    en = 1'b0;
    acc_in = 24'd999999; valid_in = 1'b1; // Must be ignored while en=0
    step_and_check("stall_hold_0");
    step_and_check("stall_hold_1");
    step_and_check("stall_hold_2");
    en = 1'b1; valid_in = 1'b0; last_in = 1'b0; col_valid_in = 1'b0;
    step_and_check("stall_rel_0");
    step_and_check("stall_rel_1");

    // 4. job_clear test while pipeline is occupied
    push_directed(24'd777, 8'd15, 5'd4, 1'b1, 1'b1, "pre_clear");
    job_clear = 1'b1;
    step_and_check("job_clear_pulse");
    job_clear = 1'b0;
    valid_in = 1'b0;
    step_and_check("post_clear");

    // 5. Randomized sweep (2000 beats with stalls, bubbles, and random M, s)
    for (k = 0; k < 2000; k = k + 1) begin
      r_val = $random(seed) & 32'h7fffffff;
      if ((r_val % 100) < 15) begin
        // Stall cycle
        en = 1'b0;
      end else begin
        en           = 1'b1;
        valid_in     = ((r_val % 10) < 8);
        acc_in       = $random(seed) & 24'hFF_FFFF;
        cfg_m        = 1 + (($random(seed) & 32'h7fffffff) % 255);
        cfg_s        = $random(seed) & 5'h1F;
        last_in      = (($random(seed) & 32'h7fffffff) % 50 == 0);
        col_valid_in = ($random(seed) & 1'b1);
      end
      step_and_check("rand_sweep");
    end

    en = 1'b1; valid_in = 1'b0; last_in = 1'b0; col_valid_in = 1'b0;
    step_and_check("final_drain_0");
    step_and_check("final_drain_1");

    if (err_cnt == 0) begin
      $display("PASS: tb_output_rescaler passed %0d checks with 0 errors.", test_cnt);
    end else begin
      $display("FAIL: tb_output_rescaler finished with %0d errors out of %0d checks.", err_cnt, test_cnt);
    end
    $finish;
  end

endmodule

