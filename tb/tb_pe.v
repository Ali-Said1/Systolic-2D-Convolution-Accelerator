// tb_pe.v - Self-checking unit testbench for rtl/pe.v (Verilog-2005)
`timescale 1ns/1ps

module tb_pe;

  reg         clk = 1'b0;
  reg         rst_n = 1'b0;
  reg         en = 1'b0;
  reg         job_clear = 1'b0;
  reg         valid_in = 1'b0;
  reg         last_mac_in = 1'b0;
  reg         shift_up = 1'b0;
  reg  [7:0]  px_in = 8'd0;
  reg  [7:0]  w_in = 8'd0;
  reg  [23:0] drain_in = 24'd0;

  wire        valid_out;
  wire        last_mac_out;
  wire [7:0]  px_out;
  wire [7:0]  w_out;
  wire [23:0] drain_out;

  pe dut (
    .clk(clk),
    .rst_n(rst_n),
    .en(en),
    .job_clear(job_clear),
    .valid_in(valid_in),
    .last_mac_in(last_mac_in),
    .shift_up(shift_up),
    .px_in(px_in),
    .w_in(w_in),
    .drain_in(drain_in),
    .valid_out(valid_out),
    .last_mac_out(last_mac_out),
    .px_out(px_out),
    .w_out(w_out),
    .drain_out(drain_out)
  );

  always #5 clk = ~clk;

  integer err_cnt = 0;
  integer i;
  integer seed = 32'h13572468;

  // Golden behavioral state for checks
  reg [23:0] g_acc;
  reg [23:0] g_drain;
  reg [7:0]  g_px_out;
  reg [7:0]  g_w_out;
  reg        g_valid_out;
  reg        g_last_out;

  reg        g_dp_known = 1'b0;

  task check_outputs;
    input [8*48-1:0] label;
    begin
      if (valid_out !== g_valid_out ||
          last_mac_out !== g_last_out ||
          (g_dp_known &&
           (px_out !== g_px_out ||
            w_out !== g_w_out ||
            drain_out !== g_drain))) begin
        $display("[FAIL] %0s @%0t: got v=%b l=%b px=%0d w=%0d dr=%0d | exp v=%b l=%b px=%0d w=%0d dr=%0d",
                 label, $time, valid_out, last_mac_out, px_out, w_out, drain_out,
                 g_valid_out, g_last_out, g_px_out, g_w_out, g_drain);
        err_cnt = err_cnt + 1;
      end
    end
  endtask

  task step_and_check;
    input [8*48-1:0] label;
    reg [23:0] next_sum;
    begin
      @(posedge clk);
      #1;
      next_sum = g_acc + (valid_in ? (px_in * w_in) : 24'd0);
      if (!rst_n || job_clear) begin
        g_acc       = 24'd0;
        g_valid_out = 1'b0;
        g_last_out  = 1'b0;
      end else if (en) begin
        g_valid_out = valid_in;
        g_last_out  = last_mac_in;
        if (valid_in && last_mac_in) begin
          g_acc = 24'd0;
        end else if (valid_in) begin
          g_acc = next_sum;
        end
      end
      // Datapath registers (px_out, w_out, drain_reg) ignore rst_n & job_clear
      if (en) begin
        g_px_out = px_in;
        g_w_out  = w_in;
        if (valid_in && last_mac_in) begin
          g_drain = next_sum;
        end else if (shift_up) begin
          g_drain = drain_in;
        end
        g_dp_known = 1'b1;
      end
      check_outputs(label);
    end
  endtask

  task drive_idle;
    begin
      en          = 1'b1;
      job_clear   = 1'b0;
      valid_in    = 1'b0;
      last_mac_in = 1'b0;
      shift_up    = 1'b0;
      px_in       = 8'd0;
      w_in        = 8'd0;
      drain_in    = 24'd0;
    end
  endtask

  initial begin
    g_acc = 24'd0; g_drain = 24'd0;
    g_px_out = 8'd0; g_w_out = 8'd0;
    g_valid_out = 1'b0; g_last_out = 1'b0;

    // ------------------------------------------------------------------
    // Test 1: Async reset clears all outputs immediately and across clk
    // ------------------------------------------------------------------
    rst_n = 1'b0;
    en = 1'b1; valid_in = 1'b1; last_mac_in = 1'b1;
    px_in = 8'd200; w_in = 8'd100; drain_in = 24'd999;
    #2;
    check_outputs("T1_async_rst");
    step_and_check("T1_sync_during_rst");

    @(negedge clk);
    rst_n = 1'b1;
    drive_idle();
    step_and_check("T1_post_rst_idle");
    $display("[PASS] Test 1: Async reset");

    // ------------------------------------------------------------------
    // Test 2: Hand-computed dot products (Fig 1 = 6, then 9-term sum)
    // ------------------------------------------------------------------
    // 4-term sum: 1*1 + 2*2 + 4*0 + 1*1 = 6
    @(negedge clk); en = 1'b1; valid_in = 1'b1; last_mac_in = 1'b0; px_in = 8'd1; w_in = 8'd1;
    step_and_check("T2_fig1_0");
    @(negedge clk); px_in = 8'd2; w_in = 8'd2;
    step_and_check("T2_fig1_1");
    @(negedge clk); px_in = 8'd4; w_in = 8'd0;
    step_and_check("T2_fig1_2");
    @(negedge clk); last_mac_in = 1'b1; px_in = 8'd1; w_in = 8'd1;
    step_and_check("T2_fig1_3_last");
    if (drain_out !== 24'd6) begin
      $display("[FAIL] Test 2a: expected drain_out=6, got %0d", drain_out);
      err_cnt = err_cnt + 1;
    end

    // Immediately start 9-term sum on very next cycle (acc must have cleared)
    // 9 * (10 * 3) = 270
    for (i = 0; i < 9; i = i + 1) begin
      @(negedge clk);
      valid_in    = 1'b1;
      last_mac_in = (i == 8) ? 1'b1 : 1'b0;
      px_in       = 8'd10;
      w_in        = 8'd3;
      step_and_check("T2_9term");
    end
    if (drain_out !== 24'd270) begin
      $display("[FAIL] Test 2b: expected drain_out=270, got %0d", drain_out);
      err_cnt = err_cnt + 1;
    end
    $display("[PASS] Test 2: Hand-computed dot products & back-to-back tile");

    // ------------------------------------------------------------------
    // Test 3: Idle padding cycles (valid_in=0, non-zero operands)
    // ------------------------------------------------------------------
    @(negedge clk); valid_in = 1'b1; last_mac_in = 1'b0; px_in = 8'd7; w_in = 8'd5; // acc = 35
    step_and_check("T3_pre_pad");
    @(negedge clk); valid_in = 1'b0; last_mac_in = 1'b1; px_in = 8'd255; w_in = 8'd255; // must hop, NOT add/snapshot
    step_and_check("T3_pad_0");
    @(negedge clk); valid_in = 1'b0; last_mac_in = 1'b0; px_in = 8'd123; w_in = 8'd45;
    step_and_check("T3_pad_1");
    @(negedge clk); valid_in = 1'b1; last_mac_in = 1'b1; px_in = 8'd2; w_in = 8'd3; // acc = 35 + 6 = 41
    step_and_check("T3_post_pad_last");
    if (drain_out !== 24'd41) begin
      $display("[FAIL] Test 3: expected drain_out=41, got %0d", drain_out);
      err_cnt = err_cnt + 1;
    end
    $display("[PASS] Test 3: Idle valid_in=0 padding cycles");

    // ------------------------------------------------------------------
    // Test 4: Global stall (en=0) freezes everything cleanly
    // ------------------------------------------------------------------
    @(negedge clk); drive_idle();
    valid_in = 1'b1; px_in = 8'd11; w_in = 8'd12; // acc = 132
    step_and_check("T4_before_stall");
    for (i = 0; i < 5; i = i + 1) begin
      @(negedge clk);
      en          = 1'b0;
      valid_in    = 1'b1;
      last_mac_in = 1'b1;
      shift_up    = 1'b1;
      px_in       = 8'd250 - i;
      w_in        = 8'd99;
      drain_in    = 24'hABCDEF;
      step_and_check("T4_stalled");
    end
    @(negedge clk);
    en = 1'b1; valid_in = 1'b1; last_mac_in = 1'b1; shift_up = 1'b0;
    px_in = 8'd5; w_in = 8'd4; // acc = 132 + 20 = 152
    step_and_check("T4_unstall_last");
    if (drain_out !== 24'd152) begin
      $display("[FAIL] Test 4: expected drain_out=152, got %0d", drain_out);
      err_cnt = err_cnt + 1;
    end
    $display("[PASS] Test 4: Global stall freeze & resume");

    // ------------------------------------------------------------------
    // Test 5: Simultaneous accumulation + shadow shift_up
    // ------------------------------------------------------------------
    @(negedge clk); drive_idle();
    valid_in = 1'b1; px_in = 8'd9; w_in = 8'd9; // acc = 81
    shift_up = 1'b1; drain_in = 24'd123456;
    step_and_check("T5_simul_mac_shift");
    if (drain_out !== 24'd123456) begin
      $display("[FAIL] Test 5: shift_up failed during accumulation, got %0d", drain_out);
      err_cnt = err_cnt + 1;
    end
    @(negedge clk);
    shift_up = 1'b0; valid_in = 1'b1; last_mac_in = 1'b1; px_in = 8'd1; w_in = 8'd19; // acc = 81 + 19 = 100
    step_and_check("T5_finish_acc");
    if (drain_out !== 24'd100) begin
      $display("[FAIL] Test 5b: acc disturbed by shift_up, expected 100, got %0d", drain_out);
      err_cnt = err_cnt + 1;
    end
    $display("[PASS] Test 5: Simultaneous accumulation + shift_up");

    // ------------------------------------------------------------------
    // Test 6: Worst-case K=16 max sum (256 * 255 * 255 = 16,646,400)
    // ------------------------------------------------------------------
    for (i = 0; i < 256; i = i + 1) begin
      @(negedge clk);
      en          = 1'b1;
      shift_up    = 1'b0;
      valid_in    = 1'b1;
      last_mac_in = (i == 255) ? 1'b1 : 1'b0;
      px_in       = 8'd255;
      w_in        = 8'd255;
      step_and_check("T6_max_k16");
    end
    if (drain_out !== 24'd16646400) begin
      $display("[FAIL] Test 6: expected 16646400, got %0d", drain_out);
      err_cnt = err_cnt + 1;
    end
    $display("[PASS] Test 6: Worst-case K=16 sum (16,646,400 < 2^24-1)");

    // ------------------------------------------------------------------
    // Test 7: Synchronous job_clear mid-accumulation
    // ------------------------------------------------------------------
    @(negedge clk); drive_idle();
    valid_in = 1'b1; px_in = 8'd50; w_in = 8'd50;
    step_and_check("T7_before_clear");
    @(negedge clk);
    job_clear = 1'b1; valid_in = 1'b1; px_in = 8'd77; w_in = 8'd88;
    step_and_check("T7_during_clear");
    @(negedge clk);
    job_clear = 1'b0; valid_in = 1'b1; last_mac_in = 1'b1; px_in = 8'd3; w_in = 8'd4;
    step_and_check("T7_after_clear");
    if (drain_out !== 24'd12) begin
      $display("[FAIL] Test 7: job_clear leaked old acc, expected 12, got %0d", drain_out);
      err_cnt = err_cnt + 1;
    end
    $display("[PASS] Test 7: Synchronous job_clear");

    // ------------------------------------------------------------------
    // Test 8: 500-cycle randomized golden comparison
    // ------------------------------------------------------------------
    for (i = 0; i < 500; i = i + 1) begin
      @(negedge clk);
      en          = (($random(seed) & 32'h7) != 0);       // ~87.5% enabled
      job_clear   = (($random(seed) & 32'h3f) == 0);      // rare job_clear
      valid_in    = (($random(seed) & 32'h3) != 0);       // ~75% valid
      last_mac_in = (($random(seed) & 32'h7) == 0);       // ~12.5% last_mac
      shift_up    = (($random(seed) & 32'h3) == 0);       // ~25% shift_up
      px_in       = $random(seed) & 8'hff;
      w_in        = $random(seed) & 8'hff;
      drain_in    = $random(seed) & 24'hffffff;
      step_and_check("T8_rand");
    end
    $display("[PASS] Test 8: 500-cycle randomized stress");

    if (err_cnt == 0) begin
      $display("=== tb_pe: ALL 8 TESTS PASSED (0 errors) ===");
    end else begin
      $display("=== tb_pe: FAILED with %0d errors ===", err_cnt);
    end
    $finish;
  end

endmodule
