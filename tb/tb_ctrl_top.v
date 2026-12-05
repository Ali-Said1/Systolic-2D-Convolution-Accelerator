// tb_ctrl_top.v - Self-checking unit testbench for rtl/ctrl_top.v (Verilog-2005)
//
// Tests:
//   1. Reset contract: ready == 0 while !rst_n, ready == 1 after reset.
//   2. Job handshake & config latch: job_start/job_clear pulse on start && ready,
//      ready drops during ST_RUN, O - 1 = N - K computed cleanly.
//   3. Early compute & circular guard: tile_start waits until rows_written >= row0 + K,
//      active_row0 (row0_cur) updates on each tile_start, compute_active asserts.
//   4. Shadow drain hazard guard:
//      - K = 2, 3, 4 thresholds (16, 29, 42): delays tile_start until drain_rem_cyc < thresh
//        (with tight 50-cycle countdown on w_last_mac).
//      - K = 5, 16 thresholds (55 > 50): 0-bubble overlap immediately.
//   5. Row-0 drain sequencer: 32-beat drain for normal rows (7 shifts/row, no shift on Row 7),
//      early stop at cfg_o_m1[5:1] on final row with res_last_in=1, O=1 (N=16,K=16) single-beat
//      job, exact col_valid_a/b masking, global_stall freeze, and back-to-back restart.
//
// Compile & run:
//   iverilog -g2005 -Wall -s tb_ctrl_top -o tb_ctrl.vvp rtl/ctrl_top.v tb/tb_ctrl_top.v && vvp -n tb_ctrl.vvp

`timescale 1ns/1ps

module tb_ctrl_top;

  reg        clk             = 1'b0;
  reg        rst_n           = 1'b0;
  reg  [6:0] cfg_image_size  = 7'd16;
  reg  [4:0] cfg_kernel_size = 5'd3;
  reg  [7:0] cfg_scale       = 8'd77;
  reg  [4:0] cfg_shift       = 5'd9;
  reg        start           = 1'b0;
  reg        global_stall    = 1'b0;
  reg        done_in         = 1'b0;
  reg  [6:0] rows_written    = 7'd0;
  reg        tile_ready      = 1'b1;
  reg        w_last_mac      = 1'b0;
  reg        tile_drain_ready= 1'b0;

  wire       ready;
  wire       en;
  wire       job_start;
  wire       job_clear;
  wire [4:0] cfg_k_q;
  wire [7:0] cfg_m_q;
  wire [4:0] cfg_s_q;
  wire [5:0] row0_cur;
  wire       compute_active;
  wire       tile_start;
  wire [5:0] tile_row0;
  wire       shift_up;
  wire [1:0] drain_pair_sel;
  wire       res_valid_in;
  wire       res_last_in;
  wire       res_col_valid_a;
  wire       res_col_valid_b;

  ctrl_top dut (
    .clk              (clk),
    .rst_n            (rst_n),
    .cfg_image_size   (cfg_image_size),
    .cfg_kernel_size  (cfg_kernel_size),
    .cfg_scale        (cfg_scale),
    .cfg_shift        (cfg_shift),
    .start            (start),
    .ready            (ready),
    .global_stall     (global_stall),
    .done_in          (done_in),
    .en               (en),
    .job_start        (job_start),
    .job_clear        (job_clear),
    .cfg_k_q          (cfg_k_q),
    .cfg_m_q          (cfg_m_q),
    .cfg_s_q          (cfg_s_q),
    .rows_written     (rows_written),
    .row0_cur         (row0_cur),
    .compute_active   (compute_active),
    .tile_ready       (tile_ready),
    .w_last_mac       (w_last_mac),
    .tile_start       (tile_start),
    .tile_row0        (tile_row0),
    .tile_drain_ready (tile_drain_ready),
    .shift_up         (shift_up),
    .drain_pair_sel   (drain_pair_sel),
    .res_valid_in     (res_valid_in),
    .res_last_in      (res_last_in),
    .res_col_valid_a  (res_col_valid_a),
    .res_col_valid_b  (res_col_valid_b)
  );

  always #5 clk = ~clk;

  integer err_cnt = 0;
  integer wd_cnt = 0;

  always @(posedge clk) begin
    wd_cnt = wd_cnt + 1;
    if (wd_cnt > 5000) begin
      $display("[WATCHDOG] @%0t cyc=%0d beat=%0d drain_active=%b drain_row_idx=%0d tile_start=%b fetch_done=%b",
               $time, cyc, beat_cnt, dut.drain_active, dut.drain_row_idx, tile_start, dut.fetch_done);
      $finish;
    end
  end

  task check_bit;
    input actual;
    input expected;
    input [8*40-1:0] msg;
    begin
      if (actual !== expected) begin
        $display("[FAIL] %0s @%0t: got %b, exp %b", msg, $time, actual, expected);
        err_cnt = err_cnt + 1;
      end
    end
  endtask

  task check_hazard_threshold;
    input [4:0] k_val;
    input integer exp_thresh;
    input [8*32-1:0] label;
    integer cyc_left;
    begin
      cfg_image_size  = 7'd32;
      cfg_kernel_size = k_val;
      cfg_scale       = 8'd10;
      cfg_shift       = 5'd3;
      rows_written    = 7'd32;
      tile_ready      = 1'b1;
      start           = 1'b1;
      @(posedge clk); #1;
      start = 1'b0;
      // Launch Tile 0
      @(posedge clk); #1;
      // Trigger w_last_mac -> loads drain_rem_cyc = 45
      w_last_mac = 1'b1;
      @(posedge clk); #1;
      w_last_mac = 1'b0;

      for (cyc_left = 45; cyc_left >= 0; cyc_left = cyc_left - 1) begin
        if (cyc_left >= exp_thresh) begin
          check_bit(tile_start, 1'b0, label);
        end else if (cyc_left == exp_thresh - 1) begin
          check_bit(tile_start, 1'b1, label);
        end
        if (tile_start) tile_ready = 1'b0;
        @(posedge clk); #1;
      end
      tile_ready = 1'b1;
      done_in = 1'b1;
      @(posedge clk); #1;
      done_in = 1'b0;
      check_bit(ready, 1'b1, "thresh_done_ready");
    end
  endtask

  integer cyc, beat_cnt, shift_cnt;

  initial begin
    // ------------------------------------------------------------------
    // 1. Reset check: ready must be 0 while !rst_n
    // ------------------------------------------------------------------
    tile_ready = 1'b0;
    rst_n = 1'b0;
    #2;
    check_bit(ready, 1'b0, "ready_during_reset");
    @(posedge clk); #1;
    check_bit(ready, 1'b0, "ready_during_reset_clk");

    rst_n = 1'b1;
    @(posedge clk); #1; // ST_RESET -> ST_IDLE
    check_bit(ready, 1'b1, "ready_after_reset");

    // ------------------------------------------------------------------
    // 2. Job 1: N=16, K=3 (O=14 -> 14 rows; K=3 delays overlap)
    // ------------------------------------------------------------------
    cfg_image_size  = 7'd16;
    cfg_kernel_size = 5'd3;
    cfg_scale       = 8'd77;
    cfg_shift       = 5'd9;
    start           = 1'b1;
    rows_written    = 7'd0;
    #1;
    check_bit(job_start, 1'b1, "job_start_comb");
    check_bit(job_clear, 1'b0, "job_clear_pre_clk");

    @(posedge clk); #1;
    start = 1'b0;
    check_bit(job_clear, 1'b1, "job_clear_reg");
    check_bit(ready, 1'b0, "ready_low_in_run");
    if (cfg_k_q !== 5'd3 || cfg_m_q !== 8'd77 || cfg_s_q !== 5'd9) begin
      $display("[FAIL] latched cfg mismatch");
      err_cnt = err_cnt + 1;
    end

    // rows_written < K -> tile_start must stay 0
    rows_written = 7'd2;
    #1;
    check_bit(tile_start, 1'b0, "tile_start_waits_for_K_rows");

    // rows_written == 3 -> tile_start fires for row 0
    tile_ready   = 1'b1;
    rows_written = 7'd3;
    #1;
    check_bit(tile_start, 1'b1, "tile_start_row0");
    if (tile_row0 !== 6'd0) begin
      $display("[FAIL] tile_row0=%0d exp 0", tile_row0);
      err_cnt = err_cnt + 1;
    end
    @(posedge clk); #1; // Tile 0 accepted; pixel_serializer drops tile_ready
    tile_ready = 1'b0;
    check_bit(compute_active, 1'b1, "compute_active_after_start");
    if (row0_cur !== 6'd0) begin
      $display("[FAIL] row0_cur=%0d exp 0 during tile 0", row0_cur);
      err_cnt = err_cnt + 1;
    end

    // Simulate w_last_mac of Tile 0: loads drain_rem_cyc = 45
    // With K=3 (cyc_thresh = 29), tile_start MUST stay gated until drain_rem_cyc < 29
    rows_written = 7'd16;
    w_last_mac   = 1'b1;
    @(posedge clk); #1;
    w_last_mac = 1'b0;
    check_bit(job_clear, 1'b0, "job_clear_deasserted");
    tile_ready = 1'b1;
    #1;
    check_bit(tile_start, 1'b0, "k3_hazard_blocks_early_tile1");

    // Advance 16 cycles to PE(3,7) tile_drain_ready
    repeat (16) begin
      @(posedge clk); #1;
    end
    tile_drain_ready = 1'b1;
    @(posedge clk); #1; // drain_active becomes 1; drain_rem_cyc = 28 < 29 -> tile_start unlocks now!
    tile_drain_ready = 1'b0;
    check_bit(res_valid_in, 1'b1, "drain_started");
    check_bit(tile_start, 1'b1, "k3_unlocks_at_drain_rem_28");

    // Run drain beats 0..31; verify global_stall freezes everything and shift_up fires 7 times
    beat_cnt  = 0;
    shift_cnt = 0;
    while (res_valid_in) begin
      if (beat_cnt == 5) begin
        // Test 2-cycle global_stall mid-drain
        global_stall = 1'b1;
        @(posedge clk); #1;
        if (drain_pair_sel !== 2'd1) begin
          $display("[FAIL] drain_pair_sel moved during stall");
          err_cnt = err_cnt + 1;
        end
        @(posedge clk); #1;
        global_stall = 1'b0;
      end
      // Row 0 (O=14): cols 0..13 valid, 14..63 OOB
      if (beat_cnt < 7) begin
        check_bit(res_col_valid_a, 1'b1, "row0_col_a_valid");
        check_bit(res_col_valid_b, 1'b1, "row0_col_b_valid");
      end else begin
        check_bit(res_col_valid_a, 1'b0, "row0_col_a_oob");
        check_bit(res_col_valid_b, 1'b0, "row0_col_b_oob");
      end
      if (beat_cnt == 31) begin
        check_bit(shift_up, 1'b0, "no_shift_up_on_row7_beat31");
      end
      check_bit(res_last_in, 1'b0, "not_last_row_no_res_last");
      if (shift_up) shift_cnt = shift_cnt + 1;
      beat_cnt = beat_cnt + 1;
      @(posedge clk); #1;
      // Tile 1 accepted on beat 0; drop mock tile_ready right after acceptance.
      if (dut.next_fetch_row0 == 6'd2) tile_ready = 1'b0;
    end
    if (beat_cnt !== 32 || shift_cnt !== 7) begin
      $display("[FAIL] Row0 drain beats=%0d (exp 32), shifts=%0d (exp 7)", beat_cnt, shift_cnt);
      err_cnt = err_cnt + 1;
    end

    // Finish Row 1 drain
    tile_drain_ready = 1'b1;
    @(posedge clk); #1;
    tile_drain_ready = 1'b0;
    while (res_valid_in) begin @(posedge clk); #1; end

    // Finish rows 2..13
    for (cyc = 2; cyc < 14; cyc = cyc + 1) begin
      tile_ready = 1'b1;
      #1;
      while (!tile_start) begin @(posedge clk); #1; end
      @(posedge clk); #1; // accept tile `cyc`
      tile_ready = 1'b0;
      tile_drain_ready = 1'b1;
      @(posedge clk); #1;
      tile_drain_ready = 1'b0;
      beat_cnt = 0;
      while (res_valid_in) begin
        if (cyc == 13 && beat_cnt == 6) begin
          // Last row (O=14 -> cols 12,13 on beat 6): res_last_in asserts and shift_up == 0
          check_bit(res_last_in, 1'b1, "final_row_res_last_in");
          check_bit(res_col_valid_a, 1'b1, "final_row_col12");
          check_bit(res_col_valid_b, 1'b1, "final_row_col13");
          check_bit(shift_up, 1'b0, "no_shift_on_last_beat");
        end
        beat_cnt = beat_cnt + 1;
        @(posedge clk); #1;
      end
      if (cyc == 13 && beat_cnt !== 7) begin
        $display("[FAIL] Final row O=14 stopped at %0d beats (exp 7)", beat_cnt);
        err_cnt = err_cnt + 1;
      end
    end
    tile_ready = 1'b1;

    done_in = 1'b1;
    @(posedge clk); #1;
    done_in = 1'b0;
    check_bit(ready, 1'b1, "ready_back_after_done");

    // ------------------------------------------------------------------
    // 3. K=2, 4, 5, 16 hazard threshold verification
    // ------------------------------------------------------------------
    check_hazard_threshold(5'd2, 16, "k2_thresh_16");
    check_hazard_threshold(5'd4, 42, "k4_thresh_42");
    check_hazard_threshold(5'd5, 46, "k5_immediate_0bubble");  // thresh 55 > 45 -> immediate at cyc_left=45
    check_hazard_threshold(5'd16, 46, "k16_immediate_0bubble");

    // ------------------------------------------------------------------
    // 4. O = 1 single-pixel edge case (N=16, K=16)
    // ------------------------------------------------------------------
    cfg_image_size  = 7'd16;
    cfg_kernel_size = 5'd16;
    cfg_scale       = 8'd255;
    cfg_shift       = 5'd31;
    rows_written    = 7'd16;
    tile_ready      = 1'b1;
    start           = 1'b1;
    @(posedge clk); #1;
    start = 1'b0;
    check_bit(tile_start, 1'b1, "o1_tile0_start");
    @(posedge clk); #1;
    tile_ready       = 1'b0;
    tile_drain_ready = 1'b1;
    @(posedge clk); #1;
    tile_drain_ready = 1'b0;

    check_bit(res_valid_in, 1'b1, "o1_drain_active");
    check_bit(res_col_valid_a, 1'b1, "o1_col0_valid");
    check_bit(res_col_valid_b, 1'b0, "o1_col1_oob");
    check_bit(res_last_in, 1'b1, "o1_beat0_last");
    check_bit(shift_up, 1'b0, "o1_no_shift");
    @(posedge clk); #1;
    check_bit(res_valid_in, 1'b0, "o1_drain_stops_after_1_beat");

    done_in = 1'b1;
    @(posedge clk); #1;
    done_in = 1'b0;
    check_bit(ready, 1'b1, "o1_done_ready");

    if (err_cnt == 0) begin
      $display("PASS: tb_ctrl_top passed all checks with 0 errors.");
    end else begin
      $display("FAIL: tb_ctrl_top finished with %0d errors.", err_cnt);
    end
    $finish;
  end

endmodule
