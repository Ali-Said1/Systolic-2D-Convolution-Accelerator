// tb_ctrl_top.v - Self-checking unit testbench for rtl/ctrl_top.v (Verilog-2005)
//
// Tests:
//   1. Reset contract: ready == 0 while !rst_n, ready == 1 after reset.
//   2. Job handshake & config latch: job_start/job_clear pulse on start && ready,
//      ready drops during ST_RUN, O = N - K + 1, cyc_to_next_lm computed cleanly.
//   3. Early compute & circular guard: tile_start waits until rows_written >= row0 + K,
//      active_row0 (row0_cur) updates on each tile_start, compute_active asserts.
//   4. Shadow drain hazard guard:
//      - K = 3 (T_krow = 12, cyc_to_next_lm = 29): delays tile_start until drain_rem_cyc < 29.
//      - K = 16 (T_krow = 24, cyc_to_next_lm = 378): 0-bubble overlap (drain_rem_cyc < 378).
//   5. Row-0 drain sequencer: 32-beat drain for normal rows, early stop at cfg_o_m1[5:1]
//      on final row with res_last_in=1, exact col_valid_a/b masking, shift_up pulses on
//      pair_sel == 3, global_stall freeze, and back-to-back job restart on done_in.
//
// Compile & run:
//   iverilog -g2005 -Wall -o tb_ctrl.vvp rtl/ctrl_top.v tb/tb_ctrl_top.v && vvp -n tb_ctrl.vvp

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
  wire [6:0] cfg_n_q;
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
    .cfg_n_q          (cfg_n_q),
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
    check_bit(job_clear, 1'b1, "job_clear_comb");

    @(posedge clk); #1;
    start = 1'b0;
    check_bit(ready, 1'b0, "ready_low_in_run");
    if (cfg_n_q !== 7'd16 || cfg_k_q !== 5'd3 || cfg_m_q !== 8'd77 || cfg_s_q !== 5'd9) begin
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

    // Simulate w_last_mac of Tile 0: loads drain_rem_cyc = 54
    // With K=3 (cyc_to_next_lm = 29), tile_start MUST stay gated until drain_rem_cyc < 29
    rows_written = 7'd16;
    w_last_mac   = 1'b1;
    @(posedge clk); #1;
    w_last_mac = 1'b0;
    tile_ready = 1'b1;
    #1;
    check_bit(tile_start, 1'b0, "k3_hazard_blocks_early_tile1");

    // Advance 21 cycles to tile_drain_ready
    repeat (21) begin
      @(posedge clk); #1;
    end
    tile_drain_ready = 1'b1;
    @(posedge clk); #1; // drain_active becomes 1; drain_rem_cyc = 32
    tile_drain_ready = 1'b0;
    check_bit(res_valid_in, 1'b1, "drain_started");
    check_bit(tile_start, 1'b0, "k3_hazard_still_blocks_at_32");

    // Run drain beats 0..31; verify global_stall freezes everything and shift_up fires 8 times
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
      check_bit(res_last_in, 1'b0, "not_last_row_no_res_last");
      if (shift_up) shift_cnt = shift_cnt + 1;
      beat_cnt = beat_cnt + 1;
      @(posedge clk); #1;
      // Tile 1 becomes eligible at beat 4 (drain_rem_cyc == 28 < 29) and is accepted on beat 5's posedge;
      // drop mock tile_ready right after acceptance.
      if (dut.next_fetch_row0 == 6'd2) tile_ready = 1'b0;
    end
    if (beat_cnt !== 32 || shift_cnt !== 8) begin
      $display("[FAIL] Row0 drain beats=%0d (exp 32), shifts=%0d (exp 8)", beat_cnt, shift_cnt);
      err_cnt = err_cnt + 1;
    end

    // Finish Row 1 drain (Tile 1 was accepted during Row 0 drain)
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
          // Last row (O=14 -> cols 12,13 on beat 6): res_last_in must assert here and stop drain!
          check_bit(res_last_in, 1'b1, "final_row_res_last_in");
          check_bit(res_col_valid_a, 1'b1, "final_row_col12");
          check_bit(res_col_valid_b, 1'b1, "final_row_col13");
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

    // Assert done_in -> returns to ST_IDLE on next posedge
    done_in = 1'b1;
    @(posedge clk); #1;
    done_in = 1'b0;
    check_bit(ready, 1'b1, "ready_back_after_done");

    // ------------------------------------------------------------------
    // 3. Job 2 (no reset!): N=64, K=16 -> K >= 5 must allow 0-bubble overlap!
    // ------------------------------------------------------------------
    cfg_image_size  = 7'd64;
    cfg_kernel_size = 5'd16;
    cfg_scale       = 8'd255;
    cfg_shift       = 5'd31;
    start           = 1'b1;
    rows_written    = 7'd64;
    @(posedge clk); #1;
    start = 1'b0;
    check_bit(tile_start, 1'b1, "k16_tile0_start");
    @(posedge clk); #1;

    // w_last_mac pulses at cyc_to_next_lm (378) -> wait 6 cycles as pixel_serializer does
    w_last_mac = 1'b1;
    @(posedge clk); #1;
    w_last_mac = 1'b0;
    repeat (6) begin @(posedge clk); #1; end
    // With drain_rem_cyc = 48 < cyc_to_next_lm (378), tile 1 MUST start immediately!
    check_bit(tile_start, 1'b1, "k16_zero_bubble_overlap_tile1");

    if (err_cnt == 0) begin
      $display("PASS: tb_ctrl_top passed all checks with 0 errors.");
    end else begin
      $display("FAIL: tb_ctrl_top finished with %0d errors.", err_cnt);
    end
    $finish;
  end

endmodule
