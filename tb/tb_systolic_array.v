// tb_systolic_arr.v - Self-checking unit testbench for rtl/systolic_arr.v (Verilog-2005)
//
// Tests 2D convolution on the 8x8 Output-Stationary systolic array using
// 1x64 row-strip tiling:
//   - Test 1: N=16, K=3 small image convolution (Row 0 and Row 1 back-to-back)
//   - Test 2: N=64, K=2 wide row convolution (63/64 PEs active) with en=0 stalls
//             and job_clear verification

`timescale 1ns/1ps

module tb_systolic_arr;

  reg          clk = 1'b0;
  reg          rst_n = 1'b0;
  reg          en = 1'b0;
  reg          job_clear = 1'b0;
  reg          shift_up = 1'b0;
  reg  [63:0]  px_west = 64'd0;
  reg  [63:0]  w_north = 64'd0;
  reg  [7:0]   valid_north = 8'd0;
  reg  [7:0]   last_mac_north = 8'd0;

  wire [191:0] drain_north_out;
  wire         tile_drain_ready;

  systolic_arr dut (
    .clk              (clk),
    .rst_n            (rst_n),
    .en               (en),
    .job_clear        (job_clear),
    .shift_up         (shift_up),
    .px_west          (px_west),
    .w_north          (w_north),
    .valid_north      (valid_north),
    .last_mac_north   (last_mac_north),
    .drain_north_out  (drain_north_out),
    .tile_drain_ready (tile_drain_ready)
  );

  always #5 clk = ~clk;

  // Storage for test image (up to 64x64) and kernel (up to 16x16)
  reg [7:0]  img  [0:63][0:63];
  reg [7:0]  kern [0:15][0:15];
  reg [23:0] gold [0:63];

  integer err_cnt = 0;
  integer r_idx, c_idx, u_idx, v_idx;

  // Task: compute golden 1D output row for image row `out_r`
  task compute_golden_row;
    input integer N;
    input integer K;
    input integer out_r;
    integer col, u, v, n_out;
    reg [23:0] sum;
    begin
      n_out = N - K + 1;
      for (col = 0; col < 64; col = col + 1) begin
        if (col < n_out) begin
          sum = 24'd0;
          for (u = 0; u < K; u = u + 1) begin
            for (v = 0; v < K; v = v + 1) begin
              sum = sum + img[out_r + u][col + v] * kern[u][v];
            end
          end
          gold[col] = sum;
        end else begin
          gold[col] = 24'd0;
        end
      end
    end
  endtask

  // Task: feed one 1x64 row-strip tile (output row `out_r`), wait for
  // tile_drain_ready, drain upward 8 rows, and compare against gold[0..n_out-1].
  task run_and_check_row_tile;
    input integer N;
    input integer K;
    input integer out_r;
    input integer do_stall_test;
    integer total_cycles, t, i, j;
    integer tp, tw, u_p, p, u_w, v_w, col_px;
    integer n_out, drain_row, pe_lin;
    reg [23:0] got_val;
    reg        seen_drain_ready;
    begin
      n_out        = N - K + 1;
      total_cycles = K * (K + 7) + 14;
      seen_drain_ready = 1'b0;

      compute_golden_row(N, K, out_r);

      for (t = 0; t < total_cycles; t = t + 1) begin
        // Optional mid-wave stall check (hold en=0 for 2 cycles)
        if (do_stall_test && (t == 5)) begin
          en = 1'b0;
          @(posedge clk); #1;
          @(posedge clk); #1;
          en = 1'b1;
        end

        shift_up = 1'b0;
        en       = 1'b1;

        // Drive west edge pixels (row i skewed by i cycles)
        for (i = 0; i < 8; i = i + 1) begin
          tp = t - i;
          if (tp >= 0 && tp < K * (K + 7)) begin
            u_p    = tp / (K + 7);
            p      = tp % (K + 7);
            col_px = 8 * i + p;
            if (col_px < N)
              px_west[8*i +: 8] = img[out_r + u_p][col_px];
            else
              px_west[8*i +: 8] = 8'd0;
          end else begin
            px_west[8*i +: 8] = 8'd0;
          end
        end

        // Drive north edge weights & tokens (col j skewed by 2*j cycles)
        for (j = 0; j < 8; j = j + 1) begin
          tw = t - 2 * j;
          if (tw >= 0 && tw < K * (K + 7)) begin
            u_w = tw / (K + 7);
            v_w = tw % (K + 7);
            if (v_w < K) begin
              w_north[8*j +: 8] = kern[u_w][v_w];
              valid_north[j]    = 1'b1;
              last_mac_north[j] = ((u_w == K - 1) && (v_w == K - 1)) ? 1'b1 : 1'b0;
            end else begin
              w_north[8*j +: 8] = 8'd0;
              valid_north[j]    = 1'b0;
              last_mac_north[j] = 1'b0;
            end
          end else begin
            w_north[8*j +: 8] = 8'd0;
            valid_north[j]    = 1'b0;
            last_mac_north[j] = 1'b0;
          end
        end

        @(posedge clk);
        #1;
        if (tile_drain_ready === 1'b1) begin
          seen_drain_ready = 1'b1;
        end
      end

      // Clear feed inputs before upward drain
      px_west        = 64'd0;
      w_north        = 64'd0;
      valid_north    = 8'd0;
      last_mac_north = 8'd0;

      if (!seen_drain_ready) begin
        $display("[FAIL] Row %0d (N=%0d,K=%0d): tile_drain_ready never pulsed!", out_r, N, K);
        err_cnt = err_cnt + 1;
      end

      // Upward drain: Row 0 is already on drain_north_out before first shift_up
      for (drain_row = 0; drain_row < 8; drain_row = drain_row + 1) begin
        for (j = 0; j < 8; j = j + 1) begin
          pe_lin  = 8 * drain_row + j;
          got_val = drain_north_out[24*j +: 24];
          if (pe_lin < n_out) begin
            if (got_val !== gold[pe_lin]) begin
              $display("[FAIL] Row %0d col %0d (PE %0d,%0d): got %0d, expected %0d",
                       out_r, pe_lin, drain_row, j, got_val, gold[pe_lin]);
              err_cnt = err_cnt + 1;
            end
          end
        end
        shift_up = 1'b1;
        @(posedge clk);
        #1;
      end
      shift_up = 1'b0;
    end
  endtask

  initial begin
    // Reset pulse
    rst_n = 1'b0;
    en    = 1'b0;
    @(posedge clk);
    @(posedge clk);
    #1;
    rst_n = 1'b1;
    en    = 1'b1;

    // ------------------------------------------------------------------
    // Test 1: Small Matrix Convolution (N=16, K=3), Rows 0 and 1
    // ------------------------------------------------------------------
    $display("--- Test 1: N=16, K=3 (Row 0 and Row 1 back-to-back) ---");
    for (r_idx = 0; r_idx < 16; r_idx = r_idx + 1)
      for (c_idx = 0; c_idx < 16; c_idx = c_idx + 1)
        img[r_idx][c_idx] = (r_idx * 3 + c_idx + 1) & 8'hFF;

    kern[0][0] = 8'd1; kern[0][1] = 8'd2; kern[0][2] = 8'd1;
    kern[1][0] = 8'd0; kern[1][1] = 8'd3; kern[1][2] = 8'd0;
    kern[2][0] = 8'd2; kern[2][1] = 8'd1; kern[2][2] = 8'd2;

    run_and_check_row_tile(16, 3, 0, 0);
    run_and_check_row_tile(16, 3, 1, 0);

    // ------------------------------------------------------------------
    // Test 2: job_clear + Wide Row (N=64, K=2 -> 63/64 PEs) + en=0 Stall
    // ------------------------------------------------------------------
    $display("--- Test 2: job_clear + N=64, K=2 (63 outputs) with en=0 stall ---");
    job_clear = 1'b1;
    @(posedge clk);
    #1;
    job_clear = 1'b0;

    for (r_idx = 0; r_idx < 4; r_idx = r_idx + 1)
      for (c_idx = 0; c_idx < 64; c_idx = c_idx + 1)
        img[r_idx][c_idx] = ((r_idx * 17 + c_idx * 5 + 7) & 8'hFF);

    kern[0][0] = 8'd4; kern[0][1] = 8'd7;
    kern[1][0] = 8'd2; kern[1][1] = 8'd9;

    run_and_check_row_tile(64, 2, 0, 1);

    // ------------------------------------------------------------------
    // Summary
    // ------------------------------------------------------------------
    if (err_cnt == 0) begin
      $display("PASS: tb_systolic_arr passed all checks with 0 errors.");
    end else begin
      $display("FAIL: tb_systolic_arr finished with %0d errors.", err_cnt);
    end
    $finish;
  end

endmodule
