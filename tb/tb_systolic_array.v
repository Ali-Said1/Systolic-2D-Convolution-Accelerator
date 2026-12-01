// tb_systolic_array.v - Self-checking unit testbench for rtl/systolic_array.v (Verilog-2005)
//
// Tests 2D convolution on the 8x8 Output-Stationary systolic array + 14-stage
// weight skew chain + Row-0 4:1 pair drain mux:
//   - T1: N=16, K=3 (T_krow=12) with OVERLAPPED Row-0 32-cycle drain + Row-1 MACs
//   - T2: N=64, K=16 (T_krow=24) worst-case 24-bit max values (255*255*256 = 16,646,400)
//   - T3: N=64, K=16 (T_krow=24) pseudo-random image/kernel (49 valid outputs)
//   - T4: N=64, K=2 (T_krow=12, 63/64 PEs) with en=0 stalls during compute & drain
//   - T5: Mid-flight job_clear abort (non-zero acc, drain_reg, weight pipe) + clean K=3

`timescale 1ns/1ps

module tb_systolic_array;

  reg         clk;
  reg         rst_n;
  reg         en;
  reg         job_clear;
  reg  [63:0] px_bus;
  reg  [7:0]  w_byte;
  reg         w_valid;
  reg         w_last_mac;
  reg         shift_up;
  reg  [1:0]  drain_pair_sel;

  wire [23:0] drain_pair_a;
  wire [23:0] drain_pair_b;
  wire        tile_drain_ready;

  systolic_array dut (
    .clk              (clk),
    .rst_n            (rst_n),
    .en               (en),
    .job_clear        (job_clear),
    .px_bus           (px_bus),
    .w_byte           (w_byte),
    .w_valid          (w_valid),
    .w_last_mac       (w_last_mac),
    .shift_up         (shift_up),
    .drain_pair_sel   (drain_pair_sel),
    .drain_pair_a     (drain_pair_a),
    .drain_pair_b     (drain_pair_b),
    .tile_drain_ready (tile_drain_ready)
  );

  initial clk = 1'b0;
  always #5 clk = ~clk;

  reg [7:0]  img  [0:63][0:63];
  reg [7:0]  kern [0:15][0:15];
  reg [23:0] gold0 [0:63];
  reg [23:0] gold1 [0:63];

  integer err_cnt;

  function integer get_t_krow;
    input integer k_val;
    begin
      get_t_krow = 4 * ((k_val + 10) / 4);
    end
  endfunction

  task compute_golden_row;
    input integer N;
    input integer K;
    input integer out_r;
    input integer target_bank; // 0->gold0, 1->gold1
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
          if (target_bank == 0) gold0[col] = sum;
          else                  gold1[col] = sum;
        end else begin
          if (target_bank == 0) gold0[col] = 24'd0;
          else                  gold1[col] = 24'd0;
        end
      end
    end
  endtask

  task apply_reset;
    begin
      @(negedge clk);
      rst_n          = 1'b0;
      en             = 1'b1;
      job_clear      = 1'b0;
      px_bus         = 64'd0;
      w_byte         = 8'd0;
      w_valid        = 1'b0;
      w_last_mac     = 1'b0;
      shift_up       = 1'b0;
      drain_pair_sel = 2'd0;
      repeat (3) @(negedge clk);
      rst_n = 1'b1;
      @(negedge clk);
    end
  endtask

  // Helper: drive scalar weight & skewed pixels for one tile relative cycle `tl`
  task drive_tile_cycle;
    input integer N;
    input integer K;
    input integer out_r;
    input integer tl;
    integer t_krow, t_tile, i, tp, u_p, p, col_px, u_w, v_w;
    begin
      t_krow = get_t_krow(K);
      t_tile = K * t_krow;

      if ((tl >= 0) && (tl < t_tile)) begin
        u_w = tl / t_krow;
        v_w = tl % t_krow;
        if (v_w < K) begin
          w_byte     = kern[u_w][v_w];
          w_valid    = 1'b1;
          w_last_mac = ((u_w == K - 1) && (v_w == K - 1)) ? 1'b1 : 1'b0;
        end else begin
          w_byte     = 8'd0;
          w_valid    = 1'b0;
          w_last_mac = 1'b0;
        end
      end else begin
        w_byte     = 8'd0;
        w_valid    = 1'b0;
        w_last_mac = 1'b0;
      end

      for (i = 0; i < 8; i = i + 1) begin
        tp = tl - i;
        if ((tp >= 0) && (tp < t_tile)) begin
          u_p    = tp / t_krow;
          p      = tp % t_krow;
          col_px = 8 * i + p;
          if (col_px < N) px_bus[8*i +: 8] = img[out_r + u_p][col_px];
          else            px_bus[8*i +: 8] = 8'd0;
        end else begin
          px_bus[8*i +: 8] = 8'd0;
        end
      end
    end
  endtask

  // Single-tile runner (with optional en=0 stalls during both compute & drain)
  task run_single_tile;
    input [8*28-1:0] tname;
    input integer    N;
    input integer    K;
    input integer    out_r;
    input integer    do_stalls;

    integer t_krow, t_tile, t0_last, drain_start, total_sim;
    integer t, drain_cyc, d_row, d_pair, lin_a, lin_b, n_out;
    integer seen_ready, drain_checks;
    reg [23:0] hold_a, hold_b;
    reg        hold_ready;
    begin
      n_out       = N - K + 1;
      t_krow      = get_t_krow(K);
      t_tile      = K * t_krow;
      t0_last     = (K - 1) * t_krow + (K - 1);
      drain_start = t0_last + 19; // Row 0 ready on t0+19..22, PE(7,7) captures at t0+21
      total_sim   = drain_start + 32;
      seen_ready  = 0;
      drain_checks = 0;

      compute_golden_row(N, K, out_r, 0);

      for (t = 0; t < total_sim; t = t + 1) begin
        // Optional stall test: freeze 2 cycles during compute & 2 cycles during drain
        if (do_stalls && ((t == 7) || (t == (drain_start + 6)))) begin
          hold_a     = drain_pair_a;
          hold_b     = drain_pair_b;
          hold_ready = tile_drain_ready;

          en             = 1'b0;
          shift_up       = 1'b1; // Must be ignored while en=0!
          px_bus         = 64'hFFFF_FFFF_FFFF_FFFF;
          w_byte         = 8'hFF;
          w_valid        = 1'b1;
          w_last_mac     = 1'b1;
          repeat (2) begin
            @(posedge clk);
            #1;
            if ((drain_pair_a !== hold_a) || (drain_pair_b !== hold_b) ||
                (tile_drain_ready !== hold_ready)) begin
              $display("[FAIL] %0s: state changed while en=0 at t=%0d", tname, t);
              err_cnt = err_cnt + 1;
            end
            @(negedge clk);
          end
          en = 1'b1;
        end

        // Drive inputs on negedge clk before upcoming posedge
        drive_tile_cycle(N, K, out_r, t);

        if ((t >= drain_start) && (t < drain_start + 32)) begin
          drain_cyc      = t - drain_start;
          d_row          = drain_cyc / 4;
          d_pair         = drain_cyc % 4;
          drain_pair_sel = d_pair[1:0];
          shift_up       = (d_pair == 3) ? 1'b1 : 1'b0;

          // Check Row-0 drain_pair_a/b BEFORE posedge clk shifts to next row
          #1;
          lin_a = d_row * 8 + d_pair * 2;
          lin_b = lin_a + 1;
          if ((lin_a < n_out) && (drain_pair_a !== gold0[lin_a])) begin
            $display("[FAIL] %0s out[%0d] got=%0d exp=%0d (t=%0d)",
                     tname, lin_a, drain_pair_a, gold0[lin_a], t);
            err_cnt = err_cnt + 1;
          end
          if ((lin_b < n_out) && (drain_pair_b !== gold0[lin_b])) begin
            $display("[FAIL] %0s out[%0d] got=%0d exp=%0d (t=%0d)",
                     tname, lin_b, drain_pair_b, gold0[lin_b], t);
            err_cnt = err_cnt + 1;
          end
          drain_checks = drain_checks + 1;
        end else begin
          drain_pair_sel = 2'd0;
          shift_up       = 1'b0;
        end

        @(posedge clk);
        #1;
        if (tile_drain_ready === 1'b1) begin
          seen_ready = seen_ready + 1;
        end
        @(negedge clk);
      end

      px_bus         = 64'd0;
      w_byte         = 8'd0;
      w_valid        = 1'b0;
      w_last_mac     = 1'b0;
      shift_up       = 1'b0;
      drain_pair_sel = 2'd0;

      if (seen_ready !== 1) begin
        $display("[FAIL] %0s: expected tile_drain_ready once, saw %0d", tname, seen_ready);
        err_cnt = err_cnt + 1;
      end else if (drain_checks !== 32) begin
        $display("[FAIL] %0s: expected 32 drain checks, ran %0d", tname, drain_checks);
        err_cnt = err_cnt + 1;
      end else begin
        $display("[PASS] %0s (N=%0d K=%0d T_krow=%0d out_r=%0d n_out=%0d)",
                 tname, N, K, t_krow, out_r, n_out);
      end
    end
  endtask

  // T1: Overlapped Row-0 32-cycle drain + Row-1 MAC accumulation simultaneously
  task run_t1_overlapped_drain;
    integer t_krow, t0_last, drain0_start, tile1_start, drain1_start, total_sim;
    integer t, drain_cyc, d_row, d_pair, lin_a, lin_b;
    integer checks0, checks1, prev_err;
    begin
      prev_err     = err_cnt;
      t_krow       = get_t_krow(3); // 12
      t0_last      = 2 * t_krow + 2; // 26
      drain0_start = t0_last + 19;   // 45..76 (32 cycles)
      tile1_start  = 51;             // Overlaps drain0[45..76]! Tile1 last_mac at 51+26=77 > 76
      drain1_start = tile1_start + t0_last + 19; // 96..127
      total_sim    = drain1_start + 32;
      checks0      = 0;
      checks1      = 0;

      compute_golden_row(16, 3, 0, 0);
      compute_golden_row(16, 3, 1, 1);

      for (t = 0; t < total_sim; t = t + 1) begin
        // Active feeds from Tile 0 [0..35] and Tile 1 [51..86] never overlap in cycle time
        if (t < tile1_start) begin
          drive_tile_cycle(16, 3, 0, t);
        end else begin
          drive_tile_cycle(16, 3, 1, t - tile1_start);
        end

        if ((t >= drain0_start) && (t < drain0_start + 32)) begin
          drain_cyc      = t - drain0_start;
          d_row          = drain_cyc / 4;
          d_pair         = drain_cyc % 4;
          drain_pair_sel = d_pair[1:0];
          shift_up       = (d_pair == 3) ? 1'b1 : 1'b0;
          #1;
          lin_a = d_row * 8 + d_pair * 2;
          lin_b = lin_a + 1;
          if ((lin_a < 14) && (drain_pair_a !== gold0[lin_a])) begin
            $display("[FAIL] T1_overlap tile0 out[%0d] got=%0d exp=%0d (t=%0d)",
                     lin_a, drain_pair_a, gold0[lin_a], t);
            err_cnt = err_cnt + 1;
          end
          if ((lin_b < 14) && (drain_pair_b !== gold0[lin_b])) begin
            $display("[FAIL] T1_overlap tile0 out[%0d] got=%0d exp=%0d (t=%0d)",
                     lin_b, drain_pair_b, gold0[lin_b], t);
            err_cnt = err_cnt + 1;
          end
          checks0 = checks0 + 1;
        end else if ((t >= drain1_start) && (t < drain1_start + 32)) begin
          drain_cyc      = t - drain1_start;
          d_row          = drain_cyc / 4;
          d_pair         = drain_cyc % 4;
          drain_pair_sel = d_pair[1:0];
          shift_up       = (d_pair == 3) ? 1'b1 : 1'b0;
          #1;
          lin_a = d_row * 8 + d_pair * 2;
          lin_b = lin_a + 1;
          if ((lin_a < 14) && (drain_pair_a !== gold1[lin_a])) begin
            $display("[FAIL] T1_overlap tile1 out[%0d] got=%0d exp=%0d (t=%0d)",
                     lin_a, drain_pair_a, gold1[lin_a], t);
            err_cnt = err_cnt + 1;
          end
          if ((lin_b < 14) && (drain_pair_b !== gold1[lin_b])) begin
            $display("[FAIL] T1_overlap tile1 out[%0d] got=%0d exp=%0d (t=%0d)",
                     lin_b, drain_pair_b, gold1[lin_b], t);
            err_cnt = err_cnt + 1;
          end
          checks1 = checks1 + 1;
        end else begin
          drain_pair_sel = 2'd0;
          shift_up       = 1'b0;
        end

        @(posedge clk);
        #1;
        @(negedge clk);
      end

      px_bus         = 64'd0;
      w_byte         = 8'd0;
      w_valid        = 1'b0;
      w_last_mac     = 1'b0;
      shift_up       = 1'b0;
      drain_pair_sel = 2'd0;

      if ((err_cnt == prev_err) && (checks0 == 32) && (checks1 == 32)) begin
        $display("[PASS] T1_overlap_K3 (N=16 K=3 T_krow=12, Row0 drain [45..76] overlapped Row1 compute [51..])");
      end
    end
  endtask

  // T5: Mid-flight job_clear while acc, drain_reg, and 14-stage w_pipe are non-zero
  task run_t5_job_clear;
    integer t, p;
    begin
      for (r_idx = 0; r_idx < 16; r_idx = r_idx + 1)
        for (c_idx = 0; c_idx < 16; c_idx = c_idx + 1)
          img[r_idx][c_idx] = 8'd200;
      for (u_idx = 0; u_idx < 3; u_idx = u_idx + 1)
        for (v_idx = 0; v_idx < 3; v_idx = v_idx + 1)
          kern[u_idx][v_idx] = 8'd50;

      // Drive halfway into a K=3 tile with non-zero weights & pixels, then abort
      for (t = 0; t < 29; t = t + 1) begin
        drive_tile_cycle(16, 3, 0, t);
        @(posedge clk);
        #1;
        @(negedge clk);
      end

      // Now PE(0,0) has snapshotted non-zero drain_reg, others have non-zero acc & w_pipe
      job_clear = 1'b1;
      px_bus    = 64'd0;
      w_byte    = 8'd0;
      w_valid   = 1'b0;
      w_last_mac = 1'b0;
      @(posedge clk);
      #1;

      if (tile_drain_ready !== 1'b0) begin
        $display("[FAIL] T5_job_clear: tile_drain_ready not cleared");
        err_cnt = err_cnt + 1;
      end
      for (p = 0; p < 4; p = p + 1) begin
        @(negedge clk);
        job_clear      = 1'b0;
        drain_pair_sel = p[1:0];
        #1;
        if ((drain_pair_a !== 24'd0) || (drain_pair_b !== 24'd0)) begin
          $display("[FAIL] T5_job_clear: Row 0 pair %0d not cleared (a=%0d b=%0d)",
                   p, drain_pair_a, drain_pair_b);
          err_cnt = err_cnt + 1;
        end
      end
      @(negedge clk);
      drain_pair_sel = 2'd0;

      // Immediately run a clean fresh K=3 tile to confirm all internal state recovered
      run_single_tile("T5_post_clear_K3", 16, 3, 2, 0);
    end
  endtask

  integer r_idx, c_idx, u_idx, v_idx, rng_seed;

  initial begin
    err_cnt = 0;
    apply_reset();

    // T1: N=16, K=3 with overlapped drain + next-row MAC
    for (r_idx = 0; r_idx < 16; r_idx = r_idx + 1)
      for (c_idx = 0; c_idx < 16; c_idx = c_idx + 1)
        img[r_idx][c_idx] = (r_idx * 7 + c_idx * 3 + 5) & 8'hFF;

    kern[0][0] = 8'd1; kern[0][1] = 8'd2; kern[0][2] = 8'd1;
    kern[1][0] = 8'd0; kern[1][1] = 8'd3; kern[1][2] = 8'd4;
    kern[2][0] = 8'd2; kern[2][1] = 8'd1; kern[2][2] = 8'd5;
    run_t1_overlapped_drain();

    // T2: N=64, K=16 worst-case 24-bit max accumulation (255 * 255 * 256 = 16,646,400)
    for (r_idx = 0; r_idx < 16; r_idx = r_idx + 1)
      for (c_idx = 0; c_idx < 64; c_idx = c_idx + 1)
        img[r_idx][c_idx] = 8'd255;
    for (u_idx = 0; u_idx < 16; u_idx = u_idx + 1)
      for (v_idx = 0; v_idx < 16; v_idx = v_idx + 1)
        kern[u_idx][v_idx] = 8'd255;
    run_single_tile("T2_max_24b_N64_K16", 64, 16, 0, 0);

    // T3: N=64, K=16 deterministic pseudo-random (49 valid outputs)
    rng_seed = 32'hCAFE_1234;
    for (r_idx = 0; r_idx < 20; r_idx = r_idx + 1) begin
      for (c_idx = 0; c_idx < 64; c_idx = c_idx + 1) begin
        rng_seed = rng_seed * 32'd1103515245 + 32'd12345;
        img[r_idx][c_idx] = rng_seed[23:16];
      end
    end
    for (u_idx = 0; u_idx < 16; u_idx = u_idx + 1) begin
      for (v_idx = 0; v_idx < 16; v_idx = v_idx + 1) begin
        rng_seed = rng_seed * 32'd1103515245 + 32'd12345;
        kern[u_idx][v_idx] = rng_seed[23:16];
      end
    end
    run_single_tile("T3_rand_N64_K16", 64, 16, 3, 0);

    // T4: N=64, K=2 (63 outputs) with en=0 stalls during both compute & drain
    for (r_idx = 0; r_idx < 4; r_idx = r_idx + 1)
      for (c_idx = 0; c_idx < 64; c_idx = c_idx + 1)
        img[r_idx][c_idx] = (r_idx * 17 + c_idx * 5 + 7) & 8'hFF;
    kern[0][0] = 8'd4; kern[0][1] = 8'd7;
    kern[1][0] = 8'd2; kern[1][1] = 8'd9;
    run_single_tile("T4_stalls_N64_K2", 64, 2, 1, 1);

    // T5: Mid-flight job_clear + clean restart
    run_t5_job_clear();

    if (err_cnt == 0) begin
      $display("============================================================");
      $display("ALL SYSTOLIC_ARRAY TESTS PASSED (0 errors)");
      $display("============================================================");
    end else begin
      $display("============================================================");
      $display("SYSTOLIC_ARRAY TESTS FAILED (%0d errors)", err_cnt);
      $display("============================================================");
    end
    $finish;
  end

endmodule
