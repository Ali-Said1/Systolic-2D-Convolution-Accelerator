`timescale 1ns/1ps

module tb_input_aligner;

  reg         clk;
  reg         rst_n;
  reg         job_start;
  reg  [6:0]  cfg_n;
  reg  [4:0]  cfg_k;
  reg  [31:0] in_data;
  reg         in_valid;
  reg  [5:0]  row0_cur;
  reg         compute_active;

  wire        in_ready;
  wire        ker_wr_en;
  wire [7:0]  ker_wr_addr;
  wire [31:0] ker_wr_data;
  wire [3:0]  ker_wr_wmask;
  wire        img_wr_en;
  wire        img_wr_bank;
  wire [7:0]  img_wr_addr;
  wire [31:0] img_wr_data;
  wire [3:0]  img_wr_wmask;
  wire [6:0]  rows_written;
  wire        input_done;

  input_aligner dut (
    .clk            (clk),
    .rst_n          (rst_n),
    .job_start      (job_start),
    .cfg_n          (cfg_n),
    .cfg_k          (cfg_k),
    .in_data        (in_data),
    .in_valid       (in_valid),
    .row0_cur       (row0_cur),
    .compute_active (compute_active),
    .in_ready       (in_ready),
    .ker_wr_en      (ker_wr_en),
    .ker_wr_addr    (ker_wr_addr),
    .ker_wr_data    (ker_wr_data),
    .ker_wr_wmask   (ker_wr_wmask),
    .img_wr_en      (img_wr_en),
    .img_wr_bank    (img_wr_bank),
    .img_wr_addr    (img_wr_addr),
    .img_wr_data    (img_wr_data),
    .img_wr_wmask   (img_wr_wmask),
    .rows_written   (rows_written),
    .input_done     (input_done)
  );

  // --------------------------------------------------------------------------
  // Behavioral 3x SRAM macros (byte write-masked Port 0)
  // --------------------------------------------------------------------------
  reg [31:0] mem_ker [0:255];
  reg [31:0] mem_b0  [0:255];
  reg [31:0] mem_b1  [0:255];

  integer err_cnt;
  integer monitor_active;
  integer exp_overflow_checks;

  always @(posedge clk) begin
    if (rst_n) begin
      if (ker_wr_en) begin
        if (ker_wr_wmask[0]) mem_ker[ker_wr_addr][7:0]   <= ker_wr_data[7:0];
        if (ker_wr_wmask[1]) mem_ker[ker_wr_addr][15:8]  <= ker_wr_data[15:8];
        if (ker_wr_wmask[2]) mem_ker[ker_wr_addr][23:16] <= ker_wr_data[23:16];
        if (ker_wr_wmask[3]) mem_ker[ker_wr_addr][31:24] <= ker_wr_data[31:24];
      end

      if (img_wr_en) begin
        if (!img_wr_bank) begin
          if (img_wr_wmask[0]) mem_b0[img_wr_addr][7:0]   <= img_wr_data[7:0];
          if (img_wr_wmask[1]) mem_b0[img_wr_addr][15:8]  <= img_wr_data[15:8];
          if (img_wr_wmask[2]) mem_b0[img_wr_addr][23:16] <= img_wr_data[23:16];
          if (img_wr_wmask[3]) mem_b0[img_wr_addr][31:24] <= img_wr_data[31:24];
        end else begin
          if (img_wr_wmask[0]) mem_b1[img_wr_addr][7:0]   <= img_wr_data[7:0];
          if (img_wr_wmask[1]) mem_b1[img_wr_addr][15:8]  <= img_wr_data[15:8];
          if (img_wr_wmask[2]) mem_b1[img_wr_addr][23:16] <= img_wr_data[23:16];
          if (img_wr_wmask[3]) mem_b1[img_wr_addr][31:24] <= img_wr_data[31:24];
        end

        if (monitor_active) begin
          if (compute_active && ((rows_written - {1'b0, row0_cur}) >= 7'd31)) begin
            $display("[FAIL] Circular overflow: img_wr_en while rows_written=%0d row0_cur=%0d",
                     rows_written, row0_cur);
            err_cnt = err_cnt + 1;
          end else if (!compute_active && (rows_written >= 7'd31)) begin
            $display("[FAIL] Circular overflow while idle: rows_written=%0d", rows_written);
            err_cnt = err_cnt + 1;
          end
          exp_overflow_checks = exp_overflow_checks + 1;
        end
      end
    end
  end

  initial clk = 1'b0;
  always #5 clk = ~clk;

  // Deterministic non-zero byte generators
  function [7:0] ker_pat;
    input [7:0] idx;
    reg   [7:0] v;
    begin
      v = ((idx * 8'd11) + 8'd5);
      ker_pat = (v == 8'd0) ? 8'h5C : v;
    end
  endfunction

  function [7:0] img_pat;
    input [6:0] r;
    input [6:0] c;
    reg   [7:0] v;
    begin
      v = (({1'b0, r} * 8'd73) + ({1'b0, c} * 8'd5) + 8'd19);
      img_pat = (v == 8'd0) ? 8'hA3 : v;
    end
  endfunction

  // Packed stream builder matching model/gold.py: pack(kernel) + pack(image)
  localparam MAX_WORDS = 2048;
  reg [31:0] stream_words [0:MAX_WORDS-1];
  integer    total_stream_words;
  integer    ker_stream_words;

  task build_stream;
    input [6:0] n_val;
    input [4:0] k_val;
    integer idx, w, b, total_img_bytes, total_ker_bytes, r, c;
    reg [31:0] cur_word;
    begin
      total_ker_bytes  = k_val * k_val;
      ker_stream_words = (total_ker_bytes + 3) / 4;
      for (w = 0; w < ker_stream_words; w = w + 1) begin
        cur_word = 32'd0;
        for (b = 0; b < 4; b = b + 1) begin
          idx = w * 4 + b;
          if (idx < total_ker_bytes) begin
            cur_word[b*8 +: 8] = ker_pat(idx[7:0]);
          end
        end
        stream_words[w] = cur_word;
      end

      total_img_bytes    = n_val * n_val;
      total_stream_words = ker_stream_words + ((total_img_bytes + 3) / 4);
      for (w = ker_stream_words; w < total_stream_words; w = w + 1) begin
        cur_word = 32'd0;
        for (b = 0; b < 4; b = b + 1) begin
          idx = (w - ker_stream_words) * 4 + b;
          if (idx < total_img_bytes) begin
            r = idx / n_val;
            c = idx % n_val;
            cur_word[b*8 +: 8] = img_pat(r[6:0], c[6:0]);
          end
        end
        stream_words[w] = cur_word;
      end
    end
  endtask

  task clear_srams;
    integer i;
    begin
      for (i = 0; i < 256; i = i + 1) begin
        mem_ker[i] = 32'hDEAD_BEEF;
        mem_b0[i]  = 32'hDEAD_BEEF;
        mem_b1[i]  = 32'hDEAD_BEEF;
      end
    end
  endtask

  task verify_kernel_sram;
    input [8*24-1:0] tname;
    input [4:0]      k_val;
    integer idx, b, total_ker_bytes, kwords;
    reg [7:0] got_b, exp_b;
    begin
      total_ker_bytes = k_val * k_val;
      kwords          = (total_ker_bytes + 3) / 4;
      for (idx = 0; idx < total_ker_bytes; idx = idx + 1) begin
        b     = idx % 4;
        got_b = mem_ker[idx / 4][b*8 +: 8];
        exp_b = ker_pat(idx[7:0]);
        if (got_b !== exp_b) begin
          $display("[FAIL] %0s ker idx=%0d got=0x%02x exp=0x%02x", tname, idx, got_b, exp_b);
          err_cnt = err_cnt + 1;
        end
      end
      // Verify unused bytes in final kernel word are zeroed from pack()
      if ((total_ker_bytes % 4) != 0) begin
        for (b = (total_ker_bytes % 4); b < 4; b = b + 1) begin
          got_b = mem_ker[kwords - 1][b*8 +: 8];
          if (got_b !== 8'd0) begin
            $display("[FAIL] %0s ker tail lane=%0d expected 0 got=0x%02x", tname, b, got_b);
            err_cnt = err_cnt + 1;
          end
        end
      end
    end
  endtask

  task verify_image_row;
    input [8*24-1:0] tname;
    input [6:0]      r_val;
    input [6:0]      n_val;
    integer c, pad_end, waddr;
    reg [6:0] col_v;
    reg [7:0] got_b, exp_b;
    begin
      pad_end = ((n_val + 3) / 4) * 4;
      for (c = 0; c < pad_end; c = c + 1) begin
        col_v = c[6:0];
        waddr = {r_val[4:0], col_v[5:4], col_v[2]};
        if (!col_v[3]) begin
          got_b = mem_b0[waddr][col_v[1:0]*8 +: 8];
        end else begin
          got_b = mem_b1[waddr][col_v[1:0]*8 +: 8];
        end
        exp_b = (c < n_val) ? img_pat(r_val, col_v) : 8'd0;
        if (got_b !== exp_b) begin
          $display("[FAIL] %0s row=%0d col=%0d bank=%0d addr=0x%02x lane=%0d got=0x%02x exp=0x%02x",
                   tname, r_val, c, col_v[3], waddr, col_v[1:0], got_b, exp_b);
          err_cnt = err_cnt + 1;
        end
      end
    end
  endtask

  task apply_reset;
    begin
      @(negedge clk);
      rst_n               = 1'b0;
      job_start           = 1'b0;
      cfg_n               = 7'd16;
      cfg_k               = 5'd3;
      in_data             = 32'd0;
      in_valid            = 1'b0;
      row0_cur            = 6'd0;
      compute_active      = 1'b0;
      monitor_active      = 0;
      exp_overflow_checks = 0;
      repeat (3) @(negedge clk);
      rst_n = 1'b1;
      @(negedge clk);
    end
  endtask

  // Generic runner with optional random in_valid gaps and rolling consumer row0_cur
  task run_job_test;
    input [8*24-1:0] tname;
    input [6:0]      n_val;
    input [4:0]      k_val;
    input            do_gaps;
    input            rolling_consumer;
    input integer    expected_flush_min;
    input integer    expected_flush_max;

    integer w_idx, verified_rows, flush_stalls, guard_cycles, seed, watchdog;
    reg     accepted, was_stall_flush, was_stall_guard;
    begin
      clear_srams();
      build_stream(n_val, k_val);

      flush_stalls   = 0;
      guard_cycles   = 0;
      verified_rows  = 0;
      seed           = 32'h2468_1357 + n_val * 31 + k_val * 13;
      monitor_active = 1;

      // Latch job_start on posedge, then scramble cfg_* like tb_conv_accel.v
      @(negedge clk);
      cfg_n          = n_val;
      cfg_k          = k_val;
      row0_cur       = 6'd0;
      compute_active = 1'b0;
      in_valid       = 1'b0;
      in_data        = 32'hCAFE_BABE;
      job_start      = 1'b1;
      @(posedge clk);
      #1;

      @(negedge clk);
      job_start      = 1'b0;
      cfg_n          = 7'd127; // confirm internal cfg_* latching
      cfg_k          = 5'd31;
      w_idx          = 0;
      watchdog       = 0;

      while ((!input_done) && (watchdog < 20000)) begin
        // Prepare next in_valid / in_data on negedge
        if (w_idx < total_stream_words) begin
          seed = seed * 32'd1103515245 + 32'd12345;
          if (do_gaps && (seed[3:0] < 4'd5)) begin
            in_valid = 1'b0;
            in_data  = seed;
          end else begin
            in_valid = 1'b1;
            in_data  = stream_words[w_idx];
          end
        end else begin
          in_valid = 1'b0;
          in_data  = 32'hA5A5_5A5A;
        end

        // Rolling consumer: mimic compute_active when K rows are ready, advance row0_cur
        if (rolling_consumer) begin
          if (rows_written >= {2'b00, k_val}) begin
            compute_active = 1'b1;
          end
          if (compute_active && (verified_rows > {1'b0, row0_cur}) && (row0_cur < (n_val - k_val))) begin
            seed = seed * 32'd1103515245 + 32'd12345;
            if (seed[2:0] != 3'd0) begin
              row0_cur = row0_cur + 6'd1;
            end
          end
        end

        // Sample combinational handshake & stall cause BEFORE posedge clk
        #1;
        accepted        = (in_valid && in_ready);
        was_stall_guard = (!in_ready) &&
                          ((compute_active && ((rows_written - {1'b0, row0_cur}) >= 7'd31)) ||
                           (!compute_active && (rows_written >= 7'd31)));
        was_stall_flush = (!in_ready) && !was_stall_guard && (w_idx >= ker_stream_words);

        @(posedge clk);
        #1;

        if (was_stall_guard) begin
          guard_cycles = guard_cycles + 1;
        end else if (was_stall_flush) begin
          flush_stalls = flush_stalls + 1;
        end

        if (accepted) begin
          w_idx = w_idx + 1;
        end

        // Verify any newly completed rows immediately (needed when N > 32 wraps)
        while (verified_rows < rows_written) begin
          verify_image_row(tname, verified_rows[6:0], n_val);
          verified_rows = verified_rows + 1;
        end

        @(negedge clk);
        watchdog = watchdog + 1;
      end

      if (!input_done) begin
        $display("[FAIL] %0s: watchdog timeout! w_idx=%0d/%0d rows_written=%0d",
                 tname, w_idx, total_stream_words, rows_written);
        err_cnt = err_cnt + 1;
      end

      if (w_idx !== total_stream_words) begin
        $display("[FAIL] %0s: word count mismatch w_idx=%0d expected=%0d",
                 tname, w_idx, total_stream_words);
        err_cnt = err_cnt + 1;
      end

      if (rows_written !== n_val) begin
        $display("[FAIL] %0s: rows_written=%0d expected=%0d", tname, rows_written, n_val);
        err_cnt = err_cnt + 1;
      end

      if ((flush_stalls < expected_flush_min) || (flush_stalls > expected_flush_max)) begin
        $display("[FAIL] %0s: flush_stalls=%0d outside [%0d..%0d]",
                 tname, flush_stalls, expected_flush_min, expected_flush_max);
        err_cnt = err_cnt + 1;
      end

      verify_kernel_sram(tname, k_val);

      if (err_cnt == 0) begin
        $display("[PASS] %0s (N=%0d K=%0d words=%0d flush_stalls=%0d guard_cyc=%0d)",
                 tname, n_val, k_val, w_idx, flush_stalls, guard_cycles);
      end
      monitor_active = 0;
    end
  endtask

  // Explicit T5 test: hold compute_active=1, row0_cur=0, verify exact stall at rows_written==31, then release
  task run_t5_circular_backpressure;
    integer w_idx, verified_rows, hold_cycles, seed, watchdog;
    integer prev_err;
    reg     accepted;
    begin
      clear_srams();
      build_stream(7'd33, 5'd9);
      prev_err       = err_cnt;
      monitor_active = 1;
      seed           = 32'h9988_7766;

      @(negedge clk);
      cfg_n          = 7'd33;
      cfg_k          = 5'd9;
      row0_cur       = 6'd0;
      compute_active = 1'b1;
      in_valid       = 1'b0;
      job_start      = 1'b1;
      @(posedge clk);
      #1;
      @(negedge clk);
      job_start      = 1'b0;

      w_idx         = 0;
      verified_rows = 0;
      hold_cycles   = 0;
      watchdog      = 0;

      // Phase A: hold row0_cur = 0 and push until circular guard engages at rows_written == 31
      while ((hold_cycles < 10) && (watchdog < 5000)) begin
        if (w_idx < total_stream_words) begin
          in_valid = 1'b1;
          in_data  = stream_words[w_idx];
        end else begin
          in_valid = 1'b0;
        end

        #1;
        accepted = (in_valid && in_ready);
        @(posedge clk);
        #1;
        if (accepted) begin
          w_idx = w_idx + 1;
        end

        while (verified_rows < rows_written) begin
          verify_image_row("T5_circ_phaseA", verified_rows[6:0], 7'd33);
          verified_rows = verified_rows + 1;
        end

        if (rows_written == 7'd31) begin
          if (in_ready !== 1'b0) begin
            $display("[FAIL] T5_circ: in_ready must drop to 0 at rows_written=31, row0_cur=0");
            err_cnt = err_cnt + 1;
          end
          hold_cycles = hold_cycles + 1;
        end else if (rows_written > 7'd31) begin
          $display("[FAIL] T5_circ: rows_written=%0d bypassed guard before row0_cur moved!",
                   rows_written);
          err_cnt = err_cnt + 1;
        end

        @(negedge clk);
        watchdog = watchdog + 1;
      end

      if (rows_written !== 7'd31) begin
        $display("[FAIL] T5_circ: expected freeze at rows_written=31, got %0d", rows_written);
        err_cnt = err_cnt + 1;
      end

      // Phase B: advance row0_cur step-by-step to allow rows 31 & 32 to wrap cleanly into slots 31 & 0
      while ((!input_done) && (watchdog < 10000)) begin
        if (row0_cur < 6'd5) begin
          row0_cur = row0_cur + 6'd1;
        end
        if (w_idx < total_stream_words) begin
          in_valid = 1'b1;
          in_data  = stream_words[w_idx];
        end else begin
          in_valid = 1'b0;
        end

        #1;
        accepted = (in_valid && in_ready);
        @(posedge clk);
        #1;
        if (accepted) begin
          w_idx = w_idx + 1;
        end
        while (verified_rows < rows_written) begin
          verify_image_row("T5_circ_phaseB", verified_rows[6:0], 7'd33);
          verified_rows = verified_rows + 1;
        end
        @(negedge clk);
        watchdog = watchdog + 1;
      end

      verify_kernel_sram("T5_circ_K9", 5'd9);

      if (err_cnt == prev_err) begin
        $display("[PASS] T5_circular_wrap_N33 (froze at row 31, wrapped rows 31..32 cleanly)");
      end
      monitor_active = 0;
    end
  endtask

  initial begin
    err_cnt = 0;
    apply_reset();

    // T1: N=16, K=3 (multiple of 4 -> 0 flush stalls)
    run_job_test("T1_N16_K3",  7'd16, 5'd3,  1'b0, 1'b0, 0, 0);

    // T2: N=17, K=2 (N%4==1, 16-row image, verifies 1-cycle flush stalls & alignment)
    run_job_test("T2_N17_K2",  7'd17, 5'd2,  1'b0, 1'b0, 1, 20);

    // T3: N=21, K=5 (same-bank row boundary wrap cols 16..19 & col 20 both Bank 0)
    run_job_test("T3_N21_K5",  7'd21, 5'd5,  1'b0, 1'b0, 1, 25);

    // T4: N=18, K=4 (N%4==2, exercises 1-cycle EOF tail flush after last input word)
    run_job_test("T4_N18_K4",  7'd18, 5'd4,  1'b0, 1'b0, 1, 20);

    // T5: N=33, K=9 (circular guard freeze at 31 rows + safe wrap into slots 31, 0)
    run_t5_circular_backpressure();

    // T6: N=63, K=16 (N%4==3, max K=16, random in_valid=0 gaps & rolling consumer)
    run_job_test("T6_N63_K16", 7'd63, 5'd16, 1'b1, 1'b1, 1, 80);

    // T7: N=64, K=3 (max width, multiple of 4 -> 0 flush stalls, random gaps & clean restart)
    run_job_test("T7_N64_K3",  7'd64, 5'd3,  1'b1, 1'b1, 0, 0);

    if (err_cnt == 0) begin
      $display("============================================================");
      $display("ALL INPUT_ALIGNER TESTS PASSED (0 errors)");
      $display("============================================================");
    end else begin
      $display("============================================================");
      $display("INPUT_ALIGNER TESTS FAILED (%0d errors)", err_cnt);
      $display("============================================================");
    end
    $finish;
  end

endmodule
