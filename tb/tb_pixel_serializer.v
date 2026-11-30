`timescale 1ns/1ps

module tb_pixel_serializer;

  reg         clk;
  reg         rst_n;
  reg         en;
  reg         job_clear;
  reg  [4:0]  cfg_k;
  reg         tile_start;
  reg  [5:0]  tile_row0;

  wire        tile_ready;
  wire        busy;
  wire        img_rd_en_b0;
  wire [7:0]  img_rd_addr_b0;
  wire        img_rd_en_b1;
  wire [7:0]  img_rd_addr_b1;
  wire [31:0] img_dout_b0;
  wire [31:0] img_dout_b1;
  wire        ker_rd_en;
  wire [7:0]  ker_rd_addr;
  wire [31:0] ker_dout;
  wire [63:0] px_bus;
  wire [7:0]  w_byte;
  wire        w_valid;
  wire        w_last_mac;

  pixel_serializer dut (
    .clk            (clk),
    .rst_n          (rst_n),
    .en             (en),
    .job_clear      (job_clear),
    .cfg_k          (cfg_k),
    .tile_start     (tile_start),
    .tile_row0      (tile_row0),
    .tile_ready     (tile_ready),
    .busy           (busy),
    .img_rd_en_b0   (img_rd_en_b0),
    .img_rd_addr_b0 (img_rd_addr_b0),
    .img_rd_en_b1   (img_rd_en_b1),
    .img_rd_addr_b1 (img_rd_addr_b1),
    .img_dout_b0    (img_dout_b0),
    .img_dout_b1    (img_dout_b1),
    .ker_rd_en      (ker_rd_en),
    .ker_rd_addr    (ker_rd_addr),
    .ker_dout       (ker_dout),
    .px_bus         (px_bus),
    .w_byte         (w_byte),
    .w_valid        (w_valid),
    .w_last_mac     (w_last_mac)
  );

  // --------------------------------------------------------------------------
  // Behavioral 3x synchronous SRAMs + 1-entry dout1 skid registers
  // --------------------------------------------------------------------------
  reg [31:0] mem_b0 [0:255];
  reg [31:0] mem_b1 [0:255];
  reg [31:0] mem_ker [0:255];

  reg [31:0] raw_b0, raw_b1, raw_ker;
  reg        stall_d;
  reg        skid_vld_b0, skid_vld_b1, skid_vld_ker;
  reg [31:0] skid_b0, skid_b1, skid_ker;

  wire stall = ~en;

  assign img_dout_b0 = skid_vld_b0  ? skid_b0  : raw_b0;
  assign img_dout_b1 = skid_vld_b1  ? skid_b1  : raw_b1;
  assign ker_dout    = skid_vld_ker ? skid_ker : raw_ker;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      raw_b0       <= 32'd0;
      raw_b1       <= 32'd0;
      raw_ker      <= 32'd0;
      stall_d      <= 1'b0;
      skid_vld_b0  <= 1'b0;
      skid_vld_b1  <= 1'b0;
      skid_vld_ker <= 1'b0;
      skid_b0      <= 32'd0;
      skid_b1      <= 32'd0;
      skid_ker     <= 32'd0;
    end else begin
      stall_d <= stall;

      if (en) begin
        if (img_rd_en_b0) raw_b0  <= mem_b0[img_rd_addr_b0];
        if (img_rd_en_b1) raw_b1  <= mem_b1[img_rd_addr_b1];
        if (ker_rd_en)    raw_ker <= mem_ker[ker_rd_addr];

        skid_vld_b0  <= 1'b0;
        skid_vld_b1  <= 1'b0;
        skid_vld_ker <= 1'b0;
      end else if (!stall_d) begin
        skid_vld_b0  <= 1'b1;
        skid_vld_b1  <= 1'b1;
        skid_vld_ker <= 1'b1;
        skid_b0      <= raw_b0;
        skid_b1      <= raw_b1;
        skid_ker     <= raw_ker;
      end
    end
  end

  // Clock generation (100 MHz)
  initial clk = 1'b0;
  always #5 clk = ~clk;

  integer err_cnt;
  integer ker_reads;

  // Deterministic non-zero pixel & kernel byte patterns
  function [7:0] img_pat;
    input [4:0] r;
    input [5:0] c;
    reg   [7:0] val;
    begin
      val = (({3'b000, r} * 8'd67) + ({2'b00, c} * 8'd3) + 8'd17);
      img_pat = (val == 8'd0) ? 8'hA5 : val;
    end
  endfunction

  function [7:0] ker_pat;
    input [7:0] idx;
    reg   [7:0] val;
    begin
      val = ((idx * 8'd7) + 8'd3);
      ker_pat = (val == 8'd0) ? 8'h5A : val;
    end
  endfunction

  task init_memories;
    input [4:0] k_val;
    integer r, c_grp, word_addr, b;
    integer idx, k_words;
    reg [5:0] col_base;
    reg [31:0] w_tmp;
    begin
      for (idx = 0; idx < 256; idx = idx + 1) begin
        mem_b0[idx]  = 32'd0;
        mem_b1[idx]  = 32'd0;
        mem_ker[idx] = 32'd0;
      end

      for (r = 0; r < 32; r = r + 1) begin
        for (c_grp = 0; c_grp < 16; c_grp = c_grp + 1) begin
          col_base = {c_grp[3:0], 2'b00};
          w_tmp = {
            img_pat(r[4:0], col_base + 6'd3),
            img_pat(r[4:0], col_base + 6'd2),
            img_pat(r[4:0], col_base + 6'd1),
            img_pat(r[4:0], col_base + 6'd0)
          };
          word_addr = {r[4:0], col_base[5:4], col_base[2]};
          if (col_base[3]) begin
            mem_b1[word_addr] = w_tmp;
          end else begin
            mem_b0[word_addr] = w_tmp;
          end
        end
      end

      k_words = (k_val * k_val + 3) / 4;
      for (idx = 0; idx < k_words; idx = idx + 1) begin
        w_tmp = 32'd0;
        for (b = 0; b < 4; b = b + 1) begin
          if ((idx * 4 + b) < (k_val * k_val)) begin
            w_tmp[b*8 +: 8] = ker_pat(idx * 4 + b);
          end
        end
        mem_ker[idx] = w_tmp;
      end
    end
  endtask

  task apply_reset;
    begin
      @(negedge clk);
      rst_n      = 1'b0;
      en         = 1'b1;
      job_clear  = 1'b0;
      cfg_k      = 5'd3;
      tile_start = 1'b0;
      tile_row0  = 6'd0;
      repeat (3) @(negedge clk);
      rst_n      = 1'b1;
      @(negedge clk);
    end
  endtask

  // Check one single tile (with optional random stalls)
  task run_single_tile;
    input [8*24-1:0] tname;
    input [4:0]      k_val;
    input [5:0]      row0_val;
    input            do_stalls;

    integer t_krow, total_fetch_cyc, max_en_cyc;
    integer t_en, r, ki, m, kidx;
    integer expected_ker_reads;
    reg [4:0] exp_row;
    reg [5:0] exp_col;
    reg [7:0] exp_px, act_px, exp_w;
    reg       exp_wv, exp_last;
    reg [63:0] held_px;
    reg [7:0]  held_wb;
    reg        held_wv, held_wl;
    reg        in_stall;
    integer    stall_seed, stall_len;
    begin
      init_memories(k_val);
      cfg_k  = k_val;
      t_krow = 4 * ((k_val + 10) / 4);
      total_fetch_cyc    = k_val * t_krow;
      max_en_cyc         = total_fetch_cyc + 9;
      expected_ker_reads = (k_val * k_val + 3) / 4;

      if (!tile_ready) begin
        $display("[FAIL] %0s: tile_ready expected 1 before start", tname);
        err_cnt = err_cnt + 1;
      end

      // Drive tile_start on negedge so it is sampled on upcoming posedge
      tile_row0  = row0_val;
      tile_start = 1'b1;
      en         = 1'b1;
      @(posedge clk);
      #1;

      @(negedge clk);
      tile_start = 1'b0;

      t_en       = 0;
      ker_reads  = 0;
      stall_seed = 32'h1357_2468 + k_val * 17 + row0_val;

      while (t_en < max_en_cyc) begin
        // Check outputs valid during current cycle BEFORE posedge
        if (en) begin
          if (ker_rd_en) begin
            ker_reads = ker_reads + 1;
          end

          // Kernel weight check synced with row 0
          if ((t_en >= 2) && (t_en < 2 + total_fetch_cyc)) begin
            ki = (t_en - 2) / t_krow;
            m  = (t_en - 2) % t_krow;
            exp_wv   = (m < k_val);
            exp_last = (ki == (k_val - 1)) && (m == (k_val - 1));
            if (exp_wv) begin
              kidx  = ki * k_val + m;
              exp_w = ker_pat(kidx[7:0]);
            end else begin
              exp_w = 8'd0;
            end

            if (w_valid !== exp_wv || w_last_mac !== exp_last || (exp_wv && (w_byte !== exp_w))) begin
              $display("[FAIL] %0s weight t_en=%0d ki=%0d m=%0d got(v=%b lm=%b b=0x%02x) exp(v=%b lm=%b b=0x%02x)",
                       tname, t_en, ki, m, w_valid, w_last_mac, w_byte, exp_wv, exp_last, exp_w);
              err_cnt = err_cnt + 1;
            end
          end else begin
            if (w_valid !== 1'b0 || w_last_mac !== 1'b0) begin
              $display("[FAIL] %0s idle weight t_en=%0d got(v=%b lm=%b) exp(0,0)",
                       tname, t_en, w_valid, w_last_mac);
              err_cnt = err_cnt + 1;
            end
          end

          // Staggered 8-row pixel check
          for (r = 0; r < 8; r = r + 1) begin
            if ((t_en >= (2 + r)) && (t_en < (2 + r + total_fetch_cyc))) begin
              ki = (t_en - 2 - r) / t_krow;
              m  = (t_en - 2 - r) % t_krow;
              exp_row = row0_val[4:0] + ki[4:0];
              exp_col = (8 * r + m) & 6'd63;
              exp_px  = img_pat(exp_row, exp_col);
              act_px  = px_bus[r*8 +: 8];
              if (act_px !== exp_px) begin
                $display("[FAIL] %0s px t_en=%0d row=%0d ki=%0d m=%0d img(%0d,%0d) got=0x%02x exp=0x%02x",
                         tname, t_en, r, ki, m, exp_row, exp_col, act_px, exp_px);
                err_cnt = err_cnt + 1;
              end
            end
          end

          if (!busy) begin
            $display("[FAIL] %0s: busy dropped early at t_en=%0d", tname, t_en);
            err_cnt = err_cnt + 1;
          end
        end

        @(posedge clk);
        #1;

        if (en) begin
          t_en = t_en + 1;
        end else begin
          // During stall, registered outputs must hold steady
          if ((px_bus !== held_px) || (w_byte !== held_wb) ||
              (w_valid !== held_wv) || (w_last_mac !== held_wl)) begin
            $display("[FAIL] %0s: outputs changed while en=0 at t_en=%0d", tname, t_en);
            err_cnt = err_cnt + 1;
          end
        end

        // Optionally inject 1..4 cycle stalls on negedge before next posedge
        @(negedge clk);
        if (do_stalls && (t_en < max_en_cyc)) begin
          stall_seed = stall_seed * 32'd1103515245 + 32'd12345;
          if ((stall_seed[3:0] == 4'd0) || (stall_seed[3:0] == 4'd5) || (stall_seed[3:0] == 4'd9)) begin
            stall_len = (stall_seed[5:4]) + 1; // 1..4 cycles
            held_px = px_bus;
            held_wb = w_byte;
            held_wv = w_valid;
            held_wl = w_last_mac;
            en = 1'b0;
            repeat (stall_len) begin
              @(posedge clk);
              #1;
              if ((px_bus !== held_px) || (w_byte !== held_wb) ||
                  (w_valid !== held_wv) || (w_last_mac !== held_wl)) begin
                $display("[FAIL] %0s: outputs mutated during multi-cycle stall at t_en=%0d", tname, t_en);
                err_cnt = err_cnt + 1;
              end
              @(negedge clk);
            end
            en = 1'b1;
          end
        end else begin
          en = 1'b1;
        end
      end

      // After max_en_cyc enabled cycles, busy must be 0 and tile_ready must be 1
      if (busy !== 1'b0 || tile_ready !== 1'b1) begin
        $display("[FAIL] %0s: expected busy=0, tile_ready=1 at end; got busy=%b tile_ready=%b",
                 tname, busy, tile_ready);
        err_cnt = err_cnt + 1;
      end

      if (ker_reads !== expected_ker_reads) begin
        $display("[FAIL] %0s: ker_reads=%0d expected=%0d", tname, ker_reads, expected_ker_reads);
        err_cnt = err_cnt + 1;
      end else begin
        $display("[PASS] %0s (K=%0d, T_krow=%0d, row0=%0d, ker_reads=%0d)",
                 tname, k_val, t_krow, row0_val, ker_reads);
      end
    end
  endtask

  // Test 4: Back-to-back zero-bubble tiles
  task run_back_to_back_test;
    input [4:0] k_val;
    input [5:0] row0_a;
    input [5:0] row0_b;

    integer t_krow, total_fetch_cyc, total_en_cyc;
    integer t_en, r, ki, m, kidx;
    reg [5:0] cur_r0;
    integer   local_t;
    reg [4:0] exp_row;
    reg [5:0] exp_col;
    reg [7:0] exp_px, act_px, exp_w;
    reg       exp_wv, exp_last;
    begin
      init_memories(k_val);
      cfg_k = k_val;
      en    = 1'b1;
      t_krow = 4 * ((k_val + 10) / 4);
      total_fetch_cyc = k_val * t_krow;
      total_en_cyc    = 2 * total_fetch_cyc + 9;

      // Launch Tile A
      tile_row0  = row0_a;
      tile_start = 1'b1;
      @(posedge clk);
      #1;
      @(negedge clk);
      tile_start = 1'b0;

      for (t_en = 0; t_en < total_en_cyc; t_en = t_en + 1) begin
        // Assert Tile B start on the exact final fetch beat of Tile A
        if (t_en == total_fetch_cyc - 1) begin
          if (!tile_ready) begin
            $display("[FAIL] B2B: tile_ready should be 1 at t_en=%0d", t_en);
            err_cnt = err_cnt + 1;
          end
          tile_row0  = row0_b;
          tile_start = 1'b1;
        end else begin
          tile_start = 1'b0;
        end

        // Check kernel weights for Tile A [2 .. 2+total_fetch_cyc-1] and Tile B right after
        if ((t_en >= 2) && (t_en < 2 + 2 * total_fetch_cyc)) begin
          if (t_en < 2 + total_fetch_cyc) begin
            local_t = t_en - 2;
          end else begin
            local_t = t_en - 2 - total_fetch_cyc;
          end
          ki = local_t / t_krow;
          m  = local_t % t_krow;
          exp_wv   = (m < k_val);
          exp_last = (ki == (k_val - 1)) && (m == (k_val - 1));
          if (exp_wv) begin
            kidx  = ki * k_val + m;
            exp_w = ker_pat(kidx[7:0]);
          end else begin
            exp_w = 8'd0;
          end
          if (w_valid !== exp_wv || w_last_mac !== exp_last || (exp_wv && (w_byte !== exp_w))) begin
            $display("[FAIL] B2B weight t_en=%0d ki=%0d m=%0d got(v=%b lm=%b b=0x%02x) exp(v=%b lm=%b b=0x%02x)",
                     t_en, ki, m, w_valid, w_last_mac, w_byte, exp_wv, exp_last, exp_w);
            err_cnt = err_cnt + 1;
          end
        end

        // Check all 8 staggered rows seamlessly across Tile A -> Tile B boundary
        for (r = 0; r < 8; r = r + 1) begin
          if ((t_en >= (2 + r)) && (t_en < (2 + r + 2 * total_fetch_cyc))) begin
            if (t_en < (2 + r + total_fetch_cyc)) begin
              cur_r0  = row0_a;
              local_t = t_en - 2 - r;
            end else begin
              cur_r0  = row0_b;
              local_t = t_en - 2 - r - total_fetch_cyc;
            end
            ki = local_t / t_krow;
            m  = local_t % t_krow;
            exp_row = cur_r0[4:0] + ki[4:0];
            exp_col = (8 * r + m) & 6'd63;
            exp_px  = img_pat(exp_row, exp_col);
            act_px  = px_bus[r*8 +: 8];
            if (act_px !== exp_px) begin
              $display("[FAIL] B2B px t_en=%0d row=%0d ki=%0d m=%0d img(%0d,%0d) got=0x%02x exp=0x%02x",
                       t_en, r, ki, m, exp_row, exp_col, act_px, exp_px);
              err_cnt = err_cnt + 1;
            end
          end
        end

        @(posedge clk);
        #1;
        @(negedge clk);
      end

      tile_start = 1'b0;
      if (busy !== 1'b0 || tile_ready !== 1'b1) begin
        $display("[FAIL] B2B: expected busy=0, tile_ready=1 at end; got busy=%b tile_ready=%b",
                 busy, tile_ready);
        err_cnt = err_cnt + 1;
      end else begin
        $display("[PASS] T4_back_to_back (K=%0d, row0_a=%0d -> row0_b=%0d, zero bubbles)",
                 k_val, row0_a, row0_b);
      end
    end
  endtask

  // Test 6: job_clear abort + clean recovery
  task run_job_clear_test;
    begin
      init_memories(5'd9);
      cfg_k = 5'd9;
      en    = 1'b1;

      tile_row0  = 6'd7;
      tile_start = 1'b1;
      @(posedge clk);
      #1;
      @(negedge clk);
      tile_start = 1'b0;

      // Run 20 cycles into the middle of the tile
      repeat (20) @(negedge clk);

      // Assert job_clear even while en=0 to verify synchronous clear priority
      en        = 1'b0;
      job_clear = 1'b1;
      @(posedge clk);
      #1;
      if (busy !== 1'b0 || tile_ready !== 1'b1 || w_valid !== 1'b0 ||
          w_last_mac !== 1'b0 || px_bus !== 64'd0) begin
        $display("[FAIL] T6_job_clear: state not cleared (busy=%b ready=%b wv=%b wl=%b px=0x%016x)",
                 busy, tile_ready, w_valid, w_last_mac, px_bus);
        err_cnt = err_cnt + 1;
      end
      @(negedge clk);
      job_clear = 1'b0;
      en        = 1'b1;

      run_single_tile("T6_post_clear_K3", 5'd3, 6'd5, 1'b0);
    end
  endtask

  initial begin
    err_cnt = 0;
    apply_reset();

    // T1: K=2 (G=3 -> T_krow=12, not 8)
    run_single_tile("T1_K2_Tkrow12", 5'd2, 6'd0, 1'b0);

    // T2: K=3, K=9, K=16
    run_single_tile("T2_K3_Tkrow12",  5'd3,  6'd2, 1'b0);
    run_single_tile("T2_K9_Tkrow16",  5'd9,  6'd5, 1'b0);
    run_single_tile("T2_K16_Tkrow24", 5'd16, 6'd1, 1'b0);

    // T3: Circular 32-row wrap (row0=30, K=5 -> rows 30,31,0,1,2)
    run_single_tile("T3_row_wrap32", 5'd5, 6'd30, 1'b0);

    // T4: Zero-bubble back-to-back tiles (K=3)
    run_back_to_back_test(5'd3, 6'd4, 6'd12);

    // T5: Heavy random en=0 stalls across K=6 (16 cycles/krow)
    run_single_tile("T5_stalls_K6", 5'd6, 6'd11, 1'b1);

    // T6: job_clear mid-tile abort + clean restart
    run_job_clear_test();

    if (err_cnt == 0) begin
      $display("============================================================");
      $display("ALL PIXEL_SERIALIZER TESTS PASSED (0 errors)");
      $display("============================================================");
    end else begin
      $display("============================================================");
      $display("PIXEL_SERIALIZER TESTS FAILED (%0d errors)", err_cnt);
      $display("============================================================");
    end
    $finish;
  end

endmodule
