// pixel_serializer.v - Lightweight Mirrored W+E Row-Buffer Serializer
//
// Reads dual-bank circular Image SRAM (8 beats/krow, 2 words/beat) into a
// single hazard-free 16-word (64B) row buffer buf0..buf15, then feeds eight
// 8-byte chained shift registers (sr_w0..7 <- sr_e0..7) at the 32-bit word
// level (no 64B 19:1 byte crossbar) with T_krow = 4 * ceil((K + 3) / 4).
// Emits synchronized scalar weights to the isolated 6-stage north skew chains.
//
// Registered one-hot emit/return control eliminates binary comparator/wrap
// glitch decoding and reconvergent select paths on sr_w4..6 / sr_e4..6.
//
// Verilog-2005 compliant.

`timescale 1ns/1ps

module pixel_serializer (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        en,
  input  wire        job_clear,
  input  wire [4:0]  cfg_k,
  input  wire        tile_start,
  input  wire [5:0]  tile_row0,
  output wire        tile_ready,
  output wire        zbuf_ready,
  output wire        busy,
  output wire        img_rd_en_b0,
  output wire [7:0]  img_rd_addr_b0,
  output wire        img_rd_en_b1,
  output wire [7:0]  img_rd_addr_b1,
  input  wire [31:0] img_dout_b0,
  input  wire [31:0] img_dout_b1,
  output wire        ker_rd_en,
  output wire [7:0]  ker_rd_addr,
  input  wire [31:0] ker_dout,
  output wire [63:0] px_west_bus,
  output wire [63:0] px_east_bus,
  output reg  [7:0]  w_byte,
  output reg         w_valid,
  output reg         w_last_mac
);

  // Fetch & emit FSM state
  reg        fetching;
  reg [5:0]  cur_row0;
  reg [4:0]  k_i;
  reg [4:0]  f_cyc;
  reg        zbuf_ready_q;

  reg        emit_active;
  reg [3:0]  emit_b_oh;
  reg [4:0]  emit_g_oh;
  reg [4:0]  g_hi_oh;
  reg        hi_reload_en_q;
  reg [2:0]  tail_cnt;

  // 2-cycle aligned SRAM return metadata (matches sram_subsystem posedge capture)
  reg        ret_v1;
  reg [2:0]  ret_b1;
  reg [7:0]  ret_we_oh;

  // Single 16-word (64B) row buffer + 8x8B chained shift registers
  reg [31:0] buf0,  buf1,  buf2,  buf3;
  reg [31:0] buf4,  buf5,  buf6,  buf7;
  reg [31:0] buf8,  buf9,  buf10, buf11;
  reg [31:0] buf12, buf13, buf14, buf15;

  reg [31:0] sr_w0, sr_w1, sr_w2, sr_w3, sr_w4, sr_w5, sr_w6, sr_w7;
  reg [31:0] sr_e0, sr_e1, sr_e2, sr_e3, sr_e4, sr_e5, sr_e6, sr_e7;

  // Kernel unpacker state (2-cycle SRAM read latency)
  reg        ker_prime_d1;
  reg        ker_rd_d1;
  reg        ker_rd_d2;
  reg        w_active;
  reg [4:0]  w_ki;
  reg [4:0]  w_kcyc;
  reg [7:0]  w_idx;
  reg [31:0] w_word_reg;

  // Derived tile geometry: G = ceil((K + 3) / 4) = (K + 6) >> 2, T_krow = 4 * G
  wire [5:0] k_plus_6   = {1'b0, cfg_k} + 6'd6;
  wire [2:0] num_groups = k_plus_6[4:2];
  wire [4:0] k_minus_1  = cfg_k - 5'd1;
  wire [4:0] t_krow_m1  = {num_groups, 2'b00} - 5'd1;
  wire [4:0] t_krow_m2  = {num_groups, 2'b00} - 5'd2;

  reg [4:0] g_last_oh;
  always @(*) begin
    case (num_groups)
      3'd2:    g_last_oh = 5'b00010;
      3'd3:    g_last_oh = 5'b00100;
      3'd4:    g_last_oh = 5'b01000;
      default: g_last_oh = 5'b10000;
    endcase
  end

  reg [5:0] ker_last_w;
  always @(*) begin
    case (cfg_k)
      5'd2:    ker_last_w = 6'd0;
      5'd3:    ker_last_w = 6'd2;
      5'd4:    ker_last_w = 6'd3;
      5'd5:    ker_last_w = 6'd6;
      5'd6:    ker_last_w = 6'd8;
      5'd7:    ker_last_w = 6'd12;
      5'd8:    ker_last_w = 6'd15;
      5'd9:    ker_last_w = 6'd20;
      5'd10:   ker_last_w = 6'd24;
      5'd11:   ker_last_w = 6'd30;
      5'd12:   ker_last_w = 6'd35;
      5'd13:   ker_last_w = 6'd42;
      5'd14:   ker_last_w = 6'd48;
      5'd15:   ker_last_w = 6'd56;
      default: ker_last_w = 6'd63;
    endcase
  end

  wire is_last_krow  = (k_i == k_minus_1);
  wire emit_last_cyc = emit_b_oh[3] && |(emit_g_oh & g_last_oh);

  // Ready when completely idle, or on final cycle of last krow for 0-bubble handoff
  assign zbuf_ready = zbuf_ready_q;
  assign busy       = fetching || emit_active || (tail_cnt != 3'd0);
  assign tile_ready = !busy || zbuf_ready_q;

  // Circular 32-row, 8-beat conflict-free image address generator
  wire [4:0] img_row = cur_row0[4:0] + k_i;
  wire       f_rd    = fetching && (f_cyc < 5'd8);

  assign img_rd_en_b0   = f_rd;
  assign img_rd_en_b1   = f_rd;
  assign img_rd_addr_b0 = {img_row, f_cyc[2:0]};
  assign img_rd_addr_b1 = {img_row, f_cyc[2:0]};

  // Kernel Port 1 (2-cycle read latency): prime word 0 at (k_i=0, f_cyc=2)
  wire ker_prime_word0   = fetching && (k_i == 5'd0) && (f_cyc == 5'd2);
  wire ker_prefetch_next = w_active && (w_idx[7:2] < ker_last_w) && (
                             ((w_kcyc < k_minus_1) && (w_idx[1:0] == 2'd2)) ||
                             ((w_kcyc == t_krow_m1) && (w_idx[1:0] == 2'd3))
                           );

  assign ker_rd_en   = ker_prime_word0 || ker_prefetch_next;
  assign ker_rd_addr = ker_prime_word0 ? 8'd0 : ({2'b00, w_idx[7:2]} + 8'd1);

  reg [7:0] reg_w_byte;
  always @(*) begin
    case (w_idx[1:0])
      2'd0: reg_w_byte = w_word_reg[7:0];
      2'd1: reg_w_byte = w_word_reg[15:8];
      2'd2: reg_w_byte = w_word_reg[23:16];
      2'd3: reg_w_byte = w_word_reg[31:24];
    endcase
  end
  wire [7:0] cur_w_byte = ker_rd_d2 ? ker_dout[7:0] : reg_w_byte;

  // Glitch-free explicit one-hot AND-OR word-reload muxes
  wire [31:0] lo_e0 = ({32{emit_g_oh[0]}} & buf1) | ({32{emit_g_oh[1]}} & buf2) |
                      ({32{emit_g_oh[2]}} & buf3) | ({32{emit_g_oh[3]}} & buf4) |
                      ({32{emit_g_oh[4]}} & buf5);
  wire [31:0] lo_e1 = ({32{emit_g_oh[0]}} & buf3) | ({32{emit_g_oh[1]}} & buf4) |
                      ({32{emit_g_oh[2]}} & buf5) | ({32{emit_g_oh[3]}} & buf6) |
                      ({32{emit_g_oh[4]}} & buf7);
  wire [31:0] lo_e2 = ({32{emit_g_oh[0]}} & buf5) | ({32{emit_g_oh[1]}} & buf6) |
                      ({32{emit_g_oh[2]}} & buf7) | ({32{emit_g_oh[3]}} & buf8) |
                      ({32{emit_g_oh[4]}} & buf9);
  wire [31:0] lo_e3 = ({32{emit_g_oh[0]}} & buf7) | ({32{emit_g_oh[1]}} & buf8) |
                      ({32{emit_g_oh[2]}} & buf9) | ({32{emit_g_oh[3]}} & buf10) |
                      ({32{emit_g_oh[4]}} & buf11);

  wire [31:0] hi_e4 = ({32{g_hi_oh[0]}} & buf9)  | ({32{g_hi_oh[1]}} & buf10) |
                      ({32{g_hi_oh[2]}} & buf11) | ({32{g_hi_oh[3]}} & buf12) |
                      ({32{g_hi_oh[4]}} & buf13);
  wire [31:0] hi_e5 = ({32{g_hi_oh[0]}} & buf11) | ({32{g_hi_oh[1]}} & buf12) |
                      ({32{g_hi_oh[2]}} & buf13) | ({32{g_hi_oh[3]}} & buf14) |
                      ({32{g_hi_oh[4]}} & buf15);
  wire [31:0] hi_e6 = ({32{g_hi_oh[0]}} & buf13) | ({32{g_hi_oh[1]}} & buf14) |
                      ({32{g_hi_oh[2]}} & buf15);
  wire [31:0] hi_e7 = ({32{g_hi_oh[0]}} & buf15);

  assign px_west_bus = {
    sr_w7[7:0], sr_w6[7:0], sr_w5[7:0], sr_w4[7:0],
    sr_w3[7:0], sr_w2[7:0], sr_w1[7:0], sr_w0[7:0]
  };
  assign px_east_bus = {
    sr_e7[7:0], sr_e6[7:0], sr_e5[7:0], sr_e4[7:0],
    sr_e3[7:0], sr_e2[7:0], sr_e1[7:0], sr_e0[7:0]
  };

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fetching       <= 1'b0;
      k_i            <= 5'd0;
      f_cyc          <= 5'd0;
      zbuf_ready_q   <= 1'b0;
      emit_active    <= 1'b0;
      emit_b_oh      <= 4'b0001;
      emit_g_oh      <= 5'b00001;
      g_hi_oh        <= 5'b00001;
      hi_reload_en_q <= 1'b0;
      tail_cnt       <= 3'd0;
      ret_v1         <= 1'b0;
      ret_b1         <= 3'd0;
      ret_we_oh      <= 8'd0;
      ker_prime_d1   <= 1'b0;
      ker_rd_d1      <= 1'b0;
      ker_rd_d2      <= 1'b0;
      w_active       <= 1'b0;
      w_ki           <= 5'd0;
      w_kcyc         <= 5'd0;
      w_idx          <= 8'd0;
      w_valid        <= 1'b0;
      w_last_mac     <= 1'b0;
    end else if (job_clear) begin
      fetching       <= 1'b0;
      k_i            <= 5'd0;
      f_cyc          <= 5'd0;
      zbuf_ready_q   <= 1'b0;
      emit_active    <= 1'b0;
      emit_b_oh      <= 4'b0001;
      emit_g_oh      <= 5'b00001;
      g_hi_oh        <= 5'b00001;
      hi_reload_en_q <= 1'b0;
      tail_cnt       <= 3'd0;
      ret_v1         <= 1'b0;
      ret_b1         <= 3'd0;
      ret_we_oh      <= 8'd0;
      ker_prime_d1   <= 1'b0;
      ker_rd_d1      <= 1'b0;
      ker_rd_d2      <= 1'b0;
      w_active       <= 1'b0;
      w_ki           <= 5'd0;
      w_kcyc         <= 5'd0;
      w_idx          <= 8'd0;
      w_valid        <= 1'b0;
      w_last_mac     <= 1'b0;
    end else if (en) begin
      // ------------------------------------------------------------------
      // 1. Image fetch schedule & 2-stage registered one-hot SRAM return
      // ------------------------------------------------------------------
      ret_we_oh <= ret_v1 ? (8'b0000_0001 << ret_b1) : 8'd0;

      if (fetching) begin
        ret_v1       <= f_rd;
        ret_b1       <= f_cyc[2:0];
        zbuf_ready_q <= is_last_krow && (f_cyc == t_krow_m2);

        if (f_cyc == t_krow_m1) begin
          f_cyc <= 5'd0;
          if (is_last_krow) begin
            k_i <= 5'd0;
            if (!tile_start) begin
              fetching <= 1'b0;
            end
          end else begin
            k_i <= k_i + 5'd1;
          end
        end else begin
          f_cyc <= f_cyc + 5'd1;
        end
      end else begin
        ret_v1       <= 1'b0;
        zbuf_ready_q <= 1'b0;
        if (!emit_active && (tail_cnt == 3'd0) && tile_start) begin
          fetching <= 1'b1;
          k_i      <= 5'd0;
          f_cyc    <= 5'd0;
        end
      end

      // ------------------------------------------------------------------
      // 2. Registered one-hot emit phase & tail drain for rows 4..7
      // ------------------------------------------------------------------
      if (emit_active) begin
        if (emit_last_cyc) begin
          emit_b_oh      <= 4'b0001;
          emit_g_oh      <= 5'b00001;
          g_hi_oh        <= g_last_oh;
          hi_reload_en_q <= 1'b1;
          if (!fetching) begin
            emit_active <= 1'b0;
            tail_cnt    <= 3'd4;
          end
        end else if (emit_b_oh[3]) begin
          emit_b_oh      <= 4'b0001;
          emit_g_oh      <= {emit_g_oh[3:0], 1'b0};
          g_hi_oh        <= emit_g_oh;
          hi_reload_en_q <= 1'b1;
        end else begin
          emit_b_oh      <= {emit_b_oh[2:0], 1'b0};
        end
      end else if (tail_cnt != 3'd0) begin
        tail_cnt <= tail_cnt - 3'd1;
        if (tail_cnt == 3'd1) begin
          emit_b_oh      <= 4'b0001;
          emit_g_oh      <= 5'b00001;
          hi_reload_en_q <= 1'b0;
        end else begin
          emit_b_oh      <= {emit_b_oh[2:0], 1'b0};
        end
      end else if (fetching && (k_i == 5'd0) && (f_cyc == 5'd3)) begin
        emit_active    <= 1'b1;
        emit_b_oh      <= 4'b0001;
        emit_g_oh      <= 5'b00001;
        g_hi_oh        <= g_last_oh;
        hi_reload_en_q <= 1'b0;
      end

      // ------------------------------------------------------------------
      // 3. Kernel unpacker control (2-cycle SRAM read latency)
      // ------------------------------------------------------------------
      ker_prime_d1 <= ker_prime_word0;
      ker_rd_d1    <= ker_rd_en;
      ker_rd_d2    <= ker_rd_d1;

      if (ker_prime_d1) begin
        w_active   <= 1'b1;
        w_ki       <= 5'd0;
        w_kcyc     <= 5'd0;
        w_idx      <= 8'd0;
        w_valid    <= 1'b0;
        w_last_mac <= 1'b0;
      end else if (w_active) begin
        if (w_kcyc < cfg_k) begin
          w_valid    <= 1'b1;
          w_last_mac <= (w_ki == k_minus_1) && (w_kcyc == k_minus_1);
          w_idx      <= w_idx + 8'd1;
        end else begin
          w_valid    <= 1'b0;
          w_last_mac <= 1'b0;
        end

        if ((w_ki == k_minus_1) && (w_kcyc == k_minus_1)) begin
          w_active <= 1'b0;
          w_kcyc   <= 5'd0;
          w_ki     <= 5'd0;
        end else if (w_kcyc == t_krow_m1) begin
          w_kcyc <= 5'd0;
          w_ki   <= w_ki + 5'd1;
        end else begin
          w_kcyc <= w_kcyc + 5'd1;
        end
      end else begin
        w_valid    <= 1'b0;
        w_last_mac <= 1'b0;
      end
    end
  end

  // Pure datapath registers (no async reset, no job_clear)
  always @(posedge clk) begin
    if (en) begin
      // 1. Write 2 words/beat into single 16-word row buffer (registered 1-hot enables)
      if (ret_we_oh[0]) begin buf0  <= img_dout_b0; buf2  <= img_dout_b1; end
      if (ret_we_oh[1]) begin buf1  <= img_dout_b0; buf3  <= img_dout_b1; end
      if (ret_we_oh[2]) begin buf4  <= img_dout_b0; buf6  <= img_dout_b1; end
      if (ret_we_oh[3]) begin buf5  <= img_dout_b0; buf7  <= img_dout_b1; end
      if (ret_we_oh[4]) begin buf8  <= img_dout_b0; buf10 <= img_dout_b1; end
      if (ret_we_oh[5]) begin buf9  <= img_dout_b0; buf11 <= img_dout_b1; end
      if (ret_we_oh[6]) begin buf12 <= img_dout_b0; buf14 <= img_dout_b1; end
      if (ret_we_oh[7]) begin buf13 <= img_dout_b0; buf15 <= img_dout_b1; end

      // 2. Default byte shift across all 8 rows (chained sr_e -> sr_w)
      sr_w0 <= {sr_e0[7:0], sr_w0[31:8]}; sr_e0 <= {8'd0, sr_e0[31:8]};
      sr_w1 <= {sr_e1[7:0], sr_w1[31:8]}; sr_e1 <= {8'd0, sr_e1[31:8]};
      sr_w2 <= {sr_e2[7:0], sr_w2[31:8]}; sr_e2 <= {8'd0, sr_e2[31:8]};
      sr_w3 <= {sr_e3[7:0], sr_w3[31:8]}; sr_e3 <= {8'd0, sr_e3[31:8]};
      sr_w4 <= {sr_e4[7:0], sr_w4[31:8]}; sr_e4 <= {8'd0, sr_e4[31:8]};
      sr_w5 <= {sr_e5[7:0], sr_w5[31:8]}; sr_e5 <= {8'd0, sr_e5[31:8]};
      sr_w6 <= {sr_e6[7:0], sr_w6[31:8]}; sr_e6 <= {8'd0, sr_e6[31:8]};
      sr_w7 <= {sr_e7[7:0], sr_w7[31:8]}; sr_e7 <= {8'd0, sr_e7[31:8]};

      // 3. Word-level reloads for rows r = 0..3
      if (emit_active) begin
        if (emit_b_oh[0]) begin
          if (emit_g_oh[0]) sr_w0 <= buf0;
          sr_e0 <= lo_e0;
        end
        if (emit_b_oh[1]) begin
          if (emit_g_oh[0]) sr_w1 <= buf2;
          sr_e1 <= lo_e1;
        end
        if (emit_b_oh[2]) begin
          if (emit_g_oh[0]) sr_w2 <= buf4;
          sr_e2 <= lo_e2;
        end
        if (emit_b_oh[3]) begin
          if (emit_g_oh[0]) sr_w3 <= buf6;
          sr_e3 <= lo_e3;
        end
      end

      // 4. Word-level reloads for rows r = 4..7
      if (hi_reload_en_q) begin
        if (emit_b_oh[0]) begin
          if (g_hi_oh[0]) sr_w4 <= buf8;
          sr_e4 <= hi_e4;
        end
        if (emit_b_oh[1]) begin
          if (g_hi_oh[0]) sr_w5 <= buf10;
          sr_e5 <= hi_e5;
        end
        if (emit_b_oh[2]) begin
          if (g_hi_oh[0]) sr_w6 <= buf12;
          sr_e6 <= hi_e6;
        end
        if (emit_b_oh[3]) begin
          if (g_hi_oh[0]) sr_w7 <= buf14;
          sr_e7 <= hi_e7;
        end
      end

      // 5. Latch tile base row & unpack kernel byte
      if ((zbuf_ready_q || !busy) && tile_start) begin
        cur_row0 <= tile_row0;
      end

      if (ker_rd_d2) begin
        w_word_reg <= ker_dout;
      end

      if (ker_prime_d1) begin
        w_byte <= 8'd0;
      end else if (w_active && (w_kcyc < cfg_k)) begin
        w_byte <= cur_w_byte;
      end else begin
        w_byte <= 8'd0;
      end
    end
  end

endmodule
