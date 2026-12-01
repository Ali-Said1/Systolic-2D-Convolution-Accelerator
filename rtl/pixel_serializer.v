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
  output wire [63:0] px_bus,
  output reg  [7:0]  w_byte,
  output reg         w_valid,
  output reg         w_last_mac
);

  // Image fetch FSM & group counters
  reg        fetching;
  reg [5:0]  cur_row0;
  reg [4:0]  k_i;
  reg [2:0]  g;
  reg [1:0]  beat;
  reg [3:0]  tail_cnt;

  // 1-cycle aligned SRAM return metadata
  reg        ret_valid;
  reg [1:0]  ret_beat;
  reg        ret_swap;

  // 8x4B pixel shift registers + 6x4B staggered holding registers
  reg [31:0] sr0, sr1, sr2, sr3, sr4, sr5, sr6, sr7;
  reg [31:0] hold1, hold3, hold4, hold5, hold6, hold7;
  reg        hold1_vld, hold3_vld, hold4_vld, hold5_vld, hold6_vld, hold7_vld;

  // Kernel unpacker state
  reg        ker_rd_d1;
  reg        w_active;
  reg [4:0]  w_ki;
  reg [4:0]  w_kcyc;
  reg [7:0]  w_idx;
  reg [31:0] w_word_reg;

  // Derived tile geometry: G = ceil((K + 7) / 4) = (K + 10) >> 2, T_krow = 4 * G
  wire [5:0] k_plus_10  = {1'b0, cfg_k} + 6'd10;
  wire [2:0] num_groups = k_plus_10[4:2];
  wire [4:0] k_minus_1  = cfg_k - 5'd1;
  wire [2:0] g_minus_1  = num_groups - 3'd1;
  wire [4:0] t_krow_m1  = {num_groups, 2'b00} - 5'd1;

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

  wire       is_last_group = (k_i == k_minus_1) && (g == g_minus_1);

  // Ready when completely idle, or on final fetch beat for zero-bubble handoff
  assign tile_ready = (!fetching && (tail_cnt == 4'd0)) ||
                      (fetching && is_last_group && (beat == 2'd1));
  assign busy       = fetching || (tail_cnt != 4'd0);

  // Circular 32-row image address generator
  wire [4:0] img_row = cur_row0[4:0] + k_i;

  reg [5:0] base_even;
  always @(*) begin
    case (beat)
      2'd2: base_even = 6'd0;
      2'd3: base_even = 6'd32;
      2'd0: base_even = 6'd16;
      2'd1: base_even = 6'd48;
    endcase
  end

  wire [5:0] col_even   = base_even + {1'b0, g, 2'b00};
  wire [5:0] col_odd    = col_even + 6'd8;
  wire       swap_banks = col_even[3];

  wire [7:0] addr_even  = {img_row, col_even[5:4], col_even[2]};
  wire [7:0] addr_odd   = {img_row, col_odd[5:4],  col_odd[2]};

  assign img_rd_en_b0   = fetching;
  assign img_rd_en_b1   = fetching;
  assign img_rd_addr_b0 = swap_banks ? addr_odd  : addr_even;
  assign img_rd_addr_b1 = swap_banks ? addr_even : addr_odd;

  wire [31:0] ret_even  = ret_swap ? img_dout_b1 : img_dout_b0;
  wire [31:0] ret_odd   = ret_swap ? img_dout_b0 : img_dout_b1;

  // Kernel Port 1: prime word 0 on (k_i=0, g=0, beat=2), prefetch on every 4th active weight
  wire       ker_prime_word0   = fetching && (k_i == 5'd0) && (g == 3'd0) && (beat == 2'd2);
  wire       ker_prefetch_next = w_active && (w_kcyc < cfg_k) &&
                                 (w_idx[1:0] == 2'd3) && (w_idx[7:2] < ker_last_w);

  assign ker_rd_en   = ker_prime_word0 || ker_prefetch_next;
  assign ker_rd_addr = ker_prime_word0 ? 8'd0 : ({2'b00, w_idx[7:2]} + 8'd1);

  wire [31:0] w_word_cur = ker_rd_d1 ? ker_dout : w_word_reg;
  reg  [7:0]  cur_w_byte;
  always @(*) begin
    case (w_idx[1:0])
      2'd0: cur_w_byte = w_word_cur[7:0];
      2'd1: cur_w_byte = w_word_cur[15:8];
      2'd2: cur_w_byte = w_word_cur[23:16];
      2'd3: cur_w_byte = w_word_cur[31:24];
    endcase
  end

  assign px_bus = {
    sr7[7:0], sr6[7:0], sr5[7:0], sr4[7:0],
    sr3[7:0], sr2[7:0], sr1[7:0], sr0[7:0]
  };

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fetching   <= 1'b0;
      cur_row0   <= 6'd0;
      k_i        <= 5'd0;
      g          <= 3'd0;
      beat       <= 2'd2;
      tail_cnt   <= 4'd0;
      ret_valid  <= 1'b0;
      ret_beat   <= 2'd0;
      ret_swap   <= 1'b0;
      sr0        <= 32'd0;
      sr1        <= 32'd0;
      sr2        <= 32'd0;
      sr3        <= 32'd0;
      sr4        <= 32'd0;
      sr5        <= 32'd0;
      sr6        <= 32'd0;
      sr7        <= 32'd0;
      hold1      <= 32'd0;
      hold3      <= 32'd0;
      hold4      <= 32'd0;
      hold5      <= 32'd0;
      hold6      <= 32'd0;
      hold7      <= 32'd0;
      hold1_vld  <= 1'b0;
      hold3_vld  <= 1'b0;
      hold4_vld  <= 1'b0;
      hold5_vld  <= 1'b0;
      hold6_vld  <= 1'b0;
      hold7_vld  <= 1'b0;
      ker_rd_d1  <= 1'b0;
      w_active   <= 1'b0;
      w_ki       <= 5'd0;
      w_kcyc     <= 5'd0;
      w_idx      <= 8'd0;
      w_word_reg <= 32'd0;
      w_byte     <= 8'd0;
      w_valid    <= 1'b0;
      w_last_mac <= 1'b0;
    end else if (job_clear) begin
      fetching   <= 1'b0;
      cur_row0   <= 6'd0;
      k_i        <= 5'd0;
      g          <= 3'd0;
      beat       <= 2'd2;
      tail_cnt   <= 4'd0;
      ret_valid  <= 1'b0;
      ret_beat   <= 2'd0;
      ret_swap   <= 1'b0;
      sr0        <= 32'd0;
      sr1        <= 32'd0;
      sr2        <= 32'd0;
      sr3        <= 32'd0;
      sr4        <= 32'd0;
      sr5        <= 32'd0;
      sr6        <= 32'd0;
      sr7        <= 32'd0;
      hold1      <= 32'd0;
      hold3      <= 32'd0;
      hold4      <= 32'd0;
      hold5      <= 32'd0;
      hold6      <= 32'd0;
      hold7      <= 32'd0;
      hold1_vld  <= 1'b0;
      hold3_vld  <= 1'b0;
      hold4_vld  <= 1'b0;
      hold5_vld  <= 1'b0;
      hold6_vld  <= 1'b0;
      hold7_vld  <= 1'b0;
      ker_rd_d1  <= 1'b0;
      w_active   <= 1'b0;
      w_ki       <= 5'd0;
      w_kcyc     <= 5'd0;
      w_idx      <= 8'd0;
      w_word_reg <= 32'd0;
      w_byte     <= 8'd0;
      w_valid    <= 1'b0;
      w_last_mac <= 1'b0;
    end else if (en) begin
      // ------------------------------------------------------------------
      // 1. Default 1-byte shift on all 8 row serializers + staggered reloads
      // ------------------------------------------------------------------
      sr0 <= {8'd0, sr0[31:8]};
      sr1 <= {8'd0, sr1[31:8]};
      sr2 <= {8'd0, sr2[31:8]};
      sr3 <= {8'd0, sr3[31:8]};
      sr4 <= {8'd0, sr4[31:8]};
      sr5 <= {8'd0, sr5[31:8]};
      sr6 <= {8'd0, sr6[31:8]};
      sr7 <= {8'd0, sr7[31:8]};

      case (beat)
        2'd3: begin
          // ret_beat == 2: returned data is (r0, r1)
          if (ret_valid && (ret_beat == 2'd2)) begin
            sr0       <= ret_even;
            hold1     <= ret_odd;
            hold1_vld <= 1'b1;
          end
          if (hold4_vld) begin
            sr4       <= hold4;
            hold4_vld <= 1'b0;
          end
        end
        2'd0: begin
          // ret_beat == 3: returned data is (r4, r5)
          if (hold1_vld) begin
            sr1       <= hold1;
            hold1_vld <= 1'b0;
          end
          if (hold5_vld) begin
            sr5       <= hold5;
            hold5_vld <= 1'b0;
          end
          if (ret_valid && (ret_beat == 2'd3)) begin
            hold4     <= ret_even;
            hold5     <= ret_odd;
            hold4_vld <= 1'b1;
            hold5_vld <= 1'b1;
          end
        end
        2'd1: begin
          // ret_beat == 0: returned data is (r2, r3)
          if (ret_valid && (ret_beat == 2'd0)) begin
            sr2       <= ret_even;
            hold3     <= ret_odd;
            hold3_vld <= 1'b1;
          end
          if (hold6_vld) begin
            sr6       <= hold6;
            hold6_vld <= 1'b0;
          end
        end
        2'd2: begin
          // ret_beat == 1: returned data is (r6, r7)
          if (hold3_vld) begin
            sr3       <= hold3;
            hold3_vld <= 1'b0;
          end
          if (hold7_vld) begin
            sr7       <= hold7;
            hold7_vld <= 1'b0;
          end
          if (ret_valid && (ret_beat == 2'd1)) begin
            hold6     <= ret_even;
            hold7     <= ret_odd;
            hold6_vld <= 1'b1;
            hold7_vld <= 1'b1;
          end
        end
      endcase

      // ------------------------------------------------------------------
      // 2. Fetch schedule, group/krow counters, and tail drain
      // ------------------------------------------------------------------
      if (fetching) begin
        ret_valid <= 1'b1;
        ret_beat  <= beat;
        ret_swap  <= swap_banks;

        if (beat == 2'd1) begin
          if (is_last_group) begin
            if (tile_start) begin
              fetching <= 1'b1;
              cur_row0 <= tile_row0;
              k_i      <= 5'd0;
              g        <= 3'd0;
              beat     <= 2'd2;
              tail_cnt <= 4'd0;
            end else begin
              fetching <= 1'b0;
              k_i      <= 5'd0;
              g        <= 3'd0;
              beat     <= 2'd2;
              tail_cnt <= 4'd9;
            end
          end else begin
            beat <= 2'd2;
            if (g == g_minus_1) begin
              g   <= 3'd0;
              k_i <= k_i + 5'd1;
            end else begin
              g   <= g + 3'd1;
            end
          end
        end else begin
          beat <= beat + 2'd1;
        end
      end else begin
        ret_valid <= 1'b0;
        if (tail_cnt != 4'd0) begin
          tail_cnt <= tail_cnt - 4'd1;
          beat     <= beat + 2'd1;
        end
        if ((tail_cnt == 4'd0) && tile_start) begin
          fetching <= 1'b1;
          cur_row0 <= tile_row0;
          k_i      <= 5'd0;
          g        <= 3'd0;
          beat     <= 2'd2;
        end
      end

      // ------------------------------------------------------------------
      // 3. Kernel 4-byte-to-1-byte/cycle unpacker (aligned 1:1 with sr0)
      // ------------------------------------------------------------------
      if (ker_rd_d1) begin
        w_word_reg <= ker_dout;
      end
      ker_rd_d1 <= ker_rd_en;

      if (ker_prime_word0) begin
        w_active   <= 1'b1;
        w_ki       <= 5'd0;
        w_kcyc     <= 5'd0;
        w_idx      <= 8'd0;
        w_byte     <= 8'd0;
        w_valid    <= 1'b0;
        w_last_mac <= 1'b0;
      end else if (w_active) begin
        if (w_kcyc < cfg_k) begin
          w_byte     <= cur_w_byte;
          w_valid    <= 1'b1;
          w_last_mac <= (w_ki == k_minus_1) && (w_kcyc == k_minus_1);
          w_idx      <= w_idx + 8'd1;
        end else begin
          w_byte     <= 8'd0;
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
        w_byte     <= 8'd0;
        w_valid    <= 1'b0;
        w_last_mac <= 1'b0;
      end
    end
  end

endmodule
