// pixel_serializer.v - 4-Beat Staggered Pixel Serializer & Kernel Weight Unpacker
//
// Reads dual-bank circular Image SRAM (2 words/cyc over 4 beats) and Kernel SRAM
// (1 word every 4 active weights) with 2-cycle SRAM read latency (aligned to
// sram_subsystem's posedge capture register). Builds the 1-cycle/row west-edge
// pixel stagger inside 8x4B shift + 6x4B holding registers and emits synchronized
// scalar weights (w_byte, w_valid, w_last_mac) to the 14-stage north skew chain.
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

  // 2-cycle aligned SRAM return metadata (matches sram_subsystem posedge capture)
  reg        ret_v1,    ret_v2;
  reg [1:0]  ret_beat1, ret_beat2;
  reg        ret_swap1, ret_swap2;

  // 8x4B pixel shift registers + 6x4B staggered holding registers
  reg [31:0] sr0, sr1, sr2, sr3, sr4, sr5, sr6, sr7;
  reg [31:0] hold1, hold3, hold4, hold5, hold6, hold7;
  reg        hold1_vld, hold3_vld, hold4_vld, hold5_vld, hold6_vld, hold7_vld;

  // Kernel unpacker state (2-cycle SRAM read latency)
  reg        ker_prime_d1;
  reg        ker_rd_d1;
  reg        ker_rd_d2;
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

  wire [31:0] ret_even  = ret_swap2 ? img_dout_b1 : img_dout_b0;
  wire [31:0] ret_odd   = ret_swap2 ? img_dout_b0 : img_dout_b1;

  // Kernel Port 1 (2-cycle read latency):
  //   - Prime word 0 on (k_i=0, g=0, beat=2).
  //   - Prefetch next word 2 cycles before byte 0 is needed, handling both
  //     intra-row transitions (w_kcyc < K-1, w_idx[1:0]==2) and odd-K row wraps
  //     where byte 3 sits at w_kcyc==0 of the next row (fire at w_kcyc==T_krow-1).
  wire       ker_prime_word0   = fetching && (k_i == 5'd0) && (g == 3'd0) && (beat == 2'd2);
  wire       ker_prefetch_next = w_active && (w_idx[7:2] < ker_last_w) && (
                                   ((w_kcyc < k_minus_1) && (w_idx[1:0] == 2'd2)) ||
                                   ((w_kcyc == t_krow_m1) && (w_idx[1:0] == 2'd3))
                                 );

  assign ker_rd_en   = ker_prime_word0 || ker_prefetch_next;
  assign ker_rd_addr = ker_prime_word0 ? 8'd0 : ({2'b00, w_idx[7:2]} + 8'd1);

  // Whenever ker_rd_d2==1 on an active weight beat, w_idx[1:0] is always 2'd0.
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

  assign px_bus = {
    sr7[7:0], sr6[7:0], sr5[7:0], sr4[7:0],
    sr3[7:0], sr2[7:0], sr1[7:0], sr0[7:0]
  };

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fetching     <= 1'b0;
      k_i          <= 5'd0;
      g            <= 3'd0;
      beat         <= 2'd2;
      tail_cnt     <= 4'd0;
      ret_v1       <= 1'b0;
      ret_v2       <= 1'b0;
      ret_beat1    <= 2'd0;
      ret_beat2    <= 2'd0;
      ret_swap1    <= 1'b0;
      ret_swap2    <= 1'b0;
      hold1_vld    <= 1'b0;
      hold3_vld    <= 1'b0;
      hold4_vld    <= 1'b0;
      hold5_vld    <= 1'b0;
      hold6_vld    <= 1'b0;
      hold7_vld    <= 1'b0;
      ker_prime_d1 <= 1'b0;
      ker_rd_d1    <= 1'b0;
      ker_rd_d2    <= 1'b0;
      w_active     <= 1'b0;
      w_ki         <= 5'd0;
      w_kcyc       <= 5'd0;
      w_idx        <= 8'd0;
      w_valid      <= 1'b0;
      w_last_mac   <= 1'b0;
    end else if (job_clear) begin
      fetching     <= 1'b0;
      k_i          <= 5'd0;
      g            <= 3'd0;
      beat         <= 2'd2;
      tail_cnt     <= 4'd0;
      ret_v1       <= 1'b0;
      ret_v2       <= 1'b0;
      ret_beat1    <= 2'd0;
      ret_beat2    <= 2'd0;
      ret_swap1    <= 1'b0;
      ret_swap2    <= 1'b0;
      hold1_vld    <= 1'b0;
      hold3_vld    <= 1'b0;
      hold4_vld    <= 1'b0;
      hold5_vld    <= 1'b0;
      hold6_vld    <= 1'b0;
      hold7_vld    <= 1'b0;
      ker_prime_d1 <= 1'b0;
      ker_rd_d1    <= 1'b0;
      ker_rd_d2    <= 1'b0;
      w_active     <= 1'b0;
      w_ki         <= 5'd0;
      w_kcyc       <= 5'd0;
      w_idx        <= 8'd0;
      w_valid      <= 1'b0;
      w_last_mac   <= 1'b0;
    end else if (en) begin
      // ------------------------------------------------------------------
      // 1. Control valid tokens for staggered reloads (rotated +1 beat for
      //    2-cycle SRAM capture latency)
      // ------------------------------------------------------------------
      case (beat)
        2'd0: begin
          if (ret_v2 && (ret_beat2 == 2'd2)) hold1_vld <= 1'b1;
          if (hold4_vld)                     hold4_vld <= 1'b0;
        end
        2'd1: begin
          if (hold1_vld)                     hold1_vld <= 1'b0;
          if (hold5_vld)                     hold5_vld <= 1'b0;
          if (ret_v2 && (ret_beat2 == 2'd3)) begin
            hold4_vld <= 1'b1;
            hold5_vld <= 1'b1;
          end
        end
        2'd2: begin
          if (ret_v2 && (ret_beat2 == 2'd0)) hold3_vld <= 1'b1;
          if (hold6_vld)                     hold6_vld <= 1'b0;
        end
        2'd3: begin
          if (hold3_vld)                     hold3_vld <= 1'b0;
          if (hold7_vld)                     hold7_vld <= 1'b0;
          if (ret_v2 && (ret_beat2 == 2'd1)) begin
            hold6_vld <= 1'b1;
            hold7_vld <= 1'b1;
          end
        end
      endcase

      // ------------------------------------------------------------------
      // 2. Fetch schedule, 2-stage return metadata, and tail drain
      // ------------------------------------------------------------------
      ret_v2    <= ret_v1;
      ret_beat2 <= ret_beat1;
      ret_swap2 <= ret_swap1;

      if (fetching) begin
        ret_v1    <= 1'b1;
        ret_beat1 <= beat;
        ret_swap1 <= swap_banks;

        if (beat == 2'd1) begin
          if (is_last_group) begin
            if (tile_start) begin
              fetching <= 1'b1;
              k_i      <= 5'd0;
              g        <= 3'd0;
              beat     <= 2'd2;
              tail_cnt <= 4'd0;
            end else begin
              fetching <= 1'b0;
              k_i      <= 5'd0;
              g        <= 3'd0;
              beat     <= 2'd2;
              tail_cnt <= 4'd10;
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
        ret_v1 <= 1'b0;
        if (tail_cnt != 4'd0) begin
          tail_cnt <= tail_cnt - 4'd1;
          beat     <= beat + 2'd1;
        end
        if ((tail_cnt == 4'd0) && tile_start) begin
          fetching <= 1'b1;
          k_i      <= 5'd0;
          g        <= 3'd0;
          beat     <= 2'd2;
        end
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

  // Pure datapath registers (no async reset, no job_clear): qualified by
  // w_valid, hold*_vld, ret_v2, and systolic valid_v tokens.
  always @(posedge clk) begin
    if (en) begin
      sr0 <= {8'd0, sr0[31:8]};
      sr1 <= {8'd0, sr1[31:8]};
      sr2 <= {8'd0, sr2[31:8]};
      sr3 <= {8'd0, sr3[31:8]};
      sr4 <= {8'd0, sr4[31:8]};
      sr5 <= {8'd0, sr5[31:8]};
      sr6 <= {8'd0, sr6[31:8]};
      sr7 <= {8'd0, sr7[31:8]};

      case (beat)
        2'd0: begin
          if (ret_v2 && (ret_beat2 == 2'd2)) begin
            sr0   <= ret_even;
            hold1 <= ret_odd;
          end
          if (hold4_vld) sr4 <= hold4;
        end
        2'd1: begin
          if (hold1_vld) sr1 <= hold1;
          if (hold5_vld) sr5 <= hold5;
          if (ret_v2 && (ret_beat2 == 2'd3)) begin
            hold4 <= ret_even;
            hold5 <= ret_odd;
          end
        end
        2'd2: begin
          if (ret_v2 && (ret_beat2 == 2'd0)) begin
            sr2   <= ret_even;
            hold3 <= ret_odd;
          end
          if (hold6_vld) sr6 <= hold6;
        end
        2'd3: begin
          if (hold3_vld) sr3 <= hold3;
          if (hold7_vld) sr7 <= hold7;
          if (ret_v2 && (ret_beat2 == 2'd1)) begin
            hold6 <= ret_even;
            hold7 <= ret_odd;
          end
        end
      endcase

      if (fetching && (beat == 2'd1) && is_last_group && tile_start) begin
        cur_row0 <= tile_row0;
      end else if (!fetching && (tail_cnt == 4'd0) && tile_start) begin
        cur_row0 <= tile_row0;
      end

      if (ker_rd_d2) begin
        w_word_reg <= ker_dout;
      end

      if (ker_prime_d1) begin
        w_byte <= 8'd0;
      end else if (w_active) begin
        if (w_kcyc < cfg_k) begin
          w_byte <= cur_w_byte;
        end else begin
          w_byte <= 8'd0;
        end
      end else begin
        w_byte <= 8'd0;
      end
    end
  end

endmodule
