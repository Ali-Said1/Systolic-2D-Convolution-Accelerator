// input_aligner.v - Kernel/Image Input Router & 3-Byte Residual Row-Aligner
//
// Receives continuous 32-bit packed words from the external stream:
//   1. First ceil(K^2/4) words -> Mirrored Kernel region (addr 192..255 in both banks).
//   2. Remaining ceil(N^2/4) words -> 3-byte residual staging aligner (24 data FFs),
//      which aligns every image row to col 0 and writes 32-bit words into Bank 0
//      (col[3]==0) and Bank 1 (col[3]==1) at addr = {wr_row_mod24[4:0], col[5:4], col[2]}
//      (addr 0..191 = 24-row circular image buffer).
//
// Key features:
//   - 15-entry LUT for ker_last_w avoids a runtime 5x5 multiplier + subtractor.
//   - Row tails (N % 4 != 0) zero-fill unused upper bytes with wmask = 4'b1111 to
//     prevent OpenRAM X-propagation in Gate-Level Simulation (GLS).
//   - 1-cycle flush stall (in_ready=0) drains buffered residuals at mid-word row
//     wraps and EOF tail; 0 flush stalls when N % 4 == 0 (e.g. N=16, 64).
//   - 24-row circular guard freezes in_ready=0 when rows_written - eff_row0 >= 23
//     (max K=16 needs at most 16 active rows -> 7-row write-ahead cushion, 0 stalls).
//
// Verilog-2005 compliant.

`timescale 1ns/1ps

module input_aligner (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        job_start,
  input  wire [6:0]  cfg_n,
  input  wire [4:0]  cfg_k,
  input  wire [31:0] in_data,
  input  wire        in_valid,
  input  wire [5:0]  row0_cur,
  input  wire        compute_active,
  output reg         in_ready,
  output reg         ker_wr_en,
  output reg  [7:0]  ker_wr_addr,
  output reg  [31:0] ker_wr_data,
  output reg  [3:0]  ker_wr_wmask,
  output reg         img_wr_en,
  output reg         img_wr_bank,
  output reg  [7:0]  img_wr_addr,
  output reg  [31:0] img_wr_data,
  output reg  [3:0]  img_wr_wmask,
  output reg  [6:0]  rows_written,
  output reg         input_done
);

  localparam [1:0] ST_IDLE = 2'd0;
  localparam [1:0] ST_KER  = 2'd1;
  localparam [1:0] ST_IMG  = 2'd2;

  reg [1:0] state;
  reg [5:0] cfg_n_m1;       // N - 1 in [15..63], latched at job_start
  reg [5:0] ker_last_w;     // ceil(K^2 / 4) - 1, latched at job_start
  reg [5:0] ker_cnt;
  reg [4:0] wr_row_mod24;   // 0..23 circular row index (addr 0..191 in each 1KB bank)

  // Word-aligned column counter (wr_col = {1'b0, wr_word_col, 2'b00}) + 3B residual
  reg [3:0] wr_word_col;
  reg [7:0] buf0;
  reg [7:0] buf1;
  reg [7:0] buf2;
  reg [1:0] cnt;

  // Combinational 15-entry LUT: ceil(K^2 / 4) - 1 for legal K in [2..16]
  reg [5:0] ker_last_w_lut;
  always @(*) begin
    case (cfg_k)
      5'd2:    ker_last_w_lut = 6'd0;
      5'd3:    ker_last_w_lut = 6'd2;
      5'd4:    ker_last_w_lut = 6'd3;
      5'd5:    ker_last_w_lut = 6'd6;
      5'd6:    ker_last_w_lut = 6'd8;
      5'd7:    ker_last_w_lut = 6'd12;
      5'd8:    ker_last_w_lut = 6'd15;
      5'd9:    ker_last_w_lut = 6'd20;
      5'd10:   ker_last_w_lut = 6'd24;
      5'd11:   ker_last_w_lut = 6'd30;
      5'd12:   ker_last_w_lut = 6'd35;
      5'd13:   ker_last_w_lut = 6'd42;
      5'd14:   ker_last_w_lut = 6'd48;
      5'd15:   ker_last_w_lut = 6'd56;
      default: ker_last_w_lut = 6'd63;
    endcase
  end

  // Circular 24-row buffer guard (no unsigned wrap; guarantees rows_written - eff_row0 <= 23)
  wire [6:0] eff_row0      = compute_active ? {1'b0, row0_cur} : 7'd0;
  wire [6:0] row_limit     = eff_row0 + 7'd23;
  wire       can_write_row = (rows_written < row_limit);

  // Image write geometry & 7-byte aligner window
  wire [6:0] cfg_n_m1_full = cfg_n - 7'd1;
  wire [5:0] cfg_n_m1_in   = cfg_n_m1_full[5:0];
  wire       is_row_last   = (wr_word_col == cfg_n_m1[5:2]);
  wire [2:0] need          = is_row_last ? ({1'b0, cfg_n_m1[1:0]} + 3'd1) : 3'd4;
  wire       do_flush      = is_row_last && (cnt > cfg_n_m1[1:0]);
  wire [1:0] next_cnt      = cnt - need[1:0];

  reg        in_ready_q;
  wire [3:0] next_wr_word_col = wr_word_col + 4'd1;
  wire [6:0] next_rows_written = rows_written + 7'd1;
  wire       next_is_row_last = (next_wr_word_col == cfg_n_m1[5:2]);
  wire       next_do_flush    = next_is_row_last && (next_cnt > cfg_n_m1[1:0]);

  reg        do_write;
  reg        do_accept;

  reg [7:0]  win0, win1, win2, win3, win4, win5, win6;
  reg [7:0]  next_buf0, next_buf1, next_buf2;

  always @(*) begin
    in_ready     = in_ready_q;
    ker_wr_en    = 1'b0;
    ker_wr_addr  = 8'd0;
    ker_wr_data  = 32'd0;
    ker_wr_wmask = 4'b0000;
    img_wr_en    = 1'b0;
    img_wr_bank  = 1'b0;
    img_wr_addr  = 8'd0;
    img_wr_data  = 32'd0;
    img_wr_wmask = 4'b0000;
    do_accept    = 1'b0;
    do_write     = 1'b0;

    // 7-byte shift/drain window: buffered residuals followed by 4 incoming bytes
    win0 = 8'd0;
    win1 = 8'd0;
    win2 = 8'd0;
    win3 = 8'd0;
    win4 = 8'd0;
    win5 = 8'd0;
    win6 = 8'd0;
    case (cnt)
      2'd0: begin
        win0 = in_data[7:0];
        win1 = in_data[15:8];
        win2 = in_data[23:16];
        win3 = in_data[31:24];
      end
      2'd1: begin
        win0 = buf0;
        win1 = in_data[7:0];
        win2 = in_data[15:8];
        win3 = in_data[23:16];
        win4 = in_data[31:24];
      end
      2'd2: begin
        win0 = buf0;
        win1 = buf1;
        win2 = in_data[7:0];
        win3 = in_data[15:8];
        win4 = in_data[23:16];
        win5 = in_data[31:24];
      end
      default: begin
        win0 = buf0;
        win1 = buf1;
        win2 = buf2;
        win3 = in_data[7:0];
        win4 = in_data[15:8];
        win5 = in_data[23:16];
        win6 = in_data[31:24];
      end
    endcase

    // Shift residual bytes left by `need` after forming the outgoing write word
    case (need)
      3'd1: begin
        next_buf0 = win1;
        next_buf1 = win2;
        next_buf2 = win3;
      end
      3'd2: begin
        next_buf0 = win2;
        next_buf1 = win3;
        next_buf2 = win4;
      end
      3'd3: begin
        next_buf0 = win3;
        next_buf1 = win4;
        next_buf2 = win5;
      end
      default: begin
        next_buf0 = win4;
        next_buf1 = win5;
        next_buf2 = win6;
      end
    endcase

    case (state)
      ST_KER: begin
        ker_wr_en    = in_valid;
        ker_wr_addr  = {2'b00, ker_cnt};
        ker_wr_data  = in_data;
        ker_wr_wmask = 4'b1111;
      end

      ST_IMG: begin
        do_accept = in_ready_q && in_valid;
        do_write  = can_write_row && (do_flush || do_accept);

        img_wr_en    = do_write;
        img_wr_bank  = wr_word_col[1];
        img_wr_addr  = {wr_row_mod24, wr_word_col[3:2], wr_word_col[0]};
        // Zero-fill upper unused bytes with 4'b1111 so OpenRAM words never retain X in GLS.
        img_wr_wmask = do_write ? 4'b1111 : 4'b0000;

        case (need)
          3'd1:    img_wr_data = {24'd0, win0};
          3'd2:    img_wr_data = {16'd0, win1, win0};
          3'd3:    img_wr_data = {8'd0,  win2, win1, win0};
          default: img_wr_data = {win3, win2, win1, win0};
        endcase
      end

      default: begin
      end
    endcase
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state        <= ST_IDLE;
      ker_cnt      <= 6'd0;
      wr_word_col  <= 4'd0;
      rows_written <= 7'd0;
      wr_row_mod24 <= 5'd0;
      cnt          <= 2'd0;
      input_done   <= 1'b0;
      in_ready_q   <= 1'b0;
    end else if (job_start) begin
      state        <= ST_KER;
      ker_cnt      <= 6'd0;
      wr_word_col  <= 4'd0;
      rows_written <= 7'd0;
      wr_row_mod24 <= 5'd0;
      cnt          <= 2'd0;
      input_done   <= 1'b0;
      in_ready_q   <= 1'b1;
    end else begin
      case (state)
        ST_KER: begin
          in_ready_q <= 1'b1;
          if (in_valid) begin
            if (ker_cnt == ker_last_w) begin
              ker_cnt <= 6'd0;
              state   <= ST_IMG;
            end else begin
              ker_cnt <= ker_cnt + 6'd1;
            end
          end
        end

        ST_IMG: begin
          if (do_write) begin
            if (is_row_last) begin
              wr_word_col  <= 4'd0;
              rows_written <= next_rows_written;
              wr_row_mod24 <= (wr_row_mod24 == 5'd23) ? 5'd0 : (wr_row_mod24 + 5'd1);
              if (rows_written[5:0] == cfg_n_m1) begin
                state      <= ST_IDLE;
                input_done <= 1'b1;
                cnt        <= 2'd0;
                in_ready_q <= 1'b0;
              end else begin
                cnt        <= next_cnt;
                in_ready_q <= (next_rows_written < row_limit);
              end
            end else begin
              wr_word_col <= next_wr_word_col;
              cnt         <= next_cnt;
              in_ready_q  <= can_write_row && !next_do_flush;
            end
          end else begin
            in_ready_q <= can_write_row && !do_flush;
          end
        end

        default: begin
          state      <= ST_IDLE;
          in_ready_q <= 1'b0;
        end
      endcase
    end
  end

  // Datapath residual & config FFs (no async reset; written before read)
  always @(posedge clk) begin
    if (job_start) begin
      cfg_n_m1   <= cfg_n_m1_in;
      ker_last_w <= ker_last_w_lut;
    end else if ((state == ST_IMG) && do_write &&
                 (!is_row_last || (rows_written[5:0] != cfg_n_m1))) begin
      if (next_cnt >= 2'd1) buf0 <= next_buf0;
      if (next_cnt >= 2'd2) buf1 <= next_buf1;
      if (next_cnt == 2'd3) buf2 <= next_buf2;
    end
  end

endmodule
