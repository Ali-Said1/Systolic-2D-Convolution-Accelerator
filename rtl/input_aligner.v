// input_aligner.v - Unified Kernel & Image 3-Byte Residual Row-Aligner (CMPG307 WS)
//
// Reuses a single 3-byte residual row-aligner for both input phases:
//   1. ST_KER: unpacks KxK weights into row-aligned 32-bit words in Bank 1
//              at addr = {kr[3:0], wcol[1:0]} (0..63), zero-filling row tails.
//              Discards unused trailing bytes of the final kernel word so the
//              image starts cleanly on the next input word.
//   2. ST_IMG: unpacks NxN pixels into row-aligned 32-bit words in Bank 0
//              at addr = {wr_row[3:0], wcol[3:0]} (0..255, 16-row circular).
//              Stalls when Bank 0 Port 0 is busy (img_p0_busy) or when
//              rows_written >= oldest_row_needed + 16.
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
  output reg         in_ready,

  // Flow control from ctrl_top / pixel_serializer
  input  wire [6:0]  oldest_row_needed, // Oldest image row still needed by active pass
  input  wire [4:0]  r0_safe_wcol,      // Word-level safe overwrite limit for oldest row during cb=1
  input  wire        img_p0_busy,       // Bank 0 Port 0 is being read by pixel_serializer

  // Kernel write port (Bank 1 Port 0, addr 0..63)
  output reg         ker_wr_en,
  output reg  [5:0]  ker_wr_addr,
  output reg  [31:0] ker_wr_data,
  output reg  [3:0]  ker_wr_wmask,

  // Image write port (Bank 0 Port 0, addr 0..255)
  output reg         img_wr_en,
  output reg  [7:0]  img_wr_addr,
  output reg  [31:0] img_wr_data,
  output reg  [3:0]  img_wr_wmask,

  // Status to ctrl_top
  output reg         ker_done,
  output reg  [6:0]  rows_written,
  output reg         input_done
);

  localparam [1:0] ST_IDLE = 2'd0;
  localparam [1:0] ST_KER  = 2'd1;
  localparam [1:0] ST_IMG  = 2'd2;

  reg [1:0] state;
  reg [6:0] cfg_n_q;
  reg [4:0] cfg_k_q;

  reg [6:0] cur_row;
  reg [6:0] cur_col; // always a multiple of 4 (word-aligned column)
  reg [7:0] buf0, buf1, buf2;
  reg [1:0] cnt;     // 0..3 residual bytes buffered

  // 2-entry unreset input skid FIFO + 11-bit word counter:
  // completely severs g_ph / img_p0_busy / r0_safe_wcol / core_ready from in_ready.
  reg        init_words_q;
  reg [10:0] in_words_rem;
  reg [1:0]  skid_cnt;
  reg [31:0] skid_d0, skid_d1;

  wire is_ker = (state == ST_KER);
  wire is_img = (state == ST_IMG);

  wire [6:0] row_width = is_ker ? {2'b00, cfg_k_q} : cfg_n_q;
  wire [6:0] rem_in_row = row_width - cur_col; // >= 1
  wire [2:0] need_bytes = (rem_in_row >= 7'd4) ? 3'd4 : rem_in_row[2:0];
  wire       row_last_word = (rem_in_row <= 7'd4);
  wire       is_last_row   = (cur_row + 7'd1 == row_width);

  // Can we form a complete output word from buffered bytes alone (flush cycle)?
  wire can_flush = ({1'b0, cnt} >= need_bytes);

  // Circular 16-row guard for ST_IMG (with word-level row0 release during cb=1)
  wire [6:0] row_limit     = oldest_row_needed + 7'd16;
  wire       wrap_word_ok  = (rows_written == row_limit) && ({1'b0, cur_col[5:2]} < r0_safe_wcol);
  wire       can_write_img = ((rows_written < row_limit) || wrap_word_ok) && !img_p0_busy;
  wire       can_emit      = is_ker ? 1'b1 : can_write_img;

  wire        ext_fire   = in_ready && in_valid;
  wire        core_ready = (is_ker || is_img) && can_emit && !can_flush;
  wire        core_valid = (skid_cnt != 2'd0) || ext_fire;
  wire [31:0] core_data  = (skid_cnt != 2'd0) ? skid_d0 : in_data;

  wire fire_flush = (is_ker || is_img) && can_emit && can_flush;
  wire fire_in    = core_ready && core_valid;
  wire fire       = fire_flush || fire_in;

  // Exact input word count computed 1 cycle after job_start from registered cfg_*_q
  wire [12:0] n_sq_p3     = ({6'd0, cfg_n_q} * {6'd0, cfg_n_q}) + 13'd3;
  wire [8:0]  k_sq_p3     = ({4'd0, cfg_k_q} * {4'd0, cfg_k_q}) + 9'd3;
  wire [10:0] total_words = n_sq_p3[12:2] + {4'd0, k_sq_p3[8:2]};
  wire [10:0] words_base  = init_words_q ? total_words : in_words_rem;
  wire [10:0] words_nxt   = ext_fire ? (words_base - 11'd1) : words_base;

  // Fast local in_ready_nxt: zero dependency on g_ph, img_p0_busy, r0_safe_wcol, or core_ready
  wire has_more_words       = init_words_q ? 1'b1 : (in_words_rem > {10'd0, ext_fire});
  wire skid_full_next_bound = (skid_cnt == 2'd2) || ((skid_cnt == 2'd1) && ext_fire);
  wire in_ready_nxt         = has_more_words && !skid_full_next_bound;

  // 7-byte window: {buf0..buf2 (cnt bytes), core_data (4 bytes if fire_in)}
  reg [7:0] w0, w1, w2, w3, w4, w5, w6;
  always @(*) begin
    case (cnt)
      2'd0: begin
        w0 = core_data[7:0];   w1 = core_data[15:8];  w2 = core_data[23:16]; w3 = core_data[31:24];
        w4 = 8'd0;             w5 = 8'd0;             w6 = 8'd0;
      end
      2'd1: begin
        w0 = buf0;             w1 = core_data[7:0];   w2 = core_data[15:8];  w3 = core_data[23:16];
        w4 = core_data[31:24]; w5 = 8'd0;             w6 = 8'd0;
      end
      2'd2: begin
        w0 = buf0;             w1 = buf1;             w2 = core_data[7:0];   w3 = core_data[15:8];
        w4 = core_data[23:16]; w5 = core_data[31:24]; w6 = 8'd0;
      end
      default: begin
        w0 = buf0;             w1 = buf1;             w2 = buf2;             w3 = core_data[7:0];
        w4 = core_data[15:8];  w5 = core_data[23:16]; w6 = core_data[31:24];
      end
    endcase
  end

  // Zero-fill unused bytes above need_bytes
  wire [7:0] b0_out = w0;
  wire [7:0] b1_out = (need_bytes >= 3'd2) ? w1 : 8'd0;
  wire [7:0] b2_out = (need_bytes >= 3'd3) ? w2 : 8'd0;
  wire [7:0] b3_out = (need_bytes >= 3'd4) ? w3 : 8'd0;
  wire [31:0] wr_word = {b3_out, b2_out, b1_out, b0_out};

  // Remaining bytes in window after consuming need_bytes
  wire [2:0] avail_bytes = {1'b0, cnt} + (fire_in ? 3'd4 : 3'd0);
  wire [2:0] next_cnt_w  = avail_bytes - need_bytes;

  reg [7:0] nb0, nb1, nb2;
  always @(*) begin
    case (need_bytes)
      3'd1: begin nb0 = w1; nb1 = w2; nb2 = w3; end
      3'd2: begin nb0 = w2; nb1 = w3; nb2 = w4; end
      3'd3: begin nb0 = w3; nb1 = w4; nb2 = w5; end
      default: begin nb0 = w4; nb1 = w5; nb2 = w6; end
    endcase
  end

  // Control registers (async active-low reset)
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state        <= ST_IDLE;
      cfg_n_q      <= 7'd16;
      cfg_k_q      <= 5'd3;
      cur_row      <= 7'd0;
      cur_col      <= 7'd0;
      buf0         <= 8'd0;
      buf1         <= 8'd0;
      buf2         <= 8'd0;
      cnt          <= 2'd0;
      init_words_q <= 1'b0;
      in_words_rem <= 11'd0;
      skid_cnt     <= 2'd0;
      ker_wr_en    <= 1'b0;
      ker_wr_addr  <= 6'd0;
      ker_wr_wmask <= 4'b1111;
      img_wr_en    <= 1'b0;
      img_wr_addr  <= 8'd0;
      img_wr_wmask <= 4'b1111;
      ker_done     <= 1'b0;
      rows_written <= 7'd0;
      input_done   <= 1'b0;
      in_ready     <= 1'b0;
    end else begin
      ker_wr_en <= 1'b0;
      img_wr_en <= 1'b0;

      if (job_start) begin
        init_words_q <= 1'b1;
        in_words_rem <= 11'd2;
        skid_cnt     <= 2'd0;
        state        <= ST_KER;
        cfg_n_q      <= cfg_n;
        cfg_k_q      <= cfg_k;
        cur_row      <= 7'd0;
        cur_col      <= 7'd0;
        cnt          <= 2'd0;
        ker_done     <= 1'b0;
        rows_written <= 7'd0;
        input_done   <= 1'b0;
        in_ready     <= 1'b1;
      end else begin
        init_words_q <= 1'b0;
        in_words_rem <= words_nxt;
        in_ready     <= in_ready_nxt;

        // 2-entry skid count update
        case (skid_cnt)
          2'd0: begin
            if (ext_fire && !core_ready) skid_cnt <= 2'd1;
          end
          2'd1: begin
            if (core_ready && !ext_fire)      skid_cnt <= 2'd0;
            else if (!core_ready && ext_fire) skid_cnt <= 2'd2;
          end
          default: begin
            if (core_ready) skid_cnt <= 2'd1;
          end
        endcase

        if (fire) begin
          if (is_ker) begin
            ker_wr_en    <= 1'b1;
            ker_wr_addr  <= {cur_row[3:0], cur_col[3:2]};
            ker_wr_wmask <= 4'b1111;
          end else begin
            img_wr_en    <= 1'b1;
            img_wr_addr  <= {cur_row[3:0], cur_col[5:2]};
            img_wr_wmask <= 4'b1111;
          end

          if (row_last_word) begin
            cur_col <= 7'd0;
            if (is_last_row) begin
              cur_row <= 7'd0;
              cnt     <= 2'd0; // discard unused padding bytes at end of part
              if (is_ker) begin
                ker_done <= 1'b1;
                state    <= ST_IMG;
              end else begin
                rows_written <= rows_written + 7'd1;
                input_done   <= 1'b1;
                state        <= ST_IDLE;
              end
            end else begin
              cur_row <= cur_row + 7'd1;
              if (is_img) rows_written <= rows_written + 7'd1;
              cnt  <= next_cnt_w[1:0];
              buf0 <= nb0;
              buf1 <= nb1;
              buf2 <= nb2;
            end
          end else begin
            cur_col <= cur_col + 7'd4;
            cnt     <= next_cnt_w[1:0];
            buf0    <= nb0;
            buf1    <= nb1;
            buf2    <= nb2;
          end
        end
      end
    end
  end

  // Pure datapath payload registers (no async reset; qualified by skid_cnt / *_wr_en)
  wire skid_d0_en = !job_start && (
    ((skid_cnt == 2'd0) && ext_fire && !core_ready) ||
    ((skid_cnt == 2'd1) && ext_fire && core_ready)  ||
    ((skid_cnt == 2'd2) && core_ready)
  );
  wire skid_d1_en = !job_start && (skid_cnt == 2'd1) && ext_fire && !core_ready;

  always @(posedge clk) begin
    if (skid_d0_en) begin
      skid_d0 <= (skid_cnt == 2'd2) ? skid_d1 : in_data;
    end
    if (skid_d1_en) begin
      skid_d1 <= in_data;
    end
    if (!job_start && fire && is_ker) begin
      ker_wr_data <= wr_word;
    end
    if (!job_start && fire && !is_ker) begin
      img_wr_data <= wr_word;
    end
  end

endmodule
