// ctrl_top.v - Top-Level Job Manager & Compute/Drain Sequencer (CMPG307)
//
// Coordinates the 1x64 Output-Stationary convolution pipeline per IMPLEMENTATION_PLAN.pdf:
//   1. Job Manager: resets safely (ready=0 while !rst_n), asserts ready=1 in ST_IDLE,
//      samples (N, K, M, s) on start && ready, pulses job_start/job_clear, and returns
//      to ST_IDLE after done_in from output_packer.
//   2. Compute/Fetch Sequencer: tracks rows_written from input_aligner, launches
//      row-tiles 0..O-1 onto pixel_serializer as soon as rows_written >= row0 + K,
//      and maintains active_row0 (row0_cur) for the 32-row circular buffer guard.
//   3. Drain & Hazard Guard: latches per-job hazard thresholds and zero-bubble flag
//      at job start so cfg_k_q/cfg_o_m1 LUTs do not toggle mid-job.
//   4. Row-0 Drain Sequencer: triggered by tile_drain_ready (gated by en), steps
//      5-bit drain_beat (0..31), pulses shift_up only on rows 0..6 (7 shifts/row),
//      masks OOB columns (col <= cfg_o_m1), and raises res_last_in on the final valid beat.
//
// Verilog-2005 compliant.

`timescale 1ns/1ps

module ctrl_top (
  input  wire       clk,
  input  wire       rst_n,

  // Top-level configuration & job handshake
  input  wire [6:0] cfg_image_size,   // N in [16..64]
  input  wire [4:0] cfg_kernel_size,  // K in [2..16]
  input  wire [7:0] cfg_scale,        // M in [1..255]
  input  wire [4:0] cfg_shift,        // s in [0..31]
  input  wire       start,
  output wire       ready,

  // Global stall & job completion from output_packer
  input  wire       global_stall,
  input  wire       done_in,

  // Global pipeline enable & per-job clear
  output wire       en,
  output wire       job_start,
  output reg        job_clear,

  // Latched configuration for downstream blocks
  output reg  [4:0] cfg_k_q,
  output reg  [7:0] cfg_m_q,
  output reg  [4:0] cfg_s_q,

  // input_aligner interface
  input  wire [6:0] rows_written,
  output wire [5:0] row0_cur,
  output reg        compute_active,

  // pixel_serializer interface
  input  wire       tile_ready,
  input  wire       ser_zbuf_ready,
  input  wire       w_last_mac,
  output wire       tile_start,
  output wire [5:0] tile_row0,

  // systolic_array drain interface
  input  wire       tile_drain_ready,
  output wire       shift_up,
  output wire [1:0] drain_pair_sel,

  // output_rescaler (x2) control interface
  output wire       res_valid_in,
  output wire       res_last_in,
  output wire       res_col_valid_a,
  output wire       res_col_valid_b
);

  localparam [1:0] ST_RESET = 2'd0;
  localparam [1:0] ST_IDLE  = 2'd1;
  localparam [1:0] ST_RUN   = 2'd2;

  reg [1:0] state;

  // Latched output geometry: O - 1 = N - K in [0..62]
  reg [5:0] cfg_o_m1;
  reg [5:0] cyc_thresh_idle_q;
  reg [5:0] drain_guard_cyc_q;
  reg       zero_bubble_ok_q;

  // Fetch sequencer state
  reg [5:0] next_fetch_row0;
  reg [5:0] active_row0;
  reg       fetch_done;

  // Shadow drain hazard countdown (13 + 4*R, max 41 en-cycles from w_last_mac, paired with PE(4,3) tap)
  reg [5:0] drain_rem_cyc;

  // Row-0 drain sequencer state: drain_beat = {drain_row[2:0], drain_pair_sel[1:0]}
  reg       drain_active;
  reg [5:0] drain_row_idx;
  reg [4:0] drain_beat;

  wire [6:0] init_o_m1_full = cfg_image_size - {2'b00, cfg_kernel_size};
  wire [5:0] init_o_m1      = init_o_m1_full[5:0];

  // Job-start precomputed hazard threshold LUTs & dynamic shadow-drain guard
  reg [5:0] init_cyc_thresh_idle;
  reg [5:0] init_tile_cyc_zbuf;
  always @(*) begin
    case (cfg_kernel_size)
      5'd2:    begin init_cyc_thresh_idle = 6'd15; init_tile_cyc_zbuf = 6'd16; end
      5'd3:    begin init_cyc_thresh_idle = 6'd24; init_tile_cyc_zbuf = 6'd24; end
      5'd4:    begin init_cyc_thresh_idle = 6'd33; init_tile_cyc_zbuf = 6'd32; end
      5'd5:    begin init_cyc_thresh_idle = 6'd42; init_tile_cyc_zbuf = 6'd40; end
      default: begin init_cyc_thresh_idle = 6'd63; init_tile_cyc_zbuf = 6'd63; end
    endcase
  end

  wire [5:0] init_drain_guard_cyc = 6'd13 + {1'b0, init_o_m1[5:3], 2'b00};
  wire       init_zero_bubble_ok  = (init_drain_guard_cyc <= init_tile_cyc_zbuf);

  // Top-level handshakes & global enables
  assign ready     = (state == ST_IDLE);
  assign en        = ~global_stall;
  assign job_start = (state == ST_IDLE) && start;

  // Fetch & circular guard
  wire [6:0] needed_rows    = {1'b0, next_fetch_row0} + {2'b00, cfg_k_q};
  wire       rows_available = (rows_written >= needed_rows);
  wire       drain_safe     = ser_zbuf_ready ? zero_bubble_ok_q : (drain_rem_cyc < cyc_thresh_idle_q);

  assign tile_start = (state == ST_RUN) && !fetch_done && tile_ready &&
                      rows_available && drain_safe;
  assign tile_row0  = next_fetch_row0;
  assign row0_cur   = active_row0;

  // Drain outputs to systolic_array & output_rescaler
  wire [5:0] cur_col_a        = {drain_beat, 1'b0};
  wire [5:0] cur_col_b        = {drain_beat, 1'b1};
  wire       is_last_row      = (drain_row_idx == cfg_o_m1);
  wire       is_row_last_beat = (drain_beat == cfg_o_m1[5:1]);
  wire       is_last_beat     = is_last_row && is_row_last_beat;
  wire       is_drain_end     = is_row_last_beat;

  assign drain_pair_sel  = drain_beat[1:0];
  // Early per-row termination: stop shifting once the last in-bounds pair is
  // drained on every row (eliminates wasted OOB shift_up pulses on rows 0..O-2).
  assign shift_up        = drain_active && (drain_beat[1:0] == 2'd3) && !is_row_last_beat;
  assign res_valid_in    = drain_active;
  assign res_last_in     = drain_active && is_last_beat;
  assign res_col_valid_a = (cur_col_a <= cfg_o_m1);
  assign res_col_valid_b = (cur_col_b <= cfg_o_m1);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state          <= ST_RESET;
      job_clear      <= 1'b0;
      fetch_done     <= 1'b0;
      compute_active <= 1'b0;
      drain_rem_cyc  <= 6'd0;
      drain_active   <= 1'b0;
    end else begin
      job_clear <= job_start;

      case (state)
        ST_RESET: begin
          state <= ST_IDLE;
        end

        ST_IDLE: begin
          if (start) begin
            state          <= ST_RUN;
            fetch_done     <= 1'b0;
            compute_active <= 1'b0;
            drain_rem_cyc  <= 6'd0;
            drain_active   <= 1'b0;
          end
        end

        ST_RUN: begin
          if (done_in) begin
            state          <= ST_IDLE;
            compute_active <= 1'b0;
            drain_active   <= 1'b0;
            drain_rem_cyc  <= 6'd0;
          end else if (en) begin
            // 1. Tile fetch launcher control
            if (tile_start) begin
              compute_active <= 1'b1;
              if (next_fetch_row0 == cfg_o_m1) begin
                fetch_done <= 1'b1;
              end
            end

            // 2. Shadow drain_reg hazard countdown (13 + 4*R en-cycles from w_last_mac)
            if (w_last_mac) begin
              drain_rem_cyc <= drain_guard_cyc_q;
            end else if (drain_rem_cyc != 6'd0) begin
              drain_rem_cyc <= drain_rem_cyc - 6'd1;
            end

            // 3. Row-0 upward drain sequencer control
            if (drain_active) begin
              if (is_drain_end) begin
                drain_active <= 1'b0;
              end
            end else if (tile_drain_ready) begin
              drain_active <= 1'b1;
            end
          end
        end

        default: begin
          state <= ST_IDLE;
        end
      endcase
    end
  end

  // Config & counter datapath FFs (no async reset; written on ST_IDLE && start before use)
  always @(posedge clk) begin
    if ((state == ST_IDLE) && start) begin
      cfg_k_q           <= cfg_kernel_size;
      cfg_m_q           <= cfg_scale;
      cfg_s_q           <= cfg_shift;
      cfg_o_m1          <= init_o_m1;
      cyc_thresh_idle_q <= init_cyc_thresh_idle;
      drain_guard_cyc_q <= init_drain_guard_cyc;
      zero_bubble_ok_q  <= init_zero_bubble_ok;
      next_fetch_row0   <= 6'd0;
      active_row0       <= 6'd0;
      drain_row_idx     <= 6'd0;
      drain_beat        <= 5'd0;
    end else if ((state == ST_RUN) && !done_in && en) begin
      if (tile_start) begin
        active_row0 <= next_fetch_row0;
        if (next_fetch_row0 != cfg_o_m1) begin
          next_fetch_row0 <= next_fetch_row0 + 6'd1;
        end
      end

      if (drain_active) begin
        if (is_drain_end) begin
          drain_beat    <= 5'd0;
          drain_row_idx <= drain_row_idx + 6'd1;
        end else begin
          drain_beat <= drain_beat + 5'd1;
        end
      end else if (tile_drain_ready) begin
        drain_beat <= 5'd0;
      end
    end
  end

endmodule
