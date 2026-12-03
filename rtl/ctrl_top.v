// ctrl_top.v - Top-Level Job Manager & Compute/Drain Sequencer (CMPG307)
//
// Coordinates the 1x64 Output-Stationary convolution pipeline per IMPLEMENTATION_PLAN.pdf:
//   1. Job Manager: resets safely (ready=0 while !rst_n), asserts ready=1 in ST_IDLE,
//      samples (N, K, M, s) on start && ready, pulses job_start/job_clear, and returns
//      to ST_IDLE after done_in from output_packer.
//   2. Compute/Fetch Sequencer: tracks rows_written from input_aligner, launches
//      row-tiles 0..O-1 onto pixel_serializer as soon as rows_written >= row0 + K,
//      and maintains active_row0 (row0_cur) for the 32-row circular buffer guard.
//   3. Drain & Hazard Guard: computes T_krow = 4*ceil((K+7)/4) and cyc_to_next_lm
//      = 3 + (K-1)*T_krow + (K-1); tracks drain_rem_cyc (54 en-cycles from w_last_mac)
//      so K >= 5 achieves 0-bubble overlap while K = 2, 3, 4 wait safely without
//      overwriting PE drain_reg.
//   4. Row-0 Drain Sequencer: triggered by tile_drain_ready (gated by en), steps
//      drain_row (0..7) and drain_pair_sel (0..3), pulses shift_up on pair 3, masks
//      OOB columns (col < O), and raises res_last_in on the exact final in-range beat.
//
// Verilog-2005 compliant. Total flip-flops: 80.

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
  output wire       job_clear,

  // Latched configuration for downstream blocks
  output reg  [6:0] cfg_n_q,
  output reg  [4:0] cfg_k_q,
  output reg  [7:0] cfg_m_q,
  output reg  [4:0] cfg_s_q,

  // input_aligner interface
  input  wire [6:0] rows_written,
  output wire [5:0] row0_cur,
  output reg        compute_active,

  // pixel_serializer interface
  input  wire       tile_ready,
  input  wire       w_last_mac,
  output wire       tile_start,
  output wire [5:0] tile_row0,

  // systolic_array drain interface
  input  wire       tile_drain_ready,
  output wire       shift_up,
  output reg  [1:0] drain_pair_sel,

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

  // Latched output geometry: O = N - K + 1 in [1..63]
  reg [5:0] cfg_o_q;
  reg [5:0] cfg_o_m1;
  reg [8:0] cyc_to_next_lm; // 3 + (K-1)*T_krow + (K-1) in [16..378]

  // Fetch sequencer state
  reg [5:0] next_fetch_row0;
  reg [5:0] active_row0;
  reg       fetch_done;

  // Shadow drain hazard countdown (54 en-cycles from w_last_mac)
  reg [5:0] drain_rem_cyc;

  // Row-0 drain sequencer state
  reg       drain_active;
  reg [5:0] drain_row_idx;
  reg [2:0] drain_row;

  // Combinational geometry for next job on job_start
  wire [6:0] init_o_full    = cfg_image_size - {2'b00, cfg_kernel_size} + 7'd1;
  wire [5:0] init_o         = init_o_full[5:0];
  wire [5:0] init_k_p10     = {1'b0, cfg_kernel_size} + 6'd10;
  wire [2:0] init_g         = init_k_p10[4:2];              // ceil((K+7)/4) in [3..6]
  wire [4:0] init_t_krow    = {init_g, 2'b00};              // 4*ceil((K+7)/4) in [12..24]
  wire [4:0] init_k_m1      = cfg_kernel_size - 5'd1;
  wire [8:0] init_km1_tkrow = {4'd0, init_k_m1} * {4'd0, init_t_krow};
  wire [8:0] init_cyc_lm    = init_km1_tkrow + {4'd0, init_k_m1} + 9'd3;

  // Top-level handshakes & global enables
  assign ready     = (state == ST_IDLE);
  assign en        = ~global_stall;
  assign job_start = (state == ST_IDLE) && start;
  assign job_clear = job_start;

  // Fetch & circular guard
  wire [6:0] needed_rows    = {1'b0, next_fetch_row0} + {2'b00, cfg_k_q};
  wire       rows_available = (rows_written >= needed_rows);
  wire       drain_safe     = ({3'd0, drain_rem_cyc} < cyc_to_next_lm);

  assign tile_start = (state == ST_RUN) && !fetch_done && tile_ready &&
                      rows_available && drain_safe;
  assign tile_row0  = next_fetch_row0;
  assign row0_cur   = active_row0;

  // Drain outputs to systolic_array & output_rescaler
  wire [5:0] cur_col_a    = {drain_row, drain_pair_sel[1], drain_pair_sel[0], 1'b0};
  wire [5:0] cur_col_b    = {drain_row, drain_pair_sel[1], drain_pair_sel[0], 1'b1};
  wire [4:0] cur_beat_idx = {drain_row, drain_pair_sel};
  wire       is_last_row  = (drain_row_idx == cfg_o_m1);
  wire       is_last_beat = is_last_row && (cur_beat_idx == cfg_o_m1[5:1]);
  wire       is_drain_end = is_last_beat || (cur_beat_idx == 5'd31);

  assign shift_up        = drain_active && (drain_pair_sel == 2'd3) && !is_last_beat;
  assign res_valid_in    = drain_active;
  assign res_last_in     = drain_active && is_last_beat;
  assign res_col_valid_a = (cur_col_a < cfg_o_q);
  assign res_col_valid_b = (cur_col_b < cfg_o_q);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state           <= ST_RESET;
      cfg_n_q         <= 7'd0;
      cfg_k_q         <= 5'd0;
      cfg_m_q         <= 8'd0;
      cfg_s_q         <= 5'd0;
      cfg_o_q         <= 6'd0;
      cfg_o_m1        <= 6'd0;
      cyc_to_next_lm  <= 9'd0;
      next_fetch_row0 <= 6'd0;
      active_row0     <= 6'd0;
      fetch_done      <= 1'b0;
      compute_active  <= 1'b0;
      drain_rem_cyc   <= 6'd0;
      drain_active    <= 1'b0;
      drain_row_idx   <= 6'd0;
      drain_row       <= 3'd0;
      drain_pair_sel  <= 2'd0;
    end else begin
      case (state)
        ST_RESET: begin
          state <= ST_IDLE;
        end

        ST_IDLE: begin
          if (start) begin
            state           <= ST_RUN;
            cfg_n_q         <= cfg_image_size;
            cfg_k_q         <= cfg_kernel_size;
            cfg_m_q         <= cfg_scale;
            cfg_s_q         <= cfg_shift;
            cfg_o_q         <= init_o;
            cfg_o_m1        <= init_o - 6'd1;
            cyc_to_next_lm  <= init_cyc_lm;
            next_fetch_row0 <= 6'd0;
            active_row0     <= 6'd0;
            fetch_done      <= 1'b0;
            compute_active  <= 1'b0;
            drain_rem_cyc   <= 6'd0;
            drain_active    <= 1'b0;
            drain_row_idx   <= 6'd0;
            drain_row       <= 3'd0;
            drain_pair_sel  <= 2'd0;
          end
        end

        ST_RUN: begin
          if (done_in) begin
            state          <= ST_IDLE;
            compute_active <= 1'b0;
            drain_active   <= 1'b0;
            drain_rem_cyc  <= 6'd0;
          end else if (en) begin
            // 1. Tile fetch launcher
            if (tile_start) begin
              active_row0    <= next_fetch_row0;
              compute_active <= 1'b1;
              if (next_fetch_row0 == cfg_o_m1) begin
                fetch_done <= 1'b1;
              end else begin
                next_fetch_row0 <= next_fetch_row0 + 6'd1;
              end
            end

            // 2. Shadow drain_reg hazard countdown (54 en-cycles from w_last_mac)
            if (w_last_mac) begin
              drain_rem_cyc <= 6'd54;
            end else if (drain_rem_cyc != 6'd0) begin
              drain_rem_cyc <= drain_rem_cyc - 6'd1;
            end

            // 3. Row-0 upward drain sequencer
            if (drain_active) begin
              if (is_drain_end) begin
                drain_active   <= 1'b0;
                drain_row      <= 3'd0;
                drain_pair_sel <= 2'd0;
                drain_row_idx  <= drain_row_idx + 6'd1;
              end else if (drain_pair_sel == 2'd3) begin
                drain_pair_sel <= 2'd0;
                drain_row      <= drain_row + 3'd1;
              end else begin
                drain_pair_sel <= drain_pair_sel + 2'd1;
              end
            end else if (tile_drain_ready) begin
              drain_active   <= 1'b1;
              drain_row      <= 3'd0;
              drain_pair_sel <= 2'd0;
            end
          end
        end

        default: begin
          state <= ST_IDLE;
        end
      endcase
    end
  end

endmodule
