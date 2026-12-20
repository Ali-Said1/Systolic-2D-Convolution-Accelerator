// systolic_array.v - 8x8 Snaked Weight-Stationary Systolic Array (CMPG307)
//
// Instantiates an 8x8 grid of identical PEs (pe.v) with strictly neighbour-only
// connections (1 hop/cycle, zero broadcast, zero external adders):
//   - Partial-sum + valid + swap snake: enters PE(0,0), moves East on even rows,
//     steps South at col 7, moves West on odd rows, steps South at col 0, and
//     exits PE(7,0).
//   - Pixels: contra-flow along each row (enter East on even rows, flow West;
//     enter West on odd rows, flow East).
//   - Shadow weights: shift North->South down all 8 columns in 8 cycles when
//     w_shift_en=1, then activate via wave-pipelined swap_in token.
//
// Verilog-2005 compliant.

`timescale 1ns/1ps

module systolic_array (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        en,
  input  wire        job_clear,

  // Per-row active enable for balanced 8x448-FF row-level clock gating
  input  wire [7:0]  row_clk_en,

  // Shadow weight shift interface (North edge, 8 bytes/cycle, 8 cycles = 64 weights)
  input  wire        w_shift_en,
  input  wire [63:0] w_load_bus,

  // Pixel edge inputs (row r in [8*r +: 8]: East edge for even r, West edge for odd r)
  input  wire [63:0] px_edge_bus,

  // Split-array mode (K<=4): breaks psum snake between row 3 and row 4
  input  wire        split_mode,

  // Partial-sum snake entry at PE(0,0)
  input  wire        valid_in,
  input  wire        swap_in,
  input  wire [23:0] psum_in,

  // Top-half exit at PE(3,0) (used in split_mode)
  output wire        valid_out_top,
  output wire [23:0] psum_out_top,

  // Partial-sum snake exit at PE(7,0)
  output wire        valid_out,
  output wire [23:0] psum_out
);

  // Flattened 1D interconnect arrays for strict Verilog-2005 / Yosys portability
  wire [7:0]  w_v    [0:71]; // [r*8 + c], r=0..8, c=0..7
  wire [7:0]  px_h   [0:71]; // [r*9 + d], r=0..7, d=0..8 (d=0 is entry edge)
  wire [23:0] p_s    [0:64]; // snake index 0..64 (0=entry, 64=exit)
  wire        v_s    [0:64];
  wire        sw_s   [0:64];

  assign p_s[0]  = psum_in;
  assign v_s[0]  = valid_in;
  assign sw_s[0] = swap_in;

  assign psum_out_top  = p_s[32];
  assign valid_out_top = v_s[32];
  assign psum_out      = p_s[64];
  assign valid_out     = v_s[64];

  genvar r, c;
  generate
    for (c = 0; c < 8; c = c + 1) begin : gen_w_north
      assign w_v[c] = w_load_bus[8*c +: 8];
    end

    for (r = 0; r < 8; r = r + 1) begin : gen_row
      wire row_en_r = en & row_clk_en[r];
      assign px_h[r*9] = px_edge_bus[8*r +: 8];

      if (r % 2 == 0) begin : gen_even_row
        // Even row: p moves East (c=0..7, snake idx = 8*r + c)
        //           px enters East (c=7) and moves West (d = 7 - c)
        for (c = 0; c < 8; c = c + 1) begin : gen_col
          pe u_pe (
            .clk         (clk),
            .rst_n       (rst_n),
            .en          (en),
            .row_en      (row_en_r),
            .job_clear   (job_clear),
            .w_shift_en  (w_shift_en),
            .w_shift_in  (w_v[r*8 + c]),
            .w_shift_out (w_v[(r + 1)*8 + c]),
            .px_in       (px_h[r*9 + (7 - c)]),
            .px_out      (px_h[r*9 + (7 - c) + 1]),
            .valid_in    (v_s[r*8 + c]),
            .swap_in     (sw_s[r*8 + c]),
            .psum_in     ((r == 4 && c == 0) ? (split_mode ? 24'd0 : p_s[32]) : p_s[r*8 + c]),
            .valid_out   (v_s[r*8 + c + 1]),
            .swap_out    (sw_s[r*8 + c + 1]),
            .psum_out    (p_s[r*8 + c + 1])
          );
        end
      end else begin : gen_odd_row
        // Odd row: p moves West (c=7..0, snake idx = 8*r + (7 - c))
        //          px enters West (c=0) and moves East (d = c)
        for (c = 0; c < 8; c = c + 1) begin : gen_col
          pe u_pe (
            .clk         (clk),
            .rst_n       (rst_n),
            .en          (en),
            .row_en      (row_en_r),
            .job_clear   (job_clear),
            .w_shift_en  (w_shift_en),
            .w_shift_in  (w_v[r*8 + c]),
            .w_shift_out (w_v[(r + 1)*8 + c]),
            .px_in       (px_h[r*9 + c]),
            .px_out      (px_h[r*9 + c + 1]),
            .valid_in    (v_s[r*8 + (7 - c)]),
            .swap_in     (sw_s[r*8 + (7 - c)]),
            .psum_in     (p_s[r*8 + (7 - c)]),
            .valid_out   (v_s[r*8 + (7 - c) + 1]),
            .swap_out    (sw_s[r*8 + (7 - c) + 1]),
            .psum_out    (p_s[r*8 + (7 - c) + 1])
          );
        end
      end
    end
  endgenerate

endmodule
