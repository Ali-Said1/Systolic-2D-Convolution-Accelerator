// pe.v - Pipelined 2-Stage Weight-Stationary PE (CMPG307 64-PE Snaked WS)
//
// Stage 1 (cycle t):   prod_q <= px_in * w_use (16-bit), px_out <= px_in
// Stage 2 (cycle t+1): psum_out <= psum_in + {8'd0, prod_q} (24-bit)
//
// Because px_in arrives 1 cycle ahead of psum_in, the 8x8 multiplier and
// 24-bit adder are completely decoupled with ZERO extra psum registers.
// Wave-pipelined swap_in enters 1 cycle ahead of psum_in so w_reg swaps
// cleanly on the exact first pixel of the next pass with 0 flush cycles.
//
// Flip-flops: 8 (w_reg) + 8 (w_shadow) + 8 (px_out) + 16 (prod_q)
//             + 24 (psum_out) + 1 (valid_out) + 1 (swap_out) = 66 FFs/PE
//             (4,224 FFs total vs 5,376 in OS -> -1,152 FFs).
// Verilog-2005 compliant.

`timescale 1ns/1ps

module pe (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        en,
  input  wire        row_en,
  input  wire        job_clear,

  // Shadow weight shift chain (North -> South, 1 hop/cycle)
  input  wire        w_shift_en,
  input  wire [7:0]  w_shift_in,
  output wire [7:0]  w_shift_out,

  // Pixel datapath (1 hop/cycle horizontal, 1 cycle ahead of psum_in)
  input  wire [7:0]  px_in,
  output reg  [7:0]  px_out,

  // Partial-sum + control snake (1 hop/cycle along 64-PE snake)
  input  wire        valid_in,
  input  wire        swap_in,
  input  wire [23:0] psum_in,
  output reg         valid_out,
  output reg         swap_out,
  output reg  [23:0] psum_out
);

  reg [7:0]  w_reg;
  reg [7:0]  w_shadow;
  reg [15:0] prod_q;

  assign w_shift_out = w_shadow;

  // Stage 1: direct 8x8 unsigned multiply (removes redundant w_nz/px_eff gates)
  wire [7:0]  w_use    = swap_in ? w_shadow : w_reg;
  wire [15:0] prod_d   = px_in * w_use;

  // Stage 2: 24-bit accumulate inside PE
  wire [23:0] psum_d   = psum_in + {8'd0, prod_q};

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      valid_out <= 1'b0;
      swap_out  <= 1'b0;
    end else if (job_clear) begin
      valid_out <= 1'b0;
      swap_out  <= 1'b0;
    end else if (en) begin
      valid_out <= valid_in;
      swap_out  <= swap_in;
    end
  end

  // Shadow weights stay on global en & w_shift_en (1 balanced 512-FF ICG)
  always @(posedge clk) begin
    if (en && w_shift_en) begin
      w_shadow <= w_shift_in;
    end
  end

  // Pure datapath FFs share balanced per-row ICG (row_en = en & row_clk_en[r])
  always @(posedge clk) begin
    if (row_en) begin
      px_out   <= px_in;
      prod_q   <= prod_d;
      psum_out <= psum_d;
      if (swap_in) begin
        w_reg <= w_shadow;
      end
    end
  end

endmodule
