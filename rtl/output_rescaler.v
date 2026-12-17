// output_rescaler.v - 3-Stage Pipelined Output Rescaler (CMPG307)
//
// Computes: out = min(round(acc * M / 2^s), 255), with exact halves (.5) rounding up.
//
// 3-Stage pipeline (breaks Stage-2 combine+barrel-shift+round path from depth 51 -> ~32):
//   Stage 1: Split 24x8 unsigned multiply (two parallel 12x8 partial products)
//            -> prod_lo_q[19:0], prod_hi_q[19:0], s_s1[4:0]
//   Stage 2: 20-bit combine -> prod_full_q[31:0], s_s2[4:0]
//   Stage 3: Shift-first 8-bit round-half-up + saturation to 255 -> px_out[7:0]
//
// Verilog-2005 compliant.

`timescale 1ns/1ps

module output_rescaler (
  input         clk,           // System clock, rising edge
  input         rst_n,         // Asynchronous active-low reset
  input         en,            // Global pipeline enable (~global_stall)
  input         job_clear,     // Synchronous clear between back-to-back jobs

  input         valid_in,      // Input accumulator is valid
  input  [23:0] acc_in,        // 24-bit unsigned full KxK MAC sum
  input  [7:0]  cfg_m,         // Scale multiplier M (1..255)
  input  [4:0]  cfg_s,         // Right-shift exponent s (0..31)
  input         last_in,       // Final-beat token pipelined to output_packer
  input         col_valid_in,  // In-bounds column token (oob_ok) pipelined to output_packer

  output reg       valid_out,     // Output pixel is valid
  output reg [7:0] px_out,        // Rescaled and saturated 8-bit output pixel
  output reg       last_out,      // Pipelined final-beat token
  output reg       col_valid_out  // Pipelined in-bounds column token
);

  // ------------------------------------------------------------------
  // Stage 1: Split unsigned 24 x 8 multiply (12x8 lo + 12x8 hi) + shift s
  // ------------------------------------------------------------------
  reg [19:0] prod_lo_q;
  reg [19:0] prod_hi_q;
  reg [4:0]  s_s1;
  reg        valid_s1;
  reg        last_s1;
  reg        col_valid_s1;

  wire        active_in = valid_in & col_valid_in;
  wire [19:0] prod_lo_d = acc_in[11:0]  * cfg_m;
  wire [19:0] prod_hi_d = acc_in[23:12] * cfg_m;

  // ------------------------------------------------------------------
  // Stage 2: 20-bit combine -> 32-bit exact product
  // ------------------------------------------------------------------
  reg [31:0] prod_full_q;
  reg [4:0]  s_s2;
  reg        valid_s2;
  reg        last_s2;
  reg        col_valid_s2;

  wire        active_s1 = valid_s1 & col_valid_s1;
  wire [19:0] sum_hi    = prod_hi_q + {12'd0, prod_lo_q[19:12]};
  wire [31:0] prod_full = {sum_hi, prod_lo_q[11:0]};

  // ------------------------------------------------------------------
  // Stage 3: Shift-first 8-bit round-half-up + saturation to 255
  // ------------------------------------------------------------------
  wire [32:0] pre_round = {prod_full_q, 1'b0} >> s_s2;
  wire        sat       = (|pre_round[32:9]) | (&pre_round[8:0]);
  wire [7:0]  px_sat    = sat ? 8'd255 : (pre_round[8:1] + {7'd0, pre_round[0]});

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      valid_s1      <= 1'b0;
      last_s1       <= 1'b0;
      col_valid_s1  <= 1'b0;
      valid_s2      <= 1'b0;
      last_s2       <= 1'b0;
      col_valid_s2  <= 1'b0;
      px_out        <= 8'd0;
      valid_out     <= 1'b0;
      last_out      <= 1'b0;
      col_valid_out <= 1'b0;
    end else if (job_clear) begin
      valid_s1      <= 1'b0;
      last_s1       <= 1'b0;
      col_valid_s1  <= 1'b0;
      valid_s2      <= 1'b0;
      last_s2       <= 1'b0;
      col_valid_s2  <= 1'b0;
      px_out        <= 8'd0;
      valid_out     <= 1'b0;
      last_out      <= 1'b0;
      col_valid_out <= 1'b0;
    end else if (en) begin
      valid_s1      <= valid_in;
      last_s1       <= last_in;
      col_valid_s1  <= col_valid_in;
      valid_s2      <= valid_s1;
      last_s2       <= last_s1;
      col_valid_s2  <= col_valid_s1;
      valid_out     <= valid_s2;
      last_out      <= last_s2;
      col_valid_out <= col_valid_s2;
      if (valid_s2 && col_valid_s2) begin
        px_out <= px_sat;
      end
    end
  end

  always @(posedge clk) begin
    if (en && active_in) begin
      prod_lo_q <= prod_lo_d;
      prod_hi_q <= prod_hi_d;
      s_s1      <= cfg_s;
    end
    if (en && active_s1) begin
      prod_full_q <= prod_full;
      s_s2        <= s_s1;
    end
  end

endmodule
