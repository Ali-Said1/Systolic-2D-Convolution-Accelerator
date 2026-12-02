// output_rescaler.v - 2-Stage Pipelined Output Rescaler (CMPG307)
//
// Computes: out = min(round(acc * M / 2^s), 255), with exact halves (.5) rounding up.
//
// Pipeline stages (gated by en = ~global_stall, cleared by !rst_n or job_clear):
//   Stage 1: 24x8 unsigned multiply -> 32-bit prod_q (+ valid_s1, last_s1, col_valid_s1)
//   Stage 2: s == 0 bypass ({1'b0, prod_q}) or 33-bit round-half-up
//            ({1'b0, prod_q} + (33'd1 << (cfg_s - 5'd1))) >> cfg_s, saturated to 255
//            -> 8-bit px_out (+ valid_out, last_out, col_valid_out).
//
// Verilog-2005 compliant. Flip-flops: 32 (prod_q) + 5 (s_s1) + 8 (px_out) + 6 (tokens) = 51.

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
  // Stage 1: Unsigned 24 x 8 multiply + capture shift exponent s
  // ------------------------------------------------------------------
  reg [31:0] prod_q;
  reg [4:0]  s_s1;
  reg        valid_s1;
  reg        last_s1;
  reg        col_valid_s1;

  wire [23:0] mul_acc = valid_in ? acc_in : 24'd0;
  wire [7:0]  mul_m   = valid_in ? cfg_m  : 8'd0;
  wire [31:0] prod_d  = mul_acc * mul_m;

  // ------------------------------------------------------------------
  // Stage 2: 33-bit round-half-up, shift by s_s1, saturate to 255
  // ------------------------------------------------------------------
  wire [32:0] round_bias = (s_s1 == 5'd0) ? 33'd0 : (33'd1 << (s_s1 - 5'd1));
  wire [32:0] rounded    = (s_s1 == 5'd0) ? {1'b0, prod_q}
                                          : ({1'b0, prod_q} + round_bias);
  wire [32:0] shifted    = rounded >> s_s1;
  wire [7:0]  px_sat     = (|shifted[32:8]) ? 8'd255 : shifted[7:0];

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      prod_q        <= 32'd0;
      s_s1          <= 5'd0;
      valid_s1      <= 1'b0;
      last_s1       <= 1'b0;
      col_valid_s1  <= 1'b0;
      px_out        <= 8'd0;
      valid_out     <= 1'b0;
      last_out      <= 1'b0;
      col_valid_out <= 1'b0;
    end else if (job_clear) begin
      prod_q        <= 32'd0;
      s_s1          <= 5'd0;
      valid_s1      <= 1'b0;
      last_s1       <= 1'b0;
      col_valid_s1  <= 1'b0;
      px_out        <= 8'd0;
      valid_out     <= 1'b0;
      last_out      <= 1'b0;
      col_valid_out <= 1'b0;
    end else if (en) begin
      // Stage 1 registers
      valid_s1     <= valid_in;
      last_s1      <= last_in;
      col_valid_s1 <= col_valid_in;
      if (valid_in) begin
        prod_q <= prod_d;
        s_s1   <= cfg_s;
      end

      // Stage 2 registers
      valid_out     <= valid_s1;
      last_out      <= last_s1;
      col_valid_out <= col_valid_s1;
      if (valid_s1) begin
        px_out <= px_sat;
      end
    end
  end

endmodule
