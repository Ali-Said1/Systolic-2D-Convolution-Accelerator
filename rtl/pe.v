// pe.v - Output-Stationary Processing Element (CMPG307 Convolution Accelerator)
//
// Performs 1 unsigned 8x8 MAC per enabled valid cycle into a 24-bit accumulator
// (exact for worst-case K=16: 256 * 255 * 255 = 16,646,400 < 2^24 - 1).
// Forwards pixels east, weights/tokens south (1 hop/cycle, no broadcast),
// and snapshots acc into a 24-bit shadow drain_reg on last_mac_in for
// shift-up draining out of Row 0. Total flip-flops per PE: 66
// (26 control/acc FFs with !rst_n + job_clear; 40 datapath FFs without reset).

`timescale 1ns/1ps

module pe (
  input         clk,          // System clock, rising edge
  input         rst_n,        // Asynchronous active-low reset
  input         en,           // Global pipeline enable (~global_stall)
  input         job_clear,    // Synchronous clear between back-to-back jobs

  input         valid_in,     // Valid MAC operand token from north
  input         last_mac_in,  // Final MAC of current output pixel from north
  input         shift_up,     // Shift-up enable for shadow drain chain

  input  [7:0]  px_in,        // 8-bit unsigned pixel from west neighbor
  input  [7:0]  w_in,         // 8-bit unsigned weight from north neighbor
  input  [23:0] drain_in,     // 24-bit shadow drain value from south neighbor

  output reg        valid_out,     // Registered valid token to south neighbor
  output reg        last_mac_out,  // Registered last_mac token to south neighbor
  output reg [7:0]  px_out,        // Registered pixel to east neighbor
  output reg [7:0]  w_out,         // Registered weight to south neighbor
  output     [23:0] drain_out      // Shadow drain value to north neighbor / mux
);

  reg [23:0] acc;        // 24-bit running sum for assigned output pixel
  reg [23:0] drain_reg;  // 24-bit shadow register for overlapped draining
  reg [15:0] prod_q;     // Stage-1 registered 8x8 product
  reg        valid_p;    // Stage-1 pipelined valid token for Stage-2 MAC
  reg        last_mac_p; // Stage-1 pipelined last_mac token for Stage-2 MAC

  // Stage 1: 8x8 unsigned multiply; Stage 2: 24-bit accumulate.
  wire [15:0] prod_d;
  wire [23:0] mac_sum;
  assign prod_d  = px_in * w_in;
  assign mac_sum = acc + {8'd0, prod_q};

  assign drain_out = drain_reg;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      acc          <= 24'd0;
      valid_out    <= 1'b0;
      last_mac_out <= 1'b0;
      valid_p      <= 1'b0;
      last_mac_p   <= 1'b0;
    end else if (job_clear) begin
      acc          <= 24'd0;
      valid_out    <= 1'b0;
      last_mac_out <= 1'b0;
      valid_p      <= 1'b0;
      last_mac_p   <= 1'b0;
    end else if (en) begin
      // Systolic hop tokens advance every enabled cycle (1 hop/cycle unchanged).
      valid_out    <= valid_in;
      last_mac_out <= last_mac_in;
      valid_p      <= valid_in;
      last_mac_p   <= last_mac_in;

      // Stage 2: on the final MAC of a tile, acc clears to 0 for the next row.
      if (valid_p && last_mac_p) begin
        acc <= 24'd0;
      end else if (valid_p) begin
        acc <= mac_sum;
      end
    end
  end

  // Pure datapath registers (no async reset, no job_clear): consumers are
  // always qualified by valid_out / valid_p / last_mac_p or tile_drain_ready.
  always @(posedge clk) begin
    if (en) begin
      px_out <= px_in;
      w_out  <= w_in;
      prod_q <= prod_d;

      // Independent of valid_p so overlapped shift_up is never suppressed.
      if (valid_p && last_mac_p) begin
        drain_reg <= mac_sum;
      end else if (shift_up) begin
        drain_reg <= drain_in;
      end
    end
  end

endmodule
