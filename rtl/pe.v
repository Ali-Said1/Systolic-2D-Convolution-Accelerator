// pe.v - Output-Stationary Processing Element (CMPG307 Convolution Accelerator)
//
// Performs 1 unsigned 8x8 MAC per enabled valid cycle into a 24-bit accumulator
// (exact for worst-case K=16: 256 * 255 * 255 = 16,646,400 < 2^24 - 1).
// Forwards pixels east, weights/tokens south (1 hop/cycle, no broadcast),
// and snapshots acc into a 24-bit shadow drain_reg on last_mac_in for
// shift-up draining out of Row 0. Total flip-flops per PE: 66.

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

  // Gate multiplier operands when valid_in is low to eliminate idle switching.
  wire [7:0]  mul_a;
  wire [7:0]  mul_b;
  wire [15:0] prod;
  wire [23:0] mac_sum;
  // Those won't synthesize into a mux, just tiny AND gates
  assign mul_a   = valid_in ? px_in : 8'd0;
  assign mul_b   = valid_in ? w_in  : 8'd0;
  assign prod    = mul_a * mul_b;
  assign mac_sum = acc + {8'd0, prod};

  assign drain_out = drain_reg;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      acc          <= 24'd0;
      drain_reg    <= 24'd0;
      px_out       <= 8'd0;
      w_out        <= 8'd0;
      valid_out    <= 1'b0;
      last_mac_out <= 1'b0;
    end else if (job_clear) begin
      acc          <= 24'd0;
      drain_reg    <= 24'd0;
      px_out       <= 8'd0;
      w_out        <= 8'd0;
      valid_out    <= 1'b0;
      last_mac_out <= 1'b0;
    end else if (en) begin
      // Systolic hop registers advance every enabled cycle so skewed data
      // streams continue moving across columns/rows even on idle valid=0 beats.
      px_out       <= px_in;
      w_out        <= w_in;
      valid_out    <= valid_in;
      last_mac_out <= last_mac_in;

      // On the final MAC of a tile, snapshot the completed sum into drain_reg
      // and clear acc for the next output row without losing a cycle.
      if (valid_in && last_mac_in) begin
        drain_reg <= mac_sum;
        acc       <= 24'd0;
      end else begin
        if (valid_in) begin
          acc <= mac_sum;
        end
        if (shift_up) begin
          drain_reg <= drain_in;
        end
      end
    end
  end

endmodule
