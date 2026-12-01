// systolic_arr.v - 8x8 Output-Stationary Systolic Array (CMPG307)
//
// Instantiates an 8x8 grid of identical PEs (pe.v) with neighbour-only
// connections (1 hop per cycle):
//   - Pixels enter from the west edge (px_west) and flow east.
//   - Weights and valid/last_mac tokens enter from the north edge and flow south.
//   - Completed 24-bit sums snapshot into each PE's shadow drain_reg and shift
//     upward (south -> north) out of Row 0 on drain_north_out when shift_up=1.
//
// Verilog-2005 compliant (packed 1D edge ports).

`timescale 1ns/1ps

module systolic_arr (
  input          clk,              // System clock, rising edge
  input          rst_n,            // Asynchronous active-low reset
  input          en,               // Global pipeline enable (~global_stall)
  input          job_clear,        // Synchronous clear between back-to-back jobs
  input          shift_up,         // Shift-up enable for shadow drain chain

  // West edge: 8 rows x 8-bit pixels (row r in [8*r +: 8])
  input  [63:0]  px_west,

  // North edge: 8 cols x 8-bit weights + 1-bit valid + 1-bit last_mac
  input  [63:0]  w_north,
  input  [7:0]   valid_north,
  input  [7:0]   last_mac_north,

  // North edge drain output: 8 cols x 24-bit sums (col c in [24*c +: 24])
  output [191:0] drain_north_out,

  // Pulses 1 cycle after PE(7,7) captures its final MAC into drain_reg
  output         tile_drain_ready
);

  // Horizontal pixel wires: [row 0..7][col 0..8]
  wire [7:0]  px_h       [0:7][0:8];

  // Vertical weight & token wires: [row 0..8][col 0..7]
  wire [7:0]  w_v        [0:8][0:7];
  wire        valid_v    [0:8][0:7];
  wire        last_mac_v [0:8][0:7];

  // Upward shadow-drain wires: [row 0..8][col 0..7] (row 8 tied to 0)
  wire [23:0] drain_v    [0:8][0:7];

  genvar r, c;
  generate
    // Connect external west edge (col 0)
    for (r = 0; r < 8; r = r + 1) begin : gen_west_edge
      assign px_h[r][0] = px_west[8*r +: 8];
    end

    // Connect external north edge (row 0) and south drain tie-off (row 8)
    for (c = 0; c < 8; c = c + 1) begin : gen_ns_edges
      assign w_v[0][c]                   = w_north[8*c +: 8];
      assign valid_v[0][c]               = valid_north[c];
      assign last_mac_v[0][c]            = last_mac_north[c];
      assign drain_v[8][c]               = 24'd0;
      assign drain_north_out[24*c +: 24] = drain_v[0][c];
    end

    // Instantiate 8x8 PE grid
    for (r = 0; r < 8; r = r + 1) begin : gen_row
      for (c = 0; c < 8; c = c + 1) begin : gen_col
        pe u_pe (
          .clk          (clk),
          .rst_n        (rst_n),
          .en           (en),
          .job_clear    (job_clear),
          .valid_in     (valid_v[r][c]),
          .last_mac_in  (last_mac_v[r][c]),
          .shift_up     (shift_up),
          .px_in        (px_h[r][c]),
          .w_in         (w_v[r][c]),
          .drain_in     (drain_v[r+1][c]),
          .valid_out    (valid_v[r+1][c]),
          .last_mac_out (last_mac_v[r+1][c]),
          .px_out       (px_h[r][c+1]),
          .w_out        (w_v[r+1][c]),
          .drain_out    (drain_v[r][c])
        );
      end
    end
  endgenerate

  // PE(7,7) registers valid_out & last_mac_out on the same clock edge that
  // it captures mac_sum into drain_reg.
  assign tile_drain_ready = valid_v[8][7] & last_mac_v[8][7];

endmodule
