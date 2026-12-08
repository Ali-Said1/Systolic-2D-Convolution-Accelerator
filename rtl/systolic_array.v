// systolic_array.v - 8x8 Output-Stationary Systolic Array (CMPG307)
//
// Instantiates an 8x8 grid of identical PEs (pe.v) with neighbour-only
// connections (1 hop per cycle) plus a 14-stage tapped weight/token skew
// chain along the north edge:
//   - Pixels enter from the west edge (px_bus) and flow east (1 hop/cycle).
//   - Single scalar weight/valid/last_mac stream shifts east across the
//     14-stage north skew chain, tapped at stages 0,2,4,6,8,10,12,14 to
//     create the 2-cycle/column horizontal stagger for c = 0..7.
//   - Completed 24-bit sums snapshot into each PE's shadow drain_reg and shift
//     upward (south -> north) out of Row 0 when shift_up=1, selected in pairs
//     (0,1), (2,3), (4,5), (6,7) by drain_pair_sel[1:0].
//
// Uses 1D unpacked wire arrays and packed shift registers for strict
// Verilog-2005 / Yosys compatibility.

`timescale 1ns/1ps

module systolic_array (
  input          clk,              // System clock, rising edge
  input          rst_n,            // Asynchronous active-low reset
  input          en,               // Global pipeline enable (~global_stall)
  input          job_clear,        // Synchronous clear between back-to-back jobs

  // West edge: 8 rows x 8-bit pixels (row r in [8*r +: 8])
  input  [63:0]  px_bus,

  // North edge scalar feed into 14-stage 2-cycle/col skew chain
  input  [7:0]   w_byte,
  input          w_valid,
  input          w_last_mac,

  // Row-0 shadow drain interface
  input          shift_up,         // Shift-up enable for shadow drain chain
  input  [1:0]   drain_pair_sel,   // Selects Row-0 pair: 0->(0,1)..3->(6,7)
  output [23:0]  drain_pair_a,     // Even PE of selected Row-0 pair
  output [23:0]  drain_pair_b,     // Odd PE of selected Row-0 pair

  // High when PE(7,7) has latched its final MAC into drain_reg (ctrl_top gates with en)
  output         tile_drain_ready
);

  // --------------------------------------------------------------------------
  // 14-stage tapped north-edge weight & token skew chain (140 FFs)
  // Stage s (1..14) is stored at index (s-1): byte [8*(s-1) +: 8], bit [s-1].
  // --------------------------------------------------------------------------
  reg [111:0] w_pipe;
  reg [13:0]  v_pipe;
  reg [13:0]  lm_pipe;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      v_pipe  <= 14'd0;
      lm_pipe <= 14'd0;
    end else if (job_clear) begin
      v_pipe  <= 14'd0;
      lm_pipe <= 14'd0;
    end else if (en) begin
      v_pipe  <= {v_pipe[12:0],  w_valid};
      lm_pipe <= {lm_pipe[12:0], w_last_mac};
    end
  end

  // Weight shift pipe needs no async reset or job_clear (qualified by v_pipe)
  always @(posedge clk) begin
    if (en) begin
      w_pipe <= {w_pipe[103:0], w_byte};
    end
  end

  // --------------------------------------------------------------------------
  // Flattened 1D interconnect arrays for Yosys/Verilog-2005 portability
  //   px_h:                    [r*9 + c], r = 0..7, c = 0..8 (0..71)
  //   w_v, valid_v, last_mac_v, drain_v: [r*8 + c], r = 0..8, c = 0..7 (0..71)
  // --------------------------------------------------------------------------
  wire [7:0]  px_h       [0:71];
  wire [7:0]  w_v        [0:71];
  wire        valid_v    [0:71];
  wire        last_mac_v [0:71];
  wire [23:0] drain_v    [0:71];

  genvar r, c;
  generate
    // Connect external west edge (col 0)
    for (r = 0; r < 8; r = r + 1) begin : gen_west_edge
      assign px_h[r*9] = px_bus[8*r +: 8];
    end

    // Connect north edge taps (stages 0, 2, 4, 6, 8, 10, 12, 14) and south tie-off
    assign w_v[0]        = w_byte;
    assign valid_v[0]    = w_valid;
    assign last_mac_v[0] = w_last_mac;

    for (c = 1; c < 8; c = c + 1) begin : gen_w_taps
      assign w_v[c]        = w_pipe[8*(2*c - 1) +: 8];
      assign valid_v[c]    = v_pipe[2*c - 1];
      assign last_mac_v[c] = lm_pipe[2*c - 1];
    end

    for (c = 0; c < 8; c = c + 1) begin : gen_south_tieoff
      assign drain_v[64 + c] = 24'd0;
    end

    // Instantiate 8x8 PE grid
    for (r = 0; r < 8; r = r + 1) begin : gen_row
      for (c = 0; c < 8; c = c + 1) begin : gen_col
        pe u_pe (
          .clk          (clk),
          .rst_n        (rst_n),
          .en           (en),
          .job_clear    (job_clear),
          .valid_in     (valid_v[r*8 + c]),
          .last_mac_in  (last_mac_v[r*8 + c]),
          .shift_up     (shift_up),
          .px_in        (px_h[r*9 + c]),
          .w_in         (w_v[r*8 + c]),
          .drain_in     (drain_v[(r + 1)*8 + c]),
          .valid_out    (valid_v[(r + 1)*8 + c]),
          .last_mac_out (last_mac_v[(r + 1)*8 + c]),
          .px_out       (px_h[r*9 + c + 1]),
          .w_out        (w_v[(r + 1)*8 + c]),
          .drain_out    (drain_v[r*8 + c])
        );
      end
    end
  endgenerate

  // Row-0 4:1 pair drain mux
  assign drain_pair_a = (drain_pair_sel == 2'd0) ? drain_v[0] :
                        (drain_pair_sel == 2'd1) ? drain_v[2] :
                        (drain_pair_sel == 2'd2) ? drain_v[4] : drain_v[6];
  assign drain_pair_b = (drain_pair_sel == 2'd0) ? drain_v[1] :
                        (drain_pair_sel == 2'd1) ? drain_v[3] :
                        (drain_pair_sel == 2'd2) ? drain_v[5] : drain_v[7];

  // Tap PE(4,7) output (valid_v[(4+1)*8+7], last_mac_v[47]), 3 cycles earlier
  // than PE(7,7)'s Stage-1 finish (4 cycles earlier than PE(7,7)'s Stage-2
  // drain_reg capture at P+22). With ctrl_top's 1-cycle registered launch,
  // Row-0 drain begins at P+20 and shift_up #1 fires at P+23 (1 cyc after P+22).
  assign tile_drain_ready = valid_v[47] & last_mac_v[47];

endmodule
