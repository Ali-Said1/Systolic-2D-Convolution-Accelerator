// systolic_array.v - Lightweight Mirrored W+E 8x8 Output-Stationary Array (CMPG307)
//
// Instantiates an 8x8 grid of identical PEs (pe.v) with neighbour-only
// connections (1 hop per cycle, zero broadcast) split into two symmetric 8x4 halves:
//   - West half (c = 0..3): pixels enter c=0 from px_west_bus and flow east (c->c+1).
//   - East half (c = 7..4): pixels enter c=7 from px_east_bus and flow west (c->c-1),
//     computing output columns 4..7 at PE columns 7, 6, 5, 4 respectively.
//   - Two isolated 6-stage north skew chains (120 FFs, taps 0,2,4,6) feed West
//     (c=0..3) and East (c=7..4) separately to prevent cross-chip PE control merges.
//   - Completed 24-bit sums snapshot into each PE's shadow drain_reg and shift
//     upward (south -> north) out of Row 0 when shift_up=1, selected in ascending
//     output pairs (0,1), (2,3), (7,6), (5,4) by drain_pair_sel[1:0].
//
// Uses 1D unpacked wire arrays and packed shift registers for strict
// Verilog-2005 / Yosys compatibility.

`timescale 1ns/1ps

`ifdef SYNTHESIS
  `define SA_USE_PDK_BUF
`endif
`ifdef __librelane__
  `define SA_USE_PDK_BUF
`endif

module systolic_array (
  input          clk,              // System clock, rising edge
  input          rst_n,            // Asynchronous active-low reset
  input          en,               // Global pipeline enable (~global_stall)
  input          job_clear,        // Synchronous clear between back-to-back jobs

  // West & East edges: 8 rows x 8-bit pixels (row r in [8*r +: 8])
  input  [63:0]  px_west_bus,
  input  [63:0]  px_east_bus,

  // North edge scalar feed into dual 6-stage 2-cycle/hop skew chains
  input  [7:0]   w_byte,
  input          w_valid,
  input          w_last_mac,

  // Row-0 shadow drain interface
  input          shift_up,         // Shift-up enable for shadow drain chain
  input  [1:0]   drain_pair_sel,   // Selects Row-0 pair: 0->(0,1),1->(2,3),2->(7,6),3->(5,4)
  output [23:0]  drain_pair_a,     // Even output column of selected Row-0 pair
  output [23:0]  drain_pair_b,     // Odd output column of selected Row-0 pair

  // High 11 en-cycles after (w_valid & w_last_mac), external to the 8x8 PE array
  output         tile_drain_ready
);

  // --------------------------------------------------------------------------
  // Isolated Stage-0 anchors + two separate 6-stage north skew chains (120 FFs)
  // --------------------------------------------------------------------------
  wire w_valid_e;
  wire w_last_mac_e;

`ifdef SA_USE_PDK_BUF
  (* keep = "true" *) sky130_fd_sc_hd__buf_2 u_iso_w_valid_e (
    .A (w_valid),
    .X (w_valid_e)
  );
  (* keep = "true" *) sky130_fd_sc_hd__buf_2 u_iso_w_last_mac_e (
    .A (w_last_mac),
    .X (w_last_mac_e)
  );
`else
  assign w_valid_e    = w_valid;
  assign w_last_mac_e = w_last_mac;
`endif

  (* keep = "true" *) reg [47:0] w_pipe_w;
  (* keep = "true" *) reg [5:0]  v_pipe_w;
  (* keep = "true" *) reg [5:0]  lm_pipe_w;
  (* keep = "true" *) reg [47:0] w_pipe_e;
  (* keep = "true" *) reg [5:0]  v_pipe_e;
  (* keep = "true" *) reg [5:0]  lm_pipe_e;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      v_pipe_w  <= 6'd0;
      lm_pipe_w <= 6'd0;
      v_pipe_e  <= 6'd0;
      lm_pipe_e <= 6'd0;
    end else if (job_clear) begin
      v_pipe_w  <= 6'd0;
      lm_pipe_w <= 6'd0;
      v_pipe_e  <= 6'd0;
      lm_pipe_e <= 6'd0;
    end else if (en) begin
      v_pipe_w  <= {v_pipe_w[4:0],  w_valid};
      lm_pipe_w <= {lm_pipe_w[4:0], w_last_mac};
      v_pipe_e  <= {v_pipe_e[4:0],  w_valid_e};
      lm_pipe_e <= {lm_pipe_e[4:0], w_last_mac_e};
    end
  end

  // Weight shift pipes need no async reset or job_clear (qualified by v_pipe_*)
  always @(posedge clk) begin
    if (en) begin
      w_pipe_w <= {w_pipe_w[39:0], w_byte};
      w_pipe_e <= {w_pipe_e[39:0], w_byte};
    end
  end

  // --------------------------------------------------------------------------
  // Flattened 1D interconnect arrays for Yosys/Verilog-2005 portability
  //   px_w_h, px_e_h:                    [r*5 + d], r = 0..7, d = 0..4 (0..39)
  //   w_v, valid_v, last_mac_v, drain_v: [r*8 + c], r = 0..8, c = 0..7 (0..71)
  // --------------------------------------------------------------------------
  wire [7:0]  px_w_h     [0:39];
  wire [7:0]  px_e_h     [0:39];
  wire [7:0]  w_v        [0:71];
  wire        valid_v    [0:71];
  wire        last_mac_v [0:71];
  wire [23:0] drain_v    [0:71];

  genvar r, c;
  generate
    // Connect external West (c=0) and East (c=7) edges
    for (r = 0; r < 8; r = r + 1) begin : gen_lr_edges
      assign px_w_h[r*5] = px_west_bus[8*r +: 8];
      assign px_e_h[r*5] = px_east_bus[8*r +: 8];
    end

    // Connect north edge taps (stages 0, 2, 4, 6 separately for W and E halves)
    assign w_v[0]        = w_byte;
    assign valid_v[0]    = w_valid;
    assign last_mac_v[0] = w_last_mac;
    assign w_v[7]        = w_byte;
    assign valid_v[7]    = w_valid_e;
    assign last_mac_v[7] = w_last_mac_e;

    for (c = 1; c < 4; c = c + 1) begin : gen_w_taps
      assign w_v[c]            = w_pipe_w[8*(2*c - 1) +: 8];
      assign valid_v[c]        = v_pipe_w[2*c - 1];
      assign last_mac_v[c]     = lm_pipe_w[2*c - 1];

      assign w_v[7 - c]        = w_pipe_e[8*(2*c - 1) +: 8];
      assign valid_v[7 - c]    = v_pipe_e[2*c - 1];
      assign last_mac_v[7 - c] = lm_pipe_e[2*c - 1];
    end

    for (c = 0; c < 8; c = c + 1) begin : gen_south_tieoff
      assign drain_v[64 + c] = 24'd0;
    end

    // Instantiate 8x8 PE grid (West half c=0..3 eastbound; East half c=7..4 westbound)
    for (r = 0; r < 8; r = r + 1) begin : gen_row
      for (c = 0; c < 4; c = c + 1) begin : gen_col_w
        pe u_pe (
          .clk          (clk),
          .rst_n        (rst_n),
          .en           (en),
          .job_clear    (job_clear),
          .valid_in     (valid_v[r*8 + c]),
          .last_mac_in  (last_mac_v[r*8 + c]),
          .shift_up     (shift_up),
          .px_in        (px_w_h[r*5 + c]),
          .w_in         (w_v[r*8 + c]),
          .drain_in     (drain_v[(r + 1)*8 + c]),
          .valid_out    (valid_v[(r + 1)*8 + c]),
          .last_mac_out (last_mac_v[(r + 1)*8 + c]),
          .px_out       (px_w_h[r*5 + c + 1]),
          .w_out        (w_v[(r + 1)*8 + c]),
          .drain_out    (drain_v[r*8 + c])
        );
      end
      for (c = 4; c < 8; c = c + 1) begin : gen_col_e
        pe u_pe (
          .clk          (clk),
          .rst_n        (rst_n),
          .en           (en),
          .job_clear    (job_clear),
          .valid_in     (valid_v[r*8 + c]),
          .last_mac_in  (last_mac_v[r*8 + c]),
          .shift_up     (shift_up),
          .px_in        (px_e_h[r*5 + (7 - c)]),
          .w_in         (w_v[r*8 + c]),
          .drain_in     (drain_v[(r + 1)*8 + c]),
          .valid_out    (valid_v[(r + 1)*8 + c]),
          .last_mac_out (last_mac_v[(r + 1)*8 + c]),
          .px_out       (px_e_h[r*5 + (7 - c) + 1]),
          .w_out        (w_v[(r + 1)*8 + c]),
          .drain_out    (drain_v[r*8 + c])
        );
      end
    end
  endgenerate

  // Row-0 4:1 pair drain mux (restores ascending cols 0..7)
  assign drain_pair_a = (drain_pair_sel == 2'd0) ? drain_v[0] :
                        (drain_pair_sel == 2'd1) ? drain_v[2] :
                        (drain_pair_sel == 2'd2) ? drain_v[7] : drain_v[5];
  assign drain_pair_b = (drain_pair_sel == 2'd0) ? drain_v[1] :
                        (drain_pair_sel == 2'd1) ? drain_v[3] :
                        (drain_pair_sel == 2'd2) ? drain_v[6] : drain_v[4];

  // External 11-stage drain_ready shift register (exact P+11 match to PE(4,3)
  // output = 6 north-skew + 5 PE row hops, zero inner-PE wires exiting array).
  reg [10:0] drain_ready_sr;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      drain_ready_sr <= 11'd0;
    end else if (job_clear) begin
      drain_ready_sr <= 11'd0;
    end else if (en) begin
      drain_ready_sr <= {drain_ready_sr[9:0], (w_valid & w_last_mac)};
    end
  end
  assign tile_drain_ready = drain_ready_sr[10];

endmodule
`undef SA_USE_PDK_BUF
