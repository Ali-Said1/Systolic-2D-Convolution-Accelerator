// conv_accel.v - Top Module of the 2D Convolution Systolic Accelerator (CMPG307)
//
// Purely structural top-level wiring the 7 submodules together:
//   - ctrl_top         : Job FSM, Tile Launcher, and Shadow-Drain Sequencer
//   - input_aligner    : Kernel/Image router & 3-byte residual row-aligner (24-row)
//   - sram_subsystem   : 2x 1KB Sky130 OpenRAM unified dual-bank macros (2 KB total)
//   - pixel_serializer : Word-level mirrored W+E serializer + weight unpacker
//   - systolic_array   : Mirrored W+E 8x8 OS PE grid + isolated 6-stage skews
//   - output_rescaler  : Dual 3-stage 33-bit round-half-up rescalers (2 px/cyc)
//   - output_packer    : Continuous OOB-masked 0/1/2-px packer + global_stall
//
// Port list is fixed per the project Specification. Verilog-2005 compliant.

`timescale 1ns/1ps

`ifdef SYNTHESIS
  `define INPUT_HOLD_DLY
`endif
`ifdef __librelane__
  `define INPUT_HOLD_DLY
`endif

module conv_accel (
  input         clk,              // clock, rising edge
  input         rst_n,            // asynchronous, active-low reset

  input  [6:0]  cfg_image_size,   // N
  input  [4:0]  cfg_kernel_size,  // K
  input  [7:0]  cfg_scale,        // M
  input  [4:0]  cfg_shift,        // s

  input         start,            // requests a job; held until accepted
  output        ready,            // a new job can be accepted
  output        done,             // one-cycle pulse after the last output word of a job

  input  [31:0] in_data,          // input word: 4 pixels, first pixel in bits 7:0
  input         in_valid,
  output        in_ready,

  output [31:0] out_data,         // output word: 4 pixels, first pixel in bits 7:0
  output        out_valid,
  input         out_ready
);

  // Input-port hold-margin buffers (synthesis only; transparent in sim)
  wire [60:0] in_raw = {
    rst_n, cfg_image_size, cfg_kernel_size, cfg_scale, cfg_shift,
    start, in_data, in_valid, out_ready
  };
  wire [60:0] in_dly;

`ifdef INPUT_HOLD_DLY
  genvar gi;
  generate
    // 2-stage dlygate4sd3_1 on streaming/control inputs (in_data, in_valid, start, out_ready)
    for (gi = 0; gi < 35; gi = gi + 1) begin : gen_in_dly2
      wire d1;
      (* keep = "true" *) sky130_fd_sc_hd__dlygate4sd3_1 u_d1 (.A (in_raw[gi]), .X (d1));
      (* keep = "true" *) sky130_fd_sc_hd__dlygate4sd3_1 u_d2 (.A (d1),         .X (in_dly[gi]));
    end
    // 3-stage dlygate4sd3_1 on rst_n + cfg_* (deepest gated-clock capture FFs)
    for (gi = 35; gi < 61; gi = gi + 1) begin : gen_in_dly3
      wire d1, d2;
      (* keep = "true" *) sky130_fd_sc_hd__dlygate4sd3_1 u_d1 (.A (in_raw[gi]), .X (d1));
      (* keep = "true" *) sky130_fd_sc_hd__dlygate4sd3_1 u_d2 (.A (d1),         .X (d2));
      (* keep = "true" *) sky130_fd_sc_hd__dlygate4sd3_1 u_d3 (.A (d2),         .X (in_dly[gi]));
    end
  endgenerate
`else
  assign in_dly = in_raw;
`endif

  wire        rst_n_d          = in_dly[60];
  wire [6:0]  cfg_image_size_d = in_dly[59:53];
  wire [4:0]  cfg_kernel_size_d= in_dly[52:48];
  wire [7:0]  cfg_scale_d      = in_dly[47:40];
  wire [4:0]  cfg_shift_d      = in_dly[39:35];
  wire        start_d          = in_dly[34];
  wire [31:0] in_data_d        = in_dly[33:2];
  wire        in_valid_d       = in_dly[1];
  wire        out_ready_d      = in_dly[0];

  // --------------------------------------------------------------------------
  // Global pipeline stall / enable & job control signals
  // --------------------------------------------------------------------------
  wire        global_stall;
  wire        en;
  wire        job_start;
  wire        job_clear;

  wire [4:0]  cfg_k_r;
  wire [7:0]  cfg_m_r;
  wire [4:0]  cfg_s_r;

  // Input aligner <-> SRAM / ctrl_top
  wire [6:0]  rows_written;
  wire [5:0]  row0_cur;
  wire        compute_active;

  wire        ker_wr_en;
  wire [7:0]  ker_wr_addr;
  wire [31:0] ker_wr_data;
  wire [3:0]  ker_wr_wmask;

  wire        img_wr_en;
  wire        img_wr_bank;
  wire [7:0]  img_wr_addr;
  wire [31:0] img_wr_data;
  wire [3:0]  img_wr_wmask;

  // SRAM <-> pixel_serializer
  wire        img_rd_en_b0;
  wire [7:0]  img_rd_addr_b0;
  wire        img_rd_en_b1;
  wire [7:0]  img_rd_addr_b1;
  wire [31:0] img_dout_b0;
  wire [31:0] img_dout_b1;
  wire        ker_rd_en;
  wire [7:0]  ker_rd_addr;
  wire [31:0] ker_dout;

  // pixel_serializer <-> ctrl_top / systolic_array
  wire        tile_start;
  wire [4:0]  tile_row0_mod24;
  wire        tile_ready;
  wire        ser_zbuf_ready;
`ifdef OVERLAPPED
  wire        input_done;
  wire        ser_busy;
`endif
  wire [63:0] px_west_bus;
  wire [63:0] px_east_bus;
  wire [7:0]  w_byte;
  wire        w_valid;
  wire        w_last_mac;

  // systolic_array <-> ctrl_top / dual output_rescalers
  wire        shift_up;
  wire [1:0]  drain_pair_sel;
  wire [23:0] drain_pair_a;
  wire [23:0] drain_pair_b;
  wire        tile_drain_ready;

  // ctrl_top -> dual output_rescalers -> output_packer
  wire        drain_valid;
  wire        col_valid_a;
  wire        col_valid_b;
  wire        drain_last;

  wire        px0_valid;
  wire [7:0]  px0_data;
  wire        px0_oob_ok;
  wire        px_last;

  wire        px1_valid;
  wire [7:0]  px1_data;
  wire        px1_oob_ok;

  // --------------------------------------------------------------------------
  // 1. Top-Level Controller
  // --------------------------------------------------------------------------
  ctrl_top u_ctrl_top (
    .clk              (clk),
    .rst_n            (rst_n_d),
    .cfg_image_size   (cfg_image_size_d),
    .cfg_kernel_size  (cfg_kernel_size_d),
    .cfg_scale        (cfg_scale_d),
    .cfg_shift        (cfg_shift_d),
    .start            (start_d),
    .ready            (ready),
    .global_stall     (global_stall),
    .done_in          (done),
`ifdef OVERLAPPED
    .input_done       (input_done),
    .ser_busy         (ser_busy),
`endif
    .en               (en),
    .job_start        (job_start),
    .job_clear        (job_clear),
    .cfg_k_q          (cfg_k_r),
    .cfg_m_q          (cfg_m_r),
    .cfg_s_q          (cfg_s_r),
    .rows_written     (rows_written),
    .row0_cur         (row0_cur),
    .compute_active   (compute_active),
    .tile_ready       (tile_ready),
    .ser_zbuf_ready   (ser_zbuf_ready),
    .w_last_mac       (w_last_mac),
    .tile_start       (tile_start),
    .tile_row0_mod24  (tile_row0_mod24),
    .tile_drain_ready (tile_drain_ready),
    .shift_up         (shift_up),
    .drain_pair_sel   (drain_pair_sel),
    .res_valid_in     (drain_valid),
    .res_last_in      (drain_last),
    .res_col_valid_a  (col_valid_a),
    .res_col_valid_b  (col_valid_b)
  );

  // --------------------------------------------------------------------------
  // 2. Input Aligner (Port 0 Writer)
  // --------------------------------------------------------------------------
  input_aligner u_input_aligner (
    .clk            (clk),
    .rst_n          (rst_n_d),
    .job_start      (job_start),
    .cfg_n          (cfg_image_size_d),
    .cfg_k          (cfg_kernel_size_d),
    .in_data        (in_data_d),
    .in_valid       (in_valid_d),
    .row0_cur       (row0_cur),
    .compute_active (compute_active),
    .in_ready       (in_ready),
    .ker_wr_en      (ker_wr_en),
    .ker_wr_addr    (ker_wr_addr),
    .ker_wr_data    (ker_wr_data),
    .ker_wr_wmask   (ker_wr_wmask),
    .img_wr_en      (img_wr_en),
    .img_wr_bank    (img_wr_bank),
    .img_wr_addr    (img_wr_addr),
    .img_wr_data    (img_wr_data),
    .img_wr_wmask   (img_wr_wmask),
    .rows_written   (rows_written),
`ifdef OVERLAPPED
    .input_done     (input_done)
`else
    .input_done     ()
`endif
  );

  // --------------------------------------------------------------------------
  // 3. SRAM Subsystem (2x 1KB Sky130 OpenRAM Macros, 2 KB Total)
  // --------------------------------------------------------------------------
  sram_subsystem u_sram_subsystem (
    .clk            (clk),
    .rst_n          (rst_n_d),
    .en             (en),
    .job_clear      (job_clear),
    .ker_wr_en      (ker_wr_en),
    .ker_wr_addr    (ker_wr_addr),
    .ker_wr_data    (ker_wr_data),
    .ker_wr_wmask   (ker_wr_wmask),
    .img_wr_en      (img_wr_en),
    .img_wr_bank    (img_wr_bank),
    .img_wr_addr    (img_wr_addr),
    .img_wr_data    (img_wr_data),
    .img_wr_wmask   (img_wr_wmask),
    .img_rd_en_b0   (img_rd_en_b0),
    .img_rd_addr_b0 (img_rd_addr_b0),
    .img_rd_en_b1   (img_rd_en_b1),
    .img_rd_addr_b1 (img_rd_addr_b1),
    .img_dout_b0    (img_dout_b0),
    .img_dout_b1    (img_dout_b1),
    .ker_rd_en      (ker_rd_en),
    .ker_rd_addr    (ker_rd_addr),
    .ker_dout       (ker_dout)
  );

  // --------------------------------------------------------------------------
  // 4. Pixel Serializer & Kernel Weight Unpacker (Port 1 Reader)
  // --------------------------------------------------------------------------
  pixel_serializer u_pixel_serializer (
    .clk             (clk),
    .rst_n           (rst_n_d),
    .en              (en),
    .job_clear       (job_clear),
    .cfg_k           (cfg_k_r),
    .tile_start      (tile_start),
    .tile_row0_mod24 (tile_row0_mod24),
    .tile_ready      (tile_ready),
    .zbuf_ready      (ser_zbuf_ready),
`ifdef OVERLAPPED
    .busy            (ser_busy),
`else
    .busy            (),
`endif
    .img_rd_en_b0    (img_rd_en_b0),
    .img_rd_addr_b0  (img_rd_addr_b0),
    .img_rd_en_b1    (img_rd_en_b1),
    .img_rd_addr_b1  (img_rd_addr_b1),
    .img_dout_b0     (img_dout_b0),
    .img_dout_b1     (img_dout_b1),
    .ker_rd_en       (ker_rd_en),
    .ker_rd_addr     (ker_rd_addr),
    .ker_dout        (ker_dout),
    .px_west_bus     (px_west_bus),
    .px_east_bus     (px_east_bus),
    .w_byte          (w_byte),
    .w_valid         (w_valid),
    .w_last_mac      (w_last_mac)
  );

  // --------------------------------------------------------------------------
  // 5. 8x8 Output-Stationary Systolic Array
  // --------------------------------------------------------------------------
  systolic_array u_systolic_array (
    .clk              (clk),
    .rst_n            (rst_n_d),
    .en               (en),
    .job_clear        (job_clear),
    .px_west_bus      (px_west_bus),
    .px_east_bus      (px_east_bus),
    .w_byte           (w_byte),
    .w_valid          (w_valid),
    .w_last_mac       (w_last_mac),
    .shift_up         (shift_up),
    .drain_pair_sel   (drain_pair_sel),
    .drain_pair_a     (drain_pair_a),
    .drain_pair_b     (drain_pair_b),
    .tile_drain_ready (tile_drain_ready)
  );

  // --------------------------------------------------------------------------
  // 5b. 1-Stage Drain-to-Rescaler Pipeline Register (breaks 4:1 mux -> 12x8 mul)
  // --------------------------------------------------------------------------
  reg [23:0] drain_pair_a_q;
  reg [23:0] drain_pair_b_q;
  reg        drain_valid_q;
  reg        drain_last_q;
  reg        col_valid_a_q;
  reg        col_valid_b_q;

  always @(posedge clk or negedge rst_n_d) begin
    if (!rst_n_d) begin
      drain_valid_q <= 1'b0;
      drain_last_q  <= 1'b0;
      col_valid_a_q <= 1'b0;
      col_valid_b_q <= 1'b0;
    end else if (job_clear) begin
      drain_valid_q <= 1'b0;
      drain_last_q  <= 1'b0;
      col_valid_a_q <= 1'b0;
      col_valid_b_q <= 1'b0;
    end else if (en) begin
      drain_valid_q <= drain_valid;
      drain_last_q  <= drain_last;
      col_valid_a_q <= col_valid_a;
      col_valid_b_q <= col_valid_b;
    end
  end

  always @(posedge clk) begin
    if (en && drain_valid) begin
      drain_pair_a_q <= drain_pair_a;
      drain_pair_b_q <= drain_pair_b;
    end
  end

  // --------------------------------------------------------------------------
  // 6. Dual 3-Stage 33-Bit Output Rescalers (2 pixels/cycle)
  // --------------------------------------------------------------------------
  output_rescaler u_rescaler_a (
    .clk           (clk),
    .rst_n         (rst_n_d),
    .en            (en),
    .job_clear     (job_clear),
    .valid_in      (drain_valid_q),
    .acc_in        (drain_pair_a_q),
    .cfg_m         (cfg_m_r),
    .cfg_s         (cfg_s_r),
    .last_in       (drain_last_q),
    .col_valid_in  (col_valid_a_q),
    .valid_out     (px0_valid),
    .px_out        (px0_data),
    .last_out      (px_last),
    .col_valid_out (px0_oob_ok)
  );

  output_rescaler u_rescaler_b (
    .clk           (clk),
    .rst_n         (rst_n_d),
    .en            (en),
    .job_clear     (job_clear),
    .valid_in      (drain_valid_q),
    .acc_in        (drain_pair_b_q),
    .cfg_m         (cfg_m_r),
    .cfg_s         (cfg_s_r),
    .last_in       (1'b0),
    .col_valid_in  (col_valid_b_q),
    .valid_out     (px1_valid),
    .px_out        (px1_data),
    .last_out      (),
    .col_valid_out (px1_oob_ok)
  );

  // --------------------------------------------------------------------------
  // 7. Continuous Output Packer (0/1/2 px/cyc + global_stall + done)
  // --------------------------------------------------------------------------
  output_packer u_output_packer (
    .clk          (clk),
    .rst_n        (rst_n_d),
    .px0_valid    (px0_valid),
    .px0_in       (px0_data),
    .px0_oob_ok   (px0_oob_ok),
    .px1_valid    (px1_valid),
    .px1_in       (px1_data),
    .px1_oob_ok   (px1_oob_ok),
    .px_last      (px_last),
    .out_ready    (out_ready_d),
    .out_data     (out_data),
    .out_valid    (out_valid),
    .done         (done),
    .global_stall (global_stall)
  );

endmodule
