// conv_accel_overlapped.v - 4-SRAM Ping-Pong Bonus Top on top of absoluterun (CMPG307)
// Exact conv_accel port list. Verilog-2005 compliant.

`timescale 1ns/1ps

`ifdef SYNTHESIS
  `define INPUT_HOLD_DLY
`endif
`ifdef __librelane__
  `define INPUT_HOLD_DLY
`endif

module conv_accel (
  input         clk,
  input         rst_n,

  input  [6:0]  cfg_image_size,
  input  [4:0]  cfg_kernel_size,
  input  [7:0]  cfg_scale,
  input  [4:0]  cfg_shift,

  input         start,
  output        ready,
  output        done,

  input  [31:0] in_data,
  input         in_valid,
  output        in_ready,

  output [31:0] out_data,
  output        out_valid,
  input         out_ready
);

  // Input-port hold-margin buffers (synthesis only; 3x on in_data, 2x on ctrl -> 0 IO hold vios TT+FF)
  wire [60:0] in_raw = {
    rst_n, cfg_image_size, cfg_kernel_size, cfg_scale, cfg_shift,
    start, in_data, in_valid, out_ready
  };
  wire [60:0] in_dly;

`ifdef INPUT_HOLD_DLY
  assign in_dly[60] = in_raw[60]; // rst_n direct
  genvar gi;
  generate
    for (gi = 0; gi < 60; gi = gi + 1) begin : gen_in_dly
      if (gi >= 2 && gi <= 33) begin : g_dly3
        wire d1, d2;
        (* keep = "true" *) sky130_fd_sc_hd__dlygate4sd3_1 u_d1 (.A (in_raw[gi]), .X (d1));
        (* keep = "true" *) sky130_fd_sc_hd__dlygate4sd3_1 u_d2 (.A (d1),         .X (d2));
        (* keep = "true" *) sky130_fd_sc_hd__dlygate4sd3_1 u_d3 (.A (d2),         .X (in_dly[gi]));
      end else begin : g_dly2
        wire d1;
        (* keep = "true" *) sky130_fd_sc_hd__dlygate4sd3_1 u_d1 (.A (in_raw[gi]), .X (d1));
        (* keep = "true" *) sky130_fd_sc_hd__dlygate4sd3_1 u_d2 (.A (d1),         .X (in_dly[gi]));
      end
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

  wire        pack_stall;
  wire        global_stall = pack_stall;
  wire        en;
  wire        job_start;
  wire        in_job_start;
  wire        split_mode_load;
  wire        split_mode_next;
  wire        in_bank_sel;
  wire        cmp_bank_sel;
  wire        job_queued;
  wire        job_clear;

  wire [6:0]  cfg_n_r;
  wire [4:0]  cfg_k_r;
  wire [7:0]  cfg_m_r;
  wire [4:0]  cfg_s_r;
  wire [5:0]  cfg_o_r;
  wire [5:0]  cfg_o_ser_r;

  wire        ker_done;
  wire [6:0]  rows_written;
  wire        input_done;
  wire [6:0]  oldest_row_needed;
  wire        img_p0_busy;
  wire        img_p0_busy_eff = job_queued ? 1'b0 : img_p0_busy;
  wire [5:0]  r0_row0_bus;
  wire [4:0]  r0_cb1_safe_wcol;
  wire [4:0]  r0_safe_wcol;

  wire        ker_wr_en;
  wire [5:0]  ker_wr_addr;
  wire [31:0] ker_wr_data;
  wire [3:0]  ker_wr_wmask;

  wire        img_wr_en;
  wire [7:0]  img_wr_addr;
  wire [31:0] img_wr_data;
  wire [3:0]  img_wr_wmask;

  wire        img_rd0_en;
  wire [7:0]  img_rd0_addr;
  wire [31:0] img_dout0;
  wire        img_rd1_en;
  wire [7:0]  img_rd1_addr;
  wire [31:0] img_dout1;

  wire        ker_rd_en;
  wire [5:0]  ker_rd_addr;
  wire [31:0] ker_dout;

  wire        ser_psum_rd_en;
  wire [7:0]  ser_psum_rd_idx;
  wire        drain_rd_en;
  wire [7:0]  drain_rd_idx;
  wire [31:0] psum_dout;

  wire        psum_wr_en;
  wire [7:0]  psum_wr_idx;
  wire [31:0] psum_wr_data;

  wire        wload_start, wload_rb, wload_cb, wload_done, wload_busy, wload_early_ok;
  wire        row_wait_stall;
  wire        pass_start, pass_slot_ok, row0_idle, psum_rd_busy, any_row_active;
  wire [5:0]  cmd_row0;
  wire        cmd_has_row1, cmd_rb, cmd_cb, cmd_pair, cmd_first_pass, cmd_swap_w;

  wire        w_shift_en;
  wire [63:0] w_load_bus;
  wire [63:0] px_edge_bus;
  wire        sa_valid_in, sa_swap_in;
  wire [23:0] sa_psum_in;
  wire [7:0]  sa_row_clk_en;
  wire        split_mode;
  (* keep = "true" *) reg split_mode_out_q;
  always @(posedge clk or negedge rst_n_d) begin
    if (!rst_n_d)             split_mode_out_q <= 1'b1;
    else if (split_mode_load) split_mode_out_q <= split_mode_next;
  end
  wire        sa_valid_out_top;
  wire [23:0] sa_psum_out_top;
  wire        sa_valid_out;
  wire [23:0] sa_psum_out;
  wire        res_b_valid_out;
  wire [7:0]  res_b_px_out;
  wire        res_b_last_out;
  wire        res_b_oob_out;
  wire        sp_px0_valid, sp_px1_valid, sp_px_last;
  wire [7:0]  sp_px0_data, sp_px1_data;

  wire        res_valid_in, res_last_in;
  wire [23:0] res_acc_in;
  wire        res_valid_out, res_last_out, res_oob_out;
  wire [7:0]  res_px_out;

  // u_psum_bank Port 1 psum_rd mux: drain vs non-first multi_blk pass psum read
  wire        psum_rd_en  = drain_rd_en | ser_psum_rd_en;
  wire [7:0]  psum_rd_idx = drain_rd_en ? drain_rd_idx : ser_psum_rd_idx;

  ctrl_top u_ctrl_top (
    .clk               (clk),
    .rst_n             (rst_n_d),
    .cfg_image_size    (cfg_image_size_d),
    .cfg_kernel_size   (cfg_kernel_size_d),
    .cfg_scale         (cfg_scale_d),
    .cfg_shift         (cfg_shift_d),
    .start             (start_d),
    .ready             (ready),
    .global_stall      (global_stall),
    .done_in           (done),
    .en                (en),
    .job_start         (job_start),
    .in_job_start      (in_job_start),
    .input_done        (input_done),
    .split_mode_load   (split_mode_load),
    .split_mode_next   (split_mode_next),
    .in_bank_sel       (in_bank_sel),
    .cmp_bank_sel      (cmp_bank_sel),
    .job_queued_out    (job_queued),
    .job_clear         (job_clear),
    .cfg_n_q           (cfg_n_r),
    .cfg_k_q           (cfg_k_r),
    .cfg_m_q           (cfg_m_r),
    .cfg_s_q           (cfg_s_r),
    .cfg_o_q           (cfg_o_r),
    .cfg_o_ser_q       (cfg_o_ser_r),
    .split_mode        (split_mode),
    .ker_done          (ker_done),
    .rows_written      (rows_written),
    .oldest_row_needed (oldest_row_needed),
    .r0_row0_in        (r0_row0_bus),
    .r0_cb1_safe_wcol  (r0_cb1_safe_wcol),
    .r0_safe_wcol      (r0_safe_wcol),
    .wload_done        (wload_done),
    .wload_busy        (wload_busy),
    .wload_early_ok    (wload_early_ok),
    .pass_slot_ok      (pass_slot_ok),
    .row0_idle         (row0_idle),
    .psum_rd_busy      (psum_rd_busy),
    .any_row_active    (any_row_active),
    .wload_start       (wload_start),
    .wload_rb          (wload_rb),
    .wload_cb          (wload_cb),
    .pass_start        (pass_start),
    .cmd_row0          (cmd_row0),
    .cmd_has_row1      (cmd_has_row1),
    .cmd_rb            (cmd_rb),
    .cmd_cb            (cmd_cb),
    .cmd_pair          (cmd_pair),
    .cmd_first_pass    (cmd_first_pass),
    .cmd_swap_w        (cmd_swap_w),
    .sa_valid_out      (sa_valid_out),
    .sa_psum_out       (sa_psum_out),
    .res_a_valid_out   (res_valid_out),
    .res_a_px_out      (res_px_out),
    .res_b_valid_out   (res_b_valid_out),
    .res_b_px_out      (res_b_px_out),
    .psum_wr_en        (psum_wr_en),
    .psum_wr_idx       (psum_wr_idx),
    .psum_wr_data      (psum_wr_data),
    .drain_rd_en       (drain_rd_en),
    .drain_rd_idx      (drain_rd_idx),
    .psum_dout         (psum_dout),
    .res_valid_in      (res_valid_in),
    .res_acc_in        (res_acc_in),
    .res_last_in       (res_last_in),
    .sp_px0_valid      (sp_px0_valid),
    .sp_px0_data       (sp_px0_data),
    .sp_px1_valid      (sp_px1_valid),
    .sp_px1_data       (sp_px1_data),
    .sp_px_last        (sp_px_last)
  );

  // Reuses absoluterun's 2-entry unreset skid FIFO input_aligner directly
  input_aligner u_input_aligner (
    .clk               (clk),
    .rst_n             (rst_n_d),
    .job_start         (in_job_start),
    .cfg_n             (cfg_image_size_d),
    .cfg_k             (cfg_kernel_size_d),
    .in_data           (in_data_d),
    .in_valid          (in_valid_d),
    .in_ready          (in_ready),
    .oldest_row_needed (oldest_row_needed),
    .r0_safe_wcol      (r0_safe_wcol),
    .img_p0_busy       (img_p0_busy_eff),
    .ker_wr_en         (ker_wr_en),
    .ker_wr_addr       (ker_wr_addr),
    .ker_wr_data       (ker_wr_data),
    .ker_wr_wmask      (ker_wr_wmask),
    .img_wr_en         (img_wr_en),
    .img_wr_addr       (img_wr_addr),
    .img_wr_data       (img_wr_data),
    .img_wr_wmask      (img_wr_wmask),
    .ker_done          (ker_done),
    .rows_written      (rows_written),
    .input_done        (input_done)
  );

  sram_subsystem u_sram_subsystem (
    .clk          (clk),
    .rst_n        (rst_n_d),
    .en           (en),
    .job_clear    (job_clear),
    .in_bank_sel  (in_bank_sel),
    .cmp_bank_sel (cmp_bank_sel),
    .img_wr_en    (img_wr_en),
    .img_wr_addr  (img_wr_addr),
    .img_wr_data  (img_wr_data),
    .img_wr_wmask (img_wr_wmask),
    .img_rd0_en   (img_rd0_en),
    .img_rd0_addr (img_rd0_addr),
    .img_dout0    (img_dout0),
    .img_rd1_en   (img_rd1_en),
    .img_rd1_addr (img_rd1_addr),
    .img_dout1    (img_dout1),
    .ker_wr_en    (ker_wr_en),
    .ker_wr_addr  (ker_wr_addr),
    .ker_wr_data  (ker_wr_data),
    .ker_wr_wmask (ker_wr_wmask),
    .ker_rd_en    (ker_rd_en),
    .ker_rd_addr  (ker_rd_addr),
    .ker_dout     (ker_dout),
    .psum_wr_en   (psum_wr_en),
    .psum_wr_idx  (psum_wr_idx),
    .psum_wr_data (psum_wr_data),
    .psum_rd_en   (psum_rd_en),
    .psum_rd_idx  (psum_rd_idx),
    .psum_dout    (psum_dout)
  );

  pixel_serializer u_pixel_serializer (
    .clk              (clk),
    .rst_n            (rst_n_d),
    .en               (en),
    .job_clear        (job_clear),
    .cfg_n            (cfg_n_r),
    .cfg_k            (cfg_k_r),
    .cfg_o            (cfg_o_ser_r),
    .wload_start      (wload_start),
    .wload_rb         (wload_rb),
    .wload_cb         (wload_cb),
    .wload_done       (wload_done),
    .wload_busy       (wload_busy),
    .wload_early_ok   (wload_early_ok),
    .rows_written     (rows_written),
    .img_wr_en        (img_wr_en),
    .row_wait_stall   (row_wait_stall),
    .pass_start       (pass_start),
    .cmd_row0         (cmd_row0),
    .cmd_has_row1     (cmd_has_row1),
    .cmd_rb           (cmd_rb),
    .cmd_cb           (cmd_cb),
    .cmd_pair         (cmd_pair),
    .cmd_first_pass   (cmd_first_pass),
    .cmd_swap_w       (cmd_swap_w),
    .pass_slot_ok     (pass_slot_ok),
    .row0_idle        (row0_idle),
    .psum_rd_busy     (psum_rd_busy),
    .any_row_active   (any_row_active),
    .img_p0_busy      (img_p0_busy),
    .r0_row0_out      (r0_row0_bus),
    .r0_cb1_safe_wcol (r0_cb1_safe_wcol),
    .img_rd0_en       (img_rd0_en),
    .img_rd0_addr     (img_rd0_addr),
    .img_dout0        (img_dout0),
    .img_rd1_en       (img_rd1_en),
    .img_rd1_addr     (img_rd1_addr),
    .img_dout1        (img_dout1),
    .ker_rd_en        (ker_rd_en),
    .ker_rd_addr      (ker_rd_addr),
    .ker_dout         (ker_dout),
    .psum_rd_en       (ser_psum_rd_en),
    .psum_rd_idx      (ser_psum_rd_idx),
    .psum_dout        (psum_dout),
    .w_shift_en       (w_shift_en),
    .w_load_bus       (w_load_bus),
    .px_edge_bus      (px_edge_bus),
    .sa_valid_in      (sa_valid_in),
    .sa_swap_in       (sa_swap_in),
    .sa_psum_in       (sa_psum_in),
    .sa_row_clk_en    (sa_row_clk_en)
  );

  systolic_array u_systolic_array (
    .clk           (clk),
    .rst_n         (rst_n_d),
    .en            (en),
    .job_clear     (job_clear),
    .row_clk_en    (sa_row_clk_en),
    .w_shift_en    (w_shift_en),
    .w_load_bus    (w_load_bus),
    .px_edge_bus   (px_edge_bus),
    .split_mode    (split_mode_out_q),
    .valid_in      (sa_valid_in),
    .swap_in       (sa_swap_in),
    .psum_in       (sa_psum_in),
    .valid_out_top (sa_valid_out_top),
    .psum_out_top  (sa_psum_out_top),
    .valid_out     (sa_valid_out),
    .psum_out      (sa_psum_out)
  );

  output_rescaler u_rescaler_a (
    .clk           (clk),
    .rst_n         (rst_n_d),
    .en            (en),
    .job_clear     (job_clear),
    .valid_in      (split_mode_out_q ? sa_valid_out_top : res_valid_in),
    .acc_in        (split_mode_out_q ? sa_psum_out_top  : res_acc_in),
    .cfg_m         (cfg_m_r),
    .cfg_s         (cfg_s_r),
    .last_in       (split_mode_out_q ? 1'b0             : res_last_in),
    .col_valid_in  (1'b1),
    .valid_out     (res_valid_out),
    .px_out        (res_px_out),
    .last_out      (res_last_out),
    .col_valid_out (res_oob_out)
  );

  // Secondary 3-stage rescaler (active only in split_mode; operand-isolated when idle)
  output_rescaler u_rescaler_b (
    .clk           (clk),
    .rst_n         (rst_n_d),
    .en            (en),
    .job_clear     (job_clear),
    .valid_in      (split_mode_out_q ? sa_valid_out : 1'b0),
    .acc_in        (split_mode_out_q ? sa_psum_out  : 24'd0),
    .cfg_m         (cfg_m_r),
    .cfg_s         (cfg_s_r),
    .last_in       (1'b0),
    .col_valid_in  (1'b1),
    .valid_out     (res_b_valid_out),
    .px_out        (res_b_px_out),
    .last_out      (res_b_last_out),
    .col_valid_out (res_b_oob_out)
  );

  output_packer u_output_packer (
    .clk          (clk),
    .rst_n        (rst_n_d),
    .px0_valid    (split_mode_out_q ? sp_px0_valid   : res_valid_out),
    .px0_in       (split_mode_out_q ? sp_px0_data    : res_px_out),
    .px0_oob_ok   (split_mode_out_q ? 1'b1           : res_oob_out),
    .px1_valid    (split_mode_out_q ? sp_px1_valid   : 1'b0),
    .px1_in       (split_mode_out_q ? sp_px1_data    : 8'd0),
    .px1_oob_ok   (split_mode_out_q ? 1'b1           : 1'b0),
    .px_last      (split_mode_out_q ? sp_px_last     : res_last_out),
    .out_ready    (out_ready_d),
    .out_data     (out_data),
    .out_valid    (out_valid),
    .done         (done),
    .global_stall (pack_stall)
  );

endmodule
`undef INPUT_HOLD_DLY
