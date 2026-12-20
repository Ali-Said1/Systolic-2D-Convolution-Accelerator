// ctrl_top_overlapped.v - 4-SRAM Ping-Pong Overlapped-Job Sequencer (CMPG307 Bonus)
//
// Exploits 4 x 1KB SRAMs (u_img_bank0_a/b, u_ker_bank, u_psum_bank):
//   - Early ready fires as soon as job j finishes input_done (not waiting for all_launched)
//   - in_bank_sel / cmp_bank_sel ping-pong invariant: in_bank_sel ^ cmp_bank_sel == job_queued
//   - Dedicated u_ker_bank allows wload_start in parallel with psum_rd / drain_rd
//   - Dedicated 256-word u_psum_bank double-buffers 2 multi_blk pairs (0..127 / 128..255)
//   - Skips ST_WAIT_KER when queued job's kernel has already finished loading
//   - Registered oldest_row_needed_q / r0_safe_wcol_q break ctrl -> in_ready setup path
//
// Verilog-2005 compliant.

`timescale 1ns/1ps

module ctrl_top (
  input  wire        clk,
  input  wire        rst_n,

  input  wire [6:0]  cfg_image_size,
  input  wire [4:0]  cfg_kernel_size,
  input  wire [7:0]  cfg_scale,
  input  wire [4:0]  cfg_shift,
  input  wire        start,
  output wire        ready,

  input  wire        global_stall,
  input  wire        done_in,

  output wire        en,
  output wire        job_start,
  output wire        in_job_start,
  input  wire        input_done,
  output wire        split_mode_load,
  output wire        split_mode_next,
  output reg         in_bank_sel,
  output reg         cmp_bank_sel,
  output wire        job_queued_out,
  output reg         job_clear,

  output reg  [6:0]  cfg_n_q,
  output reg  [4:0]  cfg_k_q,
  output reg  [7:0]  cfg_m_q,
  output reg  [4:0]  cfg_s_q,
  output reg  [5:0]  cfg_o_q,
  output reg  [5:0]  cfg_o_ser_q,

  output wire        split_mode,

  // input_aligner interface (registered to break split_mode -> in_ready path)
  input  wire        ker_done,
  input  wire [6:0]  rows_written,
  output wire [6:0]  oldest_row_needed,
  input  wire [5:0]  r0_row0_in,
  input  wire [4:0]  r0_cb1_safe_wcol,
  output wire [4:0]  r0_safe_wcol,

  // pixel_serializer interface
  input  wire        wload_done,
  input  wire        wload_busy,
  input  wire        wload_early_ok,
  input  wire        pass_slot_ok,
  input  wire        row0_idle,
  input  wire        psum_rd_busy,
  input  wire        any_row_active,
  output wire        wload_start,
  output wire        wload_rb,
  output wire        wload_cb,
  output wire        pass_start,
  output wire [5:0]  cmd_row0,
  output wire        cmd_has_row1,
  output wire        cmd_rb,
  output wire        cmd_cb,
  output wire        cmd_pair,
  output wire        cmd_first_pass,
  output wire        cmd_swap_w,

  // systolic_array outputs
  input  wire        sa_valid_out,
  input  wire [23:0] sa_psum_out,

  // rescaler outputs (used in split_mode for 4x8-bit packing into u_psum_bank)
  input  wire        res_a_valid_out,
  input  wire [7:0]  res_a_px_out,
  input  wire        res_b_valid_out,
  input  wire [7:0]  res_b_px_out,

  // Dedicated u_psum_bank write port (Port 0, addr 0..255)
  output wire        psum_wr_en,
  output wire [7:0]  psum_wr_idx,
  output wire [31:0] psum_wr_data,

  // Dedicated u_psum_bank Port 1 read override for drain (addr 0..255)
  output wire        drain_rd_en,
  output wire [7:0]  drain_rd_idx,
  input  wire [31:0] psum_dout,

  // output_rescaler_a feed (used when !split_mode)
  output wire        res_valid_in,
  output wire [23:0] res_acc_in,
  output wire        res_last_in,

  // output_packer direct 2-px/cycle feed (used when split_mode)
  output wire        sp_px0_valid,
  output wire [7:0]  sp_px0_data,
  output wire        sp_px1_valid,
  output wire [7:0]  sp_px1_data,
  output wire        sp_px_last
);

  localparam [2:0] ST_RESET     = 3'd0;
  localparam [2:0] ST_IDLE      = 3'd1;
  localparam [2:0] ST_WAIT_KER  = 3'd2;
  localparam [2:0] ST_RUN       = 3'd3;
  localparam [2:0] ST_WAIT_DONE = 3'd4;

  reg [2:0] state;
  reg       done_seen;
  reg       job_queued;
  reg [6:0] next_n_q;
  reg [4:0] next_k_q;
  reg [7:0] next_m_q;
  reg [4:0] next_s_q;
  reg [5:0] next_o_q;
  reg       next_split_q;
  reg       next_multi_q;
  reg [5:0] next_o_m1_q;
  reg [5:0] next_dr_last_x_q;
  reg [6:0] next_k_m1_q;
  reg [6:0] oldest_row_needed_q;
  reg [4:0] r0_safe_wcol_q;

  assign job_queued_out    = job_queued;
  assign oldest_row_needed = oldest_row_needed_q;
  assign r0_safe_wcol      = r0_safe_wcol_q;

  // Launch cursor: next pass to launch
  reg [5:0] row0;
  reg       rb;
  reg       cb;
  reg       all_launched;

  // Weight-shadow state
  reg       w_ready;
  reg       w_need_swap;
  reg       w_started;
  reg       w_consumed;

  // Cycles since last pass_start (saturates at 511)
  reg [8:0] cyc_since_launch;
  reg       launched_any;

  // 4-entry in-flight pass metadata FIFO
  reg [1:0] q_wr, q_rd;
  reg [2:0] q_cnt;
  reg [5:0] q_row0   [0:3];
  reg       q_rb     [0:3];
  reg       q_has1   [0:3];
  reg       q_pair   [0:3];
  reg       q_last_p [0:3];
  reg       q_last_rp[0:3];

  // Normal-mode (!split_mode) output pass counters
  reg       out_s;
  reg [5:0] out_x;

  // 3-slot ring buffer write cursor (mid_mode: 5 <= K <= 8)
  reg [1:0] wr_slot;
  wire [1:0] wr_slot_p1 = (wr_slot == 2'd2) ? 2'd0 : (wr_slot + 2'd1);
  wire [1:0] wr_slot_p2 = (wr_slot == 2'd0) ? 2'd2 : (wr_slot - 2'd1);

  // Unified u_psum_bank Port 1 drain engine
  reg        dr_act;
  reg [3:0]  dr_slot;      // 0..2 in mid, 1 or 3 in multi_blk, 0..11 in split_mode
  reg [5:0]  dr_x;         // pixel index (normal) or 2-px halfword index (split_mode)
  reg [2:0]  dr_rows_pend; // normal mode pending rows
  reg        dr_last_seen; // normal mode final row enqueued
  reg        dr_v1, dr_v2;
  reg        dr_p1, dr_p2; // split_mode px1 valid pipeline
  reg        dr_h1, dr_h2; // split_mode high-halfword select pipeline
  reg        dr_l1, dr_l2;
  reg [15:0] dr_hi_hold;   // holds psum_dout[31:16] for odd halfword cycle

  // Split-mode (K <= 4) 12-slot ring buffer (12 x 16 words = 192 words)
  reg [1:0]  qt_rd;
  reg        ta_s;
  reg [5:0]  ta_x;
  reg [23:0] ta_buf0, ta_buf1;
  reg [3:0]  ta_slot0;

  reg        tb_s;
  reg [5:0]  tb_x;
  reg [23:0] tb_buf0, tb_buf1;
  reg [3:0]  tb_slot0;

  // 4-entry pending write FIFO for bottom rescaler
  reg [2:0]  bp_cnt;
  reg [1:0]  bp_rd, bp_wr;
  reg [3:0]  bp_slot [0:3];
  reg [3:0]  bp_w    [0:3];
  reg [31:0] bp_data [0:3];
  reg        bp_last [0:3];
  wire       bp_v        = (bp_cnt != 3'd0);
  wire [3:0] bp_rd_slot  = bp_slot[bp_rd];
  wire [3:0] bp_rd_w     = bp_w[bp_rd];
  wire [31:0] bp_rd_data = bp_data[bp_rd];
  wire       bp_rd_last  = bp_last[bp_rd];

  reg [11:0] slot_ready;
  reg [3:0]  slots_used;
  reg [5:0]  sp_rows_done;

  wire [3:0] dr_slot_p1_3  = (dr_slot == 4'd2)  ? 4'd0 : (dr_slot + 4'd1);
  wire [3:0] dr_slot_p1_12 = (dr_slot == 4'd11) ? 4'd0 : (dr_slot + 4'd1);

  wire [6:0] init_o_full   = cfg_image_size - {2'b00, cfg_kernel_size} + 7'd1;
  wire [5:0] init_half_o   = ({1'b0, init_o_full[5:0]} + 7'd1) >> 1;
  wire       init_split    = (cfg_kernel_size <= 5'd4);
  wire       init_multi    = (cfg_kernel_size > 5'd8);

  reg        cfg_split_q;
  reg        cfg_multi_q;
  reg [5:0]  cfg_o_m1_q;
  reg [5:0]  cfg_dr_last_x_q;
  reg [6:0]  cfg_k_m1_q;

  wire       multi_blk   = cfg_multi_q;
  assign     split_mode  = cfg_split_q;

  wire       has_row1     = ({1'b0, row0} + 7'd1 < {1'b0, cfg_o_q});
  wire       has_bot0     = ({1'b0, row0} + 7'd2 < {1'b0, cfg_o_q});
  wire       has_bot1     = ({1'b0, row0} + 7'd3 < {1'b0, cfg_o_q});
  wire [2:0] sp_pass_rows = has_bot1 ? 3'd4 : has_bot0 ? 3'd3 : has_row1 ? 3'd2 : 3'd1;

  wire       is_first_p  = (!rb) && (!cb);
  wire       is_last_p   = multi_blk ? (rb && cb) : 1'b1;
  wire [6:0] row_step    = split_mode ? {4'd0, sp_pass_rows} : (has_row1 ? 7'd2 : 7'd1);
  wire       is_last_rp  = ({1'b0, row0} + row_step >= {1'b0, cfg_o_q});

  // Image rows required in active compute bank before launching (row0, rb)
  wire [6:0] max_kr_in_rb    = rb ? cfg_k_m1_q : (cfg_multi_q ? 7'd7 : cfg_k_m1_q);
  wire [6:0] row_span_extra  = split_mode
                               ? (has_bot1 ? 7'd3 : has_bot0 ? 7'd2 : has_row1 ? 7'd1 : 7'd0)
                               : (has_row1 ? 7'd1 : 7'd0);
  wire [6:0] needed_rows     = {1'b0, row0} + row_span_extra + max_kr_in_rb + 7'd1;
  wire       rows_ok         = job_queued ? 1'b1 : (rows_written >= needed_rows);

  // Oldest row still needed (registered output breaks ctrl -> in_ready path)
  wire [6:0] q_head_oldest = {1'b0, q_row0[q_rd]} + (q_rb[q_rd] ? 7'd2 : 7'd0);
  wire [6:0] cur_oldest    = {1'b0, row0} + (rb ? 7'd2 : 7'd0);
  wire       release_row0  = rb && !cb && row0_idle && (q_cnt != 3'd0) && (q_row0[q_rd] == row0) && !q_rb[q_rd];
  wire [6:0] oldest_row_needed_c = (state != ST_RUN || job_queued) ? 7'd0 :
                                   release_row0 ? ({1'b0, row0} + 7'd1) :
                                   (q_cnt != 3'd0) ? q_head_oldest : cur_oldest;

  wire       allow_cb1_wrap = (state == ST_RUN) && !job_queued && multi_blk && rb && !cb
                              && (q_cnt != 3'd0) && (q_row0[q_rd] == row0) && !q_rb[q_rd]
                              && (r0_row0_in == row0);
  wire [4:0] r0_safe_wcol_c = allow_cb1_wrap ? r0_cb1_safe_wcol : 5'd0;

  // Ping-pong early_ready: accept job j+1 immediately once job j finishes input_done!
  wire early_ready       = ((state == ST_RUN) || (state == ST_WAIT_DONE)) && !job_queued && input_done;
  wire early_accept      = early_ready && start;
  wire cur_job_finishing = ((state == ST_RUN) && en && all_launched && (q_cnt == 3'd0)
                            && !dr_act && !dr_v1 && !dr_v2 && !any_row_active
                            && (split_mode ? (sp_rows_done == cfg_o_q && !bp_v) : (dr_rows_pend == 3'd0))
                            && (done_seen || done_in))
                           || ((state == ST_WAIT_DONE) && done_in);

  assign ready           = (state == ST_IDLE) || early_ready;
  assign en              = ~global_stall;
  assign job_start       = (state == ST_IDLE) && start;
  assign in_job_start    = ready && start;
  assign split_mode_load = ((state == ST_IDLE) && start) || (cur_job_finishing && (job_queued || early_accept));
  assign split_mode_next = (cur_job_finishing && job_queued) ? next_split_q : init_split;

  // Launch gating with double-buffered 2-pair multi_blk psum check
  wire       spacing_ok          = (!multi_blk) || (!launched_any) || (cyc_since_launch >= 9'd70);
  wire       w_avail_now         = w_ready || (w_started && !w_consumed && wload_early_ok);
  wire       mb_pair_ok          = (!multi_blk) || (!is_first_p)
                                   || (dr_rows_pend == 3'd0)
                                   || ((dr_rows_pend == 3'd1) && (dr_slot[1] != row0[1]));
  wire       b1_p1_free_for_pass = is_first_p ? 1'b1 : (!dr_act && (dr_rows_pend == 3'd0));
  wire       sp_slots_ok         = (!split_mode) || ({1'b0, slots_used} + {2'b00, sp_pass_rows} <= 5'd12);

  assign pass_start = (state == ST_RUN) && !job_clear && !all_launched && w_avail_now && rows_ok
                      && pass_slot_ok && spacing_ok && b1_p1_free_for_pass && mb_pair_ok
                      && sp_slots_ok && (q_cnt < 3'd4);

  assign cmd_row0       = row0;
  assign cmd_has_row1   = has_row1;
  assign cmd_rb         = rb;
  assign cmd_cb         = cb;
  assign cmd_pair       = multi_blk ? row0[1] : 1'b0;
  assign cmd_first_pass = is_first_p;
  assign cmd_swap_w     = w_ready ? w_need_swap : 1'b1;

  // Head of out_q metadata
  wire [5:0] cur_row0    = q_row0[q_rd];
  wire       cur_has1    = q_has1[q_rd];
  wire       cur_pair    = q_pair[q_rd];
  wire       cur_last_p  = q_last_p[q_rd];
  wire       cur_last_rp = q_last_rp[q_rd];

  wire       sa_pass_last_px = (!split_mode) && sa_valid_out && (q_cnt != 3'd0)
                               && (out_x == cfg_o_m1_q) && (!cur_has1 || out_s);

  // Dedicated u_ker_bank: wload_start never waits for psum_rd_busy or drain_rd!
  wire       swap_safe   = (!launched_any) || (cyc_since_launch >= 9'd78);
  assign wload_start     = (state == ST_RUN) && !job_clear && !all_launched
                           && !w_ready && !w_started && !wload_busy && swap_safe;
  assign wload_rb        = rb;
  assign wload_cb        = cb;

  // --------------------------------------------------------------------------
  // Split-mode (K <= 4) 4-byte/word packing logic for res_a (top) & res_b (bottom)
  // --------------------------------------------------------------------------
  wire       ta_has1     = q_has1[qt_rd];
  wire       ta_last_col = (ta_x == cfg_o_m1_q);
  wire       ta_pass_end = split_mode && (state == ST_RUN) && res_a_valid_out
                           && ta_last_col && (!ta_has1 || ta_s);
  wire       a_wr_v      = split_mode && (state == ST_RUN) && res_a_valid_out
                           && ((ta_x[1:0] == 2'd3) || ta_last_col);
  wire [3:0] ta_slot1    = (ta_slot0 == 4'd11) ? 4'd0 : (ta_slot0 + 4'd1);
  wire [3:0] a_wr_slot   = ta_s ? ta_slot1 : ta_slot0;
  wire [3:0] a_wr_w      = ta_x[5:2];
  wire [23:0] ta_cur_buf = ta_s ? ta_buf1 : ta_buf0;
  wire [31:0] a_wr_data  = (ta_x[1:0] == 2'd3) ? {res_a_px_out, ta_cur_buf[23:0]} :
                           (ta_x[1:0] == 2'd2) ? {8'd0, res_a_px_out, ta_cur_buf[15:0]} :
                           (ta_x[1:0] == 2'd1) ? {16'd0, res_a_px_out, ta_cur_buf[7:0]} :
                                                 {24'd0, res_a_px_out};
  wire       a_wr_last   = a_wr_v && ta_last_col;

  wire       tb_has1     = cur_has1;
  wire       tb_has_b0   = ({1'b0, cur_row0} + 7'd2 < {1'b0, cfg_o_q});
  wire       tb_has_b1   = ({1'b0, cur_row0} + 7'd3 < {1'b0, cfg_o_q});
  wire       tb_row_vld  = tb_s ? tb_has_b1 : tb_has_b0;
  wire       tb_last_col = (tb_x == cfg_o_m1_q);
  wire       tb_pass_end = split_mode && (state == ST_RUN) && res_b_valid_out
                           && (q_cnt != 3'd0) && tb_last_col && (!tb_has1 || tb_s);
  wire       b_wr_v      = split_mode && (state == ST_RUN) && res_b_valid_out
                           && (q_cnt != 3'd0) && tb_row_vld && ((tb_x[1:0] == 2'd3) || tb_last_col);
  wire [3:0] tb_slot1    = (tb_slot0 == 4'd11) ? 4'd0 : (tb_slot0 + 4'd1);
  wire [3:0] b_wr_slot   = tb_s ? tb_slot1 : tb_slot0;
  wire [3:0] b_wr_w      = tb_x[5:2];
  wire [23:0] tb_cur_buf = tb_s ? tb_buf1 : tb_buf0;
  wire [31:0] b_wr_data  = (tb_x[1:0] == 2'd3) ? {res_b_px_out, tb_cur_buf[23:0]} :
                           (tb_x[1:0] == 2'd2) ? {8'd0, res_b_px_out, tb_cur_buf[15:0]} :
                           (tb_x[1:0] == 2'd1) ? {16'd0, res_b_px_out, tb_cur_buf[7:0]} :
                                                 {24'd0, res_b_px_out};
  wire       b_wr_last   = b_wr_v && tb_last_col;

  wire        sp_use_a   = a_wr_v;
  wire        sp_use_bp  = !a_wr_v && bp_v;
  wire        sp_use_b   = !a_wr_v && !bp_v && b_wr_v;
  wire        sp_wr_en   = sp_use_a || sp_use_bp || sp_use_b;
  wire [3:0]  sp_wr_slot = sp_use_a ? a_wr_slot : (sp_use_bp ? bp_rd_slot : b_wr_slot);
  wire [3:0]  sp_wr_w    = sp_use_a ? a_wr_w    : (sp_use_bp ? bp_rd_w    : b_wr_w);
  wire [31:0] sp_wr_data = sp_use_a ? a_wr_data : (sp_use_bp ? bp_rd_data : b_wr_data);
  wire [7:0]  sp_wr_idx  = {sp_wr_slot, sp_wr_w};

  // Normal-mode u_psum_bank Port 0 write
  wire norm_wr_en = (state == ST_RUN) && !split_mode && sa_valid_out && (q_cnt != 3'd0)
                    && (!multi_blk || !cur_last_p || out_s);
  wire [1:0] wr_slot_sel = multi_blk ? {cur_pair, out_s} : (out_s ? wr_slot_p1 : wr_slot);

  assign psum_wr_en   = split_mode ? sp_wr_en   : norm_wr_en;
  assign psum_wr_idx  = split_mode ? sp_wr_idx  : {wr_slot_sel, out_x};
  assign psum_wr_data = split_mode ? sp_wr_data : {8'd0, sa_psum_out};

  // --------------------------------------------------------------------------
  // Dedicated u_psum_bank Port 1 drain requests (2-cycle SRAM read latency)
  // --------------------------------------------------------------------------
  wire       dr_row_last_req = dr_act && (dr_x == cfg_dr_last_x_q);
  wire       dr_is_final_row = split_mode ? (sp_rows_done == cfg_o_m1_q)
                                          : (dr_last_seen && (dr_rows_pend == 3'd1));
  wire       dr_req_last     = dr_row_last_req && dr_is_final_row;
  wire       dr_px1_ok       = ({1'b0, dr_x[4:0], 1'b1} < {1'b0, cfg_o_q});

  assign drain_rd_en  = split_mode ? (dr_act && !dr_x[0]) : dr_act;
  assign drain_rd_idx = split_mode ? {dr_slot, dr_x[4:1]} : {dr_slot[1:0], dr_x};

  // Normal-mode rescaler feed
  wire live_res_vld  = (state == ST_RUN) && multi_blk && sa_valid_out && (q_cnt != 3'd0)
                       && cur_last_p && !out_s;
  wire live_res_last = live_res_vld && cur_last_rp && !cur_has1 && (out_x == cfg_o_m1_q);

  assign res_valid_in = (!split_mode) && (live_res_vld || dr_v2);
  assign res_acc_in   = dr_v2 ? psum_dout[23:0] : sa_psum_out;
  assign res_last_in  = (!split_mode) && (live_res_last || dr_l2);

  // Split-mode output_packer direct 2-px/cycle feed
  wire [15:0] sp_half_word = dr_h2 ? dr_hi_hold : psum_dout[15:0];
  assign sp_px0_valid = split_mode && dr_v2;
  assign sp_px0_data  = sp_half_word[7:0];
  assign sp_px1_valid = split_mode && dr_v2 && dr_p2;
  assign sp_px1_data  = sp_half_word[15:8];
  assign sp_px_last   = split_mode && dr_l2;

  // Normal-mode pending drain rows update
  wire [2:0] dr_add       = (sa_pass_last_px && cur_last_p)
                            ? (multi_blk ? (cur_has1 ? 3'd1 : 3'd0)
                                         : (cur_has1 ? 3'd2 : 3'd1))
                            : 3'd0;
  wire [2:0] dr_sub       = (!split_mode && dr_row_last_req) ? 3'd1 : 3'd0;
  wire [2:0] dr_pend_next = dr_rows_pend + dr_add - dr_sub;

  function [3:0] add_mod12;
    input [3:0] a;
    input [3:0] b;
    reg   [4:0] s;
    begin
      s = {1'b0, a} + {1'b0, b};
      add_mod12 = (s >= 5'd12) ? (s - 5'd12) : s[3:0];
    end
  endfunction

  reg [11:0] slot_ready_nxt;
  always @(*) begin
    slot_ready_nxt = slot_ready;
    if (sp_use_a && a_wr_last)          slot_ready_nxt[a_wr_slot]  = 1'b1;
    if (sp_use_bp && bp_rd_last)        slot_ready_nxt[bp_rd_slot] = 1'b1;
    if (sp_use_b && b_wr_last)          slot_ready_nxt[b_wr_slot]  = 1'b1;
    if (split_mode && dr_row_last_req)  slot_ready_nxt[dr_slot]    = 1'b0;
  end

  integer i;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state               <= ST_RESET;
      done_seen           <= 1'b0;
      job_queued          <= 1'b0;
      in_bank_sel         <= 1'b0;
      cmp_bank_sel        <= 1'b0;
      next_n_q            <= 7'd16;
      next_k_q            <= 5'd3;
      next_m_q            <= 8'd1;
      next_s_q            <= 5'd0;
      next_o_q            <= 6'd14;
      next_split_q        <= 1'b1;
      next_multi_q        <= 1'b0;
      next_o_m1_q         <= 6'd13;
      next_dr_last_x_q    <= 6'd6;
      next_k_m1_q         <= 7'd2;
      oldest_row_needed_q <= 7'd0;
      r0_safe_wcol_q      <= 5'd0;
      job_clear           <= 1'b0;
      cfg_n_q             <= 7'd16;
      cfg_k_q             <= 5'd3;
      cfg_m_q             <= 8'd1;
      cfg_s_q             <= 5'd0;
      cfg_o_q             <= 6'd14;
      cfg_o_ser_q         <= 6'd14;
      cfg_split_q         <= 1'b1;
      cfg_multi_q         <= 1'b0;
      cfg_o_m1_q          <= 6'd13;
      cfg_dr_last_x_q     <= 6'd6;
      cfg_k_m1_q          <= 7'd2;
      row0                <= 6'd0;
      rb                  <= 1'b0;
      cb                  <= 1'b0;
      all_launched        <= 1'b0;
      w_ready             <= 1'b0;
      w_need_swap         <= 1'b0;
      w_started           <= 1'b0;
      w_consumed          <= 1'b0;
      cyc_since_launch    <= 9'd0;
      launched_any        <= 1'b0;
      q_wr                <= 2'd0;
      q_rd                <= 2'd0;
      q_cnt               <= 3'd0;
      out_s               <= 1'b0;
      out_x               <= 6'd0;
      wr_slot             <= 2'd0;
      dr_act              <= 1'b0;
      dr_slot             <= 4'd0;
      dr_x                <= 6'd0;
      dr_rows_pend        <= 3'd0;
      dr_last_seen        <= 1'b0;
      dr_v1               <= 1'b0;
      dr_v2               <= 1'b0;
      dr_p1               <= 1'b0;
      dr_p2               <= 1'b0;
      dr_h1               <= 1'b0;
      dr_h2               <= 1'b0;
      dr_l1               <= 1'b0;
      dr_l2               <= 1'b0;
      qt_rd               <= 2'd0;
      ta_s                <= 1'b0;
      ta_x                <= 6'd0;
      ta_slot0            <= 4'd0;
      tb_s                <= 1'b0;
      tb_x                <= 6'd0;
      tb_slot0            <= 4'd2;
      bp_cnt              <= 3'd0;
      bp_rd               <= 2'd0;
      bp_wr               <= 2'd0;
      slot_ready          <= 12'd0;
      slots_used          <= 4'd0;
      sp_rows_done        <= 6'd0;
      for (i = 0; i < 4; i = i + 1) begin
        q_row0[i]    <= 6'd0;
        q_rb[i]      <= 1'b0;
        q_has1[i]    <= 1'b0;
        q_pair[i]    <= 1'b0;
        q_last_p[i]  <= 1'b0;
        q_last_rp[i] <= 1'b0;
      end
    end else begin
      job_clear <= job_start;

      // Ping-pong bank selector updates (invariant: in_bank_sel ^ cmp_bank_sel == job_queued)
      if (in_job_start) in_bank_sel <= ~in_bank_sel;
      if (job_start || (cur_job_finishing && (job_queued || early_accept))) cmp_bank_sel <= ~cmp_bank_sel;

      // Registered flow-control signals to input_aligner (cleared immediately on new job/queue)
      if (in_job_start || job_queued || (state != ST_RUN) || cur_job_finishing) begin
        oldest_row_needed_q <= 7'd0;
        r0_safe_wcol_q      <= 5'd0;
      end else begin
        oldest_row_needed_q <= oldest_row_needed_c;
        r0_safe_wcol_q      <= r0_safe_wcol_c;
      end

      case (state)
        ST_RESET: begin
          state <= ST_IDLE;
        end

        ST_IDLE: begin
          if (start) begin
            done_seen        <= 1'b0;
            cfg_n_q          <= cfg_image_size;
            cfg_k_q          <= cfg_kernel_size;
            cfg_m_q          <= cfg_scale;
            cfg_s_q          <= cfg_shift;
            cfg_o_q          <= init_o_full[5:0];
            cfg_o_ser_q      <= init_o_full[5:0];
            cfg_split_q      <= init_split;
            cfg_multi_q      <= init_multi;
            cfg_o_m1_q       <= init_o_full[5:0] - 6'd1;
            cfg_dr_last_x_q  <= (init_split ? init_half_o : init_o_full[5:0]) - 6'd1;
            cfg_k_m1_q       <= {2'b00, cfg_kernel_size} - 7'd1;
            row0             <= 6'd0;
            rb               <= 1'b0;
            cb               <= 1'b0;
            all_launched     <= 1'b0;
            w_ready          <= 1'b0;
            w_need_swap      <= 1'b0;
            w_started        <= 1'b0;
            w_consumed       <= 1'b0;
            cyc_since_launch <= 9'd0;
            launched_any     <= 1'b0;
            q_wr             <= 2'd0;
            q_rd             <= 2'd0;
            q_cnt            <= 3'd0;
            out_s            <= 1'b0;
            out_x            <= 6'd0;
            wr_slot          <= 2'd0;
            dr_act           <= 1'b0;
            dr_slot          <= init_multi ? 4'd1 : 4'd0;
            dr_x             <= 6'd0;
            dr_rows_pend     <= 3'd0;
            dr_last_seen     <= 1'b0;
            dr_v1            <= 1'b0;
            dr_v2            <= 1'b0;
            dr_p1            <= 1'b0;
            dr_p2            <= 1'b0;
            dr_h1            <= 1'b0;
            dr_h2            <= 1'b0;
            dr_l1            <= 1'b0;
            dr_l2            <= 1'b0;
            qt_rd            <= 2'd0;
            ta_s             <= 1'b0;
            ta_x             <= 6'd0;
            ta_slot0         <= 4'd0;
            tb_s             <= 1'b0;
            tb_x             <= 6'd0;
            tb_slot0         <= 4'd2;
            bp_cnt           <= 3'd0;
            bp_rd            <= 2'd0;
            bp_wr            <= 2'd0;
            slot_ready       <= 12'd0;
            slots_used       <= 4'd0;
            sp_rows_done     <= 6'd0;
            state            <= ST_WAIT_KER;
          end
        end

        ST_WAIT_KER: begin
          if (en && ker_done && !job_clear) begin
            state <= ST_RUN;
          end
        end

        ST_RUN: begin
          if (done_in) done_seen <= 1'b1;
          if (!cur_job_finishing && early_accept) begin
            job_queued       <= 1'b1;
            next_n_q         <= cfg_image_size;
            next_k_q         <= cfg_kernel_size;
            next_m_q         <= cfg_scale;
            next_s_q         <= cfg_shift;
            next_o_q         <= init_o_full[5:0];
            next_split_q     <= init_split;
            next_multi_q     <= init_multi;
            next_o_m1_q      <= init_o_full[5:0] - 6'd1;
            next_dr_last_x_q <= (init_split ? init_half_o : init_o_full[5:0]) - 6'd1;
            next_k_m1_q      <= {2'b00, cfg_kernel_size} - 7'd1;
          end
          if (cur_job_finishing) begin
            if (job_queued || early_accept) begin
              done_seen        <= 1'b0;
              job_queued       <= 1'b0;
              job_clear        <= 1'b1;
              cfg_n_q          <= job_queued ? next_n_q         : cfg_image_size;
              cfg_k_q          <= job_queued ? next_k_q         : cfg_kernel_size;
              cfg_m_q          <= job_queued ? next_m_q         : cfg_scale;
              cfg_s_q          <= job_queued ? next_s_q         : cfg_shift;
              cfg_o_q          <= job_queued ? next_o_q         : init_o_full[5:0];
              cfg_o_ser_q      <= job_queued ? next_o_q         : init_o_full[5:0];
              cfg_split_q      <= job_queued ? next_split_q     : init_split;
              cfg_multi_q      <= job_queued ? next_multi_q     : init_multi;
              cfg_o_m1_q       <= job_queued ? next_o_m1_q      : (init_o_full[5:0] - 6'd1);
              cfg_dr_last_x_q  <= job_queued ? next_dr_last_x_q : ((init_split ? init_half_o : init_o_full[5:0]) - 6'd1);
              cfg_k_m1_q       <= job_queued ? next_k_m1_q      : ({2'b00, cfg_kernel_size} - 7'd1);
              row0             <= 6'd0;
              rb               <= 1'b0;
              cb               <= 1'b0;
              all_launched     <= 1'b0;
              w_ready          <= 1'b0;
              w_need_swap      <= 1'b0;
              w_started        <= 1'b0;
              w_consumed       <= 1'b0;
              cyc_since_launch <= 9'd0;
              launched_any     <= 1'b0;
              q_wr             <= 2'd0;
              q_rd             <= 2'd0;
              q_cnt            <= 3'd0;
              out_s            <= 1'b0;
              out_x            <= 6'd0;
              wr_slot          <= 2'd0;
              dr_act           <= 1'b0;
              dr_slot          <= (job_queued ? next_multi_q : init_multi) ? 4'd1 : 4'd0;
              dr_x             <= 6'd0;
              dr_rows_pend     <= 3'd0;
              dr_last_seen     <= 1'b0;
              dr_v1            <= 1'b0;
              dr_v2            <= 1'b0;
              dr_p1            <= 1'b0;
              dr_p2            <= 1'b0;
              dr_h1            <= 1'b0;
              dr_h2            <= 1'b0;
              dr_l1            <= 1'b0;
              dr_l2            <= 1'b0;
              qt_rd            <= 2'd0;
              ta_s             <= 1'b0;
              ta_x             <= 6'd0;
              ta_slot0         <= 4'd0;
              tb_s             <= 1'b0;
              tb_x             <= 6'd0;
              tb_slot0         <= 4'd2;
              bp_cnt           <= 3'd0;
              bp_rd            <= 2'd0;
              bp_wr            <= 2'd0;
              slot_ready       <= 12'd0;
              slots_used       <= 4'd0;
              sp_rows_done     <= 6'd0;
              // Skip ST_WAIT_KER if queued job's kernel is already loaded
              state            <= (job_queued && ker_done) ? ST_RUN : ST_WAIT_KER;
            end else begin
              state <= ST_IDLE;
            end
          end else if (en) begin
            // 1. Track weight load progress
            if (wload_start) begin
              w_started  <= 1'b1;
              w_consumed <= 1'b0;
            end
            if (wload_done) begin
              if (!w_consumed && !(pass_start && !w_ready)) begin
                w_ready     <= 1'b1;
                w_need_swap <= 1'b1;
              end
              w_started  <= 1'b0;
              w_consumed <= 1'b0;
            end

            // 2. Track spacing counter
            if (pass_start) begin
              launched_any     <= 1'b1;
              cyc_since_launch <= 9'd0;
            end else if (launched_any && (cyc_since_launch < 9'd511)) begin
              cyc_since_launch <= cyc_since_launch + 9'd1;
            end

            // 3. Advance launch cursor & push to out_q on pass_start
            if (pass_start) begin
              q_row0[q_wr]    <= row0;
              q_rb[q_wr]      <= rb;
              q_has1[q_wr]    <= has_row1;
              q_pair[q_wr]    <= cmd_pair;
              q_last_p[q_wr]  <= is_last_p;
              q_last_rp[q_wr] <= is_last_rp;
              q_wr            <= q_wr + 2'd1;

              w_need_swap <= 1'b0;
              if (!w_ready) begin
                if (!wload_done) w_consumed <= 1'b1;
                if (!multi_blk)  w_ready    <= 1'b1;
              end else if (multi_blk) begin
                w_ready <= 1'b0;
              end

              if (is_last_p) begin
                if (is_last_rp) begin
                  all_launched <= 1'b1;
                end else begin
                  row0 <= row0 + row_step[5:0];
                  rb   <= 1'b0;
                  cb   <= 1'b0;
                end
              end else begin
                if (!cb) begin
                  cb <= 1'b1;
                end else begin
                  cb <= 1'b0;
                  rb <= 1'b1;
                end
              end
            end

            // 4A. Normal-mode (!split_mode) sa_valid_out tracking
            if (!split_mode && sa_valid_out && (q_cnt != 3'd0)) begin
              if (sa_pass_last_px) begin
                out_s <= 1'b0;
                out_x <= 6'd0;
                q_rd  <= q_rd + 2'd1;
                if (!multi_blk) begin
                  wr_slot <= cur_has1 ? wr_slot_p2 : wr_slot_p1;
                end
                if (cur_last_p && cur_last_rp && (multi_blk ? cur_has1 : 1'b1)) begin
                  dr_last_seen <= 1'b1;
                end
              end else if (cur_has1) begin
                if (out_s) begin
                  out_s <= 1'b0;
                  out_x <= out_x + 6'd1;
                end else begin
                  out_s <= 1'b1;
                end
              end else begin
                out_x <= out_x + 6'd1;
              end
            end

            // 4B. Split-mode (K <= 4) top & bottom rescaler 4-byte packing
            if (split_mode) begin
              if (res_a_valid_out) begin
                if (ta_pass_end) begin
                  ta_s     <= 1'b0;
                  ta_x     <= 6'd0;
                  qt_rd    <= qt_rd + 2'd1;
                  ta_slot0 <= add_mod12(ta_slot0, 4'd4);
                end else if (ta_has1) begin
                  if (ta_s) begin
                    ta_s <= 1'b0;
                    ta_x <= ta_x + 6'd1;
                  end else begin
                    ta_s <= 1'b1;
                  end
                end else begin
                  ta_x <= ta_x + 6'd1;
                end
              end

              if (res_b_valid_out && (q_cnt != 3'd0)) begin
                if (tb_pass_end) begin
                  tb_s     <= 1'b0;
                  tb_x     <= 6'd0;
                  q_rd     <= q_rd + 2'd1;
                  tb_slot0 <= add_mod12(tb_slot0, 4'd4);
                end else if (tb_has1) begin
                  if (tb_s) begin
                    tb_s <= 1'b0;
                    tb_x <= tb_x + 6'd1;
                  end else begin
                    tb_s <= 1'b1;
                  end
                end else begin
                  tb_x <= tb_x + 6'd1;
                end
              end

              if (b_wr_v && !sp_use_b) begin
                bp_slot[bp_wr] <= b_wr_slot;
                bp_w[bp_wr]    <= b_wr_w;
                bp_data[bp_wr] <= b_wr_data;
                bp_last[bp_wr] <= b_wr_last;
                bp_wr          <= bp_wr + 2'd1;
              end
              if (sp_use_bp) begin
                bp_rd <= bp_rd + 2'd1;
              end
              case ({(b_wr_v && !sp_use_b), sp_use_bp})
                2'b10:   bp_cnt <= bp_cnt + 3'd1;
                2'b01:   bp_cnt <= bp_cnt - 3'd1;
                default: bp_cnt <= bp_cnt;
              endcase

              slot_ready <= slot_ready_nxt;
              slots_used <= slots_used
                            + (pass_start ? {1'b0, sp_pass_rows} : 4'd0)
                            - (dr_row_last_req ? 4'd1 : 4'd0);
            end

            case ({pass_start, (split_mode ? tb_pass_end : sa_pass_last_px)})
              2'b10:   q_cnt <= q_cnt + 3'd1;
              2'b01:   q_cnt <= q_cnt - 3'd1;
              default: q_cnt <= q_cnt;
            endcase

            // 5. Unified bubble-free u_psum_bank Port 1 drain engine (independent of wload!)
            dr_v1 <= dr_act;
            dr_v2 <= dr_v1;
            dr_p1 <= dr_act && dr_px1_ok;
            dr_p2 <= dr_p1;
            dr_h1 <= dr_act && dr_x[0];
            dr_h2 <= dr_h1;
            dr_l1 <= dr_req_last;
            dr_l2 <= dr_l1;
            if (split_mode) begin
              if (dr_act) begin
                if (dr_row_last_req) begin
                  dr_x         <= 6'd0;
                  dr_slot      <= dr_slot_p1_12;
                  sp_rows_done <= sp_rows_done + 6'd1;
                  dr_act       <= slot_ready_nxt[dr_slot_p1_12];
                end else begin
                  dr_x <= dr_x + 6'd1;
                end
              end else if (slot_ready_nxt[dr_slot]) begin
                dr_act <= 1'b1;
                dr_x   <= 6'd0;
              end
            end else begin
              dr_rows_pend <= dr_pend_next;
              if (dr_act) begin
                if (dr_row_last_req) begin
                  dr_x <= 6'd0;
                  if ((dr_pend_next != 3'd0) && !psum_rd_busy) begin
                    dr_act  <= 1'b1;
                    dr_slot <= multi_blk ? {2'b00, ~dr_slot[1], 1'b1} : dr_slot_p1_3;
                  end else begin
                    dr_act  <= 1'b0;
                    dr_slot <= multi_blk ? {2'b00, ~dr_slot[1], 1'b1} : dr_slot_p1_3;
                  end
                end else begin
                  dr_x <= dr_x + 6'd1;
                end
              end else if ((dr_pend_next != 3'd0) && !psum_rd_busy) begin
                dr_act <= 1'b1;
                dr_x   <= 6'd0;
              end
            end

            // 6. Transition to ST_WAIT_DONE when compute/drain finishes before done_in
            if (all_launched && (q_cnt == 3'd0) && !dr_act && !dr_v1 && !dr_v2 && !any_row_active
                && (split_mode ? (sp_rows_done == cfg_o_q && !bp_v) : (dr_rows_pend == 3'd0))
                && !(done_seen || done_in)) begin
              state <= ST_WAIT_DONE;
            end
          end
        end

        ST_WAIT_DONE: begin
          if (!cur_job_finishing && early_accept) begin
            job_queued       <= 1'b1;
            next_n_q         <= cfg_image_size;
            next_k_q         <= cfg_kernel_size;
            next_m_q         <= cfg_scale;
            next_s_q         <= cfg_shift;
            next_o_q         <= init_o_full[5:0];
            next_split_q     <= init_split;
            next_multi_q     <= init_multi;
            next_o_m1_q      <= init_o_full[5:0] - 6'd1;
            next_dr_last_x_q <= (init_split ? init_half_o : init_o_full[5:0]) - 6'd1;
            next_k_m1_q      <= {2'b00, cfg_kernel_size} - 7'd1;
          end
          if (cur_job_finishing) begin
            if (job_queued || early_accept) begin
              done_seen        <= 1'b0;
              job_queued       <= 1'b0;
              job_clear        <= 1'b1;
              cfg_n_q          <= job_queued ? next_n_q         : cfg_image_size;
              cfg_k_q          <= job_queued ? next_k_q         : cfg_kernel_size;
              cfg_m_q          <= job_queued ? next_m_q         : cfg_scale;
              cfg_s_q          <= job_queued ? next_s_q         : cfg_shift;
              cfg_o_q          <= job_queued ? next_o_q         : init_o_full[5:0];
              cfg_o_ser_q      <= job_queued ? next_o_q         : init_o_full[5:0];
              cfg_split_q      <= job_queued ? next_split_q     : init_split;
              cfg_multi_q      <= job_queued ? next_multi_q     : init_multi;
              cfg_o_m1_q       <= job_queued ? next_o_m1_q      : (init_o_full[5:0] - 6'd1);
              cfg_dr_last_x_q  <= job_queued ? next_dr_last_x_q : ((init_split ? init_half_o : init_o_full[5:0]) - 6'd1);
              cfg_k_m1_q       <= job_queued ? next_k_m1_q      : ({2'b00, cfg_kernel_size} - 7'd1);
              row0             <= 6'd0;
              rb               <= 1'b0;
              cb               <= 1'b0;
              all_launched     <= 1'b0;
              w_ready          <= 1'b0;
              w_need_swap      <= 1'b0;
              w_started        <= 1'b0;
              w_consumed       <= 1'b0;
              cyc_since_launch <= 9'd0;
              launched_any     <= 1'b0;
              q_wr             <= 2'd0;
              q_rd             <= 2'd0;
              q_cnt            <= 3'd0;
              out_s            <= 1'b0;
              out_x            <= 6'd0;
              wr_slot          <= 2'd0;
              dr_act           <= 1'b0;
              dr_slot          <= (job_queued ? next_multi_q : init_multi) ? 4'd1 : 4'd0;
              dr_x             <= 6'd0;
              dr_rows_pend     <= 3'd0;
              dr_last_seen     <= 1'b0;
              dr_v1            <= 1'b0;
              dr_v2            <= 1'b0;
              dr_p1            <= 1'b0;
              dr_p2            <= 1'b0;
              dr_h1            <= 1'b0;
              dr_h2            <= 1'b0;
              dr_l1            <= 1'b0;
              dr_l2            <= 1'b0;
              qt_rd            <= 2'd0;
              ta_s             <= 1'b0;
              ta_x             <= 6'd0;
              ta_slot0         <= 4'd0;
              tb_s             <= 1'b0;
              tb_x             <= 6'd0;
              tb_slot0         <= 4'd2;
              bp_cnt           <= 3'd0;
              bp_rd            <= 2'd0;
              bp_wr            <= 2'd0;
              slot_ready       <= 12'd0;
              slots_used       <= 4'd0;
              sp_rows_done     <= 6'd0;
              state            <= (job_queued && ker_done) ? ST_RUN : ST_WAIT_KER;
            end else begin
              state <= ST_IDLE;
            end
          end
        end

        default: state <= ST_IDLE;
      endcase
    end
  end

  // Pure datapath split-mode byte packing & drain hold registers (no async reset; 2x48-FF ICGs)
  always @(posedge clk) begin
    if (en && (state == ST_RUN) && split_mode && res_a_valid_out) begin
      if (!ta_s) begin
        ta_buf0 <= (ta_x[1:0] == 2'd0) ? {ta_buf0[23:8], res_a_px_out} :
                   (ta_x[1:0] == 2'd1) ? {ta_buf0[23:16], res_a_px_out, ta_buf0[7:0]} :
                   (ta_x[1:0] == 2'd2) ? {res_a_px_out, ta_buf0[15:0]} : ta_buf0;
      end else begin
        ta_buf1 <= (ta_x[1:0] == 2'd0) ? {ta_buf1[23:8], res_a_px_out} :
                   (ta_x[1:0] == 2'd1) ? {ta_buf1[23:16], res_a_px_out, ta_buf1[7:0]} :
                   (ta_x[1:0] == 2'd2) ? {res_a_px_out, ta_buf1[15:0]} : ta_buf1;
      end
    end
    if (en && (state == ST_RUN) && split_mode && res_b_valid_out && (q_cnt != 3'd0)) begin
      if (!tb_s) begin
        tb_buf0 <= (tb_x[1:0] == 2'd0) ? {tb_buf0[23:8], res_b_px_out} :
                   (tb_x[1:0] == 2'd1) ? {tb_buf0[23:16], res_b_px_out, tb_buf0[7:0]} :
                   (tb_x[1:0] == 2'd2) ? {res_b_px_out, tb_buf0[15:0]} : tb_buf0;
      end else begin
        tb_buf1 <= (tb_x[1:0] == 2'd0) ? {tb_buf1[23:8], res_b_px_out} :
                   (tb_x[1:0] == 2'd1) ? {tb_buf1[23:16], res_b_px_out, tb_buf1[7:0]} :
                   (tb_x[1:0] == 2'd2) ? {res_b_px_out, tb_buf1[15:0]} : tb_buf1;
      end
    end
    if (en && (state == ST_RUN) && split_mode && dr_v2 && !dr_h2) begin
      dr_hi_hold <= psum_dout[31:16];
    end
  end

endmodule
