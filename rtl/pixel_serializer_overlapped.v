// pixel_serializer_overlapped.v - 4-SRAM Ping-Pong Bonus Variant on top of absoluterun (CMPG307)
// pixel_serializer.v - Wave-Pipelined 8-Row Contra-Flow Serializer (CMPG307 WS)
//
// Supports 0-flush wave-pipelined pass handoffs by maintaining per-row pass
// descriptors (row0, has_row1, rb, cb, active, wcnt) that shift every 8 cycles
// from row 0 down to row 7. Also runs the 19-cycle shadow-weight loader
// independently on Bank 1 Port 1 (overlappable with Pass 0 when p_in == 0).
//
// Verilog-2005 compliant.

`timescale 1ns/1ps

module pixel_serializer (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        en,
  input  wire        job_clear,

  input  wire [6:0]  cfg_n,
  input  wire [4:0]  cfg_k,
  input  wire [5:0]  cfg_o,

  // Independent shadow-weight load trigger (Bank 1 Port 1)
  input  wire        wload_start,
  input  wire        wload_rb,
  input  wire        wload_cb,
  output wire        wload_done,
  output wire        wload_busy,
  output wire        wload_early_ok,
  input  wire [6:0]  rows_written,
  input  wire        img_wr_en,
  output wire        row_wait_stall,

  // Wave-pipelined pass launch trigger (enters row 0 immediately at g_ph==7 or idle)
  input  wire        pass_start,
  input  wire [5:0]  cmd_row0,
  input  wire        cmd_has_row1,
  input  wire        cmd_rb,
  input  wire        cmd_cb,
  input  wire        cmd_pair,
  input  wire        cmd_first_pass,
  input  wire        cmd_swap_w,

  output wire        pass_slot_ok,     // High on exact cycles pass_start may assert
  output wire        row0_idle,        // High when row-0 prefetch has finished
  output wire        psum_rd_busy,     // High while Bank 1 Port 1 is reading psum
  output wire        any_row_active,   // High while any row 0..7 is streaming
  output wire        img_p0_busy,      // High when Bank 0 Port 0 is needed for pixel read
  output wire [5:0]  r0_row0_out,
  output wire [4:0]  r0_cb1_safe_wcol,

  // Bank 0 image read ports (2-cycle latency)
  output wire        img_rd0_en,
  output wire [7:0]  img_rd0_addr,
  input  wire [31:0] img_dout0,

  output wire        img_rd1_en,
  output wire [7:0]  img_rd1_addr,
  input  wire [31:0] img_dout1,

  // Dedicated Kernel SRAM Port 1 read (wload)
  output wire        ker_rd_en,
  output wire [5:0]  ker_rd_addr,
  input  wire [31:0] ker_dout,

  // Dedicated Psum SRAM Port 1 read (non-first multi_blk pass)
  output wire        psum_rd_en,
  output wire [7:0]  psum_rd_idx,
  input  wire [31:0] psum_dout,

  // To systolic_array
  output reg         w_shift_en,
  output reg  [63:0] w_load_bus,
  output reg  [63:0] px_edge_bus,
  output reg         sa_valid_in,
  output reg         sa_swap_in,
  output reg  [23:0] sa_psum_in,
  output wire [7:0]  sa_row_clk_en
);

  // --------------------------------------------------------------------------
  // 1. Independent Weight Shadow Loader (19 cycles, Bank 1 Port 1)
  // --------------------------------------------------------------------------
  reg        wl_active;
  reg [4:0]  wl_cyc;
  reg        wl_rb;
  reg        wl_cb;
  reg [31:0] wl_lo_word;

  wire [2:0] wl_k_req    = wl_cyc[3:1];
  // Job-static pre-decoded constants latched on job_clear (0 added latency).
  // Eliminates cfg_k/cfg_o cross-module fanout, ICG skew penalty, and per-cycle add/sub chains.
  reg        ps_split_q;
  reg [4:0]  ps_cfg_k_q;
  reg [5:0]  ps_cfg_o_q;
  reg [6:0]  ps_cfg_n_q;
  reg [4:0]  ps_img_wcols_q;
  reg [4:0]  ps_win_need_q;
  reg [8:0]  ps_l_last_cyc_q;
  reg [8:0]  ps_pl_done_cyc_q;
  reg [8:0]  ps_psum_end_cyc_q;

  wire [3:0] k_eff_init      = (cfg_k > 5'd8) ? 4'd8 : cfg_k[3:0];
  wire [6:0] img_wcols_sum   = cfg_n + 7'd3;
  wire [4:0] img_wcols_init  = img_wcols_sum[6:2];
  wire [6:0] win_sum_init    = {1'b0, cfg_o} + {3'b000, k_eff_init} + 7'd2;
  wire [4:0] win_need_init   = win_sum_init[6:2];
  wire [8:0] two_o_init      = {2'b00, cfg_o, 1'b0};

  wire       split_mode      = ps_split_q;
  wire [2:0] wl_r_req    = 3'd7 - wl_k_req;
  wire [4:0] wl_kr_req   = split_mode ? {3'b000, wl_r_req[1:0]} : {1'b0, wl_rb, wl_r_req};
  wire       wl_hi_req   = wl_cyc[0];
  wire       wl_req_vld  = wl_active && (wl_cyc < 5'd16);

  assign ker_rd_en   = wl_req_vld;
  assign ker_rd_addr = {wl_kr_req[3:0], wl_cb, wl_hi_req};
  assign wload_done     = wl_active && (wl_cyc == 5'd18);
  assign wload_busy     = wl_active;
  // Safe to launch pass_start once wl_active (with +1 cycle registered px_edge_bus,
  // ker_rd_en finishes at T_w+16 vs psum_rd_en at T_w+18, and w_shift_en at T_w+19 vs
  // PE(0,0) swap_in at T_w+20 -> 0 collisions for all O >= 1).
  assign wload_early_ok = wl_active;

  wire       wl_ret_vld  = wl_active && (wl_cyc >= 5'd2) && (wl_cyc < 5'd18);
  wire [4:0] wl_ret_cyc  = wl_cyc - 5'd2;
  wire [2:0] wl_r_ret    = 3'd7 - wl_ret_cyc[3:1];
  wire [4:0] wl_kr_ret   = split_mode ? {3'b000, wl_r_ret[1:0]} : {1'b0, wl_rb, wl_r_ret};
  wire       wl_ret_hi   = wl_ret_cyc[0];
  wire       wl_kr_ok    = (wl_kr_ret < ps_cfg_k_q);
  wire [4:0] wl_kc_base  = {1'b0, wl_cb, 3'b000};

  wire [31:0] wl_word_masked = wl_kr_ok ? ker_dout : 32'd0;

  wire [7:0] wb0 = (wl_kc_base + 5'd0 < ps_cfg_k_q) ? wl_lo_word[7:0]       : 8'd0;
  wire [7:0] wb1 = (wl_kc_base + 5'd1 < ps_cfg_k_q) ? wl_lo_word[15:8]      : 8'd0;
  wire [7:0] wb2 = (wl_kc_base + 5'd2 < ps_cfg_k_q) ? wl_lo_word[23:16]     : 8'd0;
  wire [7:0] wb3 = (wl_kc_base + 5'd3 < ps_cfg_k_q) ? wl_lo_word[31:24]     : 8'd0;
  wire [7:0] wb4 = (wl_kc_base + 5'd4 < ps_cfg_k_q) ? wl_word_masked[7:0]   : 8'd0;
  wire [7:0] wb5 = (wl_kc_base + 5'd5 < ps_cfg_k_q) ? wl_word_masked[15:8]  : 8'd0;
  wire [7:0] wb6 = (wl_kc_base + 5'd6 < ps_cfg_k_q) ? wl_word_masked[23:16] : 8'd0;
  wire [7:0] wb7 = (wl_kc_base + 5'd7 < ps_cfg_k_q) ? wl_word_masked[31:24] : 8'd0;

  wire [63:0] wl_row_even = {wb7, wb6, wb5, wb4, wb3, wb2, wb1, wb0};
  wire [63:0] wl_row_odd  = {wb0, wb1, wb2, wb3, wb4, wb5, wb6, wb7};

  // --------------------------------------------------------------------------
  // 2. Global 8-Cycle Window Phase + Per-Row Wave-Pipelined State (rows 0..7)
  // --------------------------------------------------------------------------
  reg [2:0]  g_ph;
  reg        g_running;
  reg        g_drain_tail;
  (* keep = "true" *) reg [2:0] b_ph_lo_q;   // Pre-registered (g_ph + 3'd6) for rows 0..3
  (* keep = "true" *) reg [2:0] b_ph_hi_q;   // Pre-registered (g_ph + 3'd6) for rows 4..7
  (* keep = "true" *) reg       latch_win_q; // Pre-registered (g_running && (g_ph == 3'd1))

  reg        r_act   [0:7];
  reg [5:0]  r_row0  [0:7];
  reg        r_has1  [0:7];
  reg        r_rb    [0:7];
  reg        r_cb    [0:7];
  reg [4:0]  r_wcnt  [0:7];

  // Row-0 launch counter
  reg        l_act;
  reg [8:0]  l_cyc;

  // PE(0,0) psum/valid/swap launch counter + 1-entry pending queue for 0-gap pass overlap
  reg        pl_act;
  reg [8:0]  pl_cyc;
  reg        pl_has1;
  reg        pl_first;
  reg        pl_swap;
  reg        pl_pair;

  reg        pl_pend;
  reg [8:0]  pl_pend_cyc;
  reg        pl_pend_has1;
  reg        pl_pend_first;
  reg        pl_pend_swap;
  reg        pl_pend_pair;

  wire [4:0] win_need   = ps_win_need_q;
  wire [8:0] l_last_cyc = ps_l_last_cyc_q;

  wire       pl_done_now = pl_act && (pl_cyc == ps_pl_done_cyc_q);

  // Ready to accept pass_start on this cycle:
  //   - Row 0 window launch finished (or finishing right now on g_ph==7)
  //   - pl_act idle (or finishing right now)
  //   - Aligned to g_ph == 7 (or g_running == 0)
  assign pass_slot_ok   = (!l_act || (l_cyc == l_last_cyc))
                          && !pl_pend
                          && (!g_running || (g_ph == 3'd7));

  assign row0_idle      = !l_act;
  assign psum_rd_busy   = pl_act && !pl_first && (pl_cyc < (ps_psum_end_cyc_q - 9'd1));
  assign any_row_active = l_act || pl_act || pl_pend
                          || r_act[0] || r_act[1] || r_act[2] || r_act[3]
                          || r_act[4] || r_act[5] || r_act[6] || r_act[7];

  // Word-level row0 release during multi_blk rb=0, cb=1 (r_act implies g_running)
  assign r0_row0_out          = r_row0[0];
  wire   r0_in_cb1            = r_act[0] && !r_rb[0] && r_cb[0];
  wire   r0_cb1_done_last     = r0_in_cb1 && ((r_wcnt[0] + 5'd1) >= win_need) && (g_ph >= 3'd1);
  assign r0_cb1_safe_wcol     = r0_cb1_done_last ? 5'd16
                                : (r0_in_cb1 ? (({1'b0, r_wcnt[0][3:0]} + 5'd2) + {4'd0, (g_ph >= 3'd1)}) : 5'd0);

  // Prefetch request at g_ph = 0..7 for row r_req = g_ph (r_act implies g_running)
  wire [2:0] r_req    = g_ph;
  wire       req_act  = r_act[r_req] && (r_wcnt[r_req] < win_need);
  wire [5:0] wcol_req = {4'b0000, r_cb[r_req], 1'b0} + {1'b0, r_wcnt[r_req]};
  wire [6:0] img_r_e  = split_mode
                        ? ({1'b0, r_row0[r_req]} + (r_req[2] ? 7'd2 : 7'd0) + {5'd0, r_req[1:0]})
                        : ({1'b0, r_row0[r_req]} + {3'b000, r_rb[r_req], r_req});
  wire [6:0] img_r_o  = img_r_e + 7'd1;

  wire       kr_req_ok = split_mode ? ({3'b000, r_req[1:0]} < ps_cfg_k_q) : ({1'b0, r_rb[r_req], r_req} < ps_cfg_k_q);
  wire       e_in_o    = (!split_mode || !r_req[2]) ? 1'b1          : ({1'b0, r_row0[r_req]} + 7'd2 < {1'b0, ps_cfg_o_q});
  wire       o_in_o    = (!split_mode || !r_req[2]) ? r_has1[r_req] : ({1'b0, r_row0[r_req]} + 7'd3 < {1'b0, ps_cfg_o_q});
  wire req_e_ok = req_act && kr_req_ok && e_in_o && (wcol_req < {1'b0, ps_img_wcols_q}) && (img_r_e < ps_cfg_n_q);
  wire req_o_ok = req_act && kr_req_ok && o_in_o && (wcol_req < {1'b0, ps_img_wcols_q}) && (img_r_o < ps_cfg_n_q);

  // Row-reuse forwarding: for r != 0 (and r != 4 in split_mode), reuse px_cur_o[r-1] as e[r]
  // and read only o[r] (or e[r] when !req_o_ok) on Port 1, freeing Bank 0 Port 0.
  wire r_can_reuse = (r_req != 3'd0) && (!split_mode || (r_req != 3'd4));
  wire use_reuse   = r_can_reuse && req_e_ok && req_o_ok;

  assign img_rd1_en   = r_can_reuse ? req_e_ok : req_e_ok;
  assign img_rd1_addr = use_reuse ? {img_r_o[3:0], wcol_req[3:0]} : {img_r_e[3:0], wcol_req[3:0]};
  assign img_rd0_en   = r_can_reuse ? 1'b0 : req_o_ok;
  assign img_rd0_addr = {img_r_o[3:0], wcol_req[3:0]};

  // Fast img_p0_busy: Bank 0 Port 0 is only ever read at r_req=0 (or r_req=4 in split_mode).
  // Assert 1 cycle ahead when en=1; hold img_rd0_en when stalled (en=0).
  // l_act and r_act[4] imply g_running==1 (decouples g_drain_tail from Bank 0).
  wire p0_nxt_r0 = pass_start ? cmd_has_row1
                   : ((g_ph == 3'd7) && l_act && (l_cyc != l_last_cyc) && r_has1[0]);
  wire p0_nxt_r4 = split_mode && (g_ph == 3'd3) && r_act[4];
  assign row_wait_stall = 1'b0;
  assign img_p0_busy    = en ? (p0_nxt_r0 || p0_nxt_r4) : img_rd0_en;

  reg       ret1_e_v, ret2_e_v;
  reg       ret1_o_v, ret2_o_v;
  reg       ret1_reuse, ret2_reuse;
  reg [2:0] ret1_r,   ret2_r;

  reg [6:0]  r_use_reuse;
  reg [6:0]  r_p1_e;

  reg [31:0] px_cur_e [0:7];
  reg [31:0] px_cur_o [0:7];
  reg [31:0] px_nxt_e0, px_nxt_e4;
  reg [31:0] px_nxt_o [0:6];

  // Active byte selection: window starts at g_ph == 2 -> b_ph = (g_ph + 6)[2:0]
  // Fanout-split pre-registered copies drive rows 0..3 and 4..7 independently.
  // Output px_edge_bus is pipeline-registered to break the edge-PE multiplier path.
  wire [63:0] px_edge_comb;
  genvar gr;
  generate
    for (gr = 0; gr < 8; gr = gr + 1) begin : gen_px_mux
      wire [2:0]  b_ph_r = (gr < 4) ? b_ph_lo_q : b_ph_hi_q;
      wire [1:0]  bsel_r = b_ph_r[2:1];
      wire        osel_r = b_ph_r[0];
      wire [31:0] w_sel  = osel_r ? px_cur_o[gr] : px_cur_e[gr];
      wire [7:0]  b_sel  = (bsel_r == 2'd0) ? w_sel[7:0]   :
                           (bsel_r == 2'd1) ? w_sel[15:8]  :
                           (bsel_r == 2'd2) ? w_sel[23:16] : w_sel[31:24];
      assign px_edge_comb[8*gr +: 8] = b_sel;
    end
  endgenerate

  // PE(0,0) psum_rd / sa_valid_in / sa_swap_in timing (+1 cycle for registered px_edge_bus)
  wire       pr_in_range = pl_act && !pl_first && (pl_cyc >= 9'd16) && (pl_cyc < ps_psum_end_cyc_q);
  wire [8:0] pr_t        = pl_cyc - 9'd16;
  assign psum_rd_en  = pr_in_range && ((pr_t[0] == 1'b0) || pl_has1);
  assign psum_rd_idx = {pl_pair, pr_t[0], pr_t[6:1]};

  wire       sa_in_range = pl_act && (pl_cyc >= 9'd18) && (pl_cyc < ps_pl_done_cyc_q);
  wire [8:0] sa_t        = pl_cyc - 9'd18;
  wire       sa_v_next   = sa_in_range && ((sa_t[0] == 1'b0) || pl_has1);
  wire       sa_sw_next  = pl_act && (pl_cyc == 9'd17) && pl_swap;

  // Balanced 8-row PE clock-gate shift chain (exact 8*r offset, low OpenSTA BDD duty)
  reg        row0_en_q;
  reg [3:0]  row0_tail;
  reg [55:0] row_en_sr;
  wire       r0_start = (pl_act && !pl_done_now && (pl_cyc == 9'd9))
                        || (pl_pend && (pl_pend_cyc == 9'd9));
  assign sa_row_clk_en = {
    row_en_sr[55], row_en_sr[47], row_en_sr[39], row_en_sr[31],
    row_en_sr[23], row_en_sr[15], row_en_sr[7],  row0_en_q
  };

  integer i;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wl_active   <= 1'b0; wl_cyc <= 5'd0; wl_rb <= 1'b0; wl_cb <= 1'b0;
      w_shift_en  <= 1'b0;
      g_ph        <= 3'd0; g_running <= 1'b0; g_drain_tail <= 1'b0;
      b_ph_lo_q         <= 3'd6; b_ph_hi_q <= 3'd6;
      latch_win_q       <= 1'b0;
      ps_split_q        <= 1'b1;
      ps_cfg_k_q        <= 5'd3;
      ps_cfg_o_q        <= 6'd14;
      ps_cfg_n_q        <= 7'd16;
      ps_img_wcols_q    <= 5'd4;
      ps_win_need_q     <= 5'd4;
      ps_l_last_cyc_q   <= 9'd31;
      ps_pl_done_cyc_q  <= 9'd46;
      ps_psum_end_cyc_q <= 9'd44;
      l_act       <= 1'b0; l_cyc <= 9'd0;
      pl_act      <= 1'b0; pl_cyc <= 9'd0;
      pl_has1     <= 1'b0; pl_first <= 1'b0; pl_swap <= 1'b0; pl_pair <= 1'b0;
      pl_pend     <= 1'b0;
      pl_pend_has1 <= 1'b0; pl_pend_first <= 1'b0; pl_pend_swap <= 1'b0; pl_pend_pair <= 1'b0; pl_pend_cyc <= 9'd0;
      ret1_e_v    <= 1'b0; ret2_e_v <= 1'b0;
      ret1_o_v    <= 1'b0; ret2_o_v <= 1'b0;
      ret1_reuse  <= 1'b0; ret2_reuse <= 1'b0;
      ret1_r      <= 3'd0; ret2_r   <= 3'd0;
      r_use_reuse <= 7'd0; r_p1_e   <= 7'd0;
      sa_valid_in <= 1'b0; sa_swap_in <= 1'b0;
      row0_en_q   <= 1'b0; row0_tail <= 4'd0; row_en_sr <= 56'd0;
      for (i = 0; i < 8; i = i + 1) begin
        r_act[i] <= 1'b0; r_row0[i] <= 6'd0; r_has1[i] <= 1'b0;
        r_rb[i]  <= 1'b0; r_cb[i]   <= 1'b0; r_wcnt[i] <= 5'd0;
      end
    end else if (job_clear) begin
      wl_active   <= 1'b0; wl_cyc <= 5'd0;
      w_shift_en  <= 1'b0;
      g_ph        <= 3'd0; g_running <= 1'b0; g_drain_tail <= 1'b0;
      b_ph_lo_q         <= 3'd6; b_ph_hi_q <= 3'd6;
      latch_win_q       <= 1'b0;
      ps_split_q        <= (cfg_k <= 5'd4);
      ps_cfg_k_q        <= cfg_k;
      ps_cfg_o_q        <= cfg_o;
      ps_cfg_n_q        <= cfg_n;
      ps_img_wcols_q    <= img_wcols_init;
      ps_win_need_q     <= win_need_init;
      ps_l_last_cyc_q   <= {win_need_init, 3'b000} - 9'd1;
      ps_pl_done_cyc_q  <= 9'd18 + two_o_init;
      ps_psum_end_cyc_q <= 9'd16 + two_o_init;
      l_act       <= 1'b0; l_cyc <= 9'd0;
      pl_act      <= 1'b0; pl_cyc <= 9'd0;
      pl_pair     <= 1'b0;
      pl_pend     <= 1'b0;
      pl_pend_has1 <= 1'b0; pl_pend_first <= 1'b0; pl_pend_swap <= 1'b0; pl_pend_pair <= 1'b0;
      ret1_e_v    <= 1'b0; ret2_e_v <= 1'b0;
      ret1_o_v    <= 1'b0; ret2_o_v <= 1'b0;
      ret1_reuse  <= 1'b0; ret2_reuse <= 1'b0;
      r_use_reuse <= 7'd0; r_p1_e   <= 7'd0;
      sa_valid_in <= 1'b0; sa_swap_in <= 1'b0;
      row0_en_q   <= 1'b0; row0_tail <= 4'd0; row_en_sr <= 56'd0;
      for (i = 0; i < 8; i = i + 1) begin
        r_act[i] <= 1'b0; r_wcnt[i] <= 5'd0;
      end
    end else if (en) begin
      // 0. Per-row PE clock-gate shift chain
      row_en_sr <= {row_en_sr[54:0], row0_en_q};
      if (r0_start) begin
        row0_en_q <= 1'b1;
        row0_tail <= 4'd11;
      end else if (sa_valid_in) begin
        row0_tail <= 4'd9;
      end else if (row0_tail == 4'd1) begin
        row0_en_q <= 1'b0;
        row0_tail <= 4'd0;
      end else if (row0_tail != 4'd0) begin
        row0_tail <= row0_tail - 4'd1;
      end

      // 1. Independent Weight Shadow Loader (control)
      w_shift_en <= 1'b0;
      if (wload_start) begin
        wl_active <= 1'b1;
        wl_cyc    <= 5'd0;
        wl_rb     <= wload_rb;
        wl_cb     <= wload_cb;
      end else if (wl_active) begin
        if (wl_ret_vld && wl_ret_hi) begin
          w_shift_en <= 1'b1;
        end
        if (wl_cyc == 5'd18) wl_active <= 1'b0;
        else                 wl_cyc    <= wl_cyc + 5'd1;
      end

      // 2. Pixel Prefetch Return Pipeline (control flags)
      ret1_e_v   <= (!use_reuse) && img_rd1_en;
      ret1_o_v   <= use_reuse ? 1'b1 : img_rd0_en;
      ret1_reuse <= use_reuse;
      ret1_r     <= r_req;
      ret2_e_v   <= ret1_e_v;
      ret2_o_v   <= ret1_o_v;
      ret2_reuse <= ret1_reuse;
      ret2_r     <= ret1_r;

      if (g_running) begin
        if (ret2_r == 3'd4) begin
          r_use_reuse[4] <= ret2_reuse;
        end else if ((ret2_r != 3'd0) && (ret2_r != 3'd7)) begin
          r_use_reuse[ret2_r] <= ret2_reuse;
          r_p1_e[ret2_r]      <= ret2_e_v;
        end
      end

      // 3. Global phase & per-row descriptor shift at g_ph == 7
      if (pass_start) begin
        g_drain_tail <= 1'b1;
        if (!g_running) begin
          g_running   <= 1'b1;
          g_ph        <= 3'd0;
          b_ph_lo_q   <= 3'd6;
          b_ph_hi_q   <= 3'd6;
          latch_win_q <= 1'b0;
          r_use_reuse <= 7'd0;
          r_p1_e      <= 7'd0;
        end else begin
          g_ph        <= g_ph + 3'd1;
          b_ph_lo_q   <= b_ph_lo_q + 3'd1;
          b_ph_hi_q   <= b_ph_hi_q + 3'd1;
          latch_win_q <= (g_ph == 3'd0);
        end

        l_act    <= 1'b1;
        l_cyc    <= 9'd0;

        if (g_running) begin
          for (i = 7; i >= 1; i = i - 1) begin
            r_act[i]  <= r_act[i-1];
            r_row0[i] <= r_row0[i-1];
            r_has1[i] <= r_has1[i-1];
            r_rb[i]   <= r_rb[i-1];
            r_cb[i]   <= r_cb[i-1];
            r_wcnt[i] <= r_wcnt[i-1];
          end
        end
        r_act[0]  <= 1'b1;
        r_row0[0] <= cmd_row0;
        r_has1[0] <= cmd_has_row1;
        r_rb[0]   <= cmd_rb;
        r_cb[0]   <= cmd_cb;
        r_wcnt[0] <= 5'd0;
      end else if (g_running) begin
        g_ph        <= g_ph + 3'd1;
        b_ph_lo_q   <= b_ph_lo_q + 3'd1;
        b_ph_hi_q   <= b_ph_hi_q + 3'd1;
        latch_win_q <= (g_ph == 3'd0);

        if (g_ph == 3'd7) begin
          for (i = 7; i >= 1; i = i - 1) begin
            r_act[i]  <= r_act[i-1];
            r_row0[i] <= r_row0[i-1];
            r_has1[i] <= r_has1[i-1];
            r_rb[i]   <= r_rb[i-1];
            r_cb[i]   <= r_cb[i-1];
            r_wcnt[i] <= r_wcnt[i-1];
          end
          if (l_act && (l_cyc != l_last_cyc)) begin
            r_act[0]  <= 1'b1;
            r_wcnt[0] <= r_wcnt[0] + 5'd1;
          end else begin
            r_act[0]  <= 1'b0;
            r_wcnt[0] <= 5'd0;
          end
        end

        if (l_act) begin
          if (l_cyc == l_last_cyc) l_act <= 1'b0;
          else                     l_cyc <= l_cyc + 9'd1;
        end

        if (any_row_active) begin
          g_drain_tail <= 1'b1;
        end else if (g_ph == 3'd1) begin
          if (g_drain_tail) g_drain_tail <= 1'b0;
          else              g_running    <= 1'b0;
        end
      end

      // 4. PE(0,0) psum/valid/swap launch (with 1-entry pl_pend overlap)
      if (pl_act && !pl_done_now) begin
        sa_valid_in <= sa_v_next;
        sa_swap_in  <= sa_sw_next;
        pl_cyc      <= pl_cyc + 9'd1;
        if (pass_start) begin
          pl_pend       <= 1'b1;
          pl_pend_cyc   <= 9'd0;
          pl_pend_has1  <= cmd_has_row1;
          pl_pend_first <= cmd_first_pass;
          pl_pend_swap  <= cmd_swap_w;
          pl_pend_pair  <= cmd_pair;
        end else if (pl_pend) begin
          pl_pend_cyc <= pl_pend_cyc + 9'd1;
        end
      end else begin
        sa_valid_in <= 1'b0;
        sa_swap_in  <= 1'b0;
        if (pl_pend) begin
          pl_act   <= 1'b1;
          pl_cyc   <= pl_pend_cyc + 9'd1;
          pl_has1  <= pl_pend_has1;
          pl_first <= pl_pend_first;
          pl_swap  <= pl_pend_swap;
          pl_pair  <= pl_pend_pair;
          pl_pend  <= 1'b0;
        end else if (pass_start) begin
          pl_act   <= 1'b1;
          pl_cyc   <= 9'd0;
          pl_has1  <= cmd_has_row1;
          pl_first <= cmd_first_pass;
          pl_swap  <= cmd_swap_w;
          pl_pair  <= cmd_pair;
        end else begin
          pl_act <= 1'b0;
        end
      end
    end
  end

  // Pure datapath registers (no async reset; enables produce clean low-duty ICGs)
  integer di;
  always @(posedge clk) begin
    // 512-FF px_cur window bank: 12.5% duty-cycle ICG (en & latch_win_q)
    if (en && latch_win_q) begin
      px_cur_e[0] <= px_nxt_e0;
      px_cur_o[0] <= px_nxt_o[0];
      px_cur_e[4] <= r_use_reuse[4] ? px_cur_o[3] : px_nxt_e4;
      px_cur_o[4] <= px_nxt_o[4];
      for (di = 1; di < 7; di = di + 1) begin
        if (di != 4) begin
          px_cur_e[di] <= r_use_reuse[di] ? px_cur_o[di-1] : (r_p1_e[di] ? px_nxt_o[di] : 32'd0);
          px_cur_o[di] <= r_use_reuse[di] ? px_nxt_o[di] : 32'd0;
        end
      end
      px_cur_e[7] <= ret2_reuse ? px_cur_o[6] : (ret2_e_v ? img_dout1 : 32'd0);
      px_cur_o[7] <= ret2_reuse ? img_dout1 : 32'd0;
    end

    // 288-FF px_nxt prefetch registers (1/8 duty per slot)
    if (en && g_running) begin
      if (ret2_r == 3'd0) begin
        px_nxt_e0   <= ret2_e_v ? img_dout1 : 32'd0;
        px_nxt_o[0] <= ret2_o_v ? img_dout0 : 32'd0;
      end else if (ret2_r == 3'd4) begin
        px_nxt_e4   <= ret2_e_v ? img_dout1 : 32'd0;
        px_nxt_o[4] <= ret2_o_v ? (ret2_reuse ? img_dout1 : img_dout0) : 32'd0;
      end else if (ret2_r != 3'd7) begin
        px_nxt_o[ret2_r] <= (ret2_e_v || ret2_o_v) ? img_dout1 : 32'd0;
      end
    end

    // 64-FF registered pixel edge bus (gated by en & g_running)
    if (en && g_running) begin
      px_edge_bus <= px_edge_comb;
    end

    // 32-FF wl_lo_word + 64-FF w_load_bus (active only during weight load)
    if (en && !wload_start && wl_active && wl_ret_vld && !wl_ret_hi) begin
      wl_lo_word <= wl_word_masked;
    end
    if (en && !wload_start && wl_active && wl_ret_vld && wl_ret_hi) begin
      w_load_bus <= wl_r_ret[0] ? wl_row_odd : wl_row_even;
    end

    // 24-FF sa_psum_in (active only during PE(0,0) launch)
    if (en && pl_act && !pl_done_now) begin
      sa_psum_in <= pl_first ? 24'd0 : psum_dout[23:0];
    end
  end

endmodule
