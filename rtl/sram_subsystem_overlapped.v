// sram_subsystem_overlapped.v - 4x 1KB Sky130 OpenRAM Ping-Pong Subsystem (CMPG307 Bonus)
//
// Doubles SRAM capacity (4 x 256x32 = 4 KB, 50% of 8 KB limit) so job j+1 can
// preload its full kernel and up to 16 image rows in parallel while job j computes:
//   1. u_img_bank0_a : Image Bank A (16-row circular, {row[3:0], wcol[3:0]})
//   2. u_img_bank0_b : Image Bank B (16-row circular, {row[3:0], wcol[3:0]})
//   3. u_ker_bank    : Dedicated Ping-Pong Kernel SRAM (Bank A: 0..63, Bank B: 64..127)
//                      Eliminates ker_rd <-> psum_rd Port-1 conflicts inside multi_blk!
//   4. u_psum_bank   : Dedicated 256-word Psum / Output Ring SRAM (addr 0..255)
//                      Supports double-buffered 2-pair multi_blk psum (0..127 / 128..255).
//
// Per-macro dlclkp_4 ICGs gate idle clk0/clk1 ports (optional NO_IMG_CLK1_ICG /
// NO_PSUM_CLK1_ICG defines allow A/B timing vs power sweeps). Shared image capture/skid
// registers keep FF overhead minimal with exact 2-cycle stall-safe read latency.
// Verilog-2005 compliant.

`timescale 1ns/1ps

`ifdef SYNTHESIS
  `define SRAM_USE_PDK_ICG
`endif
`ifdef __librelane__
  `define SRAM_USE_PDK_ICG
`endif

module sram_subsystem (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        en,
  input  wire        job_clear,

  // Ping-pong bank selectors (in_bank_sel ^ cmp_bank_sel == job_queued)
  input  wire        in_bank_sel,
  input  wire        cmp_bank_sel,

  // Image write port (Port 0 of in_bank_sel)
  input  wire        img_wr_en,
  input  wire [7:0]  img_wr_addr,
  input  wire [31:0] img_wr_data,
  input  wire [3:0]  img_wr_wmask,

  // Image read 0 (Port 0 of cmp_bank_sel, odd stream s=1)
  input  wire        img_rd0_en,
  input  wire [7:0]  img_rd0_addr,
  output wire [31:0] img_dout0,

  // Image read 1 (Port 1 of cmp_bank_sel, even stream s=0)
  input  wire        img_rd1_en,
  input  wire [7:0]  img_rd1_addr,
  output wire [31:0] img_dout1,

  // Dedicated Kernel SRAM (u_ker_bank: Port 0 = ker_wr, Port 1 = ker_rd)
  input  wire        ker_wr_en,
  input  wire [5:0]  ker_wr_addr,
  input  wire [31:0] ker_wr_data,
  input  wire [3:0]  ker_wr_wmask,

  input  wire        ker_rd_en,
  input  wire [5:0]  ker_rd_addr,
  output wire [31:0] ker_dout,

  // Dedicated Psum / Output Ring SRAM (u_psum_bank: addr 0..255)
  input  wire        psum_wr_en,
  input  wire [7:0]  psum_wr_idx,
  input  wire [31:0] psum_wr_data,

  input  wire        psum_rd_en,
  input  wire [7:0]  psum_rd_idx,
  output wire [31:0] psum_dout
);

  // Image Bank A controls (selected when bank_sel == 0)
  wire        img_a_wr_act  = img_wr_en & ~in_bank_sel;
  wire        img_a_rd0_act = en & img_rd0_en & ~cmp_bank_sel & ~img_a_wr_act;
  wire        img_a_p0_act  = img_a_wr_act | img_a_rd0_act;
  wire        img_a_csb0    = ~img_a_p0_act;
  wire        img_a_web0    = ~img_a_wr_act;
  wire [7:0]  img_a_addr0   = img_a_wr_act ? img_wr_addr : img_rd0_addr;
  wire        img_a_rd1_act = en & img_rd1_en & ~cmp_bank_sel;
  wire        img_a_csb1    = ~img_a_rd1_act;

  // Image Bank B controls (selected when bank_sel == 1)
  wire        img_b_wr_act  = img_wr_en & in_bank_sel;
  wire        img_b_rd0_act = en & img_rd0_en & cmp_bank_sel & ~img_b_wr_act;
  wire        img_b_p0_act  = img_b_wr_act | img_b_rd0_act;
  wire        img_b_csb0    = ~img_b_p0_act;
  wire        img_b_web0    = ~img_b_wr_act;
  wire [7:0]  img_b_addr0   = img_b_wr_act ? img_wr_addr : img_rd0_addr;
  wire        img_b_rd1_act = en & img_rd1_en & cmp_bank_sel;
  wire        img_b_csb1    = ~img_b_rd1_act;

  // Dedicated Kernel SRAM controls (Bank A = 0..63, Bank B = 64..127)
  wire        ker_p0_act = ker_wr_en;
  wire        ker_csb0   = ~ker_p0_act;
  wire        ker_web0   = ~ker_p0_act;
  wire [7:0]  ker_addr0  = {1'b0, in_bank_sel, ker_wr_addr};
  wire        ker_rd_act = en & ker_rd_en;
  wire        ker_csb1   = ~ker_rd_act;
  wire [7:0]  ker_addr1  = {1'b0, cmp_bank_sel, ker_rd_addr};

  // Dedicated Psum / Output Ring SRAM controls (full 0..255)
  wire        psum_wr_act = en & psum_wr_en;
  wire        psum_csb0   = ~psum_wr_act;
  wire        psum_web0   = ~psum_wr_act;
  wire        psum_rd_act = en & psum_rd_en;
  wire        psum_csb1   = ~psum_rd_act;

  wire [31:0] raw_dout0_a, raw_dout1_a;
  wire [31:0] raw_dout0_b, raw_dout1_b;
  wire [31:0] raw_dout0_k, raw_dout1_k;
  wire [31:0] raw_dout0_p, raw_dout1_p;

  // Per-macro Integrated Clock Gating
  wire imga_clk0, imgb_clk0, ker_clk0, psum_clk0;
  wire imga_clk1, imgb_clk1, ker_clk1, psum_clk1;

`ifdef SRAM_USE_PDK_ICG
  sky130_fd_sc_hd__dlclkp_4 u_icg_imga_clk0 (.CLK(clk), .GATE(img_a_p0_act), .GCLK(imga_clk0));
  sky130_fd_sc_hd__dlclkp_4 u_icg_imgb_clk0 (.CLK(clk), .GATE(img_b_p0_act), .GCLK(imgb_clk0));
  sky130_fd_sc_hd__dlclkp_4 u_icg_ker_clk0  (.CLK(clk), .GATE(ker_p0_act),   .GCLK(ker_clk0));
  sky130_fd_sc_hd__dlclkp_4 u_icg_psum_clk0 (.CLK(clk), .GATE(psum_wr_act),  .GCLK(psum_clk0));
  sky130_fd_sc_hd__dlclkp_4 u_icg_ker_clk1  (.CLK(clk), .GATE(ker_rd_act),   .GCLK(ker_clk1));
  `ifdef NO_IMG_CLK1_ICG
    assign imga_clk1 = clk;
    assign imgb_clk1 = clk;
  `else
    sky130_fd_sc_hd__dlclkp_4 u_icg_imga_clk1 (.CLK(clk), .GATE(img_a_rd1_act), .GCLK(imga_clk1));
    sky130_fd_sc_hd__dlclkp_4 u_icg_imgb_clk1 (.CLK(clk), .GATE(img_b_rd1_act), .GCLK(imgb_clk1));
  `endif
  `ifdef NO_PSUM_CLK1_ICG
    assign psum_clk1 = clk;
  `else
    sky130_fd_sc_hd__dlclkp_4 u_icg_psum_clk1 (.CLK(clk), .GATE(psum_rd_act), .GCLK(psum_clk1));
  `endif
`else
  reg imga_p0_lat, imgb_p0_lat, ker_p0_lat, psum_p0_lat;
  reg imga_p1_lat, imgb_p1_lat, ker_p1_lat, psum_p1_lat;
  initial begin
    imga_p0_lat = 1'b0; imgb_p0_lat = 1'b0; ker_p0_lat = 1'b0; psum_p0_lat = 1'b0;
    imga_p1_lat = 1'b0; imgb_p1_lat = 1'b0; ker_p1_lat = 1'b0; psum_p1_lat = 1'b0;
  end
  always @(clk or img_a_p0_act or img_b_p0_act or ker_p0_act or psum_wr_act
              or img_a_rd1_act or img_b_rd1_act or ker_rd_act or psum_rd_act) begin
    if (!clk) begin
      imga_p0_lat <= img_a_p0_act;
      imgb_p0_lat <= img_b_p0_act;
      ker_p0_lat  <= ker_p0_act;
      psum_p0_lat <= psum_wr_act;
      imga_p1_lat <= img_a_rd1_act;
      imgb_p1_lat <= img_b_rd1_act;
      ker_p1_lat  <= ker_rd_act;
      psum_p1_lat <= psum_rd_act;
    end
  end
  assign imga_clk0 = clk & imga_p0_lat;
  assign imgb_clk0 = clk & imgb_p0_lat;
  assign ker_clk0  = clk & ker_p0_lat;
  assign psum_clk0 = clk & psum_p0_lat;
  assign ker_clk1  = clk & ker_p1_lat;
  `ifdef NO_IMG_CLK1_ICG
    assign imga_clk1 = clk;
    assign imgb_clk1 = clk;
  `else
    assign imga_clk1 = clk & imga_p1_lat;
    assign imgb_clk1 = clk & imgb_p1_lat;
  `endif
  `ifdef NO_PSUM_CLK1_ICG
    assign psum_clk1 = clk;
  `else
    assign psum_clk1 = clk & psum_p1_lat;
  `endif
`endif

  sky130_sram_1kbyte_1rw1r_32x256_8 u_img_bank0_a (
    .clk0   (imga_clk0),
    .csb0   (img_a_csb0),
    .web0   (img_a_web0),
    .wmask0 (img_wr_wmask),
    .addr0  (img_a_addr0),
    .din0   (img_wr_data),
    .dout0  (raw_dout0_a),
    .clk1   (imga_clk1),
    .csb1   (img_a_csb1),
    .addr1  (img_rd1_addr),
    .dout1  (raw_dout1_a)
  );

  sky130_sram_1kbyte_1rw1r_32x256_8 u_img_bank0_b (
    .clk0   (imgb_clk0),
    .csb0   (img_b_csb0),
    .web0   (img_b_web0),
    .wmask0 (img_wr_wmask),
    .addr0  (img_b_addr0),
    .din0   (img_wr_data),
    .dout0  (raw_dout0_b),
    .clk1   (imgb_clk1),
    .csb1   (img_b_csb1),
    .addr1  (img_rd1_addr),
    .dout1  (raw_dout1_b)
  );

  sky130_sram_1kbyte_1rw1r_32x256_8 u_ker_bank (
    .clk0   (ker_clk0),
    .csb0   (ker_csb0),
    .web0   (ker_web0),
    .wmask0 (ker_wr_wmask),
    .addr0  (ker_addr0),
    .din0   (ker_wr_data),
    .dout0  (raw_dout0_k),
    .clk1   (ker_clk1),
    .csb1   (ker_csb1),
    .addr1  (ker_addr1),
    .dout1  (raw_dout1_k)
  );

  sky130_sram_1kbyte_1rw1r_32x256_8 u_psum_bank (
    .clk0   (psum_clk0),
    .csb0   (psum_csb0),
    .web0   (psum_web0),
    .wmask0 (4'b1111),
    .addr0  (psum_wr_idx),
    .din0   (psum_wr_data),
    .dout0  (raw_dout0_p),
    .clk1   (psum_clk1),
    .csb1   (psum_csb1),
    .addr1  (psum_rd_idx),
    .dout1  (raw_dout1_p)
  );

  // Posedge capture + 1-cycle stall-safe skid registers (2-cycle read latency)
  reg        rd_d1_0_a, rd_d1_0_b;
  reg        rd_d1_1_a, rd_d1_1_b;
  reg        rd_d1_k,   rd_d1_p;

  wire       rd_d1_0 = rd_d1_0_a | rd_d1_0_b;
  wire       rd_d1_1 = rd_d1_1_a | rd_d1_1_b;

  reg        s1_vld_0,   s1_vld_1,   s1_vld_k,   s1_vld_p;
  reg        s2_vld_0,   s2_vld_1,   s2_vld_k,   s2_vld_p;
  reg        skid_vld_0, skid_vld_1, skid_vld_k, skid_vld_p;
  reg [31:0] cap_0,      cap_1,      cap_k,      cap_p;
  reg [31:0] skid_0,     skid_1,     skid_k,     skid_p;

  assign img_dout0 = skid_vld_0 ? skid_0 : cap_0;
  assign img_dout1 = skid_vld_1 ? skid_1 : cap_1;
  assign ker_dout  = skid_vld_k ? skid_k : cap_k;
  assign psum_dout = skid_vld_p ? skid_p : cap_p;

  wire img_wr_same_bank = img_wr_en & (in_bank_sel == cmp_bank_sel);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_d1_0_a  <= 1'b0; rd_d1_0_b  <= 1'b0;
      rd_d1_1_a  <= 1'b0; rd_d1_1_b  <= 1'b0;
      rd_d1_k    <= 1'b0; rd_d1_p    <= 1'b0;
      s1_vld_0   <= 1'b0; s1_vld_1   <= 1'b0; s1_vld_k   <= 1'b0; s1_vld_p   <= 1'b0;
      s2_vld_0   <= 1'b0; s2_vld_1   <= 1'b0; s2_vld_k   <= 1'b0; s2_vld_p   <= 1'b0;
      skid_vld_0 <= 1'b0; skid_vld_1 <= 1'b0; skid_vld_k <= 1'b0; skid_vld_p <= 1'b0;
    end else if (job_clear) begin
      rd_d1_0_a  <= 1'b0; rd_d1_0_b  <= 1'b0;
      rd_d1_1_a  <= 1'b0; rd_d1_1_b  <= 1'b0;
      rd_d1_k    <= 1'b0; rd_d1_p    <= 1'b0;
      s1_vld_0   <= 1'b0; s1_vld_1   <= 1'b0; s1_vld_k   <= 1'b0; s1_vld_p   <= 1'b0;
      s2_vld_0   <= 1'b0; s2_vld_1   <= 1'b0; s2_vld_k   <= 1'b0; s2_vld_p   <= 1'b0;
      skid_vld_0 <= 1'b0; skid_vld_1 <= 1'b0; skid_vld_k <= 1'b0; skid_vld_p <= 1'b0;
    end else begin
      rd_d1_0_a <= img_a_rd0_act;
      rd_d1_0_b <= img_b_rd0_act;
      rd_d1_1_a <= img_a_rd1_act;
      rd_d1_1_b <= img_b_rd1_act;
      rd_d1_k   <= ker_rd_act;
      rd_d1_p   <= psum_rd_act;

      if (en) begin
        s2_vld_0   <= s1_vld_0;
        s2_vld_1   <= s1_vld_1;
        s2_vld_k   <= s1_vld_k;
        s2_vld_p   <= s1_vld_p;
        s1_vld_0   <= img_rd0_en & ~img_wr_same_bank;
        s1_vld_1   <= img_rd1_en;
        s1_vld_k   <= ker_rd_en;
        s1_vld_p   <= psum_rd_en;
        skid_vld_0 <= 1'b0;
        skid_vld_1 <= 1'b0;
        skid_vld_k <= 1'b0;
        skid_vld_p <= 1'b0;
      end else begin
        if (rd_d1_0 && s2_vld_0) skid_vld_0 <= 1'b1;
        if (rd_d1_1 && s2_vld_1) skid_vld_1 <= 1'b1;
        if (rd_d1_k && s2_vld_k) skid_vld_k <= 1'b1;
        if (rd_d1_p && s2_vld_p) skid_vld_p <= 1'b1;
      end
    end
  end

  always @(posedge clk) begin
    if (rd_d1_0_a)     cap_0 <= raw_dout0_a;
    else if (rd_d1_0_b) cap_0 <= raw_dout0_b;

    if (rd_d1_1_a)     cap_1 <= raw_dout1_a;
    else if (rd_d1_1_b) cap_1 <= raw_dout1_b;

    if (rd_d1_k)       cap_k <= raw_dout1_k;
    if (rd_d1_p)       cap_p <= raw_dout1_p;

    if (!en) begin
      if (rd_d1_0 && s2_vld_0) skid_0 <= cap_0;
      if (rd_d1_1 && s2_vld_1) skid_1 <= cap_1;
      if (rd_d1_k && s2_vld_k) skid_k <= cap_k;
      if (rd_d1_p && s2_vld_p) skid_p <= cap_p;
    end
  end

endmodule
`undef SRAM_USE_PDK_ICG
