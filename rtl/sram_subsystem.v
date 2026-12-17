// sram_subsystem.v - 2x 1KB Sky130 OpenRAM Unified Dual-Bank Subsystem (CMPG307)
//
// Instantiates ONLY TWO 256x32 (1 KB) 1rw1r PDK SRAM macros (2 KB total, -0.191 mm^2):
//   1. u_img_bank0 : addr 0..191 = 24-row circular Image Bank 0 (col[3] == 0)
//                    addr 192..255 = Mirrored Kernel weights (up to 16x16 = 64 words)
//   2. u_img_bank1 : addr 0..191 = 24-row circular Image Bank 1 (col[3] == 1)
//                    addr 192..255 = Mirrored Kernel weights (identical copy)
//
// Zero-stall conflict-free kernel reading:
//   - During ST_KER, ker_wr_en writes each kernel word simultaneously to BOTH banks
//     at addr 192..255 via Port 0.
//   - During ST_IMG / compute, image writes target at most one bank per cycle
//     (b0_img_wr and b1_img_wr are mutually exclusive). Whenever pixel_serializer
//     reads a kernel word (en & ker_rd_en), Port 0 of whichever bank is NOT writing
//     an image word services the kernel read with 0 stalls!
//   - Port 1 on both banks remains 100% dedicated to dual-bank image reads.
//
// Low-power clock gating:
//   - OpenRAM .lib assigns 9.59 pJ/edge (19.18 pJ/cycle) to clk0 and clk1 even when
//     csb=1. Gating clk0 (per bank) and clk1 (shared across both banks, disableable
//     with -DNO_SRAM_CLK1_ICG for A/B sweeps) slashes SRAM clock power.
//
// Verilog-2005 compliant.

`timescale 1ns/1ps

`ifdef SYNTHESIS
  `define SRAM_USE_PDK_ICG
`endif
`ifdef __librelane__
  `define SRAM_USE_PDK_ICG
`endif

module sram_subsystem (
  input  wire        clk,             // System clock, rising edge
  input  wire        rst_n,           // Asynchronous active-low reset
  input  wire        en,              // Global pipeline enable (~global_stall)
  input  wire        job_clear,       // Synchronous clear of skid state between jobs

  // Port 0: Kernel write (from input_aligner, active-HIGH; addr in 0..63)
  input  wire        ker_wr_en,
  input  wire [7:0]  ker_wr_addr,
  input  wire [31:0] ker_wr_data,
  input  wire [3:0]  ker_wr_wmask,

  // Port 0: Image write (from input_aligner, active-HIGH; addr in 0..191)
  input  wire        img_wr_en,
  input  wire        img_wr_bank,     // 0 -> Bank 0 (col[3]==0), 1 -> Bank 1 (col[3]==1)
  input  wire [7:0]  img_wr_addr,
  input  wire [31:0] img_wr_data,
  input  wire [3:0]  img_wr_wmask,

  // Port 1: Image dual-bank read (to/from pixel_serializer, active-HIGH; addr in 0..191)
  input  wire        img_rd_en_b0,
  input  wire [7:0]  img_rd_addr_b0,
  input  wire        img_rd_en_b1,
  input  wire [7:0]  img_rd_addr_b1,
  output wire [31:0] img_dout_b0,
  output wire [31:0] img_dout_b1,

  // Port 0 shared: Kernel read (to/from pixel_serializer, active-HIGH; addr in 0..63)
  input  wire        ker_rd_en,
  input  wire [7:0]  ker_rd_addr,
  output wire [31:0] ker_dout
);

  // --------------------------------------------------------------------------
  // Conflict-free Port-0 arbitration (Image write vs Mirrored Kernel read)
  // --------------------------------------------------------------------------
  wire b0_img_wr = img_wr_en & ~img_wr_bank;
  wire b1_img_wr = img_wr_en &  img_wr_bank;
  wire k_rd_act  = en & ker_rd_en;

  // b0_img_wr and b1_img_wr are mutually exclusive; ker_wr_en only fires in ST_KER
  wire b0_ker_rd = k_rd_act & ~b0_img_wr;
  wire b1_ker_rd = k_rd_act &  b0_img_wr;

  wire b0_wr_act = ker_wr_en | b0_img_wr;
  wire b1_wr_act = ker_wr_en | b1_img_wr;

  wire b0_p0_act = b0_wr_act | b0_ker_rd;
  wire b1_p0_act = b1_wr_act | b1_ker_rd;

  wire b0_csb0 = ~b0_p0_act;
  wire b0_web0 = ~b0_wr_act; // 0 = write, 1 = read
  wire b1_csb0 = ~b1_p0_act;
  wire b1_web0 = ~b1_wr_act;

  wire [7:0]  b0_addr0  = ker_wr_en ? {2'b11, ker_wr_addr[5:0]} :
                          b0_img_wr ? img_wr_addr :
                                      {2'b11, ker_rd_addr[5:0]};
  wire [7:0]  b1_addr0  = ker_wr_en ? {2'b11, ker_wr_addr[5:0]} :
                          b1_img_wr ? img_wr_addr :
                                      {2'b11, ker_rd_addr[5:0]};
  wire [31:0] b0_din0   = ker_wr_en ? ker_wr_data  : img_wr_data;
  wire [31:0] b1_din0   = ker_wr_en ? ker_wr_data  : img_wr_data;
  wire [3:0]  b0_wmask0 = ker_wr_en ? ker_wr_wmask : img_wr_wmask;
  wire [3:0]  b1_wmask0 = ker_wr_en ? ker_wr_wmask : img_wr_wmask;

  // Port 1: Dedicated dual-bank image reads
  wire b0_rd_act = en & img_rd_en_b0;
  wire b1_rd_act = en & img_rd_en_b1;
  wire b0_csb1   = ~b0_rd_act;
  wire b1_csb1   = ~b1_rd_act;

  wire [31:0] raw_dout0_b0;
  wire [31:0] raw_dout0_b1;
  wire [31:0] raw_dout1_b0;
  wire [31:0] raw_dout1_b1;

  // --------------------------------------------------------------------------
  // Integrated Clock Gating for Port 0 (clk0) and Port 1 (clk1)
  // --------------------------------------------------------------------------
  wire b0_clk0;
  wire b1_clk0;
  wire img_clk1;
  wire img_rd_any = b0_rd_act | b1_rd_act;

`ifdef SRAM_USE_PDK_ICG
  sky130_fd_sc_hd__dlclkp_4 u_icg_b0_clk0 (
    .CLK  (clk),
    .GATE (b0_p0_act),
    .GCLK (b0_clk0)
  );
  sky130_fd_sc_hd__dlclkp_4 u_icg_b1_clk0 (
    .CLK  (clk),
    .GATE (b1_p0_act),
    .GCLK (b1_clk0)
  );
  `ifdef NO_SRAM_CLK1_ICG
    assign img_clk1 = clk;
  `else
    sky130_fd_sc_hd__dlclkp_4 u_icg_img_clk1 (
      .CLK  (clk),
      .GATE (img_rd_any),
      .GCLK (img_clk1)
    );
  `endif
`else
  reg b0_p0_lat;
  reg b1_p0_lat;
  reg img_p1_lat;
  initial begin
    b0_p0_lat  = 1'b0;
    b1_p0_lat  = 1'b0;
    img_p1_lat = 1'b0;
  end
  always @(clk or b0_p0_act or b1_p0_act or img_rd_any) begin
    if (!clk) begin
      b0_p0_lat  <= b0_p0_act;
      b1_p0_lat  <= b1_p0_act;
      img_p1_lat <= img_rd_any;
    end
  end
  assign b0_clk0 = clk & b0_p0_lat;
  assign b1_clk0 = clk & b1_p0_lat;
  `ifdef NO_SRAM_CLK1_ICG
    assign img_clk1 = clk;
  `else
    assign img_clk1 = clk & img_p1_lat;
  `endif
`endif

  // --------------------------------------------------------------------------
  // 2x 1 KB Sky130 PDK SRAM Macros (256 x 32, 1rw1r) - 2 KB Total
  // --------------------------------------------------------------------------
  sky130_sram_1kbyte_1rw1r_32x256_8 u_img_bank0 (
    .clk0   (b0_clk0),
    .csb0   (b0_csb0),
    .web0   (b0_web0),
    .wmask0 (b0_wmask0),
    .addr0  (b0_addr0),
    .din0   (b0_din0),
    .dout0  (raw_dout0_b0),
    .clk1   (img_clk1),
    .csb1   (b0_csb1),
    .addr1  (img_rd_addr_b0),
    .dout1  (raw_dout1_b0)
  );

  sky130_sram_1kbyte_1rw1r_32x256_8 u_img_bank1 (
    .clk0   (b1_clk0),
    .csb0   (b1_csb0),
    .web0   (b1_web0),
    .wmask0 (b1_wmask0),
    .addr0  (b1_addr0),
    .din0   (b1_din0),
    .dout0  (raw_dout0_b1),
    .clk1   (img_clk1),
    .csb1   (b1_csb1),
    .addr1  (img_rd_addr_b1),
    .dout1  (raw_dout1_b1)
  );

  // --------------------------------------------------------------------------
  // Dedicated Posedge Capture + Full-Cycle Skid Registers
  // --------------------------------------------------------------------------
  reg        rd_d1_b0,    rd_d1_b1,    rd_d1_ker;
  reg        rd_d1_ker_bank;
  reg        s1_vld_b0,   s1_vld_b1,   s1_vld_ker;
  reg        s2_vld_b0,   s2_vld_b1,   s2_vld_ker;
  reg        skid_vld_b0, skid_vld_b1, skid_vld_ker;
  reg [31:0] cap_b0,      cap_b1,      cap_ker;
  reg [31:0] skid_b0,     skid_b1,     skid_ker;

  assign img_dout_b0 = skid_vld_b0  ? skid_b0  : cap_b0;
  assign img_dout_b1 = skid_vld_b1  ? skid_b1  : cap_b1;
  assign ker_dout    = skid_vld_ker ? skid_ker : cap_ker;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_d1_b0       <= 1'b0;
      rd_d1_b1       <= 1'b0;
      rd_d1_ker      <= 1'b0;
      rd_d1_ker_bank <= 1'b0;
      s1_vld_b0      <= 1'b0;
      s1_vld_b1      <= 1'b0;
      s1_vld_ker     <= 1'b0;
      s2_vld_b0      <= 1'b0;
      s2_vld_b1      <= 1'b0;
      s2_vld_ker     <= 1'b0;
      skid_vld_b0    <= 1'b0;
      skid_vld_b1    <= 1'b0;
      skid_vld_ker   <= 1'b0;
    end else if (job_clear) begin
      rd_d1_b0       <= 1'b0;
      rd_d1_b1       <= 1'b0;
      rd_d1_ker      <= 1'b0;
      rd_d1_ker_bank <= 1'b0;
      s1_vld_b0      <= 1'b0;
      s1_vld_b1      <= 1'b0;
      s1_vld_ker     <= 1'b0;
      s2_vld_b0      <= 1'b0;
      s2_vld_b1      <= 1'b0;
      s2_vld_ker     <= 1'b0;
      skid_vld_b0    <= 1'b0;
      skid_vld_b1    <= 1'b0;
      skid_vld_ker   <= 1'b0;
    end else begin
      // Track physical reads issued on this edge (unconditional)
      rd_d1_b0       <= b0_rd_act;
      rd_d1_b1       <= b1_rd_act;
      rd_d1_ker      <= k_rd_act;
      rd_d1_ker_bank <= b0_img_wr; // 0 = Bank 0 dout0, 1 = Bank 1 dout0

      if (en) begin
        s2_vld_b0    <= s1_vld_b0;
        s2_vld_b1    <= s1_vld_b1;
        s2_vld_ker   <= s1_vld_ker;
        s1_vld_b0    <= img_rd_en_b0;
        s1_vld_b1    <= img_rd_en_b1;
        s1_vld_ker   <= ker_rd_en;
        skid_vld_b0  <= 1'b0;
        skid_vld_b1  <= 1'b0;
        skid_vld_ker <= 1'b0;
      end else begin
        if (rd_d1_b0  && s2_vld_b0)  skid_vld_b0  <= 1'b1;
        if (rd_d1_b1  && s2_vld_b1)  skid_vld_b1  <= 1'b1;
        if (rd_d1_ker && s2_vld_ker) skid_vld_ker <= 1'b1;
      end
    end
  end

  // Pure datapath capture & skid payloads (no async reset; gated by valid flags)
  always @(posedge clk) begin
    if (rd_d1_b0)  cap_b0  <= raw_dout1_b0;
    if (rd_d1_b1)  cap_b1  <= raw_dout1_b1;
    if (rd_d1_ker) cap_ker <= rd_d1_ker_bank ? raw_dout0_b1 : raw_dout0_b0;

    if (!en) begin
      if (rd_d1_b0  && s2_vld_b0)  skid_b0  <= cap_b0;
      if (rd_d1_b1  && s2_vld_b1)  skid_b1  <= cap_b1;
      if (rd_d1_ker && s2_vld_ker) skid_ker <= cap_ker;
    end
  end

endmodule
`undef SRAM_USE_PDK_ICG
