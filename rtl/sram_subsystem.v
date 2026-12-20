// sram_subsystem.v - 2x 1KB Sky130 OpenRAM Subsystem for 64-PE Snaked WS (CMPG307)
//
// Keeps the exact two 256x32 (1 KB) 1rw1r PDK SRAM macro instances:
//   1. u_img_bank0 : addr 0..255 = 16-row circular Image SRAM ({row[3:0], wcol[3:0]})
//                    Port 0 (RW): img_wr (input_aligner) / img_rd0 (odd stream s=1)
//                    Port 1 (R) : img_rd1 (even stream s=0)
//   2. u_img_bank1 : addr 0..63   = Row-aligned Kernel weights ({kr[3:0], kc[3:2]})
//                    addr 64..191 = 2-row Partial Sums (64 + {s, x[5:0]})
//                    Port 0 (RW): ker_wr (ST_KER) / psum_wr (compute)
//                    Port 1 (R) : ker_rd (weight load) / psum_rd (compute)
//
// Posedge capture + 1-cycle skid registers make global_stall (en=0) 100% lossless
// with exact 2-cycle read latency. Verilog-2005 compliant.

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

  // Bank 0 Port 0: Image write (input_aligner) / Image read 0 (pixel_serializer s=1)
  input  wire        img_wr_en,
  input  wire [7:0]  img_wr_addr,
  input  wire [31:0] img_wr_data,
  input  wire [3:0]  img_wr_wmask,

  input  wire        img_rd0_en,
  input  wire [7:0]  img_rd0_addr,
  output wire [31:0] img_dout0,

  // Bank 0 Port 1: Image read 1 (pixel_serializer s=0)
  input  wire        img_rd1_en,
  input  wire [7:0]  img_rd1_addr,
  output wire [31:0] img_dout1,

  // Bank 1 Port 0: Kernel write (ST_KER) / Partial-sum write (compute)
  input  wire        ker_wr_en,
  input  wire [5:0]  ker_wr_addr,
  input  wire [31:0] ker_wr_data,
  input  wire [3:0]  ker_wr_wmask,

  input  wire        psum_wr_en,
  input  wire [7:0]  psum_wr_idx,     // {slot[1:0], x[5:0]} -> addr = 64 + psum_wr_idx
  input  wire [31:0] psum_wr_data,

  // Bank 1 Port 1: Kernel read (weight load) / Partial-sum read (compute)
  input  wire        ker_rd_en,
  input  wire [5:0]  ker_rd_addr,
  input  wire        psum_rd_en,
  input  wire [7:0]  psum_rd_idx,     // {slot[1:0], x[5:0]} -> addr = 64 + psum_rd_idx
  output wire [31:0] b1_dout1
);

  // Bank 0 Port 0: img_wr_en (unconditional when input_aligner fires) vs en & img_rd0_en
  wire b0_rd0_act = en & img_rd0_en & ~img_wr_en;
  wire b0_p0_act  = img_wr_en | b0_rd0_act;
  wire b0_csb0    = ~b0_p0_act;
  wire b0_web0    = ~img_wr_en;
  wire [7:0]  b0_addr0  = img_wr_en ? img_wr_addr  : img_rd0_addr;
  wire [31:0] b0_din0   = img_wr_data;
  wire [3:0]  b0_wmask0 = img_wr_wmask;

  // Bank 0 Port 1: dedicated image read (s=0)
  wire b0_rd1_act = en & img_rd1_en;
  wire b0_csb1    = ~b0_rd1_act;

  // Bank 1 Port 0: ker_wr_en (ST_KER) vs en & psum_wr_en (compute)
  wire b1_pwr_act = en & psum_wr_en;
  wire b1_p0_act  = ker_wr_en | b1_pwr_act;
  wire b1_csb0    = ~b1_p0_act;
  wire b1_web0    = ~b1_p0_act; // always write on Bank 1 Port 0
  wire [7:0]  b1_addr0  = ker_wr_en ? {2'b00, ker_wr_addr} : (8'd64 + psum_wr_idx);
  wire [31:0] b1_din0   = ker_wr_en ? ker_wr_data : psum_wr_data;
  wire [3:0]  b1_wmask0 = ker_wr_en ? ker_wr_wmask : 4'b1111;

  // Bank 1 Port 1: ker_rd_en (weight load) vs psum_rd_en (compute)
  wire b1_rd1_en  = ker_rd_en | psum_rd_en;
  wire b1_rd1_act = en & b1_rd1_en;
  wire b1_csb1    = ~b1_rd1_act;
  wire [7:0] b1_addr1 = ker_rd_en ? {2'b00, ker_rd_addr} : (8'd64 + psum_rd_idx);

  wire [31:0] raw_dout0_b0;
  wire [31:0] raw_dout1_b0;
  wire [31:0] raw_dout0_b1;
  wire [31:0] raw_dout1_b1;

  // Integrated Clock Gating
  wire b0_clk0, b1_clk0, img_clk1;
  wire p1_any = b0_rd1_act | b1_rd1_act;

`ifdef SRAM_USE_PDK_ICG
  sky130_fd_sc_hd__dlclkp_4 u_icg_b0_clk0 (.CLK(clk), .GATE(b0_p0_act), .GCLK(b0_clk0));
  sky130_fd_sc_hd__dlclkp_4 u_icg_b1_clk0 (.CLK(clk), .GATE(b1_p0_act), .GCLK(b1_clk0));
  `ifdef NO_SRAM_CLK1_ICG
    assign img_clk1 = clk;
  `else
    sky130_fd_sc_hd__dlclkp_4 u_icg_img_clk1 (.CLK(clk), .GATE(p1_any), .GCLK(img_clk1));
  `endif
`else
  reg b0_p0_lat, b1_p0_lat, p1_lat;
  initial begin b0_p0_lat = 1'b0; b1_p0_lat = 1'b0; p1_lat = 1'b0; end
  always @(clk or b0_p0_act or b1_p0_act or p1_any) begin
    if (!clk) begin
      b0_p0_lat <= b0_p0_act;
      b1_p0_lat <= b1_p0_act;
      p1_lat    <= p1_any;
    end
  end
  assign b0_clk0 = clk & b0_p0_lat;
  assign b1_clk0 = clk & b1_p0_lat;
  `ifdef NO_SRAM_CLK1_ICG
    assign img_clk1 = clk;
  `else
    assign img_clk1 = clk & p1_lat;
  `endif
`endif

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
    .addr1  (img_rd1_addr),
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
    .addr1  (b1_addr1),
    .dout1  (raw_dout1_b1)
  );

  // Posedge capture + 1-cycle stall-safe skid registers (2-cycle read latency)
  reg        rd_d1_0,    rd_d1_1,    rd_d1_b1;
  reg        s1_vld_0,   s1_vld_1,   s1_vld_b1;
  reg        s2_vld_0,   s2_vld_1,   s2_vld_b1;
  reg        skid_vld_0, skid_vld_1, skid_vld_b1;
  reg [31:0] cap_0,      cap_1,      cap_b1;
  reg [31:0] skid_0,     skid_1,     skid_b1;

  assign img_dout0 = skid_vld_0  ? skid_0  : cap_0;
  assign img_dout1 = skid_vld_1  ? skid_1  : cap_1;
  assign b1_dout1  = skid_vld_b1 ? skid_b1 : cap_b1;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_d1_0     <= 1'b0; rd_d1_1     <= 1'b0; rd_d1_b1    <= 1'b0;
      s1_vld_0    <= 1'b0; s1_vld_1    <= 1'b0; s1_vld_b1   <= 1'b0;
      s2_vld_0    <= 1'b0; s2_vld_1    <= 1'b0; s2_vld_b1   <= 1'b0;
      skid_vld_0  <= 1'b0; skid_vld_1  <= 1'b0; skid_vld_b1 <= 1'b0;
    end else if (job_clear) begin
      rd_d1_0     <= 1'b0; rd_d1_1     <= 1'b0; rd_d1_b1    <= 1'b0;
      s1_vld_0    <= 1'b0; s1_vld_1    <= 1'b0; s1_vld_b1   <= 1'b0;
      s2_vld_0    <= 1'b0; s2_vld_1    <= 1'b0; s2_vld_b1   <= 1'b0;
      skid_vld_0  <= 1'b0; skid_vld_1  <= 1'b0; skid_vld_b1 <= 1'b0;
    end else begin
      rd_d1_0  <= b0_rd0_act;
      rd_d1_1  <= b0_rd1_act;
      rd_d1_b1 <= b1_rd1_act;

      if (en) begin
        s2_vld_0    <= s1_vld_0;
        s2_vld_1    <= s1_vld_1;
        s2_vld_b1   <= s1_vld_b1;
        s1_vld_0    <= img_rd0_en & ~img_wr_en;
        s1_vld_1    <= img_rd1_en;
        s1_vld_b1   <= b1_rd1_en;
        skid_vld_0  <= 1'b0;
        skid_vld_1  <= 1'b0;
        skid_vld_b1 <= 1'b0;
      end else begin
        if (rd_d1_0  && s2_vld_0)  skid_vld_0  <= 1'b1;
        if (rd_d1_1  && s2_vld_1)  skid_vld_1  <= 1'b1;
        if (rd_d1_b1 && s2_vld_b1) skid_vld_b1 <= 1'b1;
      end
    end
  end

  always @(posedge clk) begin
    if (rd_d1_0)  cap_0  <= raw_dout0_b0;
    if (rd_d1_1)  cap_1  <= raw_dout1_b0;
    if (rd_d1_b1) cap_b1 <= raw_dout1_b1;

    if (!en) begin
      if (rd_d1_0  && s2_vld_0)  skid_0  <= cap_0;
      if (rd_d1_1  && s2_vld_1)  skid_1  <= cap_1;
      if (rd_d1_b1 && s2_vld_b1) skid_b1 <= cap_b1;
    end
  end

endmodule
`undef SRAM_USE_PDK_ICG
