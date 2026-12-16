// sram_subsystem.v - 3x 1KB Sky130 OpenRAM Wrapper & Port-1 Skid Registers
//
// Instantiates three 256x32 (1 KB) 1rw1r PDK SRAM macros (3 KB total Base):
//   1. u_img_bank0 : 32-row circular Image Bank 0 (col[3] == 0)
//   2. u_img_bank1 : 32-row circular Image Bank 1 (col[3] == 1)
//   3. u_ker_sram  : Kernel weight memory (up to 16x16 = 64 words, addr 0..63)
//
// Macro choice: sky130_sram_1kbyte_1rw1r_32x256_8 (vs sram_1rw1r_32_256_8_sky130)
//   - Half the .lib internal clock power (9.59 vs 19.03 pJ/edge on clk0 & clk1)
//   - Faster access/setup (0.339 vs 0.449 ns; 0.103 vs 0.165 ns)
//   - Native Sky130 vccd1/vssd1 power pins & clean .lib (no phantom wmask1 bus)
//   - Safe T_HOLD=1 ns in Verilog model (avoids zero-delay dout1=32'bx race)
//
// Port 0 (write-only, driven by input_aligner, active even during global_stall):
//   - Active-low csb0/web0 idle-gated when no write is active.
//   - clk0 gated via sky130_fd_sc_hd__dlclkp_4 (GATE = ~csb0) under SYNTHESIS/__librelane__.
//   - Active-high wmask0[3:0] passed directly.
//
// Port 1 (read-only, driven by pixel_serializer, frozen when en == 0):
//   - clk1 stays un-gated to preserve the critical setup path.
//   - Active-low csb1 = ~(en & rd_en) idles Port 1 during stalls & unused cycles.
//   - Dedicated posedge capture register (`cap_*`, fanout=1 on OpenRAM falling-edge
//     `dout1`) decouples the half-cycle macro boundary from downstream muxes,
//     followed by a 1-entry full-cycle skid register (`skid_*`) for 2-cycle-latency
//     elastic back-pressure without X-capture (Guthaus et al., OpenRAM ICCAD '16;
//     Genc et al., Gemmini arXiv:1911.09925).
//
// Verilog-2005 compliant. Flip-flops: 12 (rd_d1/s1_vld/s2_vld/skid_vld x 3)
//                                     + 96 (3 x 32b cap) + 96 (3 x 32b skid) = 204 FFs.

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

  // Port 0: Kernel write (from input_aligner, active-HIGH)
  input  wire        ker_wr_en,
  input  wire [7:0]  ker_wr_addr,
  input  wire [31:0] ker_wr_data,
  input  wire [3:0]  ker_wr_wmask,

  // Port 0: Image write (from input_aligner, active-HIGH)
  input  wire        img_wr_en,
  input  wire        img_wr_bank,     // 0 -> Bank 0 (col[3]==0), 1 -> Bank 1 (col[3]==1)
  input  wire [7:0]  img_wr_addr,
  input  wire [31:0] img_wr_data,
  input  wire [3:0]  img_wr_wmask,

  // Port 1: Image dual-bank read (to/from pixel_serializer, active-HIGH)
  input  wire        img_rd_en_b0,
  input  wire [7:0]  img_rd_addr_b0,
  input  wire        img_rd_en_b1,
  input  wire [7:0]  img_rd_addr_b1,
  output wire [31:0] img_dout_b0,
  output wire [31:0] img_dout_b1,

  // Port 1: Kernel read (to/from pixel_serializer, active-HIGH)
  input  wire        ker_rd_en,
  input  wire [7:0]  ker_rd_addr,
  output wire [31:0] ker_dout
);

  // --------------------------------------------------------------------------
  // Active-LOW macro control signals (idle-gated to cut dynamic power & avoid
  // spurious OpenRAM simultaneous-access warnings)
  // --------------------------------------------------------------------------
  wire b0_wr_act = img_wr_en & ~img_wr_bank;
  wire b1_wr_act = img_wr_en &  img_wr_bank;
  wire k_wr_act  = ker_wr_en;

  wire b0_csb0 = ~b0_wr_act;
  wire b0_web0 = ~b0_wr_act;
  wire b1_csb0 = ~b1_wr_act;
  wire b1_web0 = ~b1_wr_act;
  wire k_csb0  = ~k_wr_act;
  wire k_web0  = ~k_wr_act;

  wire b0_csb1 = ~(en & img_rd_en_b0);
  wire b1_csb1 = ~(en & img_rd_en_b1);
  wire k_csb1  = ~(en & ker_rd_en);

  wire [31:0] raw_dout1_b0;
  wire [31:0] raw_dout1_b1;
  wire [31:0] raw_dout1_ker;

  // --------------------------------------------------------------------------
  // Write-Port clk0 Integrated Clock Gating (clk1 remains un-gated)
  // --------------------------------------------------------------------------
  wire b0_clk0;
  wire b1_clk0;
  wire k_clk0;

`ifdef SRAM_USE_PDK_ICG
  sky130_fd_sc_hd__dlclkp_4 u_icg_b0_clk0 (
    .CLK  (clk),
    .GATE (b0_wr_act),
    .GCLK (b0_clk0)
  );
  sky130_fd_sc_hd__dlclkp_4 u_icg_b1_clk0 (
    .CLK  (clk),
    .GATE (b1_wr_act),
    .GCLK (b1_clk0)
  );
  sky130_fd_sc_hd__dlclkp_4 u_icg_k_clk0 (
    .CLK  (clk),
    .GATE (k_wr_act),
    .GCLK (k_clk0)
  );
`else
  reg b0_wr_lat;
  reg b1_wr_lat;
  reg k_wr_lat;
  initial begin
    b0_wr_lat = 1'b0;
    b1_wr_lat = 1'b0;
    k_wr_lat  = 1'b0;
  end
  always @(clk or b0_wr_act or b1_wr_act or k_wr_act) begin
    if (!clk) begin
      b0_wr_lat <= b0_wr_act;
      b1_wr_lat <= b1_wr_act;
      k_wr_lat  <= k_wr_act;
    end
  end
  assign b0_clk0 = clk & b0_wr_lat;
  assign b1_clk0 = clk & b1_wr_lat;
  assign k_clk0  = clk & k_wr_lat;
`endif

  // --------------------------------------------------------------------------
  // 3x 1 KB Sky130 PDK SRAM Macros (256 x 32, 1rw1r)
  // --------------------------------------------------------------------------
  sky130_sram_1kbyte_1rw1r_32x256_8 u_img_bank0 (
    .clk0   (b0_clk0),
    .csb0   (b0_csb0),
    .web0   (b0_web0),
    .wmask0 (img_wr_wmask),
    .addr0  (img_wr_addr),
    .din0   (img_wr_data),
    .dout0  (),
    .clk1   (clk),
    .csb1   (b0_csb1),
    .addr1  (img_rd_addr_b0),
    .dout1  (raw_dout1_b0)
  );

  sky130_sram_1kbyte_1rw1r_32x256_8 u_img_bank1 (
    .clk0   (b1_clk0),
    .csb0   (b1_csb0),
    .web0   (b1_web0),
    .wmask0 (img_wr_wmask),
    .addr0  (img_wr_addr),
    .din0   (img_wr_data),
    .dout0  (),
    .clk1   (clk),
    .csb1   (b1_csb1),
    .addr1  (img_rd_addr_b1),
    .dout1  (raw_dout1_b1)
  );

  sky130_sram_1kbyte_1rw1r_32x256_8 u_ker_sram (
    .clk0   (k_clk0),
    .csb0   (k_csb0),
    .web0   (k_web0),
    .wmask0 (ker_wr_wmask),
    .addr0  (ker_wr_addr),
    .din0   (ker_wr_data),
    .dout0  (),
    .clk1   (clk),
    .csb1   (k_csb1),
    .addr1  (ker_rd_addr),
    .dout1  (raw_dout1_ker)
  );

  // --------------------------------------------------------------------------
  // Dedicated Port-1 Posedge Capture + Full-Cycle Skid Registers (204 FFs total)
  //   - raw_dout1_* drives ONLY cap_* (zero combinational muxes on half-cycle path).
  //   - rd_d1_* tracks physical SRAM reads (unconditional) so cap_* always captures
  //     returning words even on en 1->0.
  //   - s1_vld / s2_vld track pipeline-aligned valid words so skid_* saves unconsumed
  //     cap_* on stall without clobbering or capturing X.
  // --------------------------------------------------------------------------
  reg        rd_d1_b0,    rd_d1_b1,    rd_d1_ker;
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
      rd_d1_b0     <= 1'b0;
      rd_d1_b1     <= 1'b0;
      rd_d1_ker    <= 1'b0;
      s1_vld_b0    <= 1'b0;
      s1_vld_b1    <= 1'b0;
      s1_vld_ker   <= 1'b0;
      s2_vld_b0    <= 1'b0;
      s2_vld_b1    <= 1'b0;
      s2_vld_ker   <= 1'b0;
      skid_vld_b0  <= 1'b0;
      skid_vld_b1  <= 1'b0;
      skid_vld_ker <= 1'b0;
    end else if (job_clear) begin
      rd_d1_b0     <= 1'b0;
      rd_d1_b1     <= 1'b0;
      rd_d1_ker    <= 1'b0;
      s1_vld_b0    <= 1'b0;
      s1_vld_b1    <= 1'b0;
      s1_vld_ker   <= 1'b0;
      s2_vld_b0    <= 1'b0;
      s2_vld_b1    <= 1'b0;
      s2_vld_ker   <= 1'b0;
      skid_vld_b0  <= 1'b0;
      skid_vld_b1  <= 1'b0;
      skid_vld_ker <= 1'b0;
    end else begin
      // Track physical Port-1 reads issued on this edge (unconditional)
      rd_d1_b0  <= en & img_rd_en_b0;
      rd_d1_b1  <= en & img_rd_en_b1;
      rd_d1_ker <= en & ker_rd_en;

      if (en) begin
        // Pipeline advances: consume skid or cap, advance valid pipeline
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
        // Stalled while an in-flight read lands in cap_*: save unconsumed cap_* to skid_*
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
    if (rd_d1_ker) cap_ker <= raw_dout1_ker;

    if (!en) begin
      if (rd_d1_b0  && s2_vld_b0)  skid_b0  <= cap_b0;
      if (rd_d1_b1  && s2_vld_b1)  skid_b1  <= cap_b1;
      if (rd_d1_ker && s2_vld_ker) skid_ker <= cap_ker;
    end
  end

endmodule
`undef SRAM_USE_PDK_ICG
