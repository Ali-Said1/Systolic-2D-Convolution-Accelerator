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
//   - Active-high wmask0[3:0] passed directly.
//
// Port 1 (read-only, driven by pixel_serializer, frozen when en == 0):
//   - Active-low csb1 = ~(en & rd_en) idles Port 1 during stalls & unused cycles.
//   - 1-entry dout1 skid register per macro captures the 1-cycle-latency returning
//     word on the stall 0->1 edge (only when a read was issued on the prior cycle,
//     preventing X-capture) and replays it on the 1->0 resume cycle while Port 1
//     simultaneously fetches the waiting next address.
//
// Verilog-2005 compliant. Flip-flops: 1 (stall_d) + 3 (rd_d1) + 3 (skid_vld)
//                                     + 96 (3 x 32b skid data) = 103 FFs.

`timescale 1ns/1ps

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
  // 3x 1 KB Sky130 PDK SRAM Macros (256 x 32, 1rw1r)
  // --------------------------------------------------------------------------
  sky130_sram_1kbyte_1rw1r_32x256_8 u_img_bank0 (
    .clk0   (clk),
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
    .clk0   (clk),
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
    .clk0   (clk),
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
  // 1-Entry Port-1 dout1 Back-Pressure Skid Registers (103 FFs total)
  // --------------------------------------------------------------------------
  reg        stall_d;
  reg        rd_d1_b0, rd_d1_b1, rd_d1_ker;
  reg        skid_vld_b0, skid_vld_b1, skid_vld_ker;
  reg [31:0] skid_b0, skid_b1, skid_ker;

  assign img_dout_b0 = skid_vld_b0  ? skid_b0  : raw_dout1_b0;
  assign img_dout_b1 = skid_vld_b1  ? skid_b1  : raw_dout1_b1;
  assign ker_dout    = skid_vld_ker ? skid_ker : raw_dout1_ker;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      stall_d      <= 1'b0;
      rd_d1_b0     <= 1'b0;
      rd_d1_b1     <= 1'b0;
      rd_d1_ker    <= 1'b0;
      skid_vld_b0  <= 1'b0;
      skid_vld_b1  <= 1'b0;
      skid_vld_ker <= 1'b0;
      skid_b0      <= 32'd0;
      skid_b1      <= 32'd0;
      skid_ker     <= 32'd0;
    end else if (job_clear) begin
      stall_d      <= 1'b0;
      rd_d1_b0     <= 1'b0;
      rd_d1_b1     <= 1'b0;
      rd_d1_ker    <= 1'b0;
      skid_vld_b0  <= 1'b0;
      skid_vld_b1  <= 1'b0;
      skid_vld_ker <= 1'b0;
      skid_b0      <= 32'd0;
      skid_b1      <= 32'd0;
      skid_ker     <= 32'd0;
    end else begin
      stall_d <= ~en;

      if (en) begin
        // Pipeline advances: consume live or skid word, track newly issued reads.
        rd_d1_b0     <= img_rd_en_b0;
        rd_d1_b1     <= img_rd_en_b1;
        rd_d1_ker    <= ker_rd_en;
        skid_vld_b0  <= 1'b0;
        skid_vld_b1  <= 1'b0;
        skid_vld_ker <= 1'b0;
      end else if (!stall_d) begin
        // Rising edge of stall (0->1): latch returning dout1 only if read was active.
        if (rd_d1_b0) begin
          skid_vld_b0 <= 1'b1;
          skid_b0     <= raw_dout1_b0;
        end
        if (rd_d1_b1) begin
          skid_vld_b1 <= 1'b1;
          skid_b1     <= raw_dout1_b1;
        end
        if (rd_d1_ker) begin
          skid_vld_ker <= 1'b1;
          skid_ker     <= raw_dout1_ker;
        end
      end
    end
  end

endmodule
