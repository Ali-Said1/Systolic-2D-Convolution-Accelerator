// tb_sram_subsystem.v - Self-checking unit testbench for rtl/sram_subsystem.v
//
// Compiles and simulates directly against the Sky130 PDK OpenRAM Verilog model:
//   sky130_sram_1kbyte_1rw1r_32x256_8.v
//
// Tests covered:
//   T1: Kernel SRAM full write (0..63), partial wmask0 byte writes, full readback
//   T2: Image Bank 0 & Bank 1 full 256-word writes + simultaneous 64-bit dual-bank read
//   T3: Simultaneous Port-0 write (row r_w) + Port-1 dual-bank read (row r_r != r_w)
//   T4: Back-pressure skid stress (1/2/5/20-cyc & alternating 1-0-1-0 stalls while Port 0
//       continues writing) - verifies zero dropped, zero duplicated, zero X words
//   T5: Sparse Kernel Port-1 reads (1/4 duty cycle) across random stalls - verifies
//       rd_d1 gating prevents X-capture into skid_ker
//   T6: Synchronous job_clear mid-stall + clean post-clear recovery

`timescale 1ns/1ps

module tb_sram_subsystem;

  reg         clk;
  reg         rst_n;
  reg         en;
  reg         job_clear;

  reg         ker_wr_en;
  reg  [7:0]  ker_wr_addr;
  reg  [31:0] ker_wr_data;
  reg  [3:0]  ker_wr_wmask;

  reg         img_wr_en;
  reg         img_wr_bank;
  reg  [7:0]  img_wr_addr;
  reg  [31:0] img_wr_data;
  reg  [3:0]  img_wr_wmask;

  reg         img_rd_en_b0;
  reg  [7:0]  img_rd_addr_b0;
  reg         img_rd_en_b1;
  reg  [7:0]  img_rd_addr_b1;
  wire [31:0] img_dout_b0;
  wire [31:0] img_dout_b1;

  reg         ker_rd_en;
  reg  [7:0]  ker_rd_addr;
  wire [31:0] ker_dout;

  sram_subsystem dut (
    .clk            (clk),
    .rst_n          (rst_n),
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

  // 10 ns clock (matches tb_conv_accel.v; OpenRAM DELAY=3 ns, T_HOLD=1 ns)
  initial clk = 1'b0;
  always #5 clk = ~clk;

  // Golden shadow arrays
  reg [31:0] g_ker [0:255];
  reg [31:0] g_b0  [0:255];
  reg [31:0] g_b1  [0:255];

  integer err_cnt;
  integer seed;

  function [31:0] pat_word;
    input [7:0] tag;
    input [7:0] addr;
    begin
      pat_word = {tag, addr, (tag ^ addr), (addr + 8'h5A)};
    end
  endfunction

  task idle_inputs;
    begin
      en             = 1'b1;
      job_clear      = 1'b0;
      ker_wr_en      = 1'b0;
      ker_wr_addr    = 8'd0;
      ker_wr_data    = 32'd0;
      ker_wr_wmask   = 4'b0000;
      img_wr_en      = 1'b0;
      img_wr_bank    = 1'b0;
      img_wr_addr    = 8'd0;
      img_wr_data    = 32'd0;
      img_wr_wmask   = 4'b0000;
      img_rd_en_b0   = 1'b0;
      img_rd_addr_b0 = 8'd0;
      img_rd_en_b1   = 1'b0;
      img_rd_addr_b1 = 8'd0;
      ker_rd_en      = 1'b0;
      ker_rd_addr    = 8'd0;
    end
  endtask

  task apply_reset;
    begin
      @(negedge clk);
      rst_n = 1'b0;
      idle_inputs();
      repeat (3) @(negedge clk);
      rst_n = 1'b1;
      @(negedge clk);
    end
  endtask

  task write_ker;
    input [7:0]  addr;
    input [31:0] data;
    input [3:0]  wmask;
    begin
      ker_wr_en    = 1'b1;
      ker_wr_addr  = addr;
      ker_wr_data  = data;
      ker_wr_wmask = wmask;
      @(posedge clk);
      if (wmask[0]) g_ker[addr][7:0]   = data[7:0];
      if (wmask[1]) g_ker[addr][15:8]  = data[15:8];
      if (wmask[2]) g_ker[addr][23:16] = data[23:16];
      if (wmask[3]) g_ker[addr][31:24] = data[31:24];
      @(negedge clk);
      ker_wr_en    = 1'b0;
      ker_wr_wmask = 4'b0000;
    end
  endtask

  task write_img;
    input        bank;
    input [7:0]  addr;
    input [31:0] data;
    input [3:0]  wmask;
    begin
      img_wr_en    = 1'b1;
      img_wr_bank  = bank;
      img_wr_addr  = addr;
      img_wr_data  = data;
      img_wr_wmask = wmask;
      @(posedge clk);
      if (!bank) begin
        if (wmask[0]) g_b0[addr][7:0]   = data[7:0];
        if (wmask[1]) g_b0[addr][15:8]  = data[15:8];
        if (wmask[2]) g_b0[addr][23:16] = data[23:16];
        if (wmask[3]) g_b0[addr][31:24] = data[31:24];
      end else begin
        if (wmask[0]) g_b1[addr][7:0]   = data[7:0];
        if (wmask[1]) g_b1[addr][15:8]  = data[15:8];
        if (wmask[2]) g_b1[addr][23:16] = data[23:16];
        if (wmask[3]) g_b1[addr][31:24] = data[31:24];
      end
      @(negedge clk);
      img_wr_en    = 1'b0;
      img_wr_wmask = 4'b0000;
    end
  endtask

  // --------------------------------------------------------------------------
  // T1: Kernel SRAM write (0..63), partial wmask0 tests, pipelined readback
  // --------------------------------------------------------------------------
  task test_t1_kernel;
    integer i, prev_err;
    begin
      prev_err = err_cnt;
      for (i = 0; i < 64; i = i + 1) begin
        write_ker(i[7:0], pat_word(8'hA1, i[7:0]), 4'b1111);
      end
      // Partial byte-mask updates on addresses 3, 17, 63
      write_ker(8'd3,  32'h0000_00EE, 4'b0001);
      write_ker(8'd17, 32'h00CC_BB00, 4'b0110);
      write_ker(8'd63, 32'hDD00_AA00, 4'b1010);

      // Pipelined Port-1 readback: issue addr i on cycle i, sample dout on posedge i+1
      for (i = 0; i <= 64; i = i + 1) begin
        if (i < 64) begin
          ker_rd_en   = 1'b1;
          ker_rd_addr = i[7:0];
        end else begin
          ker_rd_en   = 1'b0;
          ker_rd_addr = 8'd0;
        end
        @(posedge clk);
        if (i > 0) begin
          if (ker_dout !== g_ker[i - 1]) begin
            $display("[FAIL] T1 ker addr=%0d got=0x%08x exp=0x%08x",
                     i - 1, ker_dout, g_ker[i - 1]);
            err_cnt = err_cnt + 1;
          end
        end
        @(negedge clk);
      end

      if (err_cnt == prev_err)
        $display("[PASS] T1: Kernel SRAM 64-word write, partial wmask0, & pipelined readback");
    end
  endtask

  // --------------------------------------------------------------------------
  // T2: Full 256-word Image Bank 0 & Bank 1 write + simultaneous 64b readback
  // --------------------------------------------------------------------------
  task test_t2_dual_bank;
    integer i, prev_err;
    begin
      prev_err = err_cnt;
      for (i = 0; i < 256; i = i + 1) begin
        write_img(1'b0, i[7:0], pat_word(8'hB0, i[7:0]), 4'b1111);
        write_img(1'b1, i[7:0], pat_word(8'hB1, i[7:0]), 4'b1111);
      end

      // Read both banks in parallel with different addresses
      for (i = 0; i <= 256; i = i + 1) begin
        if (i < 256) begin
          img_rd_en_b0   = 1'b1;
          img_rd_addr_b0 = i[7:0];
          img_rd_en_b1   = 1'b1;
          img_rd_addr_b1 = 8'd255 - i[7:0];
        end else begin
          img_rd_en_b0   = 1'b0;
          img_rd_en_b1   = 1'b0;
        end
        @(posedge clk);
        if (i > 0) begin
          if (img_dout_b0 !== g_b0[i - 1]) begin
            $display("[FAIL] T2 b0 addr=%0d got=0x%08x exp=0x%08x",
                     i - 1, img_dout_b0, g_b0[i - 1]);
            err_cnt = err_cnt + 1;
          end
          if (img_dout_b1 !== g_b1[255 - (i - 1)]) begin
            $display("[FAIL] T2 b1 addr=%0d got=0x%08x exp=0x%08x",
                     255 - (i - 1), img_dout_b1, g_b1[255 - (i - 1)]);
            err_cnt = err_cnt + 1;
          end
        end
        @(negedge clk);
      end

      if (err_cnt == prev_err)
        $display("[PASS] T2: Full 2x256 Image Bank 0/1 write & simultaneous 64-bit readback");
    end
  endtask

  // --------------------------------------------------------------------------
  // T3: Simultaneous Port-0 write (rows 16..23) + Port-1 read (rows 0..7)
  // --------------------------------------------------------------------------
  task test_t3_simul_rw;
    integer i, prev_err;
    reg [7:0] wr_a, rd_a;
    reg       wr_bk;
    reg [31:0] wr_d;
    begin
      prev_err = err_cnt;
      for (i = 0; i <= 64; i = i + 1) begin
        if (i < 64) begin
          // Write circular rows 16..23 (addr 128..191) alternating banks
          wr_bk = i[0];
          wr_a  = 8'd128 + i[7:0];
          wr_d  = pat_word(wr_bk ? 8'hC1 : 8'hC0, wr_a);
          img_wr_en    = 1'b1;
          img_wr_bank  = wr_bk;
          img_wr_addr  = wr_a;
          img_wr_data  = wr_d;
          img_wr_wmask = 4'b1111;

          // Simultaneously read rows 0..7 (addr 0..63) on both banks
          rd_a           = i[7:0];
          img_rd_en_b0   = 1'b1;
          img_rd_addr_b0 = rd_a;
          img_rd_en_b1   = 1'b1;
          img_rd_addr_b1 = rd_a;
        end else begin
          img_wr_en    = 1'b0;
          img_wr_wmask = 4'b0000;
          img_rd_en_b0 = 1'b0;
          img_rd_en_b1 = 1'b0;
        end

        @(posedge clk);
        if (i < 64) begin
          if (!wr_bk) g_b0[wr_a] = wr_d;
          else        g_b1[wr_a] = wr_d;
        end
        if (i > 0) begin
          if (img_dout_b0 !== g_b0[i - 1]) begin
            $display("[FAIL] T3 simul b0 addr=%0d got=0x%08x exp=0x%08x",
                     i - 1, img_dout_b0, g_b0[i - 1]);
            err_cnt = err_cnt + 1;
          end
          if (img_dout_b1 !== g_b1[i - 1]) begin
            $display("[FAIL] T3 simul b1 addr=%0d got=0x%08x exp=0x%08x",
                     i - 1, img_dout_b1, g_b1[i - 1]);
            err_cnt = err_cnt + 1;
          end
        end
        @(negedge clk);
      end

      // Read back the newly written rows 16..23 to verify writes succeeded cleanly
      for (i = 0; i <= 64; i = i + 1) begin
        if (i < 64) begin
          img_rd_en_b0   = 1'b1;
          img_rd_addr_b0 = 8'd128 + i[7:0];
          img_rd_en_b1   = 1'b1;
          img_rd_addr_b1 = 8'd128 + i[7:0];
        end else begin
          img_rd_en_b0 = 1'b0;
          img_rd_en_b1 = 1'b0;
        end
        @(posedge clk);
        if (i > 0) begin
          if (img_dout_b0 !== g_b0[128 + i - 1]) begin
            $display("[FAIL] T3 verify b0 addr=%0d got=0x%08x exp=0x%08x",
                     128 + i - 1, img_dout_b0, g_b0[128 + i - 1]);
            err_cnt = err_cnt + 1;
          end
          if (img_dout_b1 !== g_b1[128 + i - 1]) begin
            $display("[FAIL] T3 verify b1 addr=%0d got=0x%08x exp=0x%08x",
                     128 + i - 1, img_dout_b1, g_b1[128 + i - 1]);
            err_cnt = err_cnt + 1;
          end
        end
        @(negedge clk);
      end

      if (err_cnt == prev_err)
        $display("[PASS] T3: Simultaneous Port-0 write + Port-1 dual-bank read (zero corruption)");
    end
  endtask

  // --------------------------------------------------------------------------
  // T4: Heavy Back-Pressure Skid Stress (directed 1/2/5/20/1-0-1-0 + random
  //     stalls while Port 0 keeps writing to disjoint circular rows)
  // --------------------------------------------------------------------------
  task test_t4_skid_stress;
    integer req_idx, ret_idx, stall_rem, cyc, prev_err;
    integer total_reqs;
    reg [7:0]  wr_a;
    reg [31:0] wr_d;
    reg        wr_bk;
    begin
      prev_err   = err_cnt;
      total_reqs = 128; // reads addr 0..127 across B0, B1, and addr[5:0] on Ker
      req_idx    = 0;
      ret_idx    = -1;
      stall_rem  = 0;
      cyc        = 0;

      while (ret_idx < total_reqs) begin
        // Decide stall (en = 0) pattern: directed edge cases then pseudo-random
        if (stall_rem > 0) begin
          en        = 1'b0;
          stall_rem = stall_rem - 1;
        end else if (cyc == 4) begin
          en = 1'b0; stall_rem = 0;   // 1-cycle stall
        end else if (cyc == 8) begin
          en = 1'b0; stall_rem = 1;   // 2-cycle stall
        end else if (cyc == 13) begin
          en = 1'b0; stall_rem = 4;   // 5-cycle stall
        end else if (cyc == 22) begin
          en = 1'b0; stall_rem = 19;  // 20-cycle stall
        end else if ((cyc >= 46) && (cyc <= 56) && (cyc[0] == 1'b0)) begin
          en = 1'b0; stall_rem = 0;   // alternating 1-0-1-0 single-cycle stalls!
        end else if (cyc > 60) begin
          seed = seed * 32'd1103515245 + 32'd12345;
          if (seed[3:0] < 4'd5) begin
            en        = 1'b0;
            stall_rem = seed[5:4];    // random 1..4 cycle stall
          end else begin
            en = 1'b1;
          end
        end else begin
          en = 1'b1;
        end

        // Drive Port-1 addresses (held steady while en == 0, matching pixel_serializer)
        if (req_idx < total_reqs) begin
          img_rd_en_b0   = 1'b1;
          img_rd_addr_b0 = req_idx[7:0];
          img_rd_en_b1   = 1'b1;
          img_rd_addr_b1 = req_idx[7:0];
          ker_rd_en      = 1'b1;
          ker_rd_addr    = {2'b00, req_idx[5:0]};
        end else begin
          img_rd_en_b0 = 1'b0;
          img_rd_en_b1 = 1'b0;
          ker_rd_en    = 1'b0;
        end

        // Port 0 keeps writing to disjoint rows (addr 192..255) EVEN WHILE STALLED!
        wr_bk        = cyc[0];
        wr_a         = 8'd192 + cyc[5:0];
        wr_d         = pat_word(8'hD0 + cyc[3:0], wr_a);
        img_wr_en    = 1'b1;
        img_wr_bank  = wr_bk;
        img_wr_addr  = wr_a;
        img_wr_data  = wr_d;
        img_wr_wmask = 4'b1111;

        @(posedge clk);
        // Port 0 always commits regardless of en
        if (!wr_bk) g_b0[wr_a] = wr_d;
        else        g_b1[wr_a] = wr_d;

        // When en == 1, consumer latches returning word for ret_idx
        if (en) begin
          if ((ret_idx >= 0) && (ret_idx < total_reqs)) begin
            if (img_dout_b0 !== g_b0[ret_idx]) begin
              $display("[FAIL] T4 skid b0 idx=%0d cyc=%0d got=0x%08x exp=0x%08x",
                       ret_idx, cyc, img_dout_b0, g_b0[ret_idx]);
              err_cnt = err_cnt + 1;
            end
            if (img_dout_b1 !== g_b1[ret_idx]) begin
              $display("[FAIL] T4 skid b1 idx=%0d cyc=%0d got=0x%08x exp=0x%08x",
                       ret_idx, cyc, img_dout_b1, g_b1[ret_idx]);
              err_cnt = err_cnt + 1;
            end
            if (ker_dout !== g_ker[ret_idx & 63]) begin
              $display("[FAIL] T4 skid ker idx=%0d cyc=%0d got=0x%08x exp=0x%08x",
                       ret_idx, cyc, ker_dout, g_ker[ret_idx & 63]);
              err_cnt = err_cnt + 1;
            end
          end
          ret_idx = req_idx;
          if (req_idx < total_reqs) req_idx = req_idx + 1;
          else                      ret_idx = total_reqs; // finished last return
        end

        @(negedge clk);
        cyc = cyc + 1;
      end

      idle_inputs();

      // Confirm Port-0 writes issued during stalls actually landed in SRAM
      for (req_idx = 0; req_idx <= 64; req_idx = req_idx + 1) begin
        if (req_idx < 64) begin
          img_rd_en_b0   = 1'b1;
          img_rd_addr_b0 = 8'd192 + req_idx[7:0];
          img_rd_en_b1   = 1'b1;
          img_rd_addr_b1 = 8'd192 + req_idx[7:0];
        end else begin
          img_rd_en_b0 = 1'b0;
          img_rd_en_b1 = 1'b0;
        end
        @(posedge clk);
        if (req_idx > 0) begin
          if (img_dout_b0 !== g_b0[192 + req_idx - 1]) begin
            $display("[FAIL] T4 stall-write b0 addr=%0d got=0x%08x exp=0x%08x",
                     192 + req_idx - 1, img_dout_b0, g_b0[192 + req_idx - 1]);
            err_cnt = err_cnt + 1;
          end
          if (img_dout_b1 !== g_b1[192 + req_idx - 1]) begin
            $display("[FAIL] T4 stall-write b1 addr=%0d got=0x%08x exp=0x%08x",
                     192 + req_idx - 1, img_dout_b1, g_b1[192 + req_idx - 1]);
            err_cnt = err_cnt + 1;
          end
        end
        @(negedge clk);
      end

      if (err_cnt == prev_err)
        $display("[PASS] T4: Back-pressure skid stress (1/2/5/20/1-0-1-0/random stalls + Port-0 writes)");
    end
  endtask

  // --------------------------------------------------------------------------
  // T5: Sparse 1/4-duty Kernel Port-1 reads across random stalls (X-safety)
  // --------------------------------------------------------------------------
  task test_t5_sparse_ker_x_safety;
    integer step, ret_vld, ret_addr, prev_err;
    begin
      prev_err = err_cnt;
      step     = 0;
      ret_vld  = 0;
      ret_addr = 0;

      while (step < 120) begin
        seed = seed * 32'd1103515245 + 32'd12345;
        en   = (seed[3:0] >= 4'd5); // ~69% enabled, ~31% stalled

        // Issue ker_rd_en only every 4th active step (75% idle like pixel_serializer)
        ker_rd_en   = (step[1:0] == 2'd0);
        ker_rd_addr = {2'b00, step[7:2]};

        @(posedge clk);
        // Internal skid_ker must NEVER contain X on any cycle!
        if (^dut.skid_ker === 1'bx) begin
          $display("[FAIL] T5: skid_ker captured X at step=%0d!", step);
          err_cnt = err_cnt + 1;
        end
        if (en) begin
          if (ret_vld && (ker_dout !== g_ker[ret_addr])) begin
            $display("[FAIL] T5 sparse ker addr=%0d got=0x%08x exp=0x%08x",
                     ret_addr, ker_dout, g_ker[ret_addr]);
            err_cnt = err_cnt + 1;
          end
          ret_vld  = ker_rd_en;
          ret_addr = ker_rd_addr;
          step     = step + 1;
        end
        @(negedge clk);
      end

      idle_inputs();
      if (err_cnt == prev_err)
        $display("[PASS] T5: Sparse 1/4-duty Kernel reads across stalls (zero X-capture in skid_ker)");
    end
  endtask

  // --------------------------------------------------------------------------
  // T6: Synchronous job_clear mid-stall + clean post-clear recovery
  // --------------------------------------------------------------------------
  task test_t6_job_clear;
    integer prev_err;
    begin
      prev_err = err_cnt;
      // Issue a read, then stall so skid_vld_b0/b1/ker all become 1
      en             = 1'b1;
      img_rd_en_b0   = 1'b1; img_rd_addr_b0 = 8'd5;
      img_rd_en_b1   = 1'b1; img_rd_addr_b1 = 8'd6;
      ker_rd_en      = 1'b1; ker_rd_addr    = 8'd7;
      @(posedge clk);
      @(negedge clk);

      // Stall 1 cycle to populate skid registers
      en = 1'b0;
      @(posedge clk);
      @(negedge clk);

      if (!dut.skid_vld_b0 || !dut.skid_vld_b1 || !dut.skid_vld_ker) begin
        $display("[FAIL] T6: expected all skid_vld=1 before job_clear");
        err_cnt = err_cnt + 1;
      end

      // Assert job_clear while en=0
      job_clear    = 1'b1;
      img_rd_en_b0 = 1'b0;
      img_rd_en_b1 = 1'b0;
      ker_rd_en    = 1'b0;
      @(posedge clk);
      @(negedge clk);

      if (dut.skid_vld_b0 || dut.skid_vld_b1 || dut.skid_vld_ker || dut.stall_d) begin
        $display("[FAIL] T6: job_clear failed to clear skid state");
        err_cnt = err_cnt + 1;
      end

      // Immediately resume with a fresh read
      job_clear      = 1'b0;
      en             = 1'b1;
      img_rd_en_b0   = 1'b1; img_rd_addr_b0 = 8'd20;
      img_rd_en_b1   = 1'b1; img_rd_addr_b1 = 8'd21;
      ker_rd_en      = 1'b1; ker_rd_addr    = 8'd22;
      @(posedge clk);
      @(negedge clk);
      img_rd_en_b0 = 1'b0; img_rd_en_b1 = 1'b0; ker_rd_en = 1'b0;

      @(posedge clk);
      if (img_dout_b0 !== g_b0[20] || img_dout_b1 !== g_b1[21] || ker_dout !== g_ker[22]) begin
        $display("[FAIL] T6 post-clear read mismatch: b0=%h(%h) b1=%h(%h) ker=%h(%h)",
                 img_dout_b0, g_b0[20], img_dout_b1, g_b1[21], ker_dout, g_ker[22]);
        err_cnt = err_cnt + 1;
      end
      @(negedge clk);

      if (err_cnt == prev_err)
        $display("[PASS] T6: Synchronous job_clear mid-stall & clean recovery");
    end
  endtask

  initial begin
    err_cnt = 0;
    seed    = 32'h519A_821A;
    apply_reset();

    test_t1_kernel();
    test_t2_dual_bank();
    test_t3_simul_rw();
    test_t4_skid_stress();
    test_t5_sparse_ker_x_safety();
    test_t6_job_clear();

    if (err_cnt == 0) begin
      $display("============================================================");
      $display("ALL SRAM_SUBSYSTEM TESTS PASSED (0 errors)");
      $display("============================================================");
    end else begin
      $display("============================================================");
      $display("SRAM_SUBSYSTEM TESTS FAILED (%0d errors)", err_cnt);
      $display("============================================================");
    end
    $finish;
  end

endmodule
