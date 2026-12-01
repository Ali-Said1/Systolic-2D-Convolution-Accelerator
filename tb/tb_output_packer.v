// tb_output_packer.v - unit testbench for rtl/output_packer.v
//
// Models what the rest of the accelerator does at the packer: for every output row a
// 64-slot strip arrives as 32 beats of 2 pixels (slot 2b, 2b+1), slots with column >= O
// are out-of-range. The testbench keeps its own reference (expected words), honours
// global_stall like the real pipeline (the beat is held while global_stall = 1), and checks
//   * every word, the word count, zero padding of the last word only
//   * valid/data held until transferred, out_valid 0 after reset
//   * done: exactly one pulse, at max(last word, px_last consumed) + 1
//   * no extra words or done pulses afterwards
// Sweeps: O sizes, px_last convention, bubbles between beats, 5 out_ready stall styles,
// jobs back to back with NO reset in between.
//
//   iverilog -g2005 -Wall -o tb_pk.vvp rtl/output_packer.v tb/tb_output_packer.v && vvp -n tb_pk.vvp

`timescale 1ns/1ps

module tb_output_packer;
  localparam MAXB = 32768;   // beats per job (incl. bubbles)
  localparam MAXP = 4096;    // kept pixels per job
  localparam MAXW = 1100;    // words per job

  reg         clk = 1'b0, rst_n = 1'b0;
  reg         px0_valid = 1'b0, px0_oob_ok = 1'b0, px1_valid = 1'b0, px1_oob_ok = 1'b0;
  reg         px_last = 1'b0;
  reg  [7:0]  px0_in = 8'd0, px1_in = 8'd0;
  reg         out_ready = 1'b0;
  wire [31:0] out_data;
  wire        out_valid, done, global_stall;

  output_packer dut (
    .clk(clk), .rst_n(rst_n),
    .px0_valid(px0_valid), .px0_in(px0_in), .px0_oob_ok(px0_oob_ok),
    .px1_valid(px1_valid), .px1_in(px1_in), .px1_oob_ok(px1_oob_ok),
    .px_last(px_last), .out_ready(out_ready),
    .out_data(out_data), .out_valid(out_valid), .done(done),
    .global_stall(global_stall));

  always #5 clk = ~clk;

  // ---------------- job data ----------------
  reg        b_v0 [0:MAXB-1], b_ok0 [0:MAXB-1], b_v1 [0:MAXB-1], b_ok1 [0:MAXB-1], b_last [0:MAXB-1];
  reg  [7:0] b_p0 [0:MAXB-1], b_p1 [0:MAXB-1];
  reg  [7:0] exp_b [0:MAXP-1];
  reg [31:0] exp_w [0:MAXW-1];
  integer nb, ne, nw, last_beat;
  integer seed = 12345;

  function integer rnd(input integer n);
    rnd = ($random(seed) & 32'h7fffffff) % n;
  endfunction

  task build_job(input integer O, input integer conv, input integer bub_pct);
    integer row, b, k, s0, s1, ok0, ok1, nbub;
    reg [7:0] v0, v1;
    begin
      nb = 0; ne = 0; last_beat = -1;
      for (row = 0; row < O; row = row + 1) begin
        for (b = 0; b < 32; b = b + 1) begin
          if (bub_pct > 0 && rnd(100) < bub_pct) begin
            nbub = 1 + rnd(3);
            for (k = 0; k < nbub; k = k + 1) begin   // bubble: slots not valid, junk on the rest
              b_v0[nb] = 1'b0; b_v1[nb] = 1'b0;
              b_ok0[nb] = rnd(2); b_ok1[nb] = rnd(2);
              b_p0[nb] = $random(seed); b_p1[nb] = $random(seed);
              b_last[nb] = 1'b0; nb = nb + 1;
            end
          end
          s0 = 2*b; s1 = 2*b + 1;
          ok0 = (s0 < O); ok1 = (s1 < O);
          v0 = $random(seed); v1 = $random(seed);
          b_v0[nb] = 1'b1; b_v1[nb] = 1'b1;
          b_ok0[nb] = ok0; b_ok1[nb] = ok1;
          b_p0[nb] = v0; b_p1[nb] = v1; b_last[nb] = 1'b0;
          if (ok0) begin exp_b[ne] = v0; ne = ne + 1; last_beat = nb; end
          if (ok1) begin exp_b[ne] = v1; ne = ne + 1; last_beat = nb; end
          nb = nb + 1;
        end
      end
      if (conv == 0) b_last[last_beat] = 1'b1;   // last beat that carries an in-range pixel
      else           b_last[nb-1]      = 1'b1;   // very last beat of the job
      nw = (ne + 3) / 4;
      for (k = 0; k < nw; k = k + 1) begin
        exp_w[k][7:0]   = (4*k+0 < ne) ? exp_b[4*k+0] : 8'd0;
        exp_w[k][15:8]  = (4*k+1 < ne) ? exp_b[4*k+1] : 8'd0;
        exp_w[k][23:16] = (4*k+2 < ne) ? exp_b[4*k+2] : 8'd0;
        exp_w[k][31:24] = (4*k+3 < ne) ? exp_b[4*k+3] : 8'd0;
      end
    end
  endtask

  // Random stream: arbitrary 0/1/2 kept pixels per beat (reaches paths the real tile layout
  // never produces, e.g. slot 0 dropped but slot 1 kept, or 3 residual bytes + 2 new pixels).
  task build_rand_job(input integer nbeats, input integer keep_pct, input integer conv);
    integer i, k;
    reg     k0, k1;
    reg [7:0] v0, v1;
    begin
      nb = 0; ne = 0; last_beat = -1;
      for (i = 0; i < nbeats; i = i + 1) begin
        v0 = $random(seed); v1 = $random(seed);
        b_v0[nb]  = (rnd(100) < 90); b_v1[nb]  = (rnd(100) < 90);
        b_ok0[nb] = (rnd(100) < keep_pct); b_ok1[nb] = (rnd(100) < keep_pct);
        if (i == 0) begin b_v0[nb] = 1'b1; b_ok0[nb] = 1'b1; end   // at least one kept pixel
        b_p0[nb] = v0; b_p1[nb] = v1; b_last[nb] = 1'b0;
        k0 = b_v0[nb] & b_ok0[nb]; k1 = b_v1[nb] & b_ok1[nb];
        if (k0) begin exp_b[ne] = v0; ne = ne + 1; last_beat = nb; end
        if (k1) begin exp_b[ne] = v1; ne = ne + 1; last_beat = nb; end
        nb = nb + 1;
      end
      if (conv == 0) b_last[last_beat] = 1'b1;
      else           b_last[nb-1]      = 1'b1;
      nw = (ne + 3) / 4;
      for (k = 0; k < nw; k = k + 1) begin
        exp_w[k][7:0]   = (4*k+0 < ne) ? exp_b[4*k+0] : 8'd0;
        exp_w[k][15:8]  = (4*k+1 < ne) ? exp_b[4*k+1] : 8'd0;
        exp_w[k][23:16] = (4*k+2 < ne) ? exp_b[4*k+2] : 8'd0;
        exp_w[k][31:24] = (4*k+3 < ne) ? exp_b[4*k+3] : 8'd0;
      end
    end
  endtask

  // ---------------- driver: inputs change on the falling edge ----------------
  integer bi = 0;
  reg     active = 1'b0;
  always @(negedge clk) begin
    if (active && bi < nb) begin
      px0_valid  = b_v0[bi];  px0_in = b_p0[bi];  px0_oob_ok = b_ok0[bi];
      px1_valid  = b_v1[bi];  px1_in = b_p1[bi];  px1_oob_ok = b_ok1[bi];
      px_last    = b_last[bi];
    end else begin           // idle: junk but not valid, no last
      px0_valid  = 1'b0; px0_in = $random(seed); px0_oob_ok = rnd(2);
      px1_valid  = 1'b0; px1_in = $random(seed); px1_oob_ok = rnd(2);
      px_last    = 1'b0;
    end
  end

  // out_ready generator
  integer stall_mode = 0, st_left = 0;
  always @(negedge clk) begin
    if (st_left > 0) begin out_ready = 1'b0; st_left = st_left - 1; end
    else case (stall_mode)
      0: out_ready = 1'b1;
      1: begin if (rnd(100) < 30) begin out_ready = 1'b0; st_left = 0; end else out_ready = 1'b1; end
      2: begin if (rnd(100) < 50) begin out_ready = 1'b0; st_left = rnd(5); end else out_ready = 1'b1; end
      3: begin if (rnd(100) < 20) begin out_ready = 1'b0; st_left = rnd(100); end else out_ready = 1'b1; end
      4: out_ready = ~out_ready;                      // alternate every cycle
      default: out_ready = 1'b1;
    endcase
  end

  // ---------------- monitor: every rising edge ----------------
  integer cycle = 0, errors = 0, total_errors = 0;
  integer wc = 0, last_cycle = -1, e_cycle = -1, done_cycle = -1, ndone = 0;
  reg     held = 1'b0;
  reg [31:0] held_data;
  integer cov_flush = 0, cov_flush_stall = 0, cov_late_done = 0;

  task err(input [8*64-1:0] msg);
    begin
      errors = errors + 1;
      if (errors <= 5) $display("  ERROR cycle %0d: %0s", cycle, msg);
    end
  endtask

  always @(posedge clk) begin
    cycle = cycle + 1;
    if (!rst_n) begin
      if (out_valid !== 1'b0 || done !== 1'b0) err("out_valid/done must be 0 in reset");
    end else begin
      if (^{out_valid, done, global_stall} === 1'bx) err("X on control outputs");
      // beat consumed on this edge when the pipeline is not stalled
      if (active && bi < nb && !global_stall) begin
        if (b_last[bi]) e_cycle = cycle;
        bi = bi + 1;
      end
      if (dut.flush_pending) begin
        cov_flush = cov_flush + 1;
        if (global_stall !== 1'b1) err("flush_pending must assert global_stall");
        if (out_valid && !out_ready) cov_flush_stall = cov_flush_stall + 1;
      end
      // held word must not change
      if (held && (out_valid !== 1'b1 || out_data !== held_data))
        err("word changed or out_valid dropped before transfer");
      // transfer
      if (out_valid === 1'b1 && out_ready) begin
        if (!active) err("word with no job running");
        else if (wc >= nw) err("too many words");
        else if (out_data !== exp_w[wc]) begin
          err("wrong word");
          if (errors <= 5) $display("    word %0d got %h exp %h", wc, out_data, exp_w[wc]);
        end
        wc = wc + 1;
        last_cycle = cycle;
      end
      held      = (out_valid === 1'b1 && !out_ready);
      held_data = out_data;
      // done
      if (done === 1'b1) begin
        if (!active) err("done with no job running");
        else begin
          ndone = ndone + 1;
          done_cycle = cycle;
          if (wc != nw) err("done before all words transferred");
          if (last_cycle >= cycle) err("done not after last word");
        end
      end
    end
  end

  // ---------------- run one job ----------------
  integer idle_cnt;
  task run_job(input integer O, input integer conv, input integer bub, input integer smode);
    begin
      build_job(O, conv, bub);
      run_built(smode, O, conv, bub);
    end
  endtask

  task run_built(input integer smode, input integer O, input integer conv, input integer bub);
    integer expect_done, guard;
    begin
      stall_mode = smode;
      errors = 0; wc = 0; last_cycle = -1; e_cycle = -1; done_cycle = -1; ndone = 0;
      @(negedge clk);
      bi = 0; active = 1'b1;
      guard = 0;
      while (ndone == 0 && guard < 400000) begin @(posedge clk); guard = guard + 1; end
      if (ndone == 0) err("timeout: no done");
      // done must be exactly at max(last word, px_last consumed) + 1
      expect_done = ((last_cycle > e_cycle) ? last_cycle : e_cycle) + 1;
      if (ndone != 0 && done_cycle != expect_done) begin
        err("done at wrong cycle");
        $display("    done at %0d, expected %0d (last word %0d, px_last %0d)",
                 done_cycle, expect_done, last_cycle, e_cycle);
      end
      if (done_cycle > last_cycle + 1) cov_late_done = cov_late_done + 1;
      // let the tail run: no extra words / done pulses
      repeat (6) @(posedge clk);
      if (wc != nw) err("word count wrong");
      if (ndone != 1) err("done not exactly once");
      active = 1'b0;
      repeat (3) @(posedge clk);
      if (errors != 0) begin
        $display("FAIL: O=%0d conv=%0d bubbles=%0d%% stall_mode=%0d (%0d errors)",
                 O, conv, bub, smode, errors);
        total_errors = total_errors + errors;
      end
    end
  endtask

  // ---------------- main ----------------
  integer oi, cv, bu, sm, njobs;
  integer osz [0:31];
  initial begin
    osz[0]=1;  osz[1]=2;  osz[2]=3;  osz[3]=4;  osz[4]=5;  osz[5]=6;  osz[6]=7;  osz[7]=8;
    osz[8]=9;  osz[9]=10; osz[10]=11; osz[11]=12; osz[12]=15; osz[13]=16; osz[14]=17;
    osz[15]=31; osz[16]=32; osz[17]=33; osz[18]=47; osz[19]=48; osz[20]=49; osz[21]=61;
    osz[22]=62; osz[23]=63; osz[24]=64;
    njobs = 0;
    #32 rst_n = 1'b1;
    @(negedge clk);
    // reset check: outputs 0 while rst_n low was verified by the monitor
    for (oi = 0; oi < 25; oi = oi + 1)
      for (cv = 0; cv < 2; cv = cv + 1)
        for (bu = 0; bu < 2; bu = bu + 1)
          for (sm = 0; sm < 5; sm = sm + 1) begin
            run_job(osz[oi], cv, bu * 25, sm);   // 0% or 25% bubbles
            njobs = njobs + 1;
          end
    // random streams: any 0/1/2 pixels per beat, any total pixel count
    for (oi = 0; oi < 400; oi = oi + 1) begin
      cv = oi % 2; sm = (oi / 2) % 5;
      build_rand_job(1 + rnd(40), 20 + rnd(81), cv);   // 1..40 beats, 20..100% kept
      run_built(sm, -1, cv, -1);                      // O = -1 marks a random stream in messages
      njobs = njobs + 1;
    end
    // targeted check: 5-byte px_last (flush_pending=1) immediately followed by Job 2 beat (0 bubbles)
    begin : blk_flush_b2b
      integer fb_guard, first_done_cyc;
      stall_mode = 0; st_left = 0; out_ready = 1'b1;
      errors = 0; wc = 0; last_cycle = -1; e_cycle = -1; done_cycle = -1; ndone = 0;
      nb = 5; nw = 2;
      // Job 1 (5 bytes = 0x11,0x22,0x33,0x44,0x55): beats 0,1,2 -> flush_pending on beat 2
      b_v0[0]=1; b_ok0[0]=1; b_p0[0]=8'h11; b_v1[0]=0; b_ok1[0]=0; b_p1[0]=8'h00; b_last[0]=0;
      b_v0[1]=1; b_ok0[1]=1; b_p0[1]=8'h22; b_v1[1]=1; b_ok1[1]=1; b_p1[1]=8'h33; b_last[1]=0;
      b_v0[2]=1; b_ok0[2]=1; b_p0[2]=8'h44; b_v1[2]=1; b_ok1[2]=1; b_p1[2]=8'h55; b_last[2]=1;
      // Job 2 (4 bytes = 0x66,0x77,0x88,0x99): starts immediately at beat 3 (held by flush_pending stall)
      b_v0[3]=1; b_ok0[3]=1; b_p0[3]=8'h66; b_v1[3]=1; b_ok1[3]=1; b_p1[3]=8'h77; b_last[3]=0;
      b_v0[4]=1; b_ok0[4]=1; b_p0[4]=8'h88; b_v1[4]=1; b_ok1[4]=1; b_p1[4]=8'h99; b_last[4]=1;
      exp_w[0] = 32'h44332211;
      exp_w[1] = 32'h00000055;
      exp_w[2] = 32'h99887766;

      @(negedge clk);
      bi = 0; active = 1'b1;
      fb_guard = 0;
      while (ndone == 0 && fb_guard < 50) begin @(posedge clk); fb_guard = fb_guard + 1; end
      if (ndone != 1) err("flush_b2b: missing Job 1 done");
      first_done_cyc = done_cycle;
      nw = 3; // Now expect Job 2's word before Job 2 done
      while (ndone < 2 && fb_guard < 50) begin @(posedge clk); fb_guard = fb_guard + 1; end
      if (ndone != 2 || wc != 3) err("flush_b2b: Job 2 dropped beat or wrong word count");
      if (done_cycle != last_cycle + 1) err("flush_b2b: Job 2 done timing wrong");
      repeat (4) @(posedge clk);
      active = 1'b0;
      repeat (2) @(posedge clk);
      if (errors != 0) total_errors = total_errors + errors;
      njobs = njobs + 1;
    end
    $display("-----------------------------------------------------------");
    $display("jobs run: %0d   (flush cycles: %0d, flush while stalled: %0d, done later than last+1: %0d)",
             njobs, cov_flush, cov_flush_stall, cov_late_done);
    if (total_errors == 0) $display("TB output_packer: ALL TESTS PASSED");
    else                   $display("TB output_packer: FAILED (%0d errors)", total_errors);
    $finish;
  end

  // global watchdog
  initial begin
    #2000000000;
    $display("TB output_packer: GLOBAL TIMEOUT");
    $finish;
  end
endmodule
