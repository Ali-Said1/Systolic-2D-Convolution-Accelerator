// tb_conv_accel.v - testbench of the convolution accelerator (Course Project)
//
// Runs one test: the list of jobs in <test>.in, back to back, on one design, with one reset
// at power-up only. Every input changes on the falling edge of clk; every output is sampled
// on the rising edge. The recorded output words, the cycles of each job and any interface
// error are written to <test>.out; scripts/check.py compares them with <test>.exp.
//
//   vvp -n sim.vvp +test=tests/public/p1          (reads p1.in, writes p1.out)
//   options: +out=<file> (another output file), +vcd (writes tb_conv_accel.vcd)
//
// The stall amounts, the start delay and the random seed of a test are part of its .in file
// (written by model/gold.py). The simulation clock period has no effect on the cycle counts.
`timescale 1ns/1ps

module tb_conv_accel;
  localparam MAXJOBS  = 64;
  localparam MAXWORDS = 131072;               // input words of all jobs of one test
  localparam JOBSPAN  = 1024;                 // output words kept per job
  localparam WATCHDOG = 1000000;              // cycles without any activity -> test stops
  localparam MAXERR   = 20;                   // error lines written per test
  localparam MAXSTOP  = 1000;                 // interface errors -> test stops

  // ---------------- signals ----------------
  reg         clk = 1'b0, rst_n = 1'b0;
  reg  [6:0]  cfg_image_size = 0;
  reg  [4:0]  cfg_kernel_size = 0;
  reg  [7:0]  cfg_scale = 0;
  reg  [4:0]  cfg_shift = 0;
  reg         start = 1'b0;
  wire        ready, done;
  reg  [31:0] in_data = 0;
  reg         in_valid = 1'b0;
  wire        in_ready;
  wire [31:0] out_data;
  wire        out_valid;
  reg         out_ready = 1'b0;

  conv_accel dut (
    .clk(clk), .rst_n(rst_n),
    .cfg_image_size(cfg_image_size), .cfg_kernel_size(cfg_kernel_size),
    .cfg_scale(cfg_scale), .cfg_shift(cfg_shift),
    .start(start), .ready(ready), .done(done),
    .in_data(in_data), .in_valid(in_valid), .in_ready(in_ready),
    .out_data(out_data), .out_valid(out_valid), .out_ready(out_ready));

  always #5 clk = ~clk;                       // 10 ns in simulation

  // ---------------- the test ----------------
  reg [8*512-1:0] tname, fname, oname;
  reg [8*16-1:0]  key;
  integer fd, fo, r, i, j, w;
  integer p_in = 0, l_in = 1, p_out = 0, l_out = 1, d_start = 0, seed_in = 1, seed_out = 2;
  integer njobs = 0, nwords = 0;
  integer job_n [0:MAXJOBS-1], job_k [0:MAXJOBS-1], job_m [0:MAXJOBS-1], job_s [0:MAXJOBS-1];
  integer job_base [0:MAXJOBS-1], job_nin [0:MAXJOBS-1], job_nout [0:MAXJOBS-1];
  reg [31:0] inw [0:MAXWORDS-1];

  function integer words(input integer pixels);
    words = (pixels + 3) / 4;
  endfunction

  function integer rnd_in(input integer n);   // 0 .. n-1, input-side random numbers
    rnd_in = ($random(seed_in) & 32'h7fffffff) % n;
  endfunction

  function integer rnd_out(input integer n);  // 0 .. n-1, output-side random numbers
    rnd_out = ($random(seed_out) & 32'h7fffffff) % n;
  endfunction

  task read_test;
    integer a, b, hdr;
    begin
      if (!$value$plusargs("test=%s", tname)) begin
        $display("[TB] ERROR no test given: +test=<path without .in>");
        $finish;
      end
      $sformat(fname, "%0s.in", tname);
      if (!$value$plusargs("out=%s", oname)) $sformat(oname, "%0s.out", tname);
      fd = $fopen(fname, "r");
      if (fd == 0) begin
        $display("[TB] ERROR cannot open %0s", fname);
        $finish;
      end
      hdr = 1;
      while (hdr) begin
        r = $fscanf(fd, "%s", key);
        if (r != 1) begin
          $display("[TB] ERROR %0s: no 'jobs' line", fname);
          $finish;
        end
        if      (key == "stall_in")    begin r = $fscanf(fd, "%d %d", p_in, l_in); end
        else if (key == "stall_out")   begin r = $fscanf(fd, "%d %d", p_out, l_out); end
        else if (key == "start_delay") begin r = $fscanf(fd, "%d", d_start); end
        else if (key == "seed")        begin r = $fscanf(fd, "%d %d", seed_in, seed_out); end
        else if (key == "jobs")        begin r = $fscanf(fd, "%d", njobs); hdr = 0; end
        else begin
          $display("[TB] ERROR %0s: unknown line '%0s'", fname, key);
          $finish;
        end
      end
      if (njobs < 1 || njobs > MAXJOBS) begin
        $display("[TB] ERROR %0s: %0d jobs (1 to %0d allowed)", fname, njobs, MAXJOBS);
        $finish;
      end
      for (j = 0; j < njobs; j = j + 1) begin
        r = $fscanf(fd, "%s %d %d %d %d", key, job_n[j], job_k[j], job_m[j], job_s[j]);
        if (r != 5 || key != "job") begin
          $display("[TB] ERROR %0s: job %0d header missing", fname, j);
          $finish;
        end
        job_base[j] = nwords;
        job_nin[j]  = words(job_k[j] * job_k[j]) + words(job_n[j] * job_n[j]);
        job_nout[j] = words((job_n[j] - job_k[j] + 1) * (job_n[j] - job_k[j] + 1));
        if (nwords + job_nin[j] > MAXWORDS) begin
          $display("[TB] ERROR %0s: too many input words", fname);
          $finish;
        end
        for (w = 0; w < job_nin[j]; w = w + 1) begin
          r = $fscanf(fd, "%h", inw[nwords]);
          if (r != 1) begin
            $display("[TB] ERROR %0s: job %0d has fewer than %0d input words", fname, j,
                     job_nin[j]);
            $finish;
          end
          nwords = nwords + 1;
        end
      end
      $fclose(fd);
      fo = $fopen(oname, "w");
      if (fo == 0) begin
        $display("[TB] ERROR cannot write %0s", oname);
        $finish;
      end
    end
  endtask

  // ---------------- monitor: every rising edge ----------------
  integer cycle = 0, idle = 0, nerr = 0;
  integer n_acc = 0, n_done = 0, oj = 0;
  integer acc_cycle [0:MAXJOBS-1], done_cycle [0:MAXJOBS-1], last_cycle [0:MAXJOBS-1];
  integer cnt [0:MAXJOBS-1];
  reg [31:0] rec [0:MAXJOBS*JOBSPAN-1];
  reg        held = 1'b0;
  reg [31:0] held_data;
  reg        rst_bad = 1'b0;

  task tb_error(input [8*96-1:0] msg);
    begin
      if (nerr < MAXERR) $fdisplay(fo, "error cycle %0d: %0s", cycle, msg);
      nerr = nerr + 1;
    end
  endtask

  always @(posedge clk) begin
    cycle = cycle + 1;
    idle  = idle + 1;
    if (!rst_n) begin
      if (!rst_bad && (ready !== 1'b0 || done !== 1'b0 || in_ready !== 1'b0 ||
                       out_valid !== 1'b0)) begin
        rst_bad = 1'b1;
        tb_error("ready, done, in_ready and out_valid must be 0 during reset");
      end
    end else if (njobs > 0) begin
      // job accepted
      if (start && ready === 1'b1) begin
        if (n_acc < njobs) acc_cycle[n_acc] = cycle;
        n_acc = n_acc + 1;
        idle  = 0;
      end
      // input word transferred
      if (in_valid && in_ready === 1'b1) idle = 0;
      // a word held by back pressure must not change or disappear
      if (held && (out_valid !== 1'b1 || out_data !== held_data))
        tb_error("out_valid lowered or out_data changed before the word was transferred");
      // output word transferred
      if (out_valid === 1'b1 && out_ready) begin
        idle = 0;
        if (oj >= njobs || oj >= n_acc)
          tb_error("output word with no job waiting for it");
        else begin
          if (cnt[oj] < JOBSPAN) rec[oj*JOBSPAN + cnt[oj]] = out_data;
          cnt[oj] = cnt[oj] + 1;
          last_cycle[oj] = cycle;
          if (cnt[oj] == job_nout[oj]) oj = oj + 1;
        end
      end
      held      = (out_valid === 1'b1 && !out_ready);
      held_data = out_data;
      // done
      if (done === 1'b1) begin
        idle = 0;
        if (n_done >= njobs || n_done >= n_acc)
          tb_error("done with no job running");
        else begin
          if (cnt[n_done] != job_nout[n_done] || last_cycle[n_done] >= cycle)
            tb_error("done before the last output word of its job was transferred, or longer than one cycle");
          done_cycle[n_done] = cycle;
        end
        n_done = n_done + 1;
      end else if (done !== 1'b0)
        tb_error("done is X or Z");
    end
  end

  // ---------------- output side: out_ready with stalls ----------------
  integer st_out = 0;
  always @(negedge clk) begin
    if (st_out > 0) begin
      out_ready = 1'b0;
      st_out    = st_out - 1;
    end else if (p_out > 0 && rnd_out(100) < p_out) begin
      out_ready = 1'b0;
      st_out    = rnd_out(l_out);             // low for 1 .. l_out cycles
    end else
      out_ready = 1'b1;
  end

  // ---------------- input side: jobs and input words ----------------
  initial begin
    for (j = 0; j < MAXJOBS; j = j + 1) begin
      cnt[j] = 0; acc_cycle[j] = -1; done_cycle[j] = -1; last_cycle[j] = -1;
    end
    read_test;
    if ($test$plusargs("vcd")) begin
      $dumpfile("tb_conv_accel.vcd");
      $dumpvars(0, tb_conv_accel);
    end
    in_data = $random(seed_in);
    #32 rst_n = 1'b1;                         // released between clock edges
    @(negedge clk);
    for (i = 0; i < njobs; i = i + 1) begin
      if (d_start > 0) repeat (rnd_in(d_start + 1)) @(negedge clk);
      cfg_image_size  = job_n[i];
      cfg_kernel_size = job_k[i];
      cfg_scale       = job_m[i];
      cfg_shift       = job_s[i];
      start           = 1'b1;
      @(posedge clk);
      while (ready !== 1'b1) @(posedge clk);  // accepted on this edge
      @(negedge clk);
      start           = 1'b0;
      cfg_image_size  = $random(seed_in);     // the configuration may change after acceptance
      cfg_kernel_size = $random(seed_in);
      cfg_scale       = $random(seed_in);
      cfg_shift       = $random(seed_in);
      for (w = 0; w < job_nin[i]; w = w + 1) begin
        if (p_in > 0 && rnd_in(100) < p_in) begin
          in_valid = 1'b0;
          in_data  = $random(seed_in);        // no meaning while in_valid is 0
          repeat (1 + rnd_in(l_in)) @(negedge clk);
        end
        in_valid = 1'b1;
        in_data  = inw[job_base[i] + w];
        @(posedge clk);
        while (in_ready !== 1'b1) @(posedge clk);
        @(negedge clk);
      end
      in_valid = 1'b0;
      in_data  = $random(seed_in);
    end
  end

  // ---------------- end of the test ----------------
  initial begin
    wait (njobs > 0 && rst_n);
    while (n_done < njobs && idle < WATCHDOG && nerr < MAXSTOP) @(posedge clk);
    if (nerr >= MAXSTOP)
      $fdisplay(fo, "error cycle %0d: stopped after %0d interface errors", cycle, MAXSTOP);
    else if (n_done < njobs) tb_error("timeout: no activity for 1000000 cycles");
    else repeat (50) @(posedge clk);          // extra words or done pulses are still caught
    for (j = 0; j < njobs; j = j + 1) begin
      $fdisplay(fo, "job %0d cycles %0d words %0d", j,
                (done_cycle[j] >= 0 && acc_cycle[j] >= 0) ? done_cycle[j] - acc_cycle[j] : -1,
                (cnt[j] < JOBSPAN) ? cnt[j] : JOBSPAN);
      for (w = 0; w < cnt[j] && w < JOBSPAN; w = w + 1)
        $fdisplay(fo, "%h", rec[j*JOBSPAN + w]);
    end
    $fclose(fo);
    $display("[TB] %0s: %0d of %0d jobs done, %0d interface errors -> %0s", tname,
             (n_done < njobs) ? n_done : njobs, njobs, nerr, oname);
    $finish;
  end
endmodule
