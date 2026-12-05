// output_packer.v - Output Packer (CMPG307 Convolution Accelerator)
//
// Takes the already-rescaled 8-bit output pixels (0, 1 or 2 per cycle, in output order)
// and turns them into the 32-bit output stream of the accelerator:
//   * drops pixels that lie outside the output row (out-of-bounds columns, 8r+c >= O),
//   * packs the kept pixels LSB-first, 4 per word, continuously across output rows,
//   * zero-pads ONLY the final word of a job,
//   * runs the valid/ready handshake of the output stream,
//   * pulses done for exactly one cycle, at (last word transferred) + 1.
//
// It also generates a REGISTERED global_stall = flush_pending | skid_vld so that
// external out_ready never drives the ~5,100-FF upstream enable tree combinationally.
// A 1-beat input skid buffer captures any live beat that arrives on the cycle
// out_valid && !out_ready first asserts while global_stall == 0; on subsequent
// cycles global_stall == 1 freezes upstream until the blocked output drains and
// the skid beat is retired. Unstalled throughput is unchanged (0 extra cycles).
//
// Input contract (one "beat" per cycle):
//   pxN_valid   : beat slot N carries a pixel position (from the rescaler pipeline)
//   pxN_oob_ok  : that position is inside the output row (col < O); 0 = drop it
//   px0 comes before px1 in output order. A pixel is kept when valid && oob_ok.
//   px_last     : this beat is the final beat of the job. Best use: raise it on the beat
//                 that carries the last IN-RANGE pixel of the job (done is then exactly
//                 last word + 1). Raising it on a later, out-of-range-only beat also
//                 works; done is then simply a little later. No kept pixel may follow
//                 px_last until the job's done has been given.
//
// Verilog-2005. Control/valid state is cleared by asynchronous active-low reset;
// pure datapath registers (out_data, res, skid payload) have no async reset and are
// always qualified by control FFs (out_valid, cnt, skid_vld).
//
// Flip-flops: 32 (out_data) + 1 (out_valid) + 1 (out_last) + 1 (done) + 24 (res)
//             + 2 (cnt) + 1 (flush_pending) + 20 (skid) + 1 (global_stall) = 83.

`timescale 1ns/1ps

module output_packer (
  input             clk,          // System clock, rising edge
  input             rst_n,        // Asynchronous active-low reset

  input             px0_valid,    // Slot 0 of this beat is a real slot
  input      [7:0]  px0_in,       // Slot 0 rescaled pixel
  input             px0_oob_ok,   // Slot 0 is inside the output row (keep it)
  input             px1_valid,    // Slot 1 of this beat is a real slot
  input      [7:0]  px1_in,       // Slot 1 rescaled pixel (later in order than slot 0)
  input             px1_oob_ok,   // Slot 1 is inside the output row (keep it)
  input             px_last,      // This beat ends the job

  input             out_ready,    // Output stream: consumer can take a word

  output reg [31:0] out_data,     // Output word, first pixel in bits 7:0
  output reg        out_valid,    // Output word is valid (held until transferred)
  output reg        done,         // One-cycle pulse after the last word was transferred
  output reg        global_stall  // Freeze the whole upstream pipeline (registered)
);

  // ------------------------------------------------------------------
  // State
  // ------------------------------------------------------------------
  // res holds the bytes of the word being built. Invariant: bytes at and above
  // position cnt are 0, so a partial word is already correctly zero-padded.
  reg [23:0] res;            // 0..3 residual pixels (byte 0 = oldest)
  reg [1:0]  cnt;            // number of valid residual bytes (0..3)
  reg        out_last;       // the word in out_data is the final word of the job
  reg        flush_pending;  // one more zero-padded word must follow the current one

  // 1-beat input skid buffer (captures live beat on first cycle of out_blocked)
  reg        skid_vld;
  reg        skid_keep0;
  reg        skid_keep1;
  reg        skid_last;
  reg [7:0]  skid_px0;
  reg [7:0]  skid_px1;

  wire out_blocked = out_valid & ~out_ready;

  // ------------------------------------------------------------------
  // Combinational: merge active beat (skid or live) behind residual bytes
  // ------------------------------------------------------------------
  wire       live_keep0 = px0_valid & px0_oob_ok;
  wire       live_keep1 = px1_valid & px1_oob_ok;

  wire       eff_keep0  = skid_vld ? skid_keep0 : live_keep0;
  wire       eff_keep1  = skid_vld ? skid_keep1 : live_keep1;
  wire       eff_last   = skid_vld ? skid_last  : px_last;
  wire [7:0] eff_px0    = skid_vld ? skid_px0   : px0_in;
  wire [7:0] eff_px1    = skid_vld ? skid_px1   : px1_in;

  wire [1:0] n_new      = {1'b0, eff_keep0} + {1'b0, eff_keep1};   // 0, 1 or 2 new pixels

  // Compact the kept pixels: if only slot 1 is kept it becomes the first new byte.
  wire [7:0] new_b0     = eff_keep0 ? eff_px0 : (eff_keep1 ? eff_px1 : 8'd0);
  wire [7:0] new_b1     = (eff_keep0 & eff_keep1) ? eff_px1 : 8'd0;

  // Explicit 4-way byte concatenation avoids a general variable shifter + OR layer.
  reg [39:0] merged;
  always @(*) begin
    case (cnt)
      2'd0:    merged = {24'd0, new_b1, new_b0};
      2'd1:    merged = {16'd0, new_b1, new_b0, res[7:0]};
      2'd2:    merged = {8'd0,  new_b1, new_b0, res[15:0]};
      default: merged = {       new_b1, new_b0, res};
    endcase
  end

  wire [2:0]  total    = {1'b0, cnt} + {1'b0, n_new}; // 0..5 bytes in merged
  wire        full     = total[2];                    // >= 4 bytes: one word is complete
  wire [31:0] word_out = merged[31:0];                // first 4 bytes (zero-padded if total < 4)

  // ------------------------------------------------------------------
  // Sequential: control state (async active-low reset)
  // ------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      out_valid     <= 1'b0;
      out_last      <= 1'b0;
      done          <= 1'b0;
      cnt           <= 2'd0;
      flush_pending <= 1'b0;
      skid_vld      <= 1'b0;
      global_stall  <= 1'b0;
    end else begin
      // done: the final word is transferred on this edge -> pulse in the next cycle.
      done <= out_valid & out_ready & out_last;

      if (!out_blocked) begin
        out_valid <= 1'b0;
        out_last  <= 1'b0;

        if (flush_pending) begin
          // Second word of a job that ended with 5 bytes: the single leftover byte, padded.
          out_valid     <= 1'b1;
          out_last      <= 1'b1;
          flush_pending <= 1'b0;
          cnt           <= 2'd0;
          global_stall  <= 1'b0;
        end else begin
          // Consume skid beat (if present) or live beat; clear skid and update stall.
          skid_vld     <= 1'b0;
          global_stall <= eff_last & full & (total != 3'd4);

          if (full || (n_new != 2'd0))
            cnt <= full ? {1'b0, total[0]} : total[1:0];

          if (full)
            out_valid <= 1'b1;

          if (eff_last) begin
            if (total == 3'd0) begin
              done <= 1'b1;
            end else if (full) begin
              if (total == 3'd4)
                out_last <= 1'b1;
              else
                flush_pending <= 1'b1;
            end else begin
              out_valid <= 1'b1;
              out_last  <= 1'b1;
              cnt       <= 2'd0;
            end
          end
        end
      end else begin
        // Output interface stalled: freeze upstream and save any uncaptured live beat.
        global_stall <= 1'b1;
        if (!global_stall)
          skid_vld <= 1'b1;
      end
    end
  end

  // ------------------------------------------------------------------
  // Sequential: datapath payloads (no async reset)
  // ------------------------------------------------------------------
  always @(posedge clk) begin
    if (!out_blocked) begin
      if (flush_pending) begin
        out_data <= {8'd0, res};
        res      <= 24'd0;
      end else begin
        if (full || (n_new != 2'd0))
          res <= full ? {16'd0, merged[39:32]} : merged[23:0];

        if (full)
          out_data <= word_out;

        if (eff_last && (total != 3'd0) && !full) begin
          out_data <= word_out;
          res      <= 24'd0;
        end
      end
    end else if (!global_stall) begin
      skid_keep0 <= live_keep0;
      skid_keep1 <= live_keep1;
      skid_last  <= px_last;
      skid_px0   <= px0_in;
      skid_px1   <= px1_in;
    end
  end

endmodule
