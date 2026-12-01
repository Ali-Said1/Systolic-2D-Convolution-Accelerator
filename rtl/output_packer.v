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
// It also generates global_stall = (out_valid & ~out_ready) | flush_pending.
// The top level uses en = ~global_stall to freeze serializer, weight chain, PE
// array, drain and rescalers, so while global_stall = 1 the pixel beat on the
// px* inputs is held by upstream logic (including across a 5-byte px_last flush
// cycle) and consumed only when !out_blocked && !flush_pending.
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
// Verilog-2005. All state is cleared by the asynchronous active-low reset; nothing is
// left over between back-to-back jobs (the final word always empties the packer).
//
// Flip-flops: 32 (out_data) + 1 (out_valid) + 1 (out_last) + 1 (done) + 24 (res)
//             + 2 (cnt) + 1 (flush_pending) = 62.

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
  output            global_stall  // Freeze the whole upstream pipeline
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

  wire out_blocked    = out_valid & ~out_ready;
  assign global_stall = out_blocked | flush_pending;

  // ------------------------------------------------------------------
  // Combinational: merge the new pixels behind the residual bytes
  // ------------------------------------------------------------------
  wire       keep0 = px0_valid & px0_oob_ok;
  wire       keep1 = px1_valid & px1_oob_ok;
  wire [1:0] n_new = {1'b0, keep0} + {1'b0, keep1};   // 0, 1 or 2 new pixels

  // Compact the kept pixels: if only slot 1 is kept it becomes the first new byte.
  wire [7:0] new_b0 = keep0 ? px0_in : (keep1 ? px1_in : 8'd0);
  wire [7:0] new_b1 = (keep0 & keep1) ? px1_in : 8'd0;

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
  // Sequential
  // ------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      out_data      <= 32'd0;
      out_valid     <= 1'b0;
      out_last      <= 1'b0;
      done          <= 1'b0;
      res           <= 24'd0;
      cnt           <= 2'd0;
      flush_pending <= 1'b0;
    end else begin
      // done: the final word is transferred on this edge -> pulse in the next cycle.
      // (Registered every cycle, so it is always exactly one cycle long.)
      done <= out_valid & out_ready & out_last;

      if (!out_blocked) begin
        // The word in out_data (if any) is transferred on this edge, or none was offered.
        out_valid <= 1'b0;
        out_last  <= 1'b0;

        if (flush_pending) begin
          // Second word of a job that ended with 5 bytes: the single leftover byte, padded.
          // global_stall=1 held upstream steady so the next beat will not be dropped.
          out_data      <= {8'd0, res};
          out_valid     <= 1'b1;
          out_last      <= 1'b1;
          flush_pending <= 1'b0;
          res           <= 24'd0;
          cnt           <= 2'd0;
        end else begin
          // Default: keep the unfinished word (or remainder); skip clock-enabling FFs on idle beats.
          if (full || (n_new != 2'd0)) begin
            res <= full ? {16'd0, merged[39:32]} : merged[23:0];
            cnt <= full ? {1'b0, total[0]}       : total[1:0];
          end

          if (full) begin
            out_data  <= word_out;
            out_valid <= 1'b1;
          end

          if (px_last) begin
            if (total == 3'd0) begin
              // Nothing left to send: the final word went out earlier (job size is a
              // multiple of 4 pixels and the last beats were out-of-range only).
              // That word is being transferred now or already was -> done next cycle.
              done <= 1'b1;
            end else if (full) begin
              if (total == 3'd4) begin
                out_last <= 1'b1;            // this word is the final word
              end else begin
                flush_pending <= 1'b1;       // 5 bytes: one padded word still to come
              end
            end else begin
              // 1..3 bytes left: send them now as the zero-padded final word.
              out_data  <= word_out;
              out_valid <= 1'b1;
              out_last  <= 1'b1;
              res       <= 24'd0;
              cnt       <= 2'd0;
            end
          end
        end
      end
    end
  end

endmodule
