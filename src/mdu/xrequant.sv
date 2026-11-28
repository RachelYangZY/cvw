///////////////////////////////////////////////////////////////////////////////////////////////
// xrequant.sv
//
// Course project extension (custom-0, funct7 = 0x2b, funct3 = 1): TFLite-exact requantization.
//   rs1[31:0]   accumulator (signed)
//   rs2[31:0]   multiplier (signed Q31),  rs2[39:32] zero point (signed),
//   rs2[47:40]  shift field (signed int8, clamped to -31..31),  rs2[49] 1 = round half away, 0 = half up
//   rd = sext8(sat_int8(round_shift(srdhm(acc << max(sh,0), mult), max(-sh,0)) + zp))
// Reference: xrequant_reference() in the project repo (src/kernels/xrequant_ref.h).
//
// Pipelined like mul: Execute does the left shift and the 32x32 multiply and registers the product
// (plus the few control bits needed later); Memory adds the nudge, truncates, rounds, adds the zero
// point and saturates. No operand value traps.
///////////////////////////////////////////////////////////////////////////////////////////////

module xrequant #(parameter XLEN = 64) (
  input  logic            clk, reset,
  input  logic            StallM, FlushM,
  input  logic [XLEN-1:0] ForwardedSrcAE, ForwardedSrcBE,   // rs1 (accumulator), rs2 (packed operand), Execute stage
  output logic [XLEN-1:0] ResultM                           // sign-extended int8 result, Memory stage
);

  // ---------------- Execute stage ----------------
  logic signed [31:0] acc, mult, x;
  logic signed [7:0]  field;
  logic [4:0]         left, right;
  logic signed [63:0] prodE;
  logic               minminE;            // INT32_MIN * INT32_MIN (saturates to INT32_MAX)
  logic               halfAwayE;
  logic [7:0]         zpE;

  assign acc   = ForwardedSrcAE[31:0];
  assign mult  = ForwardedSrcBE[31:0];
  assign field = ForwardedSrcBE[47:40];
  assign zpE        = ForwardedSrcBE[39:32];
  assign halfAwayE  = ForwardedSrcBE[49];

  // clamp the shift to -31..31: left = max(sh, 0), right = max(-sh, 0)
  always_comb begin
    if (field > 8'sd31)       begin left = 5'd31;          right = 5'd0;  end
    else if (field > 8'sd0)   begin left = field[4:0];     right = 5'd0;  end
    else if (field < -8'sd31) begin left = 5'd0;           right = 5'd31; end
    else                      begin left = 5'd0;           right = 5'(-field); end
  end

  assign x       = 32'(acc <<< left);     // 32-bit wrap, as TFLite
  assign prodE   = x * mult;              // signed 32x32 -> 64
  assign minminE = (x == 32'sh80000000) & (mult == 32'sh80000000);

  // pipeline registers Execute -> Memory
  logic signed [63:0] prodM;
  logic               minminM, halfAwayM;
  logic [4:0]         rightM;
  logic [7:0]         zpM;
  flopenrc #(64) prodReg(clk, reset, FlushM, ~StallM, prodE, prodM);
  flopenrc #(1)  minminReg(clk, reset, FlushM, ~StallM, minminE, minminM);
  flopenrc #(1)  awayReg(clk, reset, FlushM, ~StallM, halfAwayE, halfAwayM);
  flopenrc #(5)  rightReg(clk, reset, FlushM, ~StallM, right, rightM);
  flopenrc #(8)  zpReg(clk, reset, FlushM, ~StallM, zpE, zpM);

  // ---------------- Memory stage ----------------
  logic signed [63:0] nudge, n, v64, mask, rem, thr, t, tz;
  logic signed [31:0] v;

  // saturating rounding doubling high multiply: (prod + nudge) / 2^31, truncated toward zero
  assign nudge = prodM[63] ? (64'sd1 - (64'sd1 <<< 30)) : (64'sd1 <<< 30);
  assign n     = prodM + nudge;
  assign v64   = n[63] ? ((n + ((64'sd1 <<< 31) - 64'sd1)) >>> 31) : (n >>> 31);
  assign v     = minminM ? 32'sh7fffffff : v64[31:0];

  // rounding right shift
  assign mask = (64'sd1 <<< rightM) - 64'sd1;
  assign rem  = 64'(v) & mask;
  assign thr  = (mask >>> 1) + (v < 0 ? 64'sd1 : 64'sd0);
  always_comb begin
    if (rightM == 5'd0)  t = 64'(v);
    else if (!halfAwayM) t = (64'(v) + (64'sd1 <<< (rightM - 5'd1))) >>> rightM;                 // half up
    else                 t = (64'(v) >>> rightM) + ((rem > thr) ? 64'sd1 : 64'sd0);             // half away
  end

  // zero point and saturation to int8
  assign tz = t + 64'($signed(zpM));
  assign ResultM = (tz > 64'sd127) ? 64'sd127 : ((tz < -64'sd128) ? -64'sd128 : tz);
endmodule
