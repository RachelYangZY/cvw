///////////////////////////////////////////////////////////////////////////////////////////////
// xacc.sv
//
// Course project extension X7 (custom-0, funct7 = 0x2b): sixteen 32-bit accumulators.
//   xqmacc a, rs1, rs2 (funct3 = 2): acc[a] += xqmac8 dot product of rs1, rs2 (no register write)
//   xqmrd  rd, a       (funct3 = 3): rd = sext(acc[a]); acc[a] = 0
// The dot product is computed by the xqmac8 unit in Execute (unchanged critical path) and registered;
// the accumulation and the read happen in Memory and take effect when the instruction leaves Memory
// (not stalled, not flushed), so a squashed instruction leaves the accumulators unchanged. An xqmrd in
// Memory sees every older xqmacc, which has already left Memory.
// Reference: xqmacc_execute / xqmrd_execute in the project's Spike extension (src/spike_ext/xqmac8_spike.cc).
///////////////////////////////////////////////////////////////////////////////////////////////

module xacc #(parameter XLEN = 64) (
  input  logic            clk, reset,
  input  logic            StallM, FlushM, StallW, FlushW,
  input  logic            XQMaccE, XQMrdE,   // instruction in Execute
  input  logic [3:0]      AccIdxE,           // accumulator number
  input  logic [31:0]     XQDotE,            // dot product of the Execute operands
  output logic            XQMrdM,            // xqmrd in Memory (selects ResultM)
  output logic [XLEN-1:0] ResultM            // xqmrd result
);
  logic        XQMaccM, CommitM;
  logic [3:0]  AccIdxM;
  logic [31:0] DotM;
  logic [31:0] Acc [15:0];

  flopenrc #(2)  XAccMReg(clk, reset, FlushM, ~StallM, {XQMaccE, XQMrdE}, {XQMaccM, XQMrdM});
  flopenrc #(4)  AccIdxMReg(clk, reset, FlushM, ~StallM, AccIdxE, AccIdxM);
  flopenrc #(32) DotMReg(clk, reset, FlushM, ~StallM & XQMaccE, XQDotE, DotM);

  assign CommitM = ~StallW & ~FlushW;
  always_ff @(posedge clk)
    if (reset) for (int i = 0; i < 16; i++) Acc[i] <= '0;
    else if (CommitM & XQMaccM) Acc[AccIdxM] <= Acc[AccIdxM] + DotM;
    else if (CommitM & XQMrdM)  Acc[AccIdxM] <= '0;

  assign ResultM = {{(XLEN-32){Acc[AccIdxM][31]}}, Acc[AccIdxM]};
endmodule
