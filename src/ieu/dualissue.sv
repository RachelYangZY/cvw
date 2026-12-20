///////////////////////////////////////////
// dualissue.sv
//
// Course project X10: limited dual-issue of ldpi with an independent following xqmacc.
// Detects a pair when ldpi is in Decode and the Fetch instruction is xqmacc, both 32-bit,
// with no RAW from ldpi's rd or pointer (rs1) into the MAC sources.
///////////////////////////////////////////

module dualissue import cvw::*; #(parameter cvw_t P) (
  input  logic        LdPiD,                 // Decode is ldpi
  input  logic [31:0] InstrD,                // Decode instruction
  input  logic [31:0] InstrF,                // Fetch instruction (PostSpillInstrRawF)
  input  logic        CompressedF,           // Fetch instr is compressed
  input  logic        NextWordSameLine,      // I$ peek at PC+4 is in the same line
  output logic        DualIssueD,            // pair is legal (IFU gates with ~StallD)
  output logic [4:0]  MacRs1D, MacRs2D,      // xqmacc sources (from InstrF)
  output logic [3:0]  MacAccIdxD             // xqmacc accumulator (rd field of InstrF)
);

  logic        Fetch32, Decode32;
  logic        FetchXqmacc;
  logic [4:0]  LdRd, LdRs1;
  logic        Indep;

  assign Decode32 = InstrD[1:0] == 2'b11;
  assign Fetch32  = InstrF[1:0] == 2'b11 & ~CompressedF;
  assign FetchXqmacc = P.XACC_SUPPORTED & P.XQMAC8_SUPPORTED &
                       (InstrF[6:0] == 7'b0001011) & (InstrF[14:12] == 3'b010) &
                       (InstrF[31:25] == 7'b0101011) & ~InstrF[11]; // rd < 16

  assign LdRd  = InstrD[11:7];
  assign LdRs1 = InstrD[19:15];
  assign MacRs1D = InstrF[19:15];
  assign MacRs2D = InstrF[24:20];
  assign MacAccIdxD = InstrF[10:7]; // low 4 of rd

  // ldpi writes rd and rs1; MAC must not read either this cycle
  assign Indep = (MacRs1D != LdRd) & (MacRs2D != LdRd) &
                 (MacRs1D != LdRs1) & (MacRs2D != LdRs1);

  assign DualIssueD = P.DUAL_ISSUE_SUPPORTED & P.LDPI_SUPPORTED & P.XACC_SUPPORTED &
                      LdPiD & FetchXqmacc & Decode32 & Fetch32 & Indep & NextWordSameLine;
endmodule
