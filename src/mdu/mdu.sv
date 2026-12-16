///////////////////////////////////////////
// mdu.sv
//
// Written:  David Harris David_Harris@hmc.edu 9 January 2021
// Modified: James Stine, Rose Thompson
//
// Purpose: Multiply/divide unit (M extension).
//
// Documentation: RISC-V System on Chip Design
//
// A component of the CORE-V-WALLY configurable RISC-V project.
// https://github.com/openhwfoundation/cvw
//
// Copyright (C) 2021-26 Harvey Mudd College & Oklahoma State University
//
// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.1
////////////////////////////////////////////////////////////////////////////////////////////////

module mdu import cvw::*; #(parameter cvw_t P) (
  input  logic              clk, reset,
  input  logic              StallM, StallW,
  input  logic              FlushE, FlushM, FlushW,
  input  logic [P.XLEN-1:0] ForwardedSrcAE, ForwardedSrcBE, // inputs A and B from IEU forwarding mux output
  input  logic [2:0]        Funct3E, Funct3M,               // type of MDU operation
  input  logic              IntDivE, W64E,                  // Integer division/remainder, and W-type instructions
  input  logic              MDUActiveE,                     // Mul/Div instruction being executed
  input  logic              XReqE,                          // xrequant instruction being executed (course project extension)
  input  logic              XQMaccE, XQMrdE,                // xqmacc / xqmrd being executed (course project extension X7)
  input  logic [3:0]        AccIdxE,                        // their accumulator number
  input  logic [31:0]       XQDotE,                         // xqmac8 dot product from the IEU
  output logic [P.XLEN-1:0] MDUResultW,                     // multiply/divide result
  output logic              DivBusyE                        // busy signal to stall pipeline in Execute stage
);

  logic [P.XLEN*2-1:0]      ProdM;                          // double-width product from mul
  logic [P.XLEN-1:0]        QuotM, RemM;                    // quotient and remainder from divider
  logic [P.XLEN-1:0]        PrelimResultM;                  // selected result before W truncation
  logic [P.XLEN-1:0]        MDUBaseResultM;                 // mul/div result after W truncation
  logic [P.XLEN-1:0]        MDUReqResultM;                  // mul/div or xrequant result
  logic [P.XLEN-1:0]        MDUResultM;                     // result written back (mul/div, xrequant or xqmrd)
  logic                     W64M;                           // W-type instruction

  // Multiplier
  mul #(P.XLEN) mul(.clk, .reset, .StallM, .FlushM, .ForwardedSrcAE, .ForwardedSrcBE, .Funct3E, .ProdM);

  // Divider
  // Start a divide when a new division instruction is received and the divider isn't already busy or finishing
  // When IDIV_ON_FPU is set, use the FPU divider instead
  // In ZMMUL, with M_SUPPORTED = 0, omit the divider
  if ((P.IDIV_ON_FPU & P.F_SUPPORTED) | (!P.M_SUPPORTED)) begin : nodiv
    assign QuotM = '0;
    assign RemM = '0;
    assign DivBusyE = 1'b0;
  end else begin : div
    div #(P) div(.clk, .reset, .StallM, .FlushE, .DivSignedE(~Funct3E[0]), .W64E, .IntDivE,
        .ForwardedSrcAE, .ForwardedSrcBE, .DivBusyE, .QuotM, .RemM);
  end

  // Result multiplexer
  // For ZMMUL, QuotM and RemM are tied to 0, so the mux automatically simplifies
  always_comb
    case (Funct3M)
      3'b000: PrelimResultM = ProdM[P.XLEN-1:0];          // mul
      3'b001: PrelimResultM = ProdM[P.XLEN*2-1:P.XLEN];   // mulh
      3'b010: PrelimResultM = ProdM[P.XLEN*2-1:P.XLEN];   // mulhsu
      3'b011: PrelimResultM = ProdM[P.XLEN*2-1:P.XLEN];   // mulhu
      3'b100: PrelimResultM = QuotM;                      // div
      3'b101: PrelimResultM = QuotM;                      // divu
      3'b110: PrelimResultM = RemM;                       // rem
      3'b111: PrelimResultM = RemM;                       // remu
    endcase

  // Handle sign extension for W-type instructions
  flopenrc #(1) W64MReg(clk, reset, FlushM, ~StallM, W64E, W64M);
  if (P.XLEN == 64) begin : resmux // RV64 has W-type instructions
    assign MDUBaseResultM = W64M ? {{32{PrelimResultM[31]}}, PrelimResultM[31:0]} : PrelimResultM;
  end else begin : resmux // RV32 has no W-type instructions
    assign MDUBaseResultM = PrelimResultM;
  end

  // Course project extension: xrequant is executed like mul. Execute: left shift and 32x32 multiply;
  // Memory: rounding, shift, zero point, saturation. The result takes the place of the mul/div result,
  // so dependents are stalled by the same MDUStallD logic as for mul.
  if (P.XQMAC8_SUPPORTED && P.XLEN == 64) begin : xreq
    logic              XReqM;
    logic [P.XLEN-1:0] XReqResultM;
    flopenrc #(1) XReqMReg(clk, reset, FlushM, ~StallM, XReqE, XReqM);
    xrequant #(P.XLEN) xrequant(.clk, .reset, .StallM, .FlushM, .ForwardedSrcAE, .ForwardedSrcBE, .ResultM(XReqResultM));
    assign MDUReqResultM = XReqM ? XReqResultM : MDUBaseResultM;
  end else begin : noxreq
    assign MDUReqResultM = MDUBaseResultM;
  end

  // Course project extension X7: accumulator file (xqmacc, xqmrd); xqmrd's result replaces the mul/div result
  if (P.XACC_SUPPORTED && P.XQMAC8_SUPPORTED && P.XLEN == 64) begin : xaccgen
    logic              XQMrdM;
    logic [P.XLEN-1:0] XAccResultM;
    xacc #(P.XLEN) xacc(.clk, .reset, .StallM, .FlushM, .StallW, .FlushW, .XQMaccE, .XQMrdE, .AccIdxE, .XQDotE,
                        .XQMrdM, .ResultM(XAccResultM));
    assign MDUResultM = XQMrdM ? XAccResultM : MDUReqResultM;
  end else begin : noxacc
    assign MDUResultM = MDUReqResultM;
  end

  // Writeback stage pipeline register
  flopenrc #(P.XLEN) MDUResultWReg(clk, reset, FlushW, ~StallW, MDUResultM, MDUResultW);
endmodule // mdu
