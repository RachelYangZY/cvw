///////////////////////////////////////////////////////////////////////////////////////////////
// xqmac8.sv
//
// Course project extension (custom-0, funct7 = 0x2b, funct3 = 0).
// Eight-lane signed int8 dot product: result = sum over lane i of a[8i+7:8i] * b[8i+7:8i],
// sign-extended to XLEN. Purely combinational; used as an ALU-class result in the Execute stage.
// Reference: xqmac8_reference() in the project repo (src/kernels/xqmac8.c).
///////////////////////////////////////////////////////////////////////////////////////////////

module xqmac8 #(parameter XLEN = 64) (
  input  logic [XLEN-1:0] A, B,   // eight packed int8 lanes (lane 0 is bits [7:0])
  output logic [XLEN-1:0] Y       // sum of the eight products, sign-extended
);
  // Each product fits in 16 bits signed (|p| <= 16384); the sum of eight fits in 19 bits signed.
  logic signed [15:0] prod [7:0];
  logic signed [18:0] sum;

  always_comb begin
    for (int i = 0; i < 8; i++)
      prod[i] = $signed(A[8*i +: 8]) * $signed(B[8*i +: 8]);
    sum = '0;
    for (int i = 0; i < 8; i++)
      sum = sum + 19'(prod[i]);
  end

  assign Y = {{(XLEN-19){sum[18]}}, sum};
endmodule
