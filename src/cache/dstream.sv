///////////////////////////////////////////
// dstream.sv
//
// Course project extension X9: multi-stream next-line D-cache prefetcher.
// Tracks NSTREAMS independent streams. On a demand load miss of line L, or a demand
// load hit that consumes the line a stream predicted, the stream's next address
// becomes L+1 and is marked pending. When the cache is idle, one pending line is
// offered as PrefetchAdr; the cache FSM fetches it into the D$ without stalling the
// CPU (unless a new demand access arrives mid-fetch).
//
// NSTREAMS = 8 matches the GEMM inner loop (8 ldpi streams). A single stream would
// thrash under that interleaving.
///////////////////////////////////////////

module dstream #(
  parameter PA_BITS = 56,
  parameter OFFSETLEN = 6,
  parameter NSTREAMS = 8
) (
  input  logic                 clk, reset,
  input  logic                 LoadAccess,
  input  logic                 LoadMiss,
  input  logic                 LoadHit,
  input  logic [PA_BITS-1:0]   PAdr,
  input  logic                 PrefetchIssue,
  input  logic                 PrefetchDone,
  input  logic                 PrefetchBusy,
  output logic                 PrefetchPending,
  output logic [PA_BITS-1:0]   PrefetchAdr
);
  localparam LINEADDRW = PA_BITS - OFFSETLEN;
  localparam IDXW = $clog2(NSTREAMS);

  logic [NSTREAMS-1:0]  Valid, Pending;
  logic [LINEADDRW-1:0] NextLine [NSTREAMS-1:0];
  logic [IDXW-1:0]      Victim, IssueIdx, MatchIdx, FreeIdx, IssuedIdx, AllocIdx;
  logic                 HaveMatch, HaveFree;
  logic [LINEADDRW-1:0] DemandLine, NextDemand;
  logic [NSTREAMS-1:0]  MatchOH, FreeOH, PendOH;

  assign DemandLine = PAdr[PA_BITS-1:OFFSETLEN];
  assign NextDemand = DemandLine + 1'b1;

  for (genvar i = 0; i < NSTREAMS; i++) begin : m
    assign MatchOH[i] = Valid[i] & (NextLine[i] == DemandLine);
    assign FreeOH[i]  = ~Valid[i];
    assign PendOH[i]  = Valid[i] & Pending[i];
  end
  assign HaveMatch = |MatchOH;
  assign HaveFree  = |FreeOH;

  always_comb begin
    MatchIdx = '0;
    FreeIdx  = '0;
    IssueIdx = '0;
    for (int i = NSTREAMS - 1; i >= 0; i--) begin
      if (MatchOH[i]) MatchIdx = IDXW'(i);
      if (FreeOH[i])  FreeIdx  = IDXW'(i);
      if (PendOH[i])  IssueIdx = IDXW'(i);
    end
  end

  flopenr #(IDXW) VictimReg(clk, reset, LoadAccess & LoadMiss & ~HaveFree, Victim + 1'b1, Victim);
  flopenr #(IDXW) IssuedReg(clk, reset, PrefetchIssue, IssueIdx, IssuedIdx);
  // Hold the issued line address for the whole fill. PrefetchAdr must not track IssueIdx
  // combinationally: after PrefetchIssue clears Pending[IssueIdx], IssueIdx can move to another
  // pending stream and would retarget EffPAdr / CacheBusAdr mid-fetch.
  logic [LINEADDRW-1:0] IssuedLine;
  flopenr #(LINEADDRW) IssuedLineReg(clk, reset, PrefetchIssue, NextLine[IssueIdx], IssuedLine);
  assign AllocIdx = HaveFree ? FreeIdx : Victim;

  // DEBUG A/B: force no prefetch issue. If blk_b8 PASSes, the fill path still corrupts under load.
  assign PrefetchPending = 1'b0; // (|PendOH) & ~PrefetchBusy;
  assign PrefetchAdr = {IssuedLine, {OFFSETLEN{1'b0}}};

  always_ff @(posedge clk) begin
    if (reset) begin
      Valid   <= '0;
      Pending <= '0;
      for (int i = 0; i < NSTREAMS; i++) NextLine[i] <= '0;
    end else begin
      if (LoadAccess & LoadMiss) begin
        Valid[AllocIdx]    <= 1'b1;
        Pending[AllocIdx]  <= 1'b1;
        NextLine[AllocIdx] <= NextDemand;
      end else if (LoadAccess & LoadHit & HaveMatch) begin
        Pending[MatchIdx]  <= 1'b1;
        NextLine[MatchIdx] <= NextDemand;
      end
      if (PrefetchIssue) Pending[IssueIdx]  <= 1'b0;
      if (PrefetchDone)  Pending[IssuedIdx] <= 1'b0;
    end
  end
endmodule
