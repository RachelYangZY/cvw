///////////////////////////////////////////
// cachefsm.sv
//
// Written:  Rose Thompson rose@rosethompson.net 25 August 2021
// Modified: David Harris, Alec Vercruysse, Limnanthes Serafini, Haiqua Ghaffar
//           Course project X9: STREAM_PREFETCH next-line D$ prefetch states
//
// Purpose: Cache controller state machine.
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

module cachefsm import cvw::*; #(parameter READ_ONLY_CACHE = 0, parameter STREAM_PREFETCH = 0) (
  input  logic       clk,
  input  logic       reset,
  // hazard and privilege unit
  input  logic       Stall,             // Stall the cache, preventing new accesses. In-flight access finished but does not return to READY
  input  logic       FlushStage,        // Pipeline flush of second stage (prevent writes and bus operations)
  input  logic       InvalidateFlushStage, // Flush of the stage issuing InvalidateCache (suppresses the invalidate)
  output logic       CacheCommitted,    // Cache has started bus operation that shouldn't be interrupted
  output logic       CacheStall,        // Cache stalls pipeline during multicycle operation
  // inputs from IEU
  input  logic [1:0] CacheRW,           // [1] Read, [0] Write
  input  logic       FlushCache,        // Flush all dirty lines back to memory
  input  logic       InvalidateCache,   // Clear all valid bits
  input  logic [3:0] CMOpM,             // 0001: cbo.inval; 0010: cbo.clean; 0100: cbo.flush; 1000: cbo.zero
  // Bus controls
  input  logic       CacheBusAck,       // Bus operation completed
  output logic [1:0] CacheBusRW,        // [1] Read (cache line fetch) or [0] write bus (cache line writeback)
  // performance counter outputs
  output logic       CacheMiss,         // Cache miss
  output logic       CacheAccess,       // Cache access

  // cache internals
  input  logic       Hit,               // Exactly 1 way hits
  input  logic       LineDirty,         // The selected line and way is dirty
  input  logic       HitLineDirty,      // The cache hit way is dirty
  input  logic       FlushAdrFlag,      // On last set of a cache flush
  input  logic       FlushWayFlag,      // On the last way for any set of a cache flush
  output logic       SelAdrData,        // [0] SRAM reads from NextAdr, [1] SRAM reads from PAdr
  output logic       SelAdrTag,         // [0] SRAM reads from NextAdr, [1] SRAM reads from PAdr
  output logic       SetValid,          // Set the valid bit in the selected way and set
  output logic       ClearValid,        // Clear the valid bit in the selected way and set
  output logic       SetDirty,          // Set the dirty bit in the selected way and set
  output logic       ClearDirty,        // Clear the dirty bit in the selected way and set
  output logic       SelWriteback,      // Overrides cached tag check to select a specific way and set for writeback
  output logic       LRUWriteEn,        // Update the LRU state
  output logic       SelVictim,         // Overrides HitWay Tag matching.  Selects the victim tag/data regardless of hit
  output logic       FlushAdrCntEn,     // Enable the counter for Flush Adr
  output logic       FlushWayCntEn,     // Enable the way counter during a flush
  output logic       FlushCntRst,       // Reset both flush counters
  output logic       SelFetchBuffer,    // Bypass the SRAM for a load hit by directly using the read data from the ahbcacheinterface's FetchBuffer
  output logic       CacheEn,           // Enable the cache memory arrays.  Disable hold read data constant
  // X9 stream prefetch
  input  logic       PrefetchPending,   // dstream has a line to fetch
  output logic       PrefetchSel,       // use PrefetchAdr as the cache address
  output logic       PrefetchBusy,      // prefetch bus op in flight (LSU gates BusStall)
  output logic       PrefetchIssue,     // accepted a pending prefetch this cycle
  output logic       PrefetchDone,      // prefetch finished or was skipped
  output logic       LoadAccess,        // demand load in ACCESS (for dstream)
  output logic       LoadMissOut,       // that load missed
  output logic       LoadHitOut         // that load hit
);

  logic              resetDelay;
  logic              AnyUpdateHit, AnyHit;
  logic              AnyMiss;
  logic              FlushFlag;
  logic              CMOWriteback;
  logic              CMOZeroNoEviction;
  logic              StallConditions;
  logic              DemandConflict;
  logic              PrefetchIdleStart;
  logic              LoadMiss;
  logic              PrefetchBusHold;
  logic              PrefetchSelAdr;

  typedef enum logic [3:0] {STATE_ACCESS,
                           STATE_FETCH,
                           STATE_WRITEBACK,
                           STATE_WRITE_LINE,
                           STATE_ADDRESS_SETUP,
                           STATE_FLUSH,
                           STATE_FLUSH_WRITEBACK,
                           STATE_PREFETCH_PROBE,   // drive PrefetchAdr into tag/data arrays
                           STATE_PREFETCH_CHECK,   // Hit/Dirty valid for that set (1-cycle RAM latency)
                           STATE_PREFETCH_FETCH,
                           STATE_PREFETCH_WRITE,
                           // Re-read demand PAdr for one cycle after PrefetchSel drops. Tag/data RAMs
                           // are synchronous: the first cycle with EffPAdr=PAdr still outputs the
                           // prefetch set, so Hit can false-match and return the wrong line.
                           STATE_PREFETCH_RECOVER
                           } statetype;

  statetype CurrState, NextState;

  assign AnyMiss = (CacheRW[0] | CacheRW[1]) & ~Hit & ~InvalidateCache; // exclusion-tag: cache AnyMiss
  assign AnyUpdateHit = (CacheRW[0]) & Hit;                            // exclusion-tag: icache storeAMO1
  assign AnyHit = AnyUpdateHit | (CacheRW[1] & Hit);                  // exclusion-tag: icache AnyUpdateHit
  assign CMOZeroNoEviction = CMOpM[CMO_ZERO] & (Hit | ~LineDirty);   // (hit or miss) with no writeback store zeros now
  // cbo.clean or cbo.flush of a dirty hit, or cbo.zero miss with a dirty victim, must write back first
  assign CMOWriteback = ((CMOpM[CMO_CLEAN] | CMOpM[CMO_FLUSH]) & Hit & HitLineDirty) | (CMOpM[CMO_ZERO] & ~Hit & LineDirty);

  assign FlushFlag = FlushAdrFlag & FlushWayFlag;
  assign LoadMiss = (CacheRW[1]) & ~Hit & ~InvalidateCache; // exclusion-tag: cache AnyMiss
  assign LoadAccess = (CurrState == STATE_ACCESS) & CacheRW[1] & ~FlushStage;
  assign LoadMissOut = LoadAccess & ~Hit & ~InvalidateCache;
  assign LoadHitOut  = LoadAccess & Hit;

  // outputs for the performance counters.
  assign CacheAccess = (|CacheRW) & ((CurrState == STATE_ACCESS & ~Stall & ~FlushStage) | (CurrState == STATE_ADDRESS_SETUP & ~Stall & ~FlushStage)); // exclusion-tag: icache CacheW
  assign CacheMiss = CurrState == STATE_WRITE_LINE; // one cycle per line fill; flushes and CMOs pass through ADDRESS_SETUP without a fill

  // Special case on reset.  When the FSM first exits reset, PCNextF no longer
  // points to the correct address, but PCF is the reset vector.  Read from PAdr for one cycle.
  flop #(1) resetDelayReg(.clk, .d(reset), .q(resetDelay));

  // Do not abandon an in-flight prefetch bus fill on FlushStage (AHB Flush is gated in the LSU).
  assign PrefetchBusHold = STREAM_PREFETCH &
                           ((CurrState == STATE_PREFETCH_FETCH) | (CurrState == STATE_PREFETCH_WRITE));

  always_ff @(posedge clk)
    if (reset)                                    CurrState <= STATE_ACCESS;
    else if (FlushStage & ~PrefetchBusHold)       CurrState <= STATE_ACCESS;
    else                                          CurrState <= NextState;

  assign DemandConflict = (|CacheRW) | FlushCache | (|CMOpM);
  assign PrefetchIdleStart = STREAM_PREFETCH & PrefetchPending & ~DemandConflict & ~Stall & ~InvalidateCache;

  always_comb begin
    NextState = STATE_ACCESS;
    case (CurrState)                                                                                        // exclusion-tag: icache state-case
      STATE_ACCESS:          if (InvalidateCache & ~InvalidateFlushStage)          NextState = STATE_ACCESS;          // exclusion-tag: dcache InvalidateCheck
                             else if (FlushCache & ~READ_ONLY_CACHE)               NextState = STATE_FLUSH;           // exclusion-tag: icache FLUSHStatement
                             else if (AnyMiss & (READ_ONLY_CACHE | ~LineDirty))    NextState = STATE_FETCH;           // exclusion-tag: icache FETCHStatement
                             else if ((AnyMiss | CMOWriteback) & ~READ_ONLY_CACHE) NextState = STATE_WRITEBACK;       // exclusion-tag: icache WRITEBACKStatement
                             else if ((|CMOpM) & ~CMOWriteback)                    NextState = STATE_ADDRESS_SETUP;   // any CMO without dirty writeback: stall and re-read SRAM next cycle
                             else if (PrefetchIdleStart)                           NextState = STATE_PREFETCH_PROBE;
                             else                                                  NextState = STATE_ACCESS;
      STATE_FETCH:           if (CacheBusAck)                                      NextState = STATE_WRITE_LINE;
                             else                                                  NextState = STATE_FETCH;
      STATE_WRITE_LINE:                                                            NextState = STATE_ADDRESS_SETUP;
      STATE_ADDRESS_SETUP:   if (Stall)                                            NextState = STATE_ADDRESS_SETUP;
                             else                                                  NextState = STATE_ACCESS;
      // exclusion-tag-start: icache case
      STATE_WRITEBACK:       if (CacheBusAck & ~(|CMOpM[3:1]))                     NextState = STATE_FETCH; // exclusion-tag: cachefsm-writeback-arm
                             else if (CacheBusAck)                                 NextState = STATE_ADDRESS_SETUP;   // ADDRESS_SETUP lowers CacheStall
                             else                                                  NextState = STATE_WRITEBACK;
      // eviction needs a delay as the bus fsm does not correctly handle sending the write command at the same time as getting back the bus ack.
      STATE_FLUSH:           if (LineDirty)                                        NextState = STATE_FLUSH_WRITEBACK;
                             else if (FlushFlag)                                   NextState = STATE_ADDRESS_SETUP;
                             else                                                  NextState = STATE_FLUSH;
      STATE_FLUSH_WRITEBACK: if (CacheBusAck & ~FlushFlag)                         NextState = STATE_FLUSH;
                             else if (CacheBusAck)                                 NextState = STATE_ADDRESS_SETUP;
                             else                                                  NextState = STATE_FLUSH_WRITEBACK; // exclusion-tag: cachefsm-flush-writeback-wait
      // exclusion-tag-end: icache case
      // X9: next-line prefetch. Tag/valid are registered (1-cycle latency): PROBE selects
      // PrefetchAdr, CHECK samples Hit/LineDirty. Install with PREFETCH_WRITE, then RECOVER
      // (re-read PAdr) — not ADDRESS_SETUP (that early-returns FetchBuffer at demand PAdr).
      STATE_PREFETCH_PROBE:  if (~STREAM_PREFETCH)                                 NextState = STATE_ACCESS;
                             else if (DemandConflict)                              NextState = STATE_PREFETCH_RECOVER;
                             else                                                  NextState = STATE_PREFETCH_CHECK;
      STATE_PREFETCH_CHECK:  if (~STREAM_PREFETCH)                                 NextState = STATE_ACCESS;
                             else if (DemandConflict)                              NextState = STATE_PREFETCH_RECOVER;
                             else if (Hit | LineDirty)                             NextState = STATE_ACCESS; // present, or skip dirty victim
                             else                                                  NextState = STATE_PREFETCH_FETCH;
      STATE_PREFETCH_FETCH:  if (~STREAM_PREFETCH)                                 NextState = STATE_ACCESS;
                             else if (CacheBusAck)                                 NextState = STATE_PREFETCH_WRITE;
                             else                                                  NextState = STATE_PREFETCH_FETCH;
      STATE_PREFETCH_WRITE:                                                        NextState = STATE_PREFETCH_RECOVER;
      STATE_PREFETCH_RECOVER:                                                      NextState = STATE_ACCESS;
      default:                                                                     NextState = STATE_ACCESS;
    endcase
  end

  assign PrefetchIssue = STREAM_PREFETCH & (CurrState == STATE_ACCESS) & (NextState == STATE_PREFETCH_PROBE);
  assign PrefetchDone  = STREAM_PREFETCH & (
                           ((CurrState == STATE_PREFETCH_CHECK) & (NextState == STATE_ACCESS)) |
                           (CurrState == STATE_PREFETCH_WRITE) |
                           (CurrState == STATE_PREFETCH_RECOVER));
  assign PrefetchSel   = STREAM_PREFETCH & (
                           (CurrState == STATE_PREFETCH_PROBE) |
                           (CurrState == STATE_PREFETCH_CHECK) |
                           (CurrState == STATE_PREFETCH_FETCH) |
                           (CurrState == STATE_PREFETCH_WRITE));
  // Busy covers RECOVER so a waiting demand stays stalled until Hit is for PAdr.
  assign PrefetchBusy  = PrefetchSel | (STREAM_PREFETCH & (CurrState == STATE_PREFETCH_RECOVER));
  // SRAM read address during prefetch. CHECK only consumes the PROBE read, so it reads NextSet:
  // the pipeline keeps running, and a load/store entering M at the end of CHECK must see its own
  // set when CHECK returns straight to ACCESS. FETCH re-reads the prefetch set before WRITE.
  assign PrefetchSelAdr = STREAM_PREFETCH & (
                            (CurrState == STATE_PREFETCH_PROBE) |
                            (CurrState == STATE_PREFETCH_FETCH) |
                            (CurrState == STATE_PREFETCH_WRITE) |
                            (CurrState == STATE_PREFETCH_RECOVER));

  // Idle prefetch is not a demand mem op: keep CacheCommitted low so the pipeline can flush.
  // PrefetchBusHold + LSU gating of AHB Flush keep the bus fill coherent.
  assign CacheCommitted = (CurrState != STATE_ACCESS) & ~(READ_ONLY_CACHE & (CurrState == STATE_ADDRESS_SETUP))
                          & ~(STREAM_PREFETCH & PrefetchBusy & ~DemandConflict);
  assign StallConditions = FlushCache | AnyMiss | (|CMOpM);                            // exclusion-tag: icache FlushCache
  assign CacheStall = (CurrState == STATE_ACCESS & StallConditions) | // exclusion-tag: icache StallStates
                      (CurrState == STATE_FETCH) |
                      (CurrState == STATE_WRITEBACK) |
                      (CurrState == STATE_WRITE_LINE) |
                      (CurrState == STATE_FLUSH) |
                      (CurrState == STATE_FLUSH_WRITEBACK) |
                      (STREAM_PREFETCH & (CurrState == STATE_PREFETCH_RECOVER)) |
                      (STREAM_PREFETCH & PrefetchSel & DemandConflict);
  // write enables internal to cache
  assign SetValid = CurrState == STATE_WRITE_LINE |
                    (CurrState == STATE_PREFETCH_WRITE) |
                    (CurrState == STATE_ACCESS & CMOZeroNoEviction) |
                    (CurrState == STATE_WRITEBACK & CacheBusAck & CMOpM[CMO_ZERO]);
  assign ClearValid = (CurrState == STATE_ACCESS & (CMOpM[CMO_INVAL] | (CMOpM[CMO_FLUSH] & ~HitLineDirty))) |
                      (CurrState == STATE_WRITEBACK & CMOpM[CMO_FLUSH] & CacheBusAck);
  assign LRUWriteEn = (((CurrState == STATE_ACCESS & (AnyHit | CMOZeroNoEviction)) |
                       (CurrState == STATE_WRITE_LINE) |
                       (CurrState == STATE_PREFETCH_WRITE)) & ~FlushStage) |
                      (CurrState == STATE_WRITEBACK & CMOpM[CMO_ZERO] & CacheBusAck);
  // exclusion-tag-start: icache flushdirtycontrols
  assign SetDirty = (CurrState == STATE_ACCESS & (AnyUpdateHit | CMOZeroNoEviction)) |         // exclusion-tag: icache SetDirty
                    (CurrState == STATE_WRITE_LINE & (CacheRW[0])) |
                    (CurrState == STATE_WRITEBACK & (CMOpM[CMO_ZERO] & CacheBusAck));
  assign ClearDirty = (CurrState == STATE_WRITE_LINE & ~(CacheRW[0])) |   // exclusion-tag: icache ClearDirty
                      (CurrState == STATE_PREFETCH_WRITE) |
                      (CurrState == STATE_FLUSH & LineDirty) | // This is wrong in a multicore snoop cache protocol.  Dirty must be cleared concurrently and atomically with writeback.  For single core cannot clear after writeback on bus ack and change flushadr.  Clears the wrong set.
  // Flush and eviction controls
                      CurrState == STATE_WRITEBACK & (CMOpM[CMO_CLEAN] | CMOpM[CMO_FLUSH]) & CacheBusAck;
  assign SelVictim = (CurrState == STATE_WRITEBACK & ((~CacheBusAck & ~(CMOpM[CMO_CLEAN] | CMOpM[CMO_FLUSH])) | (CacheBusAck & CMOpM[CMO_ZERO]))) |
                     (CurrState == STATE_ACCESS & ((AnyMiss & LineDirty) | (CMOZeroNoEviction & ~Hit))) |
                     (CurrState == STATE_WRITE_LINE) |
                     (CurrState == STATE_PREFETCH_CHECK) |
                     (CurrState == STATE_PREFETCH_FETCH) |
                     (CurrState == STATE_PREFETCH_WRITE);
  assign SelWriteback = (CurrState == STATE_WRITEBACK & (CMOpM[CMO_CLEAN] | CMOpM[CMO_FLUSH] | ~CacheBusAck)) | // exclusion-tag: cachefsm-sel-writeback
                        (CurrState == STATE_ACCESS & AnyMiss & LineDirty);
  // coverage off -item e 1 -fecexprrow 1
  // (state is always FLUSH_WRITEBACK when FlushWayFlag & CacheBusAck)
  assign FlushAdrCntEn = (CurrState == STATE_FLUSH_WRITEBACK & FlushWayFlag & CacheBusAck) |
                         (CurrState == STATE_FLUSH & FlushWayFlag & ~LineDirty);
  assign FlushWayCntEn = (CurrState == STATE_FLUSH & ~LineDirty) |
                         (CurrState == STATE_FLUSH_WRITEBACK & CacheBusAck);
  assign FlushCntRst = (CurrState == STATE_FLUSH & FlushFlag & ~LineDirty) |
                       (CurrState == STATE_FLUSH_WRITEBACK & FlushFlag & CacheBusAck);
  // exclusion-tag-end: icache flushdirtycontrols
  // Bus interface controls
  assign CacheBusRW[1] = (CurrState == STATE_ACCESS & AnyMiss & ~LineDirty) | // exclusion-tag: icache CacheBusRCauses
                         (CurrState == STATE_FETCH & ~CacheBusAck) |
                         (CurrState == STATE_WRITEBACK & CacheBusAck & ~(|CMOpM)) |
                         (CurrState == STATE_PREFETCH_FETCH & ~CacheBusAck);

  assign CacheBusRW[0] = (CurrState == STATE_ACCESS & LoadMiss & LineDirty) | // exclusion-tag: icache CacheBusW
                         (CurrState == STATE_WRITEBACK & ~CacheBusAck) |
                         (CurrState == STATE_FLUSH_WRITEBACK & ~CacheBusAck) |
                         (CurrState == STATE_WRITEBACK & (CMOpM[CMO_CLEAN] | CMOpM[CMO_FLUSH]) & ~CacheBusAck);

  assign SelAdrData = (CurrState == STATE_ACCESS & (CacheRW[0] | AnyMiss | (|CMOpM))) | // exclusion-tag: icache SelAdrCauses // changes if store delay hazard removed
                      (CurrState == STATE_FETCH) |
                      (CurrState == STATE_WRITEBACK) |
                      (CurrState == STATE_WRITE_LINE) |
                      PrefetchSelAdr |
                      resetDelay;
  assign SelAdrTag = (CurrState == STATE_ACCESS & (AnyMiss | (|CMOpM))) | // exclusion-tag: icache SelAdrTag // changes if store delay hazard removed
                     (CurrState == STATE_FETCH) |
                     (CurrState == STATE_WRITEBACK) |
                     (CurrState == STATE_WRITE_LINE) |
                     PrefetchSelAdr |
                     resetDelay;
  assign SelFetchBuffer = CurrState == STATE_WRITE_LINE | CurrState == STATE_ADDRESS_SETUP;
  assign CacheEn = (~Stall | StallConditions) | (CurrState != STATE_ACCESS) | reset | InvalidateCache | PrefetchSel |
                   (STREAM_PREFETCH & (CurrState == STATE_PREFETCH_RECOVER)); // exclusion-tag: dcache CacheEn

endmodule // cachefsm
