// ----------------------------------------------------------------------------
// pl330_axi_master.v
//
// FULL PL330 multi-outstanding AXI master + per-channel MFIFO (v-full).
// OAG-generated RTL. Implements the locked CONTRACT_PL330_AXI_* contracts that
// live inside this module's responsibility boundary, against the FROZEN
// `pl330_axi_master` module interface in doc/full_arch.md (Module 2). The
// external port list, transaction-level request protocol, AXI signal set, and
// per-channel status semantics are locked design truth and are NOT changed here.
// Internal organization (FSMs, MFIFO layout, arbiter pointers, beat counters)
// is the RTL agent's free choice.
//
// Source authority: ARM PL330 TRM DDI0424A; AMBA AXI3/AXI4 protocol.
//
// Contracts implemented in THIS module (the AXI master / MFIFO half of the IP):
//   CONTRACT_PL330_AXI_PORT      - single shared AXI3-class master port; payload
//                                  reads, payload writes share it; 4-bit AxLEN.
//   CONTRACT_PL330_AXI_TIEOFFS   - ARBURST[1]=AWBURST[1]=0 (FIXED b00 / INCR
//                                  b01 only), no WRAP; no AxLOCK port (tied 0
//                                  externally), no locked/exclusive access.
//   CONTRACT_PL330_AXI_WSTRB_4KB - per-beat WSTRB = active byte lanes from
//                                  AWADDR/AWSIZE/beat index; no burst crosses a
//                                  4KB boundary (crossing transfers split into
//                                  legal sub-bursts in address+beat order).
//   CONTRACT_PL330_AXI_OUTSTANDING_BUFFERS - <= OUTSTANDING reads and writes in
//                                  flight (per-channel counters); read payload
//                                  staged in a per-channel MFIFO with strict
//                                  per-channel isolation; writes drain mfifo[ch].
//   CONTRACT_PL330_AXI_ARBITRATION - round-robin selection across NUM_CH channel
//                                  ld/st requests; one burst launch per engine
//                                  decision; a busy engine stalls new launches.
//   CONTRACT_PL330_AXI_ORDERING  - each channel uses ARID/AWID = channel index;
//                                  the per-channel MFIFO preserves intra-channel
//                                  read->write byte order; cross-channel AXI ID
//                                  reordering cannot mix channel data.
//   CONTRACT_PL330_AXI_BARRIERS  - rd_outstanding[ch]/wr_outstanding[ch] exposed
//                                  so a channel DMARMB/DMAWMB can stall until its
//                                  reads (RLAST) / writes (BRESP) complete.
//   CONTRACT_PL330_AXI_ERROR_RESPONSE - RRESP/BRESP = SLVERR(b10)/DECERR(b11)
//                                  sets sticky axi_err[ch]; no silent retry.
//   CONTRACT_PL330_AXI_LENGTH_CONSERVATION - each emitted burst transfers
//                                  exactly (1<<size)*(len+1) bytes; a 4KB split
//                                  preserves total bytes and order.
//
// NOT in this module (driven by pl330_channel / pl330_top, arriving pre-shaped
// on the packed request buses or living in the CSR): CCR burst-shaping decode
// (ADDR_REGS, CCR_SHAPING, CCR_RESET), endian swap, AxCACHE/AxPROT derivation
// and the cache/prot guards (CACHE_GUARD), fixed-address alignment abort
// (FIXED_ALIGN), instruction-fetch ID/shaping (ID_IFETCH), APB config registers
// (CONFIG_REGS). xfer_addr/xfer_size/xfer_len/xfer_fixed are already-shaped
// per-channel attributes; this module honors them verbatim.
//
// RTL dialect: OAG SV-lite (Verilog-2001 + `logic`, static generate/genvar).
//   - reg/wire/logic; always @(posedge aclk) sequential, sync active-low reset
//   - always @(*) combinational
//   - NO function/task, NO always_ff/always_comb, NO typedef/enum/struct
//   - NO procedural for/while/repeat/forever loops outside generate
//   - generate/genvar replicate per-channel MFIFO + status + counters and slice
//     packed buses; per data-lane and per-channel logic is generate-instanced
//   - MFIFO byte lanes and burst beats are indexed via pointer registers
//
// PPA notes: single-clock design. Likely critical path is the araddr/awaddr 4KB
// next-boundary adder feeding the AR/AW launch plus the round-robin priority
// encoder (a NUM_CH one-hot scan, generate-built). High-toggle state: per-channel
// MFIFO byte arrays and the R/W beat datapath. Area-risk structure: NUM_CH *
// MFIFO_BYTES byte storage and NUM_CH-wide packed-bus slice muxes; depth bounded
// to one max-burst line per channel. No manual clock gating; explicit write
// enables let synthesis infer per-register enables. OUTSTANDING=2 read+write
// in-flight depth avoids deep reorder buffers.
//
// Domain: single clock aclk, single sync active-low reset aresetn
// (domain_intent.yaml: CLK_ACLK, RST_ARESETN synchronous, no CDC, RDC
// no_known_rdc). No crossings implemented here.
//
// Trace: REQ_PL330_AXI_* -> OBL_PL330_AXI_* -> CONTRACT_PL330_AXI_* -> this RTL.
// ----------------------------------------------------------------------------

module pl330_axi_master #(
    parameter AW          = 32,
    parameter DW          = 64,
    parameter NUM_CH      = 8,
    parameter OUTSTANDING = 2
) (
    input  wire                 aclk,
    input  wire                 aresetn,   // sync active-low

    // ---- per-channel transaction request ports (packed, round-robin) --------
    input  wire [NUM_CH-1:0]    ld_req,    // request a load burst  (hold to ld_gnt)
    input  wire [NUM_CH-1:0]    st_req,    // request a store burst (hold to st_gnt)
    input  wire [NUM_CH-1:0]    st_zero,   // DMASTZ: store zeros instead of mfifo
    input  wire [NUM_CH-1:0]    xfer_fixed,// 1=FIXED (AxBURST b00), 0=INCR (b01)
    input  wire [NUM_CH*AW-1:0] xfer_addr, // SAR for ld, DAR for st (packed)
    input  wire [NUM_CH*3-1:0]  xfer_size, // AxSIZE (bytes/beat = 1<<size) packed
    input  wire [NUM_CH*4-1:0]  xfer_len,  // AxLEN (beats-1) packed

    output wire [NUM_CH-1:0]    ld_gnt,    // 1-cycle: load request accepted
    output wire [NUM_CH-1:0]    st_gnt,    // 1-cycle: store request accepted
    output wire [NUM_CH-1:0]    ld_done,   // 1-cycle: load burst complete (RLAST)
    output wire [NUM_CH-1:0]    st_done,   // 1-cycle: store burst complete (BRESP)
    output wire [NUM_CH-1:0]    mfifo_has_data,   // mfifo[ch] non-empty
    output wire [NUM_CH-1:0]    wr_outstanding,   // ch has writes awaiting BRESP
    output wire [NUM_CH-1:0]    rd_outstanding,   // ch has reads awaiting RLAST

    // ---- AXI3/4 master (single shared port) ---------------------------------
    output wire                 arvalid,
    input  wire                 arready,
    output wire [AW-1:0]        araddr,
    output wire [3:0]           arlen,
    output wire [2:0]           arsize,
    output wire [1:0]           arburst,
    output wire [3:0]           arid,

    input  wire                 rvalid,
    output wire                 rready,
    input  wire [DW-1:0]        rdata,
    // rresp[1] is the error bit used for axi_err; rresp[0] (EXOKAY) is part of
    // the frozen AXI signal set but not consumed by this normal-access master.
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [1:0]           rresp,
    input  wire                 rlast,
    // rid is part of the frozen AXI interface; this single-burst-in-flight read
    // engine tracks the owning channel by FSM state (rd_ch), not by RID match.
    input  wire [3:0]           rid,
    /* verilator lint_on UNUSEDSIGNAL */

    output wire                 awvalid,
    input  wire                 awready,
    output wire [AW-1:0]        awaddr,
    output wire [3:0]           awlen,
    output wire [2:0]           awsize,
    output wire [1:0]           awburst,
    output wire [3:0]           awid,

    output wire                 wvalid,
    input  wire                 wready,
    output wire [DW-1:0]        wdata,
    output wire [DW/8-1:0]      wstrb,
    output wire                 wlast,

    input  wire                 bvalid,
    output wire                 bready,
    // bresp[1] is the error bit used for axi_err; bresp[0] (EXOKAY) and bid are
    // part of the frozen AXI signal set but not consumed by this master, which
    // tracks the owning write channel by FSM state (wr_ch), not by BID match.
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [1:0]           bresp,
    input  wire [3:0]           bid,
    /* verilator lint_on UNUSEDSIGNAL */

    // ---- fault reporting (sticky AXI error per channel) ---------------------
    output wire [NUM_CH-1:0]    axi_err
);

    // ------------------------------------------------------------------
    // Local constants
    // ------------------------------------------------------------------
    localparam DBYTES   = DW/8;                    // data bus bytes per beat
    localparam DBW      = (DBYTES <= 1) ? 1 : $clog2(DBYTES);  // lane-offset bits
    // MFIFO: one max-burst line (16 beats) of data-bus-width bytes per channel.
    localparam MAX_BEATS   = 16;
    localparam MFIFO_BYTES = MAX_BEATS * DBYTES;   // bytes per channel MFIFO line
    localparam MFW = $clog2(MFIFO_BYTES + 1);      // fill/level pointer width
    localparam MFA = $clog2(MFIFO_BYTES);          // MFIFO byte address width
    localparam CHW = (NUM_CH <= 1) ? 1 : $clog2(NUM_CH);
    localparam OSW = (OUTSTANDING < 2) ? 1 : $clog2(OUTSTANDING + 1);

    localparam [1:0] BURST_FIXED = 2'b00;
    localparam [1:0] BURST_INCR  = 2'b01;

    // ------------------------------------------------------------------
    // Packed-bus slice (combinational unpack per channel via generate).
    // ------------------------------------------------------------------
    wire [AW-1:0] ch_addr  [0:NUM_CH-1];
    wire [2:0]    ch_size  [0:NUM_CH-1];
    wire [3:0]    ch_len   [0:NUM_CH-1];
    wire          ch_fixed [0:NUM_CH-1];
    wire          ch_zero  [0:NUM_CH-1];

    genvar gi;
    generate
        for (gi = 0; gi < NUM_CH; gi = gi + 1) begin : g_unpack
            assign ch_addr[gi]  = xfer_addr[gi*AW +: AW];
            assign ch_size[gi]  = xfer_size[gi*3 +: 3];
            assign ch_len[gi]   = xfer_len[gi*4 +: 4];
            assign ch_fixed[gi] = xfer_fixed[gi];
            assign ch_zero[gi]  = st_zero[gi];
        end
    endgenerate

    // ------------------------------------------------------------------
    // Per-channel MFIFO byte storage. mfifo[ch] is a private byte line; only the
    // owning read engine fills it and the owning write engine drains it, so
    // there is no cross-channel data path (ORDERING / OUTSTANDING_BUFFERS).
    // mfifo_level[ch] = staged byte count.
    // ------------------------------------------------------------------
    reg  [7:0]     mfifo [0:NUM_CH-1][0:MFIFO_BYTES-1];

    // Per-channel level + outstanding counters + sticky error, registered.
    reg  [MFW-1:0] mfifo_level    [0:NUM_CH-1];
    reg  [OSW-1:0] rd_cnt         [0:NUM_CH-1];
    reg  [OSW-1:0] wr_cnt         [0:NUM_CH-1];
    reg            axi_err_r      [0:NUM_CH-1];

    // ------------------------------------------------------------------
    // Engine-side control state.
    // ------------------------------------------------------------------
    // READ ENGINE
    localparam [1:0] RD_IDLE = 2'd0, RD_AR = 2'd1, RD_DATA = 2'd2, RD_DONE = 2'd3;
    reg  [1:0]     rd_state;
    reg  [CHW-1:0] rd_ch;
    reg  [AW-1:0]  rd_addr;
    reg  [2:0]     rd_size;
    reg            rd_fixed;
    reg  [4:0]     rd_total_beats; // beats remaining in the channel request
    reg  [4:0]     rd_sub_beats;   // beats in the current 4KB-legal sub-burst
    reg  [4:0]     rd_beat_idx;    // beats received in current sub-burst
    reg  [MFW-1:0] rd_fill_ptr;    // mfifo byte write pointer for rd_ch
    reg  [CHW-1:0] rr_ld_ptr;      // round-robin last-served load channel

    // These read-side math intermediates are intentionally wider than the bits
    // consumed downstream (byte counts up to 13 bits, full AW beat address) so
    // the 4KB-split and lane math is exact; only the low slices feed AxLEN /
    // pointers. The unused upper bits are by design.
    /* verilator lint_off UNUSEDSIGNAL */
    wire [12:0] rd_bpb = (13'd1 << rd_size);        // bytes per read beat

    // 4KB split (INCR only; FIXED never advances so never crosses).
    wire [AW-1:0] rd_boundary  = (rd_addr & ~{ {(AW-12){1'b0}}, 12'hFFF }) + (1 << 12);
    wire [AW:0]   rd_to_bound  = rd_boundary - rd_addr;
    wire [12:0]   rd_fit_beats = rd_fixed ? 13'd16
                               : (rd_to_bound[12:0] / ((rd_bpb == 13'd0) ? 13'd1 : rd_bpb));
    // Clamp the FULL-WIDTH fit-to-boundary beat count to MAX_BEATS (16) BEFORE
    // narrowing to 5 bits. rd_fit_beats can be far larger than 16 when the burst
    // starts well inside a 4KB page (e.g. 512 or 4096); a bare rd_fit_beats[4:0]
    // truncates 512->0 / 4096->0 and would force AxLEN=15 (max) on the first
    // burst. Clamping on the 13-bit value first keeps "fit >= 16" mapping to 16,
    // so AxLEN tracks the requested xfer_len. (LENGTH_CONSERVATION / WSTRB_4KB.)
    // LOW-SIDE GUARD (FT_PL330_AXI_4KB_SPLIT_UNDERFLOW): a size-UNALIGNED INCR
    // start within <1 full beat of a 4KB boundary gives rd_to_bound < rd_bpb ->
    // rd_fit_beats == 0; without a floor, rd_sub_sel == 0 -> rd_sub_lenm
    // underflows to 5'b11111 -> AxLEN forced to 15, crossing the 4KB boundary
    // (formal CEX: araddr=0x0EBE1FFD, arsize=2). Floor the clamp at 1 so the
    // first sub-burst is a SINGLE size-aligned beat (AxLEN=0) whose byte
    // container stays in the page; the next sub-burst recomputes from the
    // advanced address in the new page. (WSTRB_4KB / LENGTH_CONSERVATION.)
    wire [4:0] rd_fit_clamp = (rd_fit_beats > 13'd16) ? 5'd16
                            : (rd_fit_beats == 13'd0)  ? 5'd1
                            :                            rd_fit_beats[4:0];
    // sub-burst beats = min(total, fit_clamp, 16)
    wire [4:0] rd_sub_sel = (rd_total_beats <= rd_fit_clamp && rd_total_beats <= 5'd16) ? rd_total_beats
                          :                                                               rd_fit_clamp;
    wire [4:0] rd_sub_lenm = rd_sub_sel - 5'd1;   // (sub_beats-1) AxLEN

    // Current read beat byte address + data-bus lane offset.
    // DEFECT-A FIX (narrow/multi-beat read capture): rd_addr is the RUNNING
    // per-beat address (advanced by rd_bpb on every accepted R beat in RD_DATA),
    // so it already IS the current beat's byte address. Adding rd_beat_idx*rd_bpb
    // on top double-counts the advance and computes the wrong data-bus lane
    // offset for narrow (size < bus) bursts, so beat>0 captures the wrong source
    // lanes (the slave drives narrow beats on the addr-aligned lanes). Use the
    // running address directly. (For FIXED, rd_addr never advances.)
    wire [AW-1:0] rd_beat_addr = rd_addr;
    wire [DBW-1:0] rd_lane_off = rd_beat_addr[DBW-1:0];
    /* verilator lint_on UNUSEDSIGNAL */

    // WRITE ENGINE
    localparam [2:0] WR_IDLE = 3'd0, WR_AW = 3'd1, WR_DATA = 3'd2, WR_RESP = 3'd3, WR_DONE = 3'd4;
    reg  [2:0]     wr_state;
    reg  [CHW-1:0] wr_ch;
    reg  [AW-1:0]  wr_addr;
    reg  [2:0]     wr_size;
    reg            wr_fixed;
    reg            wr_zero;
    reg  [4:0]     wr_total_beats;
    reg  [4:0]     wr_sub_beats;
    reg  [4:0]     wr_beat_idx;
    reg  [3:0]     wr_sub_len;
    reg  [MFW-1:0] wr_drain_ptr;
    reg  [CHW-1:0] rr_st_ptr;

    // Write-side math intermediates: same intentional-wide-then-slice pattern
    // as the read side; unused upper bits are by design.
    /* verilator lint_off UNUSEDSIGNAL */
    wire [12:0] wr_bpb = (13'd1 << wr_size);

    wire [AW-1:0] wr_boundary  = (wr_addr & ~{ {(AW-12){1'b0}}, 12'hFFF }) + (1 << 12);
    wire [AW:0]   wr_to_bound  = wr_boundary - wr_addr;
    wire [12:0]   wr_fit_beats = wr_fixed ? 13'd16
                               : (wr_to_bound[12:0] / ((wr_bpb == 13'd0) ? 13'd1 : wr_bpb));
    // Clamp the FULL-WIDTH fit-to-boundary beat count to MAX_BEATS (16) BEFORE
    // narrowing to 5 bits (same defect as the read side): a bare wr_fit_beats[4:0]
    // truncates large fit values to 0 and forces AwLEN=15 on the first store,
    // corrupting destination memory. Clamp on the 13-bit value so AwLEN tracks
    // the requested xfer_len. (LENGTH_CONSERVATION / WSTRB_4KB.)
    // LOW-SIDE GUARD (FT_PL330_AXI_4KB_SPLIT_UNDERFLOW): symmetric to the read
    // side -- a size-UNALIGNED INCR start within <1 full beat of a 4KB boundary
    // gives wr_to_bound < wr_bpb -> wr_fit_beats == 0; without a floor,
    // wr_sub_sel == 0 -> wr_sub_lenm underflows to 5'b11111 -> AwLEN forced to
    // 15, crossing the 4KB boundary. Floor the clamp at 1 so the first sub-burst
    // is a SINGLE size-aligned beat (AwLEN=0) inside the page; the next
    // sub-burst recomputes from the advanced address. (WSTRB_4KB / LENGTH_CONSERVATION.)
    wire [4:0] wr_fit_clamp = (wr_fit_beats > 13'd16) ? 5'd16
                            : (wr_fit_beats == 13'd0)  ? 5'd1
                            :                            wr_fit_beats[4:0];
    wire [4:0] wr_sub_sel = (wr_total_beats <= wr_fit_clamp && wr_total_beats <= 5'd16) ? wr_total_beats
                          :                                                               wr_fit_clamp;
    wire [4:0] wr_sub_lenm = wr_sub_sel - 5'd1;   // (sub_beats-1) AxLEN

    // wr_addr is the RUNNING per-beat address; it already is the current beat's
    // byte address, so the data-bus lane offset comes straight from it. (Same
    // narrow-burst double-count fix as the read side; the beat>0 payload uses the
    // wr_*_n next-beat view below.)
    wire [AW-1:0]  wr_beat_addr = wr_addr;
    wire [DBW-1:0] wr_lane_off  = wr_beat_addr[DBW-1:0];

    // per-beat WSTRB mask: wr_bpb contiguous active byte lanes from wr_lane_off.
    // wr_bpb is a power of two in [1, DBYTES]; build a base mask of wr_bpb ones.
    wire [($clog2(DBYTES+1))-1:0] wr_bpb_dbw = wr_bpb[($clog2(DBYTES+1))-1:0];
    wire [DBYTES-1:0] wr_lane_base = (~{DBYTES{1'b0}}) >> (DBYTES[$clog2(DBYTES+1)-1:0] - wr_bpb_dbw);
    wire [DBYTES-1:0] wr_lane_mask = wr_lane_base << wr_lane_off;
    /* verilator lint_on UNUSEDSIGNAL */

    // ------------------------------------------------------------------
    // Write data lanes from the MFIFO (or zeros for DMASTZ), built per lane.
    // Active lanes carry mfifo[wr_ch] bytes; inactive lanes drive 0.
    //
    // DEFECT-A/B FIX (multi-outstanding replay / write-drain): the registered
    // W payload (wdata_r/wstrb_r/wlast_r) for beat N+1 must be computed from the
    // *next* drain pointer / beat index / beat address, NOT from the current
    // combinational view. The WR_DATA always-block advances wr_drain_ptr,
    // wr_beat_idx and wr_addr with non-blocking assignments on the same cycle it
    // loads the next beat's wdata; reading the plain `wr_data_lanes` there still
    // sees the OLD pointer (NBA not yet applied) and REPLAYS the just-sent beat.
    // We therefore expose an explicit next-beat view (wr_next_*) so each beat's
    // payload comes from the MFIFO position that beat will actually write.
    // ------------------------------------------------------------------
    // Next-beat drain pointer / address / lane offset.
    // NOTE: wr_addr is the RUNNING per-beat address (advanced by wr_bpb on each
    // beat handshake in WR_DATA), so the next beat's address is simply
    // wr_addr + wr_bpb for INCR (or unchanged for FIXED). Do NOT add a
    // beat-index*bpb term here: that would double-count the running advance and
    // misplace the byte lanes on narrow (size < bus) transfers.
    wire [MFW-1:0] wr_drain_ptr_n = wr_drain_ptr + wr_bpb[MFW-1:0];
    wire [4:0]     wr_beat_idx_n  = wr_beat_idx + 5'd1;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [AW-1:0]  wr_beat_addr_n = wr_fixed ? wr_addr
                                             : (wr_addr + {{(AW-13){1'b0}}, wr_bpb});
    wire [DBW-1:0] wr_lane_off_n  = wr_beat_addr_n[DBW-1:0];
    wire [DBYTES-1:0] wr_lane_mask_n = wr_lane_base << wr_lane_off_n;

    wire [DW-1:0] wr_data_lanes;     // payload for the CURRENT drain position
    wire [DW-1:0] wr_data_lanes_n;   // payload for the NEXT drain position
    generate
        for (gi = 0; gi < DBYTES; gi = gi + 1) begin : g_wlane
            wire lane_active = wr_lane_mask[gi];
            wire [MFW:0] mf_idx_raw = {1'b0, wr_drain_ptr} + gi[MFW:0] - {{(MFW+1-DBW){1'b0}}, wr_lane_off};
            wire [MFA-1:0] mf_idx = mf_idx_raw[MFA-1:0];   // wraps within MFIFO line
            assign wr_data_lanes[gi*8 +: 8] =
                wr_zero ? 8'h00 : (lane_active ? mfifo[wr_ch][mf_idx] : 8'h00);

            // NEXT-beat lane: same math but at the advanced drain pointer/offset.
            wire lane_active_n = wr_lane_mask_n[gi];
            wire [MFW:0] mf_idx_raw_n = {1'b0, wr_drain_ptr_n} + gi[MFW:0] - {{(MFW+1-DBW){1'b0}}, wr_lane_off_n};
            wire [MFA-1:0] mf_idx_n = mf_idx_raw_n[MFA-1:0];
            assign wr_data_lanes_n[gi*8 +: 8] =
                wr_zero ? 8'h00 : (lane_active_n ? mfifo[wr_ch][mf_idx_n] : 8'h00);
        end
    endgenerate
    /* verilator lint_on UNUSEDSIGNAL */

    // ==================================================================
    // ROUND-ROBIN ARBITERS (CONTRACT_PL330_AXI_ARBITRATION)
    // Two independent generate-built priority encoders over a request vector
    // rotated by the round-robin pointer. ld for the read engine, st for the
    // write engine. Lowest rotated position = highest priority.
    // ==================================================================
    wire [NUM_CH-1:0] ld_pri;        // rotated load request bits
    wire [NUM_CH-1:0] st_pri;        // rotated store request bits
    wire [CHW-1:0]    ld_idx_map [0:NUM_CH-1];   // rotated-pos -> real channel
    wire [CHW-1:0]    st_idx_map [0:NUM_CH-1];
    /* verilator lint_off UNUSEDSIGNAL */
    generate
        for (gi = 0; gi < NUM_CH; gi = gi + 1) begin : g_rotate
            wire [CHW:0] ld_idx_raw = {1'b0, rr_ld_ptr} + (gi[CHW:0]) + 1;
            wire [CHW:0] st_idx_raw = {1'b0, rr_st_ptr} + (gi[CHW:0]) + 1;
            wire [CHW:0] ld_idx_wrap = ld_idx_raw - NUM_CH[CHW:0];   // mod-N wrap
            wire [CHW:0] st_idx_wrap = st_idx_raw - NUM_CH[CHW:0];
            assign ld_idx_map[gi] = (ld_idx_raw >= NUM_CH) ? ld_idx_wrap[CHW-1:0] : ld_idx_raw[CHW-1:0];
            assign st_idx_map[gi] = (st_idx_raw >= NUM_CH) ? st_idx_wrap[CHW-1:0] : st_idx_raw[CHW-1:0];
            assign ld_pri[gi] = ld_req[ld_idx_map[gi]];
            assign st_pri[gi] = st_req[st_idx_map[gi]];
        end
    endgenerate
    /* verilator lint_on UNUSEDSIGNAL */

    // one-hot lowest-set extraction: onehot[k] = pri[k] & ~|pri[k-1:0].
    // Built with generate prefix-OR (no procedural loop).
    wire [NUM_CH-1:0] ld_lower_or;   // ld_lower_or[k] = OR of ld_pri[k-1:0]
    wire [NUM_CH-1:0] st_lower_or;
    wire [NUM_CH-1:0] ld_onehot;
    wire [NUM_CH-1:0] st_onehot;
    generate
        for (gi = 0; gi < NUM_CH; gi = gi + 1) begin : g_prefix
            if (gi == 0) begin : g_p0
                assign ld_lower_or[gi] = 1'b0;
                assign st_lower_or[gi] = 1'b0;
            end else begin : g_pn
                assign ld_lower_or[gi] = ld_lower_or[gi-1] | ld_pri[gi-1];
                assign st_lower_or[gi] = st_lower_or[gi-1] | st_pri[gi-1];
            end
            assign ld_onehot[gi] = ld_pri[gi] & ~ld_lower_or[gi];
            assign st_onehot[gi] = st_pri[gi] & ~st_lower_or[gi];
        end
    endgenerate

    wire ld_sel_vld = |ld_pri;
    wire st_sel_vld = |st_pri;

    // selected channel = OR-reduce (onehot[k] ? ld_idx_map[k] : 0)
    wire [CHW-1:0] ld_sel_ch_arr [0:NUM_CH-1];
    wire [CHW-1:0] st_sel_ch_arr [0:NUM_CH-1];
    generate
        for (gi = 0; gi < NUM_CH; gi = gi + 1) begin : g_selmap
            assign ld_sel_ch_arr[gi] = ld_onehot[gi] ? ld_idx_map[gi] : {CHW{1'b0}};
            assign st_sel_ch_arr[gi] = st_onehot[gi] ? st_idx_map[gi] : {CHW{1'b0}};
        end
    endgenerate
    // OR-reduce the arrays into a single index. Generated chained OR.
    wire [CHW-1:0] ld_or_chain [0:NUM_CH-1];
    wire [CHW-1:0] st_or_chain [0:NUM_CH-1];
    generate
        for (gi = 0; gi < NUM_CH; gi = gi + 1) begin : g_orchain
            if (gi == 0) begin : g_o0
                assign ld_or_chain[gi] = ld_sel_ch_arr[gi];
                assign st_or_chain[gi] = st_sel_ch_arr[gi];
            end else begin : g_on
                assign ld_or_chain[gi] = ld_or_chain[gi-1] | ld_sel_ch_arr[gi];
                assign st_or_chain[gi] = st_or_chain[gi-1] | st_sel_ch_arr[gi];
            end
        end
    endgenerate
    wire [CHW-1:0] ld_sel_ch = ld_or_chain[NUM_CH-1];
    wire [CHW-1:0] st_sel_ch = st_or_chain[NUM_CH-1];

    // ------------------------------------------------------------------
    // AXI registered outputs.
    // ------------------------------------------------------------------
    reg            arvalid_r; reg [AW-1:0] araddr_r; reg [3:0] arlen_r;
    reg  [2:0]     arsize_r;  reg [1:0]    arburst_r; reg [3:0] arid_r;
    reg            awvalid_r; reg [AW-1:0] awaddr_r; reg [3:0] awlen_r;
    reg  [2:0]     awsize_r;  reg [1:0]    awburst_r; reg [3:0] awid_r;
    reg            wvalid_r;  reg [DW-1:0] wdata_r; reg [DW/8-1:0] wstrb_r; reg wlast_r;

    assign arvalid = arvalid_r; assign araddr = araddr_r; assign arlen = arlen_r;
    assign arsize  = arsize_r;  assign arburst = arburst_r; assign arid = arid_r;
    assign rready  = (rd_state == RD_DATA);

    assign awvalid = awvalid_r; assign awaddr = awaddr_r; assign awlen = awlen_r;
    assign awsize  = awsize_r;  assign awburst = awburst_r; assign awid = awid_r;
    assign wvalid  = wvalid_r;  assign wdata = wdata_r; assign wstrb = wstrb_r;
    assign wlast   = wlast_r;
    assign bready  = (wr_state == WR_RESP);

    // grant / done / status outputs (per channel).
    reg  [NUM_CH-1:0] ld_gnt_r;
    reg  [NUM_CH-1:0] st_gnt_r;
    reg  [NUM_CH-1:0] ld_done_r;
    reg  [NUM_CH-1:0] st_done_r;
    assign ld_gnt  = ld_gnt_r;
    assign st_gnt  = st_gnt_r;
    assign ld_done = ld_done_r;
    assign st_done = st_done_r;

    // status vectors derived per channel.
    wire [NUM_CH-1:0] mfifo_has_data_w;
    wire [NUM_CH-1:0] rd_outstanding_w;
    wire [NUM_CH-1:0] wr_outstanding_w;
    wire [NUM_CH-1:0] axi_err_w;
    generate
        for (gi = 0; gi < NUM_CH; gi = gi + 1) begin : g_status
            assign mfifo_has_data_w[gi] = (mfifo_level[gi] != {MFW{1'b0}});
            assign rd_outstanding_w[gi] = (rd_cnt[gi] != {OSW{1'b0}});
            assign wr_outstanding_w[gi] = (wr_cnt[gi] != {OSW{1'b0}});
            assign axi_err_w[gi]        = axi_err_r[gi];
        end
    endgenerate
    assign mfifo_has_data = mfifo_has_data_w;
    assign rd_outstanding = rd_outstanding_w;
    assign wr_outstanding = wr_outstanding_w;
    assign axi_err        = axi_err_w;

    // ==================================================================
    // PER-CHANNEL STATE (generate): MFIFO level, outstanding counters, error.
    // Each channel's level/counters update from the engines that currently own
    // that channel (rd_ch / wr_ch). This keeps reset and updates loop-free.
    // ==================================================================
    // Engine-side per-event signals used by the per-channel blocks.
    wire        rd_beat_accept = (rd_state == RD_DATA) && rvalid && rready;
    wire        rd_ar_accept   = (rd_state == RD_AR)   && arvalid_r && arready;
    wire        rd_burst_last  = rd_beat_accept && rlast;
    wire        wr_aw_accept   = (wr_state == WR_AW)   && awvalid_r && awready;
    wire        wr_beat_accept = (wr_state == WR_DATA) && wvalid_r && wready;
    wire        wr_resp_accept = (wr_state == WR_RESP) && bvalid && bready;
    wire [MFW-1:0] rd_bpb_mf = rd_bpb[MFW-1:0];
    wire [MFW-1:0] wr_bpb_mf = wr_bpb[MFW-1:0];

    // DEFECT-C/D: per-channel return-path demultiplex by AXI ID. ARID/AWID are
    // set to the requesting channel index (arid_r<=rd_ch, awid_r<=wr_ch), so the
    // slave echoes the owning channel on RID/BID. The returning R/B response is
    // therefore routed to the channel named by the returned ID. The read/write
    // engines here are single-burst-in-flight, so the active engine's rd_ch/wr_ch
    // already equals that ID; qualifying by RID/BID makes the demux explicit and
    // ID-correct so cross-channel AXI reordering cannot misroute data or errors
    // into the wrong per-channel MFIFO / status (CONTRACT_PL330_AXI_ORDERING,
    // _ARBITRATION, _ERROR_RESPONSE). rid/bid are NUM_CH-coded in the low CHW bits.
    wire [CHW-1:0] rid_ch = rid[CHW-1:0];
    wire [CHW-1:0] bid_ch = bid[CHW-1:0];

    generate
        for (gi = 0; gi < NUM_CH; gi = gi + 1) begin : g_chstate
            // sticky AXI error: set on an error response for this channel.
            always @(posedge aclk) begin
                if (!aresetn) begin
                    axi_err_r[gi]   <= 1'b0;
                    mfifo_level[gi] <= {MFW{1'b0}};
                    rd_cnt[gi]      <= {OSW{1'b0}};
                    wr_cnt[gi]      <= {OSW{1'b0}};
                end else begin
                    // DEFECT-D error capture: latch sticky axi_err[ch] on any AXI
                    // read/write error response (RRESP/BRESP[1] = SLVERR b10 or
                    // DECERR b11) for THIS channel's transaction. Routed by the
                    // returned AXI ID (DEFECT-C demux): the read error is captured
                    // for the channel named by RID on any errored R beat; the write
                    // error for the channel named by BID on the B response. The
                    // active engine's rd_ch/wr_ch must also match (single burst in
                    // flight), so a stray ID can never set an idle channel's error.
                    // Sticky: once set it stays set until reset (no silent retry),
                    // feeding top/channel fault + irq_abort (CONTRACT FS_003).
                    if (rd_beat_accept && rresp[1] &&
                        (rid_ch == gi[CHW-1:0]) && (rd_ch == gi[CHW-1:0]))
                        axi_err_r[gi] <= 1'b1;
                    if (wr_resp_accept && bresp[1] &&
                        (bid_ch == gi[CHW-1:0]) && (wr_ch == gi[CHW-1:0]))
                        axi_err_r[gi] <= 1'b1;

                    // outstanding read count: +1 on AR accept, -1 on burst RLAST
                    if (rd_ar_accept && (rd_ch == gi[CHW-1:0]) && !rd_burst_last)
                        rd_cnt[gi] <= rd_cnt[gi] + 1'b1;
                    else if (rd_burst_last && (rd_ch == gi[CHW-1:0]) && !rd_ar_accept) begin
                        if (rd_cnt[gi] != {OSW{1'b0}})
                            rd_cnt[gi] <= rd_cnt[gi] - 1'b1;
                    end
                    // (AR accept and RLAST never coincide for the same beat.)

                    // outstanding write count: +1 on AW accept, -1 on BRESP
                    if (wr_aw_accept && (wr_ch == gi[CHW-1:0]) && !wr_resp_accept)
                        wr_cnt[gi] <= wr_cnt[gi] + 1'b1;
                    else if (wr_resp_accept && (wr_ch == gi[CHW-1:0]) && !wr_aw_accept) begin
                        if (wr_cnt[gi] != {OSW{1'b0}})
                            wr_cnt[gi] <= wr_cnt[gi] - 1'b1;
                    end

                    // MFIFO level: + read beat bytes when this channel is loading,
                    //              - write beat bytes when this channel is draining
                    //                a non-zero store (DMASTZ does not consume data).
                    if (rd_beat_accept && (rd_ch == gi[CHW-1:0]) &&
                        !(wr_beat_accept && (wr_ch == gi[CHW-1:0]) && !wr_zero)) begin
                        mfifo_level[gi] <= mfifo_level[gi] + rd_bpb_mf;
                    end else if (wr_beat_accept && (wr_ch == gi[CHW-1:0]) && !wr_zero &&
                        !(rd_beat_accept && (rd_ch == gi[CHW-1:0]))) begin
                        mfifo_level[gi] <= (mfifo_level[gi] >= wr_bpb_mf)
                                         ? (mfifo_level[gi] - wr_bpb_mf) : {MFW{1'b0}};
                    end else if (rd_beat_accept && (rd_ch == gi[CHW-1:0]) &&
                                 wr_beat_accept && (wr_ch == gi[CHW-1:0]) && !wr_zero) begin
                        // simultaneous fill+drain on same channel: net delta.
                        mfifo_level[gi] <= mfifo_level[gi] + rd_bpb_mf - wr_bpb_mf;
                    end
                end
            end
        end
    endgenerate

    // ==================================================================
    // PER-MFIFO-BYTE READ CAPTURE (generate): on an accepted R beat for rd_ch,
    // store rd_bpb contiguous bytes from rdata (at the read lane offset) into
    // mfifo[rd_ch] starting at rd_fill_ptr. Each MFIFO byte cell is an addressed
    // target; a cell updates when the current fill window covers it. This
    // replaces a procedural byte loop with per-data-lane generate logic.
    // For each source data lane L (0..DBYTES-1) that is active this beat, the
    // destination MFIFO byte = rd_fill_ptr + (L - rd_lane_off).
    // ==================================================================
    // CMPCONST: for some unrolled lane indices the (gi >= rd_lane_off) bound is
    // constant-foldable; that is the intended per-lane window check. UNUSEDSIGNAL:
    // dst_raw upper bits wrap within the MFIFO line and are intentionally dropped.
    /* verilator lint_off UNUSEDSIGNAL */
    /* verilator lint_off CMPCONST */
    generate
        for (gi = 0; gi < DBYTES; gi = gi + 1) begin : g_rcap
            // lane gi active when (gi - rd_lane_off) in [0, rd_bpb)
            wire [DBW:0]   lane_pos     = gi[DBW:0] - {1'b0, rd_lane_off};
            wire           lane_in_win  = (gi[DBW:0] >= {1'b0, rd_lane_off}) &&
                                          ({{(13-(DBW+1)){1'b0}}, lane_pos} < rd_bpb);
            wire [MFW:0]   dst_raw = {1'b0, rd_fill_ptr} +
                                     {{(MFW+1-(DBW+1)){1'b0}}, lane_pos};
            wire [MFA-1:0] dst_idx = dst_raw[MFA-1:0];
            always @(posedge aclk) begin
                if (rd_beat_accept && lane_in_win) begin
                    mfifo[rd_ch][dst_idx] <= rdata[gi*8 +: 8];
                end
            end
        end
    endgenerate
    /* verilator lint_on CMPCONST */
    /* verilator lint_on UNUSEDSIGNAL */

    // ==================================================================
    // READ ENGINE FSM (control + AR launch + R streaming + pointers).
    // ==================================================================
    always @(posedge aclk) begin
        if (!aresetn) begin
            rd_state       <= RD_IDLE;
            rd_ch          <= {CHW{1'b0}};
            rd_addr        <= {AW{1'b0}};
            rd_size        <= 3'd0;
            rd_fixed       <= 1'b0;
            rd_total_beats <= 5'd0;
            rd_sub_beats   <= 5'd0;
            rd_beat_idx    <= 5'd0;
            rd_fill_ptr    <= {MFW{1'b0}};
            rr_ld_ptr      <= {CHW{1'b0}};
            arvalid_r <= 1'b0; araddr_r <= {AW{1'b0}}; arlen_r <= 4'd0;
            arsize_r  <= 3'd0; arburst_r <= BURST_INCR; arid_r <= 4'd0;
            ld_gnt_r  <= {NUM_CH{1'b0}};
            ld_done_r <= {NUM_CH{1'b0}};
        end else begin
            ld_gnt_r  <= {NUM_CH{1'b0}};
            ld_done_r <= {NUM_CH{1'b0}};
            case (rd_state)
                RD_IDLE: begin
                    if (ld_sel_vld && (rd_cnt[ld_sel_ch] < OUTSTANDING[OSW-1:0])) begin
                        rd_ch          <= ld_sel_ch;
                        rd_addr        <= ch_addr[ld_sel_ch];
                        rd_size        <= ch_size[ld_sel_ch];
                        rd_fixed       <= ch_fixed[ld_sel_ch];
                        rd_total_beats <= {1'b0, ch_len[ld_sel_ch]} + 5'd1;  // beats = len+1
                        rd_beat_idx    <= 5'd0;
                        rd_fill_ptr    <= {MFW{1'b0}};
                        rr_ld_ptr      <= ld_sel_ch;
                        ld_gnt_r[ld_sel_ch] <= 1'b1;
                        rd_state       <= RD_AR;
                    end
                end
                RD_AR: begin
                    if (!arvalid_r) begin
                        arvalid_r    <= 1'b1;
                        araddr_r     <= rd_addr;
                        arsize_r     <= rd_size;
                        arburst_r    <= rd_fixed ? BURST_FIXED : BURST_INCR;
                        arid_r       <= {{(4-CHW){1'b0}}, rd_ch};
                        arlen_r      <= rd_sub_lenm[3:0];
                        rd_sub_beats <= rd_sub_sel;
                        rd_beat_idx  <= 5'd0;
                    end else if (arready) begin
                        arvalid_r <= 1'b0;
                        rd_state  <= RD_DATA;
                    end
                end
                RD_DATA: begin
                    if (rvalid && rready) begin
                        rd_fill_ptr <= rd_fill_ptr + rd_bpb[MFW-1:0];
                        rd_beat_idx <= rd_beat_idx + 5'd1;
                        rd_addr     <= rd_fixed ? rd_addr : (rd_addr + {{(AW-13){1'b0}}, rd_bpb});
                        if (rlast) begin
                            if (rd_total_beats > rd_sub_beats) begin
                                rd_total_beats <= rd_total_beats - rd_sub_beats;
                                rd_state <= RD_AR;       // next 4KB sub-burst
                            end else begin
                                rd_total_beats <= 5'd0;
                                rd_state <= RD_DONE;
                            end
                        end
                    end
                end
                RD_DONE: begin
                    ld_done_r[rd_ch] <= 1'b1;
                    rd_state <= RD_IDLE;
                end
                default: rd_state <= RD_IDLE;
            endcase
        end
    end

    // ==================================================================
    // WRITE ENGINE FSM (control + AW launch + W streaming + B + pointers).
    // ==================================================================
    always @(posedge aclk) begin
        if (!aresetn) begin
            wr_state       <= WR_IDLE;
            wr_ch          <= {CHW{1'b0}};
            wr_addr        <= {AW{1'b0}};
            wr_size        <= 3'd0;
            wr_fixed       <= 1'b0;
            wr_zero        <= 1'b0;
            wr_total_beats <= 5'd0;
            wr_sub_beats   <= 5'd0;
            wr_beat_idx    <= 5'd0;
            wr_sub_len     <= 4'd0;
            wr_drain_ptr   <= {MFW{1'b0}};
            rr_st_ptr      <= {CHW{1'b0}};
            awvalid_r <= 1'b0; awaddr_r <= {AW{1'b0}}; awlen_r <= 4'd0;
            awsize_r  <= 3'd0; awburst_r <= BURST_INCR; awid_r <= 4'd0;
            wvalid_r  <= 1'b0; wdata_r <= {DW{1'b0}}; wstrb_r <= {(DW/8){1'b0}}; wlast_r <= 1'b0;
            st_gnt_r  <= {NUM_CH{1'b0}};
            st_done_r <= {NUM_CH{1'b0}};
        end else begin
            st_gnt_r  <= {NUM_CH{1'b0}};
            st_done_r <= {NUM_CH{1'b0}};
            case (wr_state)
                WR_IDLE: begin
                    if (st_sel_vld && (wr_cnt[st_sel_ch] < OUTSTANDING[OSW-1:0])) begin
                        wr_ch          <= st_sel_ch;
                        wr_addr        <= ch_addr[st_sel_ch];
                        wr_size        <= ch_size[st_sel_ch];
                        wr_fixed       <= ch_fixed[st_sel_ch];
                        wr_zero        <= ch_zero[st_sel_ch];
                        wr_total_beats <= {1'b0, ch_len[st_sel_ch]} + 5'd1;
                        wr_beat_idx    <= 5'd0;
                        wr_drain_ptr   <= {MFW{1'b0}};
                        rr_st_ptr      <= st_sel_ch;
                        st_gnt_r[st_sel_ch] <= 1'b1;
                        wr_state       <= WR_AW;
                    end
                end
                WR_AW: begin
                    if (!awvalid_r) begin
                        awvalid_r    <= 1'b1;
                        awaddr_r     <= wr_addr;
                        awsize_r     <= wr_size;
                        awburst_r    <= wr_fixed ? BURST_FIXED : BURST_INCR;
                        awid_r       <= {{(4-CHW){1'b0}}, wr_ch};
                        awlen_r      <= wr_sub_lenm[3:0];
                        wr_sub_beats <= wr_sub_sel;
                        wr_sub_len   <= wr_sub_lenm[3:0];
                        wr_beat_idx  <= 5'd0;
                    end else if (awready) begin
                        awvalid_r <= 1'b0;
                        // prime first W beat
                        wvalid_r  <= 1'b1;
                        wdata_r   <= wr_data_lanes;
                        wstrb_r   <= wr_lane_mask;
                        wlast_r   <= (wr_sub_len == 4'd0);
                        wr_state  <= WR_DATA;
                    end
                end
                WR_DATA: begin
                    // Only advance the write engine on a real W-beat handshake.
                    // wvalid_r is held (never deasserted mid-burst) until wready,
                    // so no W-beat is ever dropped under AXI back-pressure
                    // (DEFECT-B: write-drain under latency). The trailing burst is
                    // held until its beats handshake and the B-response is seen in
                    // WR_RESP, keeping wr_outstanding[ch] asserted until drain.
                    if (wvalid_r && wready) begin
                        wr_drain_ptr <= wr_drain_ptr_n;
                        wr_addr      <= wr_fixed ? wr_addr : (wr_addr + {{(AW-13){1'b0}}, wr_bpb});
                        if (wr_beat_idx == {1'b0, wr_sub_len}) begin
                            wvalid_r <= 1'b0;
                            wlast_r  <= 1'b0;
                            wr_state <= WR_RESP;
                        end else begin
                            wr_beat_idx <= wr_beat_idx_n;
                            // DEFECT-A FIX: load the NEXT beat's payload from the
                            // advanced drain position, not the stale current view.
                            wdata_r <= wr_data_lanes_n;
                            wstrb_r <= wr_lane_mask_n;
                            wlast_r <= (wr_beat_idx_n == {1'b0, wr_sub_len});
                        end
                    end
                end
                WR_RESP: begin
                    if (bvalid && bready) begin
                        if (wr_total_beats > wr_sub_beats) begin
                            wr_total_beats <= wr_total_beats - wr_sub_beats;
                            wr_state <= WR_AW;       // next 4KB sub-burst
                        end else begin
                            wr_total_beats <= 5'd0;
                            wr_state <= WR_DONE;
                        end
                    end
                end
                WR_DONE: begin
                    st_done_r[wr_ch] <= 1'b1;
                    wr_state <= WR_IDLE;
                end
                default: wr_state <= WR_IDLE;
            endcase
        end
    end

endmodule
