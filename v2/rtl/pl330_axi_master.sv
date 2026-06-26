module pl330_axi_master #(
  parameter DATA_WIDTH = 32,
  parameter AXI_ID_WIDTH = 4,
  parameter READ_ISSUING_CAP = 1,
  parameter WRITE_ISSUING_CAP = 1
) (
  input  logic                    aclk,
  input  logic                    aresetn,
  input  logic                    cmd_read_valid_i,
  input  logic                    cmd_write_valid_i,
  input  logic [31:0]             cmd_addr_i,
  input  logic [31:0]             cmd_ccr_i,
  input  logic [2:0]              cmd_channel_i,
  input  logic                    cmd_channel_ns_i,
  input  logic                    cmd_store_zero_i,
  input  logic [DATA_WIDTH-1:0]   cmd_wdata_i,
  output logic                    cmd_read_accept_o,
  output logic                    cmd_write_accept_o,
  output logic [31:0]             awaddr,
  output logic [1:0]              awburst,
  output logic [3:0]              awcache,
  output logic [AXI_ID_WIDTH-1:0] awid,
  output logic [3:0]              awlen,
  output logic [2:0]              awprot,
  input  logic                    awready,
  output logic [2:0]              awsize,
  output logic                    awvalid,
  output logic [DATA_WIDTH-1:0]   wdata,
  output logic [AXI_ID_WIDTH-1:0] wid,
  output logic                    wlast,
  input  logic                    wready,
  output logic [(DATA_WIDTH/8)-1:0] wstrb,
  output logic                    wvalid,
  input  logic [AXI_ID_WIDTH-1:0] bid,
  output logic                    bready,
  input  logic [1:0]              bresp,
  input  logic                    bvalid,
  output logic [31:0]             araddr,
  output logic [1:0]              arburst,
  output logic [3:0]              arcache,
  output logic [AXI_ID_WIDTH-1:0] arid,
  output logic [3:0]              arlen,
  output logic [2:0]              arprot,
  input  logic                    arready,
  output logic [2:0]              arsize,
  output logic                    arvalid,
  input  logic [DATA_WIDTH-1:0]   rdata,
  input  logic [AXI_ID_WIDTH-1:0] rid,
  input  logic                    rlast,
  output logic                    rready,
  input  logic [1:0]              rresp,
  input  logic                    rvalid,
  output logic                    axi_resp_error_o,
  output logic [3:0]              outstanding_reads_o,
  output logic [3:0]              outstanding_writes_o,
  // Wave E2: channel-tagged transfer-completion strobes for DMALDP/DMASTP
  // peripheral acknowledge timing (TRM 2.6.5 L1226-L1235). A read completes
  // (DMALDP ack) when rvalid & rlast; a write completes (DMASTP ack) on
  // bvalid (buffered write response). The completed-transaction channel comes
  // from the AXI id, which carries cmd_channel_i (see cmd_axi_id_w).
  output logic                    read_resp_done_o,
  output logic [2:0]              read_resp_channel_o,
  output logic                    write_resp_done_o,
  output logic [2:0]              write_resp_channel_o,
  // Wave E3 multi-beat data movement. READ: each accepted read beat is
  // forwarded to the MFIFO (TRM B.1 read-side data manipulation). WRITE: each
  // write beat pulls the next MFIFO entry instead of replaying one captured
  // word.
  output logic [DATA_WIDTH-1:0]   read_data_o,
  output logic                    read_data_valid_o,
  output logic [2:0]              read_data_channel_o,
  input  logic [DATA_WIDTH-1:0]   store_data_i,
  input  logic                    store_data_valid_i,
  output logic                    store_data_req_o,
  // Wave E4: NS-channel secure-AXI violation. A Non-secure channel
  // (cmd_channel_ns_i=1) that programs PROT[1] LOW (CCR src/dst prot bit clear)
  // must abort, not be silently coerced (TRM CCRn prot notes L2983-L2986 /
  // L3038-L3040). The flag feeds ch_rdwr_err in fault_abort; prot bits are now
  // driven directly from the CCR with no auto-mask.
  output logic                    prot_secure_violation_o,
  // Wave E4b: AXI transfer-size limit violation (TRM 2.10.4 L1795-L1799).
  // "If you program the src_burst_size or dst_burst_size fields to be larger
  // than [the configured AXI data bus width] then the DMAC signals a precise
  // abort." The wire path still clamps to AXI_SIZE_MAX so an unrelated legal
  // burst is never corrupted, but the over-size programming is reported here as
  // a PRECISE abort (operand_invalid FTRn[1]) and aborts the channel upstream
  // rather than being silently absorbed. The offending channel is implicit: the
  // channel thread consumes this flag on its own load/store issue cycle.
  output logic                    burst_size_violation_o,
  // Wave E6 (additive): instruction-fetch read client. A SECOND AR client that
  // shares the single physical AR/R channel with the data read. It is granted
  // ONLY when the data-read path is fully idle (no AR in flight, no split
  // pending, no outstanding reads, no data-read command this cycle), so data
  // reads keep strict priority and the existing data-read AR/accept logic is
  // bit-identical when no fetch is requested. The instruction-fetch attributes
  // are supplied pre-computed by pl330_instr_fetch (TRM-derived), NOT from
  // cmd_ccr_i. Returning R beats are demuxed by the fetch-class flag.
  input  logic                    fetch_read_valid_i,
  input  logic [31:0]             fetch_addr_i,
  input  logic [AXI_ID_WIDTH-1:0] fetch_arid_i,
  input  logic [3:0]              fetch_arcache_i,
  input  logic [2:0]              fetch_arprot_i,
  input  logic [3:0]              fetch_arlen_i,
  input  logic [2:0]              fetch_arsize_i,
  input  logic [1:0]              fetch_arburst_i,
  output logic                    fetch_read_accept_o,
  output logic [DATA_WIDTH-1:0]   fetch_rdata_o,
  output logic                    fetch_rvalid_o,
  output logic                    fetch_rlast_o,
  output logic                    fetch_rresp_err_o
);

  localparam [2:0] AXI_SIZE_MAX = (DATA_WIDTH == 128) ? 3'b100 :
                                  (DATA_WIDTH == 64)  ? 3'b011 :
                                  (DATA_WIDTH == 32)  ? 3'b010 : 3'b000;

  // FT_20260624T214347Z fix: partial-beat WSTRB byte-lane masking for unaligned
  // / narrow / fixed-destination stores (TRM Appendix B.3 + AXI write-strobe
  // semantics). STRB_BYTES is the bus byte count; BUS_ADDR_BITS = log2(bytes) is
  // the width of the in-bus byte offset (e.g. 2 for a 32-bit bus). These are used
  // by the combinational wstrb_beat_w generator below; for a fully aligned
  // full-width beat (offset 0, beat size == bus width) the generator returns the
  // all-ones strobe, so every previously-closed aligned/fixed-size write keeps
  // WSTRB = {STRB_BYTES{1'b1}} byte-identically.
  localparam integer STRB_BYTES = DATA_WIDTH / 8;
  localparam integer BUS_ADDR_BITS = (STRB_BYTES <= 1)  ? 1 :
                                     (STRB_BYTES <= 2)  ? 1 :
                                     (STRB_BYTES <= 4)  ? 2 :
                                     (STRB_BYTES <= 8)  ? 3 : 4;

  logic [3:0] wbeat_count_q;
  // Wave E6: instruction-fetch read in-flight flag. While set, the shared R
  // channel belongs to the fetch client (data reads are guaranteed idle because
  // a fetch is only granted when no data read is outstanding).
  logic        fetch_read_active_q;
  logic       read_split_pending_q;
  logic [31:0] read_next_addr_q;
  logic [4:0]  read_remaining_beats_q;
  logic [1:0]  read_saved_burst_q;
  logic [3:0]  read_saved_cache_q;
  logic [AXI_ID_WIDTH-1:0] read_saved_id_q;
  logic [2:0]  read_saved_prot_q;
  logic [2:0]  read_saved_size_q;
  logic       write_split_pending_q;
  logic [31:0] write_next_addr_q;
  logic [4:0]  write_remaining_beats_q;
  logic [1:0]  write_saved_burst_q;
  logic [3:0]  write_saved_cache_q;
  logic [AXI_ID_WIDTH-1:0] write_saved_id_q;
  logic [2:0]  write_saved_prot_q;
  logic [2:0]  write_saved_size_q;
  logic [DATA_WIDTH-1:0] write_saved_data_q;
  logic                  write_store_zero_q;

  wire [2:0] read_size_w;
  wire [2:0] write_size_w;
  wire [2:0] read_issue_size_w;
  wire [2:0] write_issue_size_w;
  wire [3:0] read_len_w;
  wire [3:0] write_len_w;
  wire [4:0] read_requested_beats_w;
  wire [4:0] write_requested_beats_w;
  wire [4:0] read_issue_beats_w;
  wire [4:0] write_issue_beats_w;
  wire [4:0] read_remaining_after_cmd_w;
  wire [4:0] write_remaining_after_cmd_w;
  wire [2:0] read_remainder_issue_size_w;
  wire [2:0] write_remainder_issue_size_w;
  wire [4:0] read_remainder_issue_beats_w;
  wire [4:0] write_remainder_issue_beats_w;
  wire [4:0] read_remaining_after_remainder_w;
  wire [4:0] write_remaining_after_remainder_w;
  wire       read_credit_w;
  wire       write_credit_w;
  wire       read_resp_done_w;
  wire       write_resp_done_w;
  wire       read_addr_done_w;
  wire       write_addr_done_w;
  wire       write_data_done_w;
  wire [2:0] read_prot_w;
  wire [2:0] write_prot_w;
  wire [3:0] read_cache_w;
  wire [3:0] write_cache_w;
  wire [AXI_ID_WIDTH-1:0] cmd_axi_id_w;
  wire       read_remainder_launch_w;
  wire       write_remainder_launch_w;
  wire [3:0] read_remainder_len_w;
  wire [3:0] write_remainder_len_w;
  wire [4:0] read_len5_w;
  wire [4:0] write_len5_w;
  wire [4:0] read_remainder_len5_w;
  wire [4:0] write_remainder_len5_w;
  wire [12:0] read_cmd_bytes_left_w;
  wire [12:0] write_cmd_bytes_left_w;
  wire [12:0] read_remainder_bytes_left_w;
  wire [12:0] write_remainder_bytes_left_w;
  wire [31:0] read_cmd_next_addr_w;
  wire [31:0] write_cmd_next_addr_w;
  wire [31:0] read_remainder_next_addr_w;
  wire [31:0] write_remainder_next_addr_w;
  logic [2:0] read_issue_size_r;
  logic [2:0] write_issue_size_r;
  logic [2:0] read_remainder_issue_size_r;
  logic [2:0] write_remainder_issue_size_r;
  logic [12:0] read_size_bytes_r;
  logic [12:0] write_size_bytes_r;
  logic [12:0] read_remainder_size_bytes_r;
  logic [12:0] write_remainder_size_bytes_r;
  logic [12:0] read_cmd_beats_left_r;
  logic [12:0] write_cmd_beats_left_r;
  logic [12:0] read_remainder_beats_left_r;
  logic [12:0] write_remainder_beats_left_r;
  logic [4:0] read_issue_beats_r;
  logic [4:0] write_issue_beats_r;
  logic [4:0] read_remainder_issue_beats_r;
  logic [4:0] write_remainder_issue_beats_r;
  logic [4:0] read_clipped_beats_r;
  logic [4:0] write_clipped_beats_r;
  logic [4:0] read_remainder_clipped_beats_r;
  logic [4:0] write_remainder_clipped_beats_r;
  logic [31:0] read_cmd_advance_bytes_r;
  logic [31:0] write_cmd_advance_bytes_r;
  logic [31:0] read_remainder_advance_bytes_r;
  logic [31:0] write_remainder_advance_bytes_r;

  assign read_size_w         = (cmd_ccr_i[3:1] > AXI_SIZE_MAX) ? AXI_SIZE_MAX : cmd_ccr_i[3:1];
  assign write_size_w        = (cmd_ccr_i[17:15] > AXI_SIZE_MAX) ? AXI_SIZE_MAX : cmd_ccr_i[17:15];
  assign read_issue_size_w   = read_issue_size_r;
  assign write_issue_size_w  = write_issue_size_r;
  assign read_requested_beats_w = {1'b0, cmd_ccr_i[7:4]} + 5'd1;
  assign write_requested_beats_w = {1'b0, cmd_ccr_i[21:18]} + 5'd1;
  assign read_issue_beats_w  = read_issue_beats_r;
  assign write_issue_beats_w = write_issue_beats_r;
  assign read_remaining_after_cmd_w = read_requested_beats_w - read_issue_beats_w;
  assign write_remaining_after_cmd_w = write_requested_beats_w - write_issue_beats_w;
  assign read_len5_w         = read_issue_beats_w - 5'd1;
  assign write_len5_w        = write_issue_beats_w - 5'd1;
  assign read_len_w          = (read_issue_beats_w == 5'd0) ? 4'h0 : read_len5_w[3:0];
  assign write_len_w         = (write_issue_beats_w == 5'd0) ? 4'h0 : write_len5_w[3:0];
  assign read_remainder_issue_size_w = read_remainder_issue_size_r;
  assign write_remainder_issue_size_w = write_remainder_issue_size_r;
  assign read_remainder_issue_beats_w = read_remainder_issue_beats_r;
  assign write_remainder_issue_beats_w = write_remainder_issue_beats_r;
  assign read_remaining_after_remainder_w = read_remaining_beats_q - read_remainder_issue_beats_w;
  assign write_remaining_after_remainder_w = write_remaining_beats_q - write_remainder_issue_beats_w;
  assign read_remainder_len5_w = read_remainder_issue_beats_w - 5'd1;
  assign write_remainder_len5_w = write_remainder_issue_beats_w - 5'd1;
  assign read_remainder_len_w = (read_remainder_issue_beats_w == 5'd0) ? 4'h0 : read_remainder_len5_w[3:0];
  assign write_remainder_len_w = (write_remainder_issue_beats_w == 5'd0) ? 4'h0 : write_remainder_len5_w[3:0];
  assign read_cmd_bytes_left_w = 13'h1000 - {1'b0, cmd_addr_i[11:0]};
  assign write_cmd_bytes_left_w = 13'h1000 - {1'b0, cmd_addr_i[11:0]};
  assign read_remainder_bytes_left_w = 13'h1000 - {1'b0, read_next_addr_q[11:0]};
  assign write_remainder_bytes_left_w = 13'h1000 - {1'b0, write_next_addr_q[11:0]};
  assign read_cmd_next_addr_w = cmd_addr_i + read_cmd_advance_bytes_r;
  assign write_cmd_next_addr_w = cmd_addr_i + write_cmd_advance_bytes_r;
  assign read_remainder_next_addr_w = read_next_addr_q + read_remainder_advance_bytes_r;
  assign write_remainder_next_addr_w = write_next_addr_q + write_remainder_advance_bytes_r;
  assign read_credit_w       = (outstanding_reads_o < READ_ISSUING_CAP);
  assign write_credit_w      = (outstanding_writes_o < WRITE_ISSUING_CAP);
  // Wave E6: the shared AR/R address/response handshakes. When a fetch read is
  // in flight (fetch_read_active_q) these handshakes belong to the fetch client;
  // the DATA-class qualified versions below (read_addr_done_data_w /
  // read_resp_done_data_w) drive the data outstanding counter and MFIFO egress
  // so a fetch never perturbs data-read accounting.
  assign read_addr_done_w    = arvalid & arready;
  assign write_addr_done_w   = awvalid & awready;
  assign read_resp_done_w    = rvalid & rready & rlast;
  wire read_addr_done_data_w;
  wire read_resp_done_data_w;
  wire read_resp_done_fetch_w;
  assign read_addr_done_data_w  = read_addr_done_w & !fetch_read_active_q;
  assign read_resp_done_data_w  = read_resp_done_w & !fetch_read_active_q;
  assign read_resp_done_fetch_w = read_resp_done_w &  fetch_read_active_q;
  assign write_resp_done_w   = bvalid & bready;
  assign write_data_done_w   = wvalid & wready & wlast;
  // Wave E4: drive PROT directly from CCR (no NS auto-mask). prot[1] now
  // reflects the programmed src/dst prot ctrl bit; a NS channel that programs
  // prot[1] LOW is reported via prot_secure_violation_o and aborted upstream
  // rather than coerced to Secure (TRM L2983-L2986 / L3038-L3040).
  assign read_prot_w         = {cmd_ccr_i[10], cmd_ccr_i[9], cmd_ccr_i[8]};
  assign write_prot_w        = {cmd_ccr_i[24], cmd_ccr_i[23], cmd_ccr_i[22]};
  assign prot_secure_violation_o = cmd_channel_ns_i & (~cmd_ccr_i[9] | ~cmd_ccr_i[23]);
  // Wave E4b: AXI transfer-size limit violation (TRM 2.10.4). A read command
  // carries src_burst_size in CCR[3:1]; a write command carries dst_burst_size
  // in CCR[17:15]. Programming either larger than the configured AXI bus width
  // (AXI_SIZE_MAX) is a precise-abort operand error. Detected on the command
  // valid (decode) cycle so the abort is precise and the channel is reported via
  // the command channel tag.
  wire read_burst_size_bad_w;
  wire write_burst_size_bad_w;
  assign read_burst_size_bad_w  = cmd_read_valid_i  & (cmd_ccr_i[3:1]   > AXI_SIZE_MAX);
  assign write_burst_size_bad_w = cmd_write_valid_i & (cmd_ccr_i[17:15] > AXI_SIZE_MAX);
  assign burst_size_violation_o = read_burst_size_bad_w | write_burst_size_bad_w;
  assign read_cache_w        = {1'b0, cmd_ccr_i[13], cmd_ccr_i[12], cmd_ccr_i[11]};
  assign write_cache_w       = {cmd_ccr_i[27], 1'b0, cmd_ccr_i[26], cmd_ccr_i[25]};
  assign cmd_axi_id_w        = {{(AXI_ID_WIDTH-3){1'b0}}, cmd_channel_i};
  assign cmd_read_accept_o   = cmd_read_valid_i & !arvalid & !read_split_pending_q & read_credit_w;
  // Wave E6: instruction-fetch AR grant. The fetch client wins the shared AR
  // ONLY when the data-read path is fully idle: no AR currently asserted, no
  // split-burst remainder pending, no outstanding data reads, no data-read
  // command being accepted this cycle, and no fetch read already in flight.
  // Data reads therefore keep strict priority and the data-read AR/accept logic
  // is unperturbed when fetch is dormant.
  wire fetch_data_read_idle_w;
  assign fetch_data_read_idle_w = !arvalid & !read_split_pending_q &
                                  (outstanding_reads_o == 4'h0) &
                                  !cmd_read_accept_o & !fetch_read_active_q;
  assign fetch_read_accept_o = fetch_read_valid_i & fetch_data_read_idle_w & read_credit_w;
  assign cmd_write_accept_o  = cmd_write_valid_i & !awvalid & !wvalid & !write_split_pending_q & write_credit_w;
  assign read_remainder_launch_w = read_split_pending_q & !arvalid & read_resp_done_w;
  assign write_remainder_launch_w = write_split_pending_q & !awvalid & !wvalid & write_resp_done_w;

  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALDP_S_B_E7556F
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMASTP_S_B_A3B784
  // Wave E2: export channel-tagged completion strobes (TRM 2.6.5 L1226-L1235).
  // read_resp_done_w/write_resp_done_w already encode rvalid&rready&rlast and
  // bvalid&bready; the completed channel is the low bits of the AXI response id
  // (rid/bid), which the master sets from cmd_channel_i on issue (cmd_axi_id_w).
  // Wave E6: a fetch-class R completion must not be reported as a DATA read
  // completion (DMALDP ack). Qualify with the data class.
  assign read_resp_done_o     = read_resp_done_w & !fetch_read_active_q;
  assign read_resp_channel_o  = rid[2:0];
  assign write_resp_done_o    = write_resp_done_w;
  assign write_resp_channel_o = bid[2:0];

  // Wave E3 read-data egress (TRM B.1 L4758-4760): every accepted DATA read beat
  // is forwarded to the MFIFO load path, tagged by the read response channel
  // (rid). Wave E6: instruction-fetch beats are excluded from the MFIFO egress
  // (fetch_read_active_q HIGH) and routed to the fetch client instead, so DATA
  // beats stay on their proven path and the MFIFO never sees instruction data.
  assign read_data_o         = rdata;
  assign read_data_valid_o   = rvalid & rready & !fetch_read_active_q;
  assign read_data_channel_o = rid[2:0];

  // Wave E6: instruction-fetch R-channel egress. While a fetch read is in
  // flight, returning beats are presented to the fetch engine line buffer.
  assign fetch_rdata_o     = rdata;
  assign fetch_rvalid_o    = rvalid & rready & fetch_read_active_q;
  assign fetch_rlast_o     = rlast;
  assign fetch_rresp_err_o = rvalid & rready & fetch_read_active_q & rresp[1];

  // Wave E3 per-beat write-data pull: request the next MFIFO entry on each
  // accepted write beat that is not the last, and on write launch, so wdata is
  // sourced beat-by-beat (store_zero writes do not pull). The request is the
  // cycle that frees the current beat; the MFIFO presents the next head and the
  // store_data_i mux below registers it.
  assign store_data_req_o    = (wvalid & wready & !wlast & !write_store_zero_q) |
                               (write_addr_done_w & !write_store_zero_q);

  // -------------------------------------------------------------------------
  // FT_20260624T214347Z: per-beat WSTRB byte-lane masking (TRM Appendix B.3 +
  // AXI write strobes). The MFIFO byte-lane realignment SHIFT already lands the
  // store data on the correct destination byte lanes; this generator narrows
  // WSTRB so a byte-misaligned / narrow / fixed-destination store asserts ONLY
  // the destination byte lanes it actually writes, instead of full-width. A
  // full-width strobe on an unaligned beat corrupts adjacent destination bytes
  // (MFIFO_UNALIGNED_TRANSFERS "no state corruption").
  //
  // The MFIFO byte-lane realignment lands the live source bytes at the
  // destination byte lanes off..STRB_BYTES-1 of the bus word (TRM B.1 left
  // byte-rotate). The first/only partial beat of an unaligned destination must
  // therefore strobe ONLY those high lanes; the low lanes (< off) carry the
  // realignment wrap and must NOT be written:
  //     wstrb = ({STRB_BYTES{1'b1}} << off)   (masked to the bus byte width)
  // The byte offset `off` is taken from the registered AW burst address:
  //   * FIXED destination (awburst==2'b00): the address does not advance, so
  //     every beat uses the same in-bus offset awaddr[BUS_ADDR_BITS-1:0].
  //   * INCR destination (awburst==2'b01): the first beat carries the unaligned
  //     start offset; subsequent INCR beats are bus-aligned (offset 0) and so
  //     strobe full-width, matching AXI narrow/unaligned-burst semantics.
  // For a fully aligned beat (off==0) the shift is 0, so wstrb == {STRB_BYTES{1'b1}},
  // preserving every previously-closed aligned/fixed write byte-identically.
  wire [STRB_BYTES-1:0]     wstrb_full_mask_w; // all-ones bus byte mask
  // beat 0 of the burst (used when wvalid is first asserted, wbeat_count_q==0)
  wire [BUS_ADDR_BITS-1:0]  wstrb_beat0_off_w;
  wire [(2*STRB_BYTES)-1:0] wstrb_beat0_shifted_w;
  wire [STRB_BYTES-1:0]     wstrb_beat0_w;
  // subsequent beats (used on each per-beat advance, wbeat_count_q+1)
  wire [BUS_ADDR_BITS-1:0]  wstrb_next_off_w;
  wire [(2*STRB_BYTES)-1:0] wstrb_next_shifted_w;
  wire [STRB_BYTES-1:0]     wstrb_next_w;

  assign wstrb_full_mask_w = {STRB_BYTES{1'b1}};

  // Beat-0 strobe: in-bus byte offset = awaddr[BUS_ADDR_BITS-1:0] (the unaligned
  // destination start offset). Full mask shifted up, truncated to the bus.
  assign wstrb_beat0_off_w     = awaddr[BUS_ADDR_BITS-1:0];
  assign wstrb_beat0_shifted_w = {{STRB_BYTES{1'b0}}, wstrb_full_mask_w} << wstrb_beat0_off_w;
  assign wstrb_beat0_w         = wstrb_beat0_shifted_w[STRB_BYTES-1:0];

  // Subsequent-beat strobe: FIXED destination keeps the same byte offset every
  // beat; INCR is bus-aligned after beat 0, so its in-bus offset is 0 and the
  // strobe is full-width.
  assign wstrb_next_off_w      = (awburst == 2'b00) ? awaddr[BUS_ADDR_BITS-1:0] :
                                                      {BUS_ADDR_BITS{1'b0}};
  assign wstrb_next_shifted_w  = {{STRB_BYTES{1'b0}}, wstrb_full_mask_w} << wstrb_next_off_w;
  assign wstrb_next_w          = wstrb_next_shifted_w[STRB_BYTES-1:0];

  always @(*) begin
    case (read_size_w)
      3'b000: read_size_bytes_r = 13'd1;
      3'b001: read_size_bytes_r = 13'd2;
      3'b010: read_size_bytes_r = 13'd4;
      3'b011: read_size_bytes_r = 13'd8;
      default: read_size_bytes_r = 13'd16;
    endcase
  end

  always @(*) begin
    case (write_size_w)
      3'b000: write_size_bytes_r = 13'd1;
      3'b001: write_size_bytes_r = 13'd2;
      3'b010: write_size_bytes_r = 13'd4;
      3'b011: write_size_bytes_r = 13'd8;
      default: write_size_bytes_r = 13'd16;
    endcase
  end

  always @(*) begin
    case (read_saved_size_q)
      3'b000: read_remainder_size_bytes_r = 13'd1;
      3'b001: read_remainder_size_bytes_r = 13'd2;
      3'b010: read_remainder_size_bytes_r = 13'd4;
      3'b011: read_remainder_size_bytes_r = 13'd8;
      default: read_remainder_size_bytes_r = 13'd16;
    endcase
  end

  always @(*) begin
    case (write_saved_size_q)
      3'b000: write_remainder_size_bytes_r = 13'd1;
      3'b001: write_remainder_size_bytes_r = 13'd2;
      3'b010: write_remainder_size_bytes_r = 13'd4;
      3'b011: write_remainder_size_bytes_r = 13'd8;
      default: write_remainder_size_bytes_r = 13'd16;
    endcase
  end

  always @(*) begin
    if (read_cmd_bytes_left_w >= read_size_bytes_r) begin
      read_issue_size_r = read_size_w;
    end else if (read_cmd_bytes_left_w >= 13'd8) begin
      read_issue_size_r = 3'b011;
    end else if (read_cmd_bytes_left_w >= 13'd4) begin
      read_issue_size_r = 3'b010;
    end else if (read_cmd_bytes_left_w >= 13'd2) begin
      read_issue_size_r = 3'b001;
    end else begin
      read_issue_size_r = 3'b000;
    end
  end

  always @(*) begin
    if (write_cmd_bytes_left_w >= write_size_bytes_r) begin
      write_issue_size_r = write_size_w;
    end else if (write_cmd_bytes_left_w >= 13'd8) begin
      write_issue_size_r = 3'b011;
    end else if (write_cmd_bytes_left_w >= 13'd4) begin
      write_issue_size_r = 3'b010;
    end else if (write_cmd_bytes_left_w >= 13'd2) begin
      write_issue_size_r = 3'b001;
    end else begin
      write_issue_size_r = 3'b000;
    end
  end

  always @(*) begin
    if (read_remainder_bytes_left_w >= read_remainder_size_bytes_r) begin
      read_remainder_issue_size_r = read_saved_size_q;
    end else if (read_remainder_bytes_left_w >= 13'd8) begin
      read_remainder_issue_size_r = 3'b011;
    end else if (read_remainder_bytes_left_w >= 13'd4) begin
      read_remainder_issue_size_r = 3'b010;
    end else if (read_remainder_bytes_left_w >= 13'd2) begin
      read_remainder_issue_size_r = 3'b001;
    end else begin
      read_remainder_issue_size_r = 3'b000;
    end
  end

  always @(*) begin
    if (write_remainder_bytes_left_w >= write_remainder_size_bytes_r) begin
      write_remainder_issue_size_r = write_saved_size_q;
    end else if (write_remainder_bytes_left_w >= 13'd8) begin
      write_remainder_issue_size_r = 3'b011;
    end else if (write_remainder_bytes_left_w >= 13'd4) begin
      write_remainder_issue_size_r = 3'b010;
    end else if (write_remainder_bytes_left_w >= 13'd2) begin
      write_remainder_issue_size_r = 3'b001;
    end else begin
      write_remainder_issue_size_r = 3'b000;
    end
  end

  always @(*) begin
    case (read_issue_size_w)
      3'b000: read_cmd_beats_left_r = read_cmd_bytes_left_w;
      3'b001: read_cmd_beats_left_r = read_cmd_bytes_left_w >> 1;
      3'b010: read_cmd_beats_left_r = read_cmd_bytes_left_w >> 2;
      3'b011: read_cmd_beats_left_r = read_cmd_bytes_left_w >> 3;
      default: read_cmd_beats_left_r = read_cmd_bytes_left_w >> 4;
    endcase
  end

  always @(*) begin
    case (write_issue_size_w)
      3'b000: write_cmd_beats_left_r = write_cmd_bytes_left_w;
      3'b001: write_cmd_beats_left_r = write_cmd_bytes_left_w >> 1;
      3'b010: write_cmd_beats_left_r = write_cmd_bytes_left_w >> 2;
      3'b011: write_cmd_beats_left_r = write_cmd_bytes_left_w >> 3;
      default: write_cmd_beats_left_r = write_cmd_bytes_left_w >> 4;
    endcase
  end

  always @(*) begin
    case (read_remainder_issue_size_w)
      3'b000: read_remainder_beats_left_r = read_remainder_bytes_left_w;
      3'b001: read_remainder_beats_left_r = read_remainder_bytes_left_w >> 1;
      3'b010: read_remainder_beats_left_r = read_remainder_bytes_left_w >> 2;
      3'b011: read_remainder_beats_left_r = read_remainder_bytes_left_w >> 3;
      default: read_remainder_beats_left_r = read_remainder_bytes_left_w >> 4;
    endcase
  end

  always @(*) begin
    case (write_remainder_issue_size_w)
      3'b000: write_remainder_beats_left_r = write_remainder_bytes_left_w;
      3'b001: write_remainder_beats_left_r = write_remainder_bytes_left_w >> 1;
      3'b010: write_remainder_beats_left_r = write_remainder_bytes_left_w >> 2;
      3'b011: write_remainder_beats_left_r = write_remainder_bytes_left_w >> 3;
      default: write_remainder_beats_left_r = write_remainder_bytes_left_w >> 4;
    endcase
  end

  always @(*) begin
    if (read_requested_beats_w == 5'd0) begin
      read_clipped_beats_r = 5'd1;
    end else if (read_cmd_beats_left_r == 13'h0000) begin
      read_clipped_beats_r = 5'd1;
    end else if (read_cmd_beats_left_r >= {8'h00, read_requested_beats_w}) begin
      read_clipped_beats_r = read_requested_beats_w;
    end else begin
      read_clipped_beats_r = read_cmd_beats_left_r[4:0];
    end
    if (read_clipped_beats_r == 5'd0) begin
      read_issue_beats_r = 5'd1;
    end else begin
      read_issue_beats_r = read_clipped_beats_r;
    end
  end

  always @(*) begin
    if (write_requested_beats_w == 5'd0) begin
      write_clipped_beats_r = 5'd1;
    end else if (write_cmd_beats_left_r == 13'h0000) begin
      write_clipped_beats_r = 5'd1;
    end else if (write_cmd_beats_left_r >= {8'h00, write_requested_beats_w}) begin
      write_clipped_beats_r = write_requested_beats_w;
    end else begin
      write_clipped_beats_r = write_cmd_beats_left_r[4:0];
    end
    if (write_clipped_beats_r == 5'd0) begin
      write_issue_beats_r = 5'd1;
    end else begin
      write_issue_beats_r = write_clipped_beats_r;
    end
  end

  always @(*) begin
    if (read_remaining_beats_q == 5'd0) begin
      read_remainder_clipped_beats_r = 5'd1;
    end else if (read_remainder_beats_left_r == 13'h0000) begin
      read_remainder_clipped_beats_r = 5'd1;
    end else if (read_remainder_beats_left_r >= {8'h00, read_remaining_beats_q}) begin
      read_remainder_clipped_beats_r = read_remaining_beats_q;
    end else begin
      read_remainder_clipped_beats_r = read_remainder_beats_left_r[4:0];
    end
    if (read_remainder_clipped_beats_r == 5'd0) begin
      read_remainder_issue_beats_r = 5'd1;
    end else begin
      read_remainder_issue_beats_r = read_remainder_clipped_beats_r;
    end
  end

  always @(*) begin
    if (write_remaining_beats_q == 5'd0) begin
      write_remainder_clipped_beats_r = 5'd1;
    end else if (write_remainder_beats_left_r == 13'h0000) begin
      write_remainder_clipped_beats_r = 5'd1;
    end else if (write_remainder_beats_left_r >= {8'h00, write_remaining_beats_q}) begin
      write_remainder_clipped_beats_r = write_remaining_beats_q;
    end else begin
      write_remainder_clipped_beats_r = write_remainder_beats_left_r[4:0];
    end
    if (write_remainder_clipped_beats_r == 5'd0) begin
      write_remainder_issue_beats_r = 5'd1;
    end else begin
      write_remainder_issue_beats_r = write_remainder_clipped_beats_r;
    end
  end

  always @(*) begin
    case (read_issue_size_w)
      3'b000: read_cmd_advance_bytes_r = {27'd0, read_issue_beats_w};
      3'b001: read_cmd_advance_bytes_r = {26'd0, read_issue_beats_w, 1'b0};
      3'b010: read_cmd_advance_bytes_r = {25'd0, read_issue_beats_w, 2'b00};
      3'b011: read_cmd_advance_bytes_r = {24'd0, read_issue_beats_w, 3'b000};
      default: read_cmd_advance_bytes_r = {23'd0, read_issue_beats_w, 4'b0000};
    endcase
  end

  always @(*) begin
    case (write_issue_size_w)
      3'b000: write_cmd_advance_bytes_r = {27'd0, write_issue_beats_w};
      3'b001: write_cmd_advance_bytes_r = {26'd0, write_issue_beats_w, 1'b0};
      3'b010: write_cmd_advance_bytes_r = {25'd0, write_issue_beats_w, 2'b00};
      3'b011: write_cmd_advance_bytes_r = {24'd0, write_issue_beats_w, 3'b000};
      default: write_cmd_advance_bytes_r = {23'd0, write_issue_beats_w, 4'b0000};
    endcase
  end

  always @(*) begin
    case (read_remainder_issue_size_w)
      3'b000: read_remainder_advance_bytes_r = {27'd0, read_remainder_issue_beats_w};
      3'b001: read_remainder_advance_bytes_r = {26'd0, read_remainder_issue_beats_w, 1'b0};
      3'b010: read_remainder_advance_bytes_r = {25'd0, read_remainder_issue_beats_w, 2'b00};
      3'b011: read_remainder_advance_bytes_r = {24'd0, read_remainder_issue_beats_w, 3'b000};
      default: read_remainder_advance_bytes_r = {23'd0, read_remainder_issue_beats_w, 4'b0000};
    endcase
  end

  always @(*) begin
    case (write_remainder_issue_size_w)
      3'b000: write_remainder_advance_bytes_r = {27'd0, write_remainder_issue_beats_w};
      3'b001: write_remainder_advance_bytes_r = {26'd0, write_remainder_issue_beats_w, 1'b0};
      3'b010: write_remainder_advance_bytes_r = {25'd0, write_remainder_issue_beats_w, 2'b00};
      3'b011: write_remainder_advance_bytes_r = {24'd0, write_remainder_issue_beats_w, 3'b000};
      default: write_remainder_advance_bytes_r = {23'd0, write_remainder_issue_beats_w, 4'b0000};
    endcase
  end

  // OAG_CONTRACT: CONTRACT_PL330_SIGNAL_GROUP_A_2_1_A_2_1_WRITE_ADDRESS_AXI_AW_CHANNEL_5CD463
  // OAG_CONTRACT: CONTRACT_PL330_SIGNAL_GROUP_A_2_2_A_2_2_WRITE_DATA_AXI_W_CHANNEL_SIGN_D9FDF3
  // OAG_CONTRACT: CONTRACT_PL330_SIGNAL_GROUP_A_2_3_A_2_3_WRITE_RESPONSE_AXI_B_CHANNEL_23B026
  // OAG_CONTRACT: CONTRACT_PL330_SIGNAL_GROUP_A_2_4_A_2_4_READ_ADDRESS_AXI_AR_CHANNEL_S_81B4BA
  // OAG_CONTRACT: CONTRACT_PL330_SIGNAL_GROUP_A_2_5_A_2_5_READ_DATA_AXI_R_CHANNEL_SIGNA_800635
  // OAG_CONTRACT: CONTRACT_PL330_AXI_MASTER_TRANSFER_CONTROL_6073CD
  // OAG_CONTRACT: CONTRACT_PL330_AXI_TRANSFER_SIZE_LIMITS_DEE51C
  // OAG_CONTRACT: CONTRACT_PL330_AXI_4K_BOUNDARY_1C0985
  // OAG_CONTRACT: CONTRACT_PL330_AXI_BURST_TYPES_41605B
  // OAG_CONTRACT: CONTRACT_PL330_AXI_WRITE_ADDRESS_DATA_ORDER_FE0712
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      awaddr               <= 32'h00000000;
      awburst              <= 2'b01;
      awcache              <= 4'b0000;
      awid                 <= {AXI_ID_WIDTH{1'b0}};
      awlen                <= 4'h0;
      awprot               <= 3'b000;
      awsize               <= 3'b000;
      awvalid              <= 1'b0;
      wdata                <= {DATA_WIDTH{1'b0}};
      wid                  <= {AXI_ID_WIDTH{1'b0}};
      wlast                <= 1'b0;
      wstrb                <= {(DATA_WIDTH/8){1'b0}};
      wvalid               <= 1'b0;
      bready               <= 1'b1;
      araddr               <= 32'h00000000;
      arburst              <= 2'b01;
      arcache              <= 4'b0000;
      arid                 <= {AXI_ID_WIDTH{1'b0}};
      arlen                <= 4'h0;
      arprot               <= 3'b000;
      arsize               <= 3'b000;
      arvalid              <= 1'b0;
      rready               <= 1'b0;
      outstanding_reads_o  <= 4'h0;
      outstanding_writes_o <= 4'h0;
      axi_resp_error_o     <= 1'b0;
      fetch_read_active_q  <= 1'b0;
      wbeat_count_q        <= 4'h0;
      read_split_pending_q <= 1'b0;
      read_next_addr_q     <= 32'h00000000;
      read_remaining_beats_q <= 5'd0;
      read_saved_burst_q   <= 2'b01;
      read_saved_cache_q   <= 4'b0000;
      read_saved_id_q      <= {AXI_ID_WIDTH{1'b0}};
      read_saved_prot_q    <= 3'b000;
      read_saved_size_q    <= 3'b000;
      write_split_pending_q <= 1'b0;
      write_next_addr_q    <= 32'h00000000;
      write_remaining_beats_q <= 5'd0;
      write_saved_burst_q  <= 2'b01;
      write_saved_cache_q  <= 4'b0000;
      write_saved_id_q     <= {AXI_ID_WIDTH{1'b0}};
      write_saved_prot_q   <= 3'b000;
      write_saved_size_q   <= 3'b000;
      write_saved_data_q   <= {DATA_WIDTH{1'b0}};
      write_store_zero_q   <= 1'b0;
    end else begin
      // Wave E6: assert rready while either a DATA read or an instruction FETCH
      // read is outstanding. fetch_read_active_q tracks the single in-flight
      // fetch line fill (granted only when data reads are idle).
      rready <= (outstanding_reads_o != 4'h0) | fetch_read_active_q;
      bready <= 1'b1;

      // Wave E6: instruction-fetch AR launch. Lowest priority on the shared AR:
      // it is reached only when no data-read command/remainder fired this cycle
      // (cmd_read_accept_o / read_remainder_launch_w both LOW are implied by
      // fetch_read_accept_o's idle condition). Drives the AR registers with the
      // pre-computed TRM-derived fetch attributes and marks the read active.
      if (fetch_read_accept_o) begin
        araddr              <= fetch_addr_i;
        arburst             <= fetch_arburst_i;
        arcache             <= fetch_arcache_i;
        arid                <= fetch_arid_i;
        arlen               <= fetch_arlen_i;
        arprot              <= fetch_arprot_i;
        arsize              <= fetch_arsize_i;
        arvalid             <= 1'b1;
        fetch_read_active_q <= 1'b1;
      end else if (read_resp_done_fetch_w) begin
        // Fetch line fill complete: clear the active flag so the shared R
        // channel reverts to the data class.
        fetch_read_active_q <= 1'b0;
      end

      if (cmd_read_accept_o) begin
        araddr  <= cmd_addr_i;
        arburst <= {1'b0, cmd_ccr_i[0]};
        arcache <= read_cache_w;
        arid    <= cmd_axi_id_w;
        arlen   <= read_len_w;
        arprot  <= read_prot_w;
        arsize  <= read_issue_size_w;
        arvalid <= 1'b1;
        read_saved_burst_q <= {1'b0, cmd_ccr_i[0]};
        read_saved_cache_q <= read_cache_w;
        read_saved_id_q    <= cmd_axi_id_w;
        read_saved_prot_q  <= read_prot_w;
        read_saved_size_q  <= read_size_w;
        if (read_remaining_after_cmd_w != 5'd0) begin
          read_split_pending_q  <= 1'b1;
          read_next_addr_q      <= read_cmd_next_addr_w;
          read_remaining_beats_q <= read_remaining_after_cmd_w;
        end else begin
          read_split_pending_q  <= 1'b0;
          read_remaining_beats_q <= 5'd0;
        end
      end else if (read_remainder_launch_w) begin
        araddr  <= read_next_addr_q;
        arburst <= read_saved_burst_q;
        arcache <= read_saved_cache_q;
        arid    <= read_saved_id_q;
        arlen   <= read_remainder_len_w;
        arprot  <= read_saved_prot_q;
        arsize  <= read_remainder_issue_size_w;
        arvalid <= 1'b1;
        if (read_remaining_after_remainder_w != 5'd0) begin
          read_next_addr_q      <= read_remainder_next_addr_w;
          read_remaining_beats_q <= read_remaining_after_remainder_w;
        end else begin
          read_split_pending_q  <= 1'b0;
          read_remaining_beats_q <= 5'd0;
        end
      end else if (read_addr_done_w) begin
        arvalid <= 1'b0;
      end

      if (cmd_write_accept_o) begin
        awaddr        <= cmd_addr_i;
        awburst       <= {1'b0, cmd_ccr_i[14]};
        awcache       <= write_cache_w;
        awid          <= cmd_axi_id_w;
        awlen         <= write_len_w;
        awprot        <= write_prot_w;
        awsize        <= write_issue_size_w;
        awvalid       <= 1'b1;
        wid           <= cmd_axi_id_w;
        // Wave E3: write data is sourced from the MFIFO head (store_data_i) for
        // a normal store; DMASTZ (store-zero) still drives zeros. The captured
        // value is retained for split-burst remainder launches.
        wdata         <= cmd_store_zero_i ? {DATA_WIDTH{1'b0}} :
                         (store_data_valid_i ? store_data_i : cmd_wdata_i);
        wstrb         <= {(DATA_WIDTH/8){1'b1}};
        wbeat_count_q <= 4'h0;
        wlast         <= 1'b0;
        write_saved_burst_q <= {1'b0, cmd_ccr_i[14]};
        write_saved_cache_q <= write_cache_w;
        write_saved_id_q    <= cmd_axi_id_w;
        write_saved_prot_q  <= write_prot_w;
        write_saved_size_q  <= write_size_w;
        write_saved_data_q  <= cmd_store_zero_i ? {DATA_WIDTH{1'b0}} :
                               (store_data_valid_i ? store_data_i : cmd_wdata_i);
        write_store_zero_q  <= cmd_store_zero_i;
        if (write_remaining_after_cmd_w != 5'd0) begin
          write_split_pending_q  <= 1'b1;
          write_next_addr_q      <= write_cmd_next_addr_w;
          write_remaining_beats_q <= write_remaining_after_cmd_w;
        end else begin
          write_split_pending_q  <= 1'b0;
          write_remaining_beats_q <= 5'd0;
        end
      end else if (write_remainder_launch_w) begin
        awaddr        <= write_next_addr_q;
        awburst       <= write_saved_burst_q;
        awcache       <= write_saved_cache_q;
        awid          <= write_saved_id_q;
        awlen         <= write_remainder_len_w;
        awprot        <= write_saved_prot_q;
        awsize        <= write_remainder_issue_size_w;
        awvalid       <= 1'b1;
        wid           <= write_saved_id_q;
        // Wave E3: continue sourcing the split-burst remainder from the MFIFO
        // (DMASTZ remainder still drives zeros via the saved value).
        wdata         <= write_store_zero_q ? write_saved_data_q :
                         (store_data_valid_i ? store_data_i : write_saved_data_q);
        wstrb         <= {(DATA_WIDTH/8){1'b1}};
        wbeat_count_q <= 4'h0;
        wlast         <= 1'b0;
        if (write_remaining_after_remainder_w != 5'd0) begin
          write_next_addr_q      <= write_remainder_next_addr_w;
          write_remaining_beats_q <= write_remaining_after_remainder_w;
        end else begin
          write_split_pending_q  <= 1'b0;
          write_remaining_beats_q <= 5'd0;
        end
      end else if (write_addr_done_w) begin
        awvalid       <= 1'b0;
        wvalid        <= 1'b1;
        wbeat_count_q <= 4'h0;
        wlast         <= (awlen == 4'h0);
        // FT_20260624T214347Z: assert the partial-beat WSTRB for the first beat
        // now that the AW burst attributes (awaddr/awsize/awburst) are registered
        // and wbeat_count_q==0. For an aligned full-width beat this is all-ones,
        // preserving the prior aligned/fixed closures byte-identically.
        wstrb         <= wstrb_beat0_w;
      end

      if (wvalid & wready) begin
        if (wlast) begin
          wvalid <= 1'b0;
          wlast  <= 1'b0;
        end else begin
          wbeat_count_q <= wbeat_count_q + 4'h1;
          wlast         <= ((wbeat_count_q + 4'h1) == awlen);
          // FT_20260624T214347Z: advance the partial-beat WSTRB to the next beat's
          // destination byte lanes (FIXED keeps the same offset; INCR re-aligns).
          wstrb         <= wstrb_next_w;
          // Wave E3: pull the next beat's data from the MFIFO (store_data_req_o
          // requested this same cycle). DMASTZ keeps driving zeros.
          if (!write_store_zero_q & store_data_valid_i) begin
            wdata <= store_data_i;
          end
        end
      end

      // Wave E6: only DATA-class read handshakes move the data outstanding
      // counter; instruction-fetch reads are tracked by fetch_read_active_q.
      if (read_addr_done_data_w & !read_resp_done_data_w) begin
        outstanding_reads_o <= outstanding_reads_o + 4'h1;
      end else if (!read_addr_done_data_w & read_resp_done_data_w) begin
        outstanding_reads_o <= outstanding_reads_o - 4'h1;
      end

      if (write_addr_done_w & !write_resp_done_w) begin
        outstanding_writes_o <= outstanding_writes_o + 4'h1;
      end else if (!write_addr_done_w & write_resp_done_w) begin
        outstanding_writes_o <= outstanding_writes_o - 4'h1;
      end

      // Wave E6: a DATA-class read/write RRESP/BRESP error is captured in the
      // existing data error register; an instruction-FETCH RRESP error is routed
      // to fetch_rresp_err_o (combinational) for the precise-abort path, not into
      // axi_resp_error_o.
      if ((write_resp_done_w & bresp[1]) |
          (rvalid & rready & rresp[1] & !fetch_read_active_q)) begin
        axi_resp_error_o <= 1'b1;
      end
    end
  end

endmodule
