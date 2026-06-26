module pl330_mfifo_datapath #(
  parameter DATA_WIDTH = 32,
  parameter DATA_BUFFER_DEPTH = 4
) (
  input  logic        aclk,
  input  logic        aresetn,
  // Load (AXI read -> MFIFO) path. load_data_valid_i marks an accepted read
  // beat; load_data_i is the rdata of that beat; load_channel_i tags the owner.
  input  logic        load_req_i,
  input  logic        load_data_valid_i,
  input  logic [DATA_WIDTH-1:0] load_data_i,
  input  logic [2:0]  load_channel_i,
  // Byte-lane realignment controls (TRM B.1-B.4), derived from SAR/DAR/CCR.
  input  logic [2:0]  src_offset_i,    // SAR[2:0] byte offset of the load
  input  logic [2:0]  dst_offset_i,    // DAR[2:0] byte offset of the store
  input  logic [2:0]  ss_size_i,       // CCR SS field (source burst size) - datapath
  input  logic [2:0]  ds_size_i,       // CCR DS field (dest burst size) - datapath
  input  logic        daf_i,           // fixed-destination flag (DAF) - datapath
  // Wave E4 endian-swap restriction inputs (TRM 2.11.2 L1847-L1872). The CCR
  // endian_swap_size field selects the natural element width for byte reversal;
  // es==0 means no swap. The check uses the full SAR/DAR addresses, the
  // source-fixed flag, and the destination burst length.
  input  logic [2:0]  endian_swap_size_i,  // CCR ES field (encoded element size)
  input  logic [31:0] src_addr_i,          // SARn (alignment check)
  input  logic [31:0] dst_addr_i,          // DARn (alignment check)
  input  logic        saf_i,               // fixed-source flag (SAF, src_inc=0)
  input  logic        endian_check_valid_i,// a DMALD/DMAST instruction is decoding
  input  logic [3:0]  dst_burst_len_i,     // CCR dst burst_len encoded (beats-1)
  // Wave E4e (TRM 2.11.1 / 2.11.2): COMMAND-COHERENT restriction-check inputs.
  // The endian-swap / fixed-unaligned restriction checks must read SS/DS/DAF
  // from the SAME registered AXI command snapshot that endian_swap_size_i,
  // src_addr_i, dst_addr_i, saf_i and endian_check_valid_i are taken from
  // (axi_cmd_ccr_w). Reusing the datapath's live per-channel ss_size_i/ds_size_i/
  // daf_i mixed a settling combinational source into the check and could glitch
  // the precise-abort qualifier (regression REG-1 surface). These dedicated
  // inputs keep every term of the restriction check on one coherent registered
  // command; the datapath ports above stay on the live per-channel values for
  // byte-lane realignment and entry bookkeeping.
  input  logic [2:0]  chk_ss_size_i,       // SS of the issued AXI command (registered)
  input  logic [2:0]  chk_ds_size_i,       // DS of the issued AXI command (registered)
  input  logic        chk_daf_i,           // DAF of the issued AXI command (registered)
  // Store (MFIFO -> AXI write) path. store_req_i asks for the head entry of
  // store_channel_i; store_beat_ack_i pops one entry when the AXI write beat is
  // accepted.
  input  logic        store_req_i,
  input  logic [2:0]  store_channel_i,
  input  logic        store_beat_ack_i,
  output logic [DATA_WIDTH-1:0] store_data_o,
  output logic        store_data_valid_o,
  output logic [2:0]  head_dst_size_o,   // destination beat size of head entry
  output logic        head_daf_o,        // fixed-destination flag of head entry
  output logic [2:0]  load_src_size_o,   // source beat size of in-flight load
  // Load-lock resource sharing (TRM 2.11.4).
  input  logic [2:0]  load_instr_channel_i,
  input  logic        ld_claim_i,      // DMALD/DMALDP pulse for this channel
  input  logic        lock_release_i,  // DMAST/barrier/wait/end/abort pulse
  output logic [2:0]  load_lock_owner_o,
  output logic        load_lock_busy_o,
  output logic        resource_overcommit_o,
  // Wave E4b: cross-channel resource-sharing observable (TRM 2.11.4 single
  // owner). Asserted when a channel that is NOT the current load-lock owner
  // still requires a load while the lock is held by another channel. This is
  // the resource-sharing (load-lock) violation observable that must be kept
  // SEPARATE from the watchdog-timeout path: it reports the mfifo_err
  // resource-overcommit cause (imprecise) without conflating it with the
  // watchdog lockup_err timeout. resource_share_channel_o tags the blocked
  // requester. (TRM 2.8.2 imprecise abort: MFIFO too small / resource sharing.)
  output logic        resource_share_violation_o,
  output logic [2:0]  resource_share_channel_o,
  // Wave E4b: fixed-unaligned burst restriction fault (TRM 2.11.1 L1832-L1848).
  // The DMAC does not support fixed unaligned bursts: a fixed source (src_inc=0)
  // whose SARn is not aligned to src_burst_size, or a fixed destination
  // (dst_inc=0) whose DARn is not aligned to dst_burst_size, is a precise-abort
  // programming error reported as operand_invalid (FTRn[1]).
  output logic        fixed_unaligned_violation_o,
  // Wave E4 endian-swap restriction fault (TRM 2.11.2). Asserted when the
  // programmed endian_swap_size violates a TRM alignment/size restriction;
  // routed to fault_abort as operand_invalid (precise).
  output logic        endian_restriction_violation_o,
  // Status.
  output logic [7:0]  mfifo_occupancy_o,
  output logic        load_lock_o,     // this load is blocked (full or not owner)
  output logic        mfifo_ready_o    // an entry can be allocated
);

  // OAG_CONTRACT: CONTRACT_PL330_MFIFO_RESOURCE_SHARING_AE83E1
  // OAG_CONTRACT: CONTRACT_PL330_MFIFO_ALIGNED_TRANSFERS_6C42C3
  // OAG_CONTRACT: CONTRACT_PL330_MFIFO_UNALIGNED_TRANSFERS_9CADD2
  // OAG_CONTRACT: CONTRACT_PL330_MFIFO_FIXED_TRANSFERS_CDE6F5
  // OAG_OBLIGATION: OBL_PL330_MFIFO_RESOURCE_SHARING_AE83E1
  // OAG_OBLIGATION: OBL_PL330_MFIFO_ALIGNED_TRANSFERS_6C42C3
  // OAG_OBLIGATION: OBL_PL330_MFIFO_UNALIGNED_TRANSFERS_9CADD2
  // OAG_OBLIGATION: OBL_PL330_MFIFO_FIXED_TRANSFERS_CDE6F5
  // OAG_BEHAVIOR_REF: behavior_model.requirements.mfifo_resource_sharing_ae83e1
  // OAG_BEHAVIOR_REF: behavior_model.requirements.mfifo_aligned_transfers_6c42c3
  // OAG_BEHAVIOR_REF: behavior_model.requirements.mfifo_unaligned_transfers_9cadd2
  // OAG_BEHAVIOR_REF: behavior_model.requirements.mfifo_fixed_transfers_cde6f5
  // OAG_CYCLE_REF: cycle_rules.pl330_mfifo_datapath.mfifo_resource_sharing_ae83e1
  // OAG_CYCLE_REF: cycle_rules.pl330_mfifo_datapath.mfifo_aligned_transfers_6c42c3
  // OAG_CYCLE_REF: cycle_rules.pl330_mfifo_datapath.mfifo_unaligned_transfers_9cadd2
  // OAG_CYCLE_REF: cycle_rules.pl330_mfifo_datapath.mfifo_fixed_transfers_cde6f5
  //
  // TRM B.1 (DDI0424D L4750-4790): "a set of variable-depth parallel FIFOs, one
  // per channel, with the restriction that the total depth of all the FIFOs
  // cannot exceed the configured size." This is modelled as one shared circular
  // store of DATA_BUFFER_DEPTH entries, each carrying its owning-channel tag.
  // Within a channel entries are first-come-first-served, so the shared store
  // presents as N variable-depth FIFOs. "All byte manipulations occur when data
  // enters the MFIFO, as a result of an AXI read ... the DMAC is not required to
  // manipulate the data when it removes it" (L4756-4762): byte-lane realignment
  // is applied on the load (write) path only; the store drain is plain.

  localparam integer DEPTH_BITS  = (DATA_BUFFER_DEPTH <= 1)  ? 1 :
                                   (DATA_BUFFER_DEPTH <= 2)  ? 1 :
                                   (DATA_BUFFER_DEPTH <= 4)  ? 2 :
                                   (DATA_BUFFER_DEPTH <= 8)  ? 3 :
                                   (DATA_BUFFER_DEPTH <= 16) ? 4 : 5;
  localparam [7:0] DEPTH8 = DATA_BUFFER_DEPTH[7:0];
  localparam integer BYTES = DATA_WIDTH/8;

  // Shared store: data + per-entry channel tag + per-entry destination size and
  // fixed-destination flag. The destination size/DAF are recorded at load time
  // (TRM B.1 L4761 "storage is determined by the destination address and the
  // transfer characteristics") so the store-side drain can expose the correct
  // destination beat size and fixed-vs-incrementing addressing without
  // re-deriving it from the live CCR (which a mid-transfer DMAMOV may change).
  logic [DATA_WIDTH-1:0] entry_data_q    [0:DATA_BUFFER_DEPTH-1];
  logic [2:0]            entry_channel_q  [0:DATA_BUFFER_DEPTH-1];
  logic [2:0]            entry_dst_size_q [0:DATA_BUFFER_DEPTH-1];
  logic                  entry_daf_q      [0:DATA_BUFFER_DEPTH-1];

  // Destination beat size and fixed flag of the head entry, exported so the
  // AXI write side can observe the per-entry destination characteristics.
  wire [2:0] head_dst_size_w;
  wire       head_daf_w;
  wire [2:0] load_src_size_w;

  logic [DEPTH_BITS-1:0] head_q;   // next entry to drain (store)
  logic [DEPTH_BITS-1:0] tail_q;   // next free slot (load)
  logic [7:0]            count_q;  // occupied entries

  // Load-lock state (TRM 2.11.4): single owner or free.
  logic        load_lock_valid_q;
  logic [2:0]  load_lock_owner_q;

  wire       full_w;
  wire       empty_w;
  wire       head_is_store_ch_w;
  wire       do_load_w;
  wire       do_store_w;
  wire [DATA_WIDTH-1:0] realigned_data_w;

  // Byte-lane realignment shift amount (TRM B.1 L4757): the data is shifted so
  // that the byte that the source delivers in src_offset lands at the
  // destination's dst_offset lane. shift = (dst_offset - src_offset) mod
  // bus_bytes. For a fixed destination (DAF) the destination address does not
  // advance, so the realignment uses dst_offset directly. The shift is a byte
  // rotate within the bus width.
  localparam integer LANE_BITS = (BYTES <= 1)  ? 1 :
                                  (BYTES <= 2)  ? 1 :
                                  (BYTES <= 4)  ? 2 :
                                  (BYTES <= 8)  ? 3 : 4;
  wire [LANE_BITS-1:0] shift_bytes_w;
  assign shift_bytes_w = dst_offset_i[LANE_BITS-1:0] - src_offset_i[LANE_BITS-1:0];

  // Byte-rotate load_data_i left by shift_bytes_w bytes within the bus width.
  // Unrolled per byte lane via generate to stay in SV-lite. The modulo-BYTES
  // wrap is implicit in the LANE_BITS-wide subtraction.
  genvar lane;
  generate
    for (lane = 0; lane < BYTES; lane = lane + 1) begin : g_realign
      wire [LANE_BITS-1:0] src_lane_w;
      assign src_lane_w = lane[LANE_BITS-1:0] - shift_bytes_w;
      assign realigned_data_w[lane*8 +: 8] =
        load_data_i[ (src_lane_w*8) +: 8 ];
    end
  endgenerate

  // Wave E4: endian byte-lane reversal within each endian_swap_size element
  // (TRM 2.11.2). The reversed lane is (lane ^ es_mask) within the bus; outside
  // an active swap (es=0) the realigned data passes through unchanged. The XOR
  // mask reverses byte order inside each power-of-two element group.
  wire [LANE_BITS-1:0] es_lane_mask_w;
  assign es_lane_mask_w = es_mask_w[LANE_BITS-1:0];
  wire [DATA_WIDTH-1:0] endian_data_w;
  genvar elane;
  generate
    for (elane = 0; elane < BYTES; elane = elane + 1) begin : g_endian
      wire [LANE_BITS-1:0] rev_lane_w;
      assign rev_lane_w = elane[LANE_BITS-1:0] ^ es_lane_mask_w;
      assign endian_data_w[elane*8 +: 8] = es_active_w ?
        realigned_data_w[ (rev_lane_w*8) +: 8 ] :
        realigned_data_w[ elane*8 +: 8 ];
    end
  endgenerate

  assign full_w  = (count_q >= DEPTH8);
  assign empty_w = (count_q == 8'h00);

  // Head-entry channel match for the store drain.
  assign head_is_store_ch_w = (entry_channel_q[head_q] == store_channel_i);

  // A load beat is accepted when there is room. The lock check is enforced at
  // the channel-thread issue boundary; here we gate on capacity so the shared
  // store never overflows.
  assign do_load_w  = load_data_valid_i & !full_w;
  // A store drains the head entry on each per-beat pull from the AXI master
  // (store_beat_ack_i), which only fires while an active write is sourcing data
  // from this MFIFO. The single-cycle store_req_i pulse marks the initiating
  // DMAST/DMASTP but is not required to stay asserted for every beat, so the
  // drain follows store_beat_ack_i with the non-empty + channel-match guards.
  assign do_store_w = store_beat_ack_i & !empty_w & head_is_store_ch_w;

  assign store_data_o       = entry_data_q[head_q];
  assign store_data_valid_o = !empty_w & head_is_store_ch_w;
  assign mfifo_occupancy_o  = count_q;
  assign mfifo_ready_o      = !full_w;
  assign head_dst_size_w    = entry_dst_size_q[head_q];
  assign head_daf_w         = entry_daf_q[head_q];
  assign load_src_size_w    = ss_size_i;
  assign head_dst_size_o    = head_dst_size_w;
  assign head_daf_o         = head_daf_w;
  // Source burst size of the in-flight load, exposed for the packing oracle.
  // (Variable entry-count packing per TRM B.2/B.3.4/B.4.1 is deferred; the
  // realignment shift is applied, but a 64-bit-bus pack ratio is not yet
  // collapsed into fewer entries.)
  assign load_src_size_o    = load_src_size_w;

  // load_lock_o: this channel's load is blocked because either the store is
  // full (no room to allocate the read beat) or another channel owns the lock.
  assign load_lock_o = (load_req_i & full_w) |
                       (load_req_i & load_lock_valid_q &
                        (load_lock_owner_q != load_instr_channel_i));

  assign load_lock_owner_o = load_lock_owner_q;
  assign load_lock_busy_o  = load_lock_valid_q;

  // Resource overcommit (TRM 2.11.4 L1945-1948): the shared store is fully
  // occupied yet a further load is still required. Feeds the watchdog/lockup
  // path in pl330_top.
  assign resource_overcommit_o = full_w & load_req_i;

  // Wave E4b: cross-channel resource-sharing (load-lock single-owner) violation
  // observable (TRM 2.11.4 L1923-1924 / TRM 2.8.2 imprecise abort "MFIFO too
  // small ... resource sharing"). A requester that is not the current lock owner
  // is blocked while another channel holds the lock. This is reported as its own
  // observable so it is NOT conflated with the watchdog-timeout lockup_err: it
  // carries the mfifo_err (resource overcommit) cause and tags the blocked
  // requester channel. The lock-held-by-other condition is the load-lock
  // single-owner case; the store-full condition is the overcommit case.
  assign resource_share_violation_o = (load_req_i & load_lock_valid_q &
                                       (load_lock_owner_q != load_instr_channel_i)) |
                                      (load_req_i & full_w);
  assign resource_share_channel_o   = load_instr_channel_i;

  // Wave E4b: fixed-unaligned burst restriction (TRM 2.11.1 L1832-L1848). A
  // fixed source (saf_i: src_inc=0) whose SARn is not aligned to the source
  // burst size, or a fixed destination (daf_i: dst_inc=0) whose DARn is not
  // aligned to the destination burst size, is a precise-abort programming error.
  // size_mask = (1<<burst_size)-1; address must have those low bits clear. The
  // check is qualified by a load/store instruction decode (endian_check_valid_i
  // already marks a DMALD/DMAST issue) so it is precise to the offending op.
  wire [4:0] ss_size_mask_w;
  wire [4:0] ds_size_mask_w;
  wire       fixed_src_unaligned_w;
  wire       fixed_dst_unaligned_w;
  // Wave E4e: the fixed-unaligned check uses the command-coherent SS/DS/DAF
  // (chk_*) so every term comes from the registered AXI command snapshot, never
  // a mixed live/registered source that could glitch the precise-abort.
  assign ss_size_mask_w = ss_bytes_w - 5'd1;
  assign ds_size_mask_w = ds_bytes_w - 5'd1;
  assign fixed_src_unaligned_w = saf_i & ((src_addr_i[4:0] & ss_size_mask_w) != 5'd0);
  assign fixed_dst_unaligned_w = chk_daf_i & ((dst_addr_i[4:0] & ds_size_mask_w) != 5'd0);
  assign fixed_unaligned_violation_o = endian_check_valid_i &
           (fixed_src_unaligned_w | fixed_dst_unaligned_w);

  // -------------------------------------------------------------------------
  // Wave E4: endian-swap byte-lane reversal + programming restrictions
  // (TRM 2.11.2 L1847-L1872, ENDIAN_SWAP_RESTRICTIONS_36843B).
  //
  // The endian_swap_size CCR field selects the natural element width that the
  // DMAC byte-reverses while data is in the MFIFO. element_bytes = 1<<es, with
  // es=0 meaning no swap (single byte). The reversal swaps byte lanes within
  // each element_bytes-wide group (e.g. es=2 -> 32-bit groups: bytes 3,2,1,0).
  // OAG_CONTRACT: CONTRACT_PL330_ENDIAN_SWAP_RESTRICTIONS_36843B
  // OAG_OBLIGATION: OBL_PL330_ENDIAN_SWAP_RESTRICTIONS_36843B
  // OAG_BEHAVIOR_REF: behavior_model.requirements.endian_swap_restrictions_36843b
  // OAG_CYCLE_REF: cycle_rules.pl330_mfifo_datapath.endian_swap_restrictions_36843b
  wire [4:0] es_bytes_w;            // element width in bytes (1,2,4,8,16)
  wire [4:0] es_mask_w;             // element_bytes-1, used for alignment test
  wire [4:0] ss_bytes_w;           // source bytes/beat (1<<SS)
  wire [4:0] ds_bytes_w;           // dest bytes/beat (1<<DS)
  wire [12:0] dst_xfer_bytes_w;    // dst_burst_len_beats * ds_bytes
  wire        es_active_w;
  wire        src_align_bad_w;
  wire        dst_align_bad_w;
  wire        fixed_size_bad_w;
  wire        incr_multiple_bad_w;

  // Wave E4e: SS/DS bytes-per-beat for the restriction check come from the
  // command-coherent chk_ss_size_i / chk_ds_size_i (registered AXI command),
  // matching endian_swap_size_i / src_addr_i / dst_addr_i / saf_i. This removes
  // the mixed live/registered hazard on the precise-abort qualifier.
  assign es_bytes_w  = 5'd1 << endian_swap_size_i;
  assign es_mask_w   = es_bytes_w - 5'd1;
  assign ss_bytes_w  = 5'd1 << chk_ss_size_i;
  assign ds_bytes_w  = 5'd1 << chk_ds_size_i;
  // dst_burst_len_i is encoded as (beats-1); transferred bytes per DMAST burst.
  wire [4:0] dst_beats_w;
  assign dst_beats_w = {1'b0, dst_burst_len_i} + 5'd1;  // beats = encoded_len + 1
  assign dst_xfer_bytes_w = {8'd0, dst_beats_w} * {8'd0, ds_bytes_w};
  assign es_active_w = (endian_swap_size_i != 3'b000);

  // SARn/DARn must be aligned to endian_swap_size (TRM 2.11.2): low log2(es)
  // address bits must be zero.
  assign src_align_bad_w = es_active_w &
                           ((src_addr_i[4:0] & es_mask_w) != 5'd0);
  assign dst_align_bad_w = es_active_w &
                           ((dst_addr_i[4:0] & es_mask_w) != 5'd0);
  // Fixed source/destination: the (fixed) burst size must be >= endian_swap_size
  // so a whole element is moved per beat. Uses command-coherent SAF/DAF + sizes.
  assign fixed_size_bad_w = es_active_w &
                            ((saf_i & (ss_bytes_w < es_bytes_w)) |
                             (chk_daf_i & (ds_bytes_w < es_bytes_w)));
  // Incrementing destination: dst_burst_len*dst_burst_size must be a multiple of
  // endian_swap_size.
  assign incr_multiple_bad_w = es_active_w & !chk_daf_i &
                               ((dst_xfer_bytes_w & {8'd0, es_mask_w}) != 13'd0);

  assign endian_restriction_violation_o = endian_check_valid_i &
           (src_align_bad_w | dst_align_bad_w | fixed_size_bad_w | incr_multiple_bad_w);

  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      head_q            <= {DEPTH_BITS{1'b0}};
      tail_q            <= {DEPTH_BITS{1'b0}};
      count_q           <= 8'h00;
      load_lock_valid_q <= 1'b0;
      load_lock_owner_q <= 3'b000;
    end else begin
      // Load: write the realigned beat into the tail slot, recording the
      // destination characteristics (TRM B.1 L4761) for the store-side drain.
      if (do_load_w) begin
        entry_data_q[tail_q]     <= endian_data_w;
        entry_channel_q[tail_q]  <= load_channel_i;
        entry_dst_size_q[tail_q] <= ds_size_i;
        entry_daf_q[tail_q]      <= daf_i;
        if (tail_q == (DEPTH8[DEPTH_BITS-1:0] - {{(DEPTH_BITS-1){1'b0}}, 1'b1})) begin
          tail_q <= {DEPTH_BITS{1'b0}};
        end else begin
          tail_q <= tail_q + {{(DEPTH_BITS-1){1'b0}}, 1'b1};
        end
      end

      // Store: drain the head slot.
      if (do_store_w) begin
        if (head_q == (DEPTH8[DEPTH_BITS-1:0] - {{(DEPTH_BITS-1){1'b0}}, 1'b1})) begin
          head_q <= {DEPTH_BITS{1'b0}};
        end else begin
          head_q <= head_q + {{(DEPTH_BITS-1){1'b0}}, 1'b1};
        end
      end

      // Occupancy update (load adds, store removes).
      if (do_load_w & !do_store_w) begin
        count_q <= count_q + 8'h01;
      end else if (!do_load_w & do_store_w) begin
        count_q <= count_q - 8'h01;
      end

      // Load-lock claim/release (TRM 2.11.4 L1925-1933). A channel claims the
      // lock at DMALD/DMALDP when it is free; it releases on
      // DMAST/DMASTP/DMASTZ, barrier, wait, end, or abort.
      if (lock_release_i & load_lock_valid_q &
          (load_lock_owner_q == load_instr_channel_i)) begin
        load_lock_valid_q <= 1'b0;
      end else if (ld_claim_i & !load_lock_valid_q) begin
        load_lock_valid_q <= 1'b1;
        load_lock_owner_q <= load_instr_channel_i;
      end
    end
  end

endmodule
