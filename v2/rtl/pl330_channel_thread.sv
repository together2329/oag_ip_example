module pl330_channel_thread (
  input  logic        aclk,
  input  logic        aresetn,
  input  logic        debug_accept_pulse_i,
  // Wave E7 (additive): registered "this accepted instruction was sourced from
  // the autonomous instruction-fetch engine" qualifier from pl330_instr_frontend.
  // It is LOW for every debug-issued instruction (the external debugger supplies
  // the next instruction, so the channel must NOT self-advance its CPCn past a
  // DMALD/DMAST), and HIGH only while autonomous fetch is driving the channel.
  // Used solely to gate the DMALD/DMAST per-instruction PC advance below, so the
  // debug-issue (ifetch_en_i=0) path is bit-identical to the prior closures.
  input  logic        fetch_executed_i,
  input  logic        decoded_manager_thread_i,
  input  logic [2:0]  decoded_debug_channel_i,
  input  logic        channel_start_valid_i,
  input  logic [2:0]  channel_start_channel_i,
  input  logic        channel_start_ns_i,
  input  logic [31:0] channel_start_pc_i,
  input  logic        dmaend_pulse_i,
  input  logic        dmakill_pulse_i,
  input  logic        dmawfe_pulse_i,
  input  logic [4:0]  event_num_i,
  input  logic [31:0] event_raw_status_i,
  input  logic        dmamov_pulse_i,
  input  logic [2:0]  dmamov_rd_i,
  input  logic [31:0] dmamov_imm_i,
  input  logic        dmalp_pulse_i,
  input  logic        dmalp_lc_sel_i,
  input  logic [7:0]  dmalp_iterations_i,
  input  logic        dmaaddh_pulse_i,
  input  logic        dmaadnh_pulse_i,
  input  logic        dmaadd_ra_i,
  input  logic [31:0] dmaadd_value_i,
  input  logic        dmalpend_pulse_i,
  input  logic        dmalpend_lc_sel_i,
  input  logic        dmalpend_nf_i,
  input  logic        dmalpend_bs_i,
  input  logic        dmalpend_x_i,
  input  logic [7:0]  dmalpend_backjump_i,
  input  logic        dmarmb_pulse_i,
  input  logic        dmawmb_pulse_i,
  // Wave E2 peripheral-instruction consumer inputs (TRM 2.6, 4.3.x).
  input  logic        dmawfp_pulse_i,
  input  logic        dmawfp_bs_i,
  input  logic        dmawfp_p_i,
  input  logic [4:0]  dmawfp_periph_i,
  input  logic        dmaldp_pulse_i,
  input  logic        dmaldp_bs_i,
  input  logic [4:0]  dmaldp_periph_i,
  input  logic        dmastp_pulse_i,
  input  logic        dmastp_bs_i,
  input  logic [4:0]  dmastp_periph_i,
  input  logic        dmaflushp_pulse_i,
  input  logic [4:0]  dmaflushp_periph_i,
  input  logic        dmald_bs_i,
  input  logic        dmald_x_i,
  input  logic        dmast_bs_i,
  input  logic        dmast_x_i,
  // Head-of-FIFO request flags from periph_req (combinational, head entry).
  input  logic [31:0] request_type_flat_i,
  input  logic [31:0] request_last_flat_i,
  input  logic [31:0] request_present_flat_i,
  // AXI channel-tagged completion strobes for DMALDP/DMASTP ack timing.
  input  logic        read_resp_done_i,
  input  logic [2:0]  read_resp_channel_i,
  input  logic        write_resp_done_i,
  input  logic [2:0]  write_resp_channel_i,
  input  logic        load_req_pulse_i,
  input  logic        store_req_pulse_i,
  input  logic        store_zero_pulse_i,
  input  logic        mfifo_ready_i,
  input  logic [7:0]  mfifo_occupancy_i,
  // Wave E3: per-channel arbiter execute-enable (one-hot grant from arbiter).
  // A channel presents its AXI request to the master only while granted so the
  // arbiter serializes threads at the AXI clock (TRM 2.10.1).
  input  logic [7:0]  channel_grant_i,
  // Wave E3: load-lock ownership feedback from the MFIFO (TRM 2.11.4).
  input  logic [2:0]  load_lock_owner_i,
  input  logic        load_lock_busy_i,
  input  logic        axi_read_accept_i,
  input  logic        axi_write_accept_i,
  input  logic        channel_fault_i,
  input  logic [2:0]  channel_fault_channel_i,
  // Wave E4 (additive): per-channel TrustZone restriction faults (TRM 2.9.4).
  // The classification (CNS/PNS/INS gating) is computed in pl330_security and
  // presented combinationally; this thread NOPs the offending instruction (by
  // not asserting its execute side-effects) and reports the fault. The AXI prot
  // violation comes from pl330_axi_master.
  input  logic        sec_channel_event_violation_i,   // DMAWFE secure event
  input  logic        sec_channel_periph_violation_i,  // DMAWFP/DMALDP/DMASTP/DMAFLUSHP secure periph
  input  logic        prot_secure_violation_i,         // NS channel secure AXI prot
  input  logic        ccr_operand_invalid_i,           // illegal CCR operand
  // Wave E4b (additive): additional precise-abort operand-invalid sources that
  // must produce the channel observable fault. burst_size: AXI transfer-size
  // limit exceeded (TRM 2.10.4); fixed_unaligned: fixed-address unaligned burst
  // (TRM 2.11.1). Both classify as operand_invalid (FTRn[1]) and are precise.
  input  logic        burst_size_violation_i,          // TRM 2.10.4 (operand_invalid)
  input  logic        fixed_unaligned_violation_i,     // TRM 2.11.1 (operand_invalid)
  // Wave E4b (additive): per-channel fault-entry pulse from pl330_fault_abort.
  // When a precise/imprecise abort is registered for a channel, the channel FSM
  // moves that channel to FAULTING and freezes its PC (CPCn = faulting-instr PC).
  // This is purely additive to the FSM next-state: it only fires on the fault
  // condition and never alters any non-fault transition.
  input  logic [7:0]  channel_fault_entry_i,
  output logic [31:0] channel_status_flat_o,
  // Wave E6 (additive): per-channel EXECUTING qualifier for the autonomous
  // instruction-fetch engine. A channel presents its CPCn (the per-channel word
  // of channel_pc_flat_o) as a fetch request while it is EXECUTING. PC advance
  // is already performed by the existing per-instruction +len logic on the
  // decoded pulses (which fire identically for debug- and fetch-issued
  // instructions), so no new PC-advance path is added here. This output is a
  // pure combinational view of channel_status_flat_o; the proven execution/
  // fault/instruction blocks are untouched.
  output logic [7:0]  channel_executing_o,
  output logic [255:0] channel_pc_flat_o,
  output logic [255:0] source_addr_flat_o,
  output logic [255:0] dest_addr_flat_o,
  output logic [255:0] channel_control_flat_o,
  output logic [255:0] loop_counter0_flat_o,
  output logic [255:0] loop_counter1_flat_o,
  output logic [7:0]  channel_ns_o,
  output logic [31:0] event_wait_clear_o,
  output logic        load_req_o,
  output logic        store_req_o,
  output logic        axi_read_req_o,
  output logic        axi_write_req_o,
  output logic [31:0] axi_addr_o,
  output logic [31:0] axi_ccr_o,
  output logic [2:0]  axi_channel_o,
  output logic        axi_channel_ns_o,
  output logic        axi_store_zero_o,
  output logic [7:0]  channel_req_o,
  // Wave E2 peripheral-request control outputs to periph_req.
  output logic        wfp_pop_valid_o,
  output logic [4:0]  wfp_peripheral_o,
  output logic [1:0]  wfp_mode_o,        // 0=single, 1=burst, 2=periph
  output logic        dmaldp_ack_o,
  output logic        dmastp_ack_o,
  output logic        dmaflushp_o,
  output logic [4:0]  ack_peripheral_o,
  output logic [1:0]  ack_type_o,
  // Wave E3 MFIFO load-lock + byte-lane realignment controls to the datapath.
  output logic [2:0]  load_instr_channel_o,
  output logic        ld_claim_o,         // DMALD/DMALDP claims the load-lock
  output logic        lock_release_o,     // DMAST/barrier/wait/end/abort release
  output logic [2:0]  mfifo_src_offset_o, // SAR[2:0] of the in-flight load
  output logic [2:0]  mfifo_dst_offset_o, // DAR[2:0] of the in-flight store
  output logic [2:0]  mfifo_ss_size_o,    // CCR SS field
  output logic [2:0]  mfifo_ds_size_o,    // CCR DS field
  output logic        mfifo_daf_o,        // CCR DAF (fixed destination)
  output logic [2:0]  mfifo_store_channel_o,
  // Wave E4 (additive): per-channel security/operand fault report to fault_abort.
  // ftr_bits carries the FTRn-encoded cause: [1]operand_invalid, [5]ch_evnt_err,
  // [6]ch_periph_err, [7]ch_rdwr_err (TRM Table 3-16 L2717-L2748).
  output logic        channel_sec_fault_valid_o,
  output logic [2:0]  channel_sec_fault_channel_o,
  output logic [31:0] channel_sec_fault_ftr_o
);

  // DDI0424D Channel Status Register [3:0] encoding (TRM 3.3.11, L2809-L2822)
  // and operating-state model (TRM 2.3, L770-L885).
  localparam [3:0] PL330_STATE_STOPPED             = 4'h0;
  localparam [3:0] PL330_STATE_EXECUTING           = 4'h1;
  localparam [3:0] PL330_STATE_CACHE_MISS          = 4'h2;
  localparam [3:0] PL330_STATE_UPDATING_PC         = 4'h3;
  localparam [3:0] PL330_STATE_WAIT_EVENT          = 4'h4;
  localparam [3:0] PL330_STATE_AT_BARRIER          = 4'h5;
  localparam [3:0] PL330_STATE_WAIT_PERIPH         = 4'h7;
  localparam [3:0] PL330_STATE_KILLING             = 4'h8;
  localparam [3:0] PL330_STATE_COMPLETING          = 4'h9;
  localparam [3:0] PL330_STATE_FAULTING_COMPLETING = 4'hE;
  localparam [3:0] PL330_STATE_FAULTING            = 4'hF;

  logic        read_pending_q;
  logic        write_pending_q;
  logic [31:0] axi_addr_q;
  logic [31:0] axi_ccr_q;
  logic [2:0]  axi_channel_q;
  logic        axi_channel_ns_q;
  logic        axi_store_zero_q;
  logic [7:0]  wait_event_active_q;
  logic [39:0] wait_event_num_flat_q;
  logic [7:0]  kill_pending_q;
  logic [7:0]  barrier_active_q;
  logic [7:0]  barrier_is_write_q;
  // Wave E2 per-channel peripheral request state (TRM 2.6.4 request flags).
  logic [7:0]  request_type_q;     // 0=Single, 1=Burst (latched on DMAWFP pop)
  logic [7:0]  request_last_q;     // request_last latched on DMAWFP pop
  logic [7:0]  wait_periph_q;      // channel parked in WAIT_PERIPH (0x7)
  // Pending DMALDP/DMASTP acknowledge tracking. The debug-issue model carries a
  // single outstanding read and a single outstanding write (axi_channel_q tag),
  // so one pending LDP and one pending STP are tracked, with the mapped
  // peripheral that must receive the datype Ack on AXI completion.
  logic        ldp_ack_pending_q;
  logic [2:0]  ldp_ack_channel_q;
  logic [4:0]  ldp_ack_periph_q;
  logic        stp_ack_pending_q;
  logic [2:0]  stp_ack_channel_q;
  logic [4:0]  stp_ack_periph_q;

  wire        channel_debug_w;
  wire        axi_pending_grant_w;
  wire        lock_ok_w;
  wire        load_attempt_w;
  wire        load_issue_w;
  wire        store_issue_w;
  // Wave E7 (additive): autonomous-fetch DMALD/DMAST PC advance qualifier.
  wire        fetch_ldst_advance_w;
  wire        read_outstanding_next_w;
  wire        write_outstanding_next_w;
  wire [2:0]  axi_channel_next_w;
  wire [31:0] channel_event_mask_w;
  wire [31:0] selected_pc_w;
  wire [31:0] selected_sar_w;
  wire [31:0] selected_dar_w;
  wire [31:0] selected_ccr_w;
  wire        selected_ns_w;
  wire [3:0]  channel_status0_w;
  wire [3:0]  channel_status1_w;
  wire [3:0]  channel_status2_w;
  wire [3:0]  channel_status3_w;
  wire [3:0]  channel_status4_w;
  wire [3:0]  channel_status5_w;
  wire [3:0]  channel_status6_w;
  wire [3:0]  channel_status7_w;
  wire [4:0]  wait_event0_w;
  wire [4:0]  wait_event1_w;
  wire [4:0]  wait_event2_w;
  wire [4:0]  wait_event3_w;
  wire [4:0]  wait_event4_w;
  wire [4:0]  wait_event5_w;
  wire [4:0]  wait_event6_w;
  wire [4:0]  wait_event7_w;
  logic [31:0] selected_pc_r;
  logic [31:0] selected_sar_r;
  logic [31:0] selected_dar_r;
  logic [31:0] selected_ccr_r;
  logic        selected_ns_r;
  logic [7:0]  channel_req_r;
  logic [31:0] selected_lc0_r;
  logic [31:0] selected_lc1_r;
  wire  [31:0] dmalpend_lc_value_w;
  // Wave E2 peripheral consumer helpers.
  wire [1:0]  dmawfp_mode_w;
  wire        dmawfp_head_present_w;
  wire        dmawfp_head_type_w;
  wire        dmawfp_continue_w;
  wire        dmald_conditional_match_w;
  wire        dmast_conditional_match_w;
  wire        dmaldp_match_w;
  wire        dmastp_match_w;

  assign channel_debug_w     = debug_accept_pulse_i & !decoded_manager_thread_i;

  // Wave E2 conditional gating (TRM 2.6.4): DMALD/DMAST with the optional B|S
  // suffix (x=1) execute a DMANOP if request_type does not match bs. Without a
  // suffix (x=0) they execute unconditionally. The request_type is the
  // per-channel flag latched by the most recent DMAWFP for that channel.
  assign dmald_conditional_match_w = !dmald_x_i | (request_type_q[decoded_debug_channel_i] == dmald_bs_i);
  assign dmast_conditional_match_w = !dmast_x_i | (request_type_q[decoded_debug_channel_i] == dmast_bs_i);

  // DMAWFP mode and head evaluation (TRM 2.6.4/2.6.5).
  assign dmawfp_mode_w         = dmawfp_p_i ? 2'b10 : (dmawfp_bs_i ? 2'b01 : 2'b00);
  assign dmawfp_head_present_w = request_present_flat_i[dmawfp_periph_i];
  assign dmawfp_head_type_w    = request_type_flat_i[dmawfp_periph_i];
  // "continue" (pop + advance) condition by mode:
  //   single -> present (pops only Single head, but continues on either);
  //   burst  -> present & head==Burst;
  //   periph -> present (pops either).
  assign dmawfp_continue_w     = dmawfp_head_present_w &
                                 ((dmawfp_mode_w == 2'b01) ? (dmawfp_head_type_w == 1'b1) : 1'b1);

  // DMALDP<B|S>/DMASTP<B|S> match (TRM 4.3.8/4.3.17): execute DMANOP if the
  // request_type flag does not match the B|S suffix.
  assign dmaldp_match_w = (request_type_q[decoded_debug_channel_i] == dmaldp_bs_i);
  assign dmastp_match_w = (request_type_q[decoded_debug_channel_i] == dmastp_bs_i);

  // Issue is suppressed (acts as DMANOP) on a conditional mismatch. The load
  // path now also serves matched DMALDP, the store path matched DMASTP.
  // Wave E3 load-lock ownership gate (TRM 2.11.4 L1923-1924): a channel must own
  // the MFIFO load-lock, or find it free, before a DMALD/DMALDP may proceed;
  // otherwise it pauses. With the lock free at reset the first DMALD always
  // proceeds (free => allowed), preserving the existing single-beat DMA flow.
  assign lock_ok_w = !load_lock_busy_i | (load_lock_owner_i == decoded_debug_channel_i);
  assign load_attempt_w      = channel_debug_w &
                               ((load_req_pulse_i & dmald_conditional_match_w) |
                                (dmaldp_pulse_i  & dmaldp_match_w));
  assign load_issue_w        = load_attempt_w & mfifo_ready_i & lock_ok_w;
  assign store_issue_w       = channel_debug_w &
                               ((store_zero_pulse_i) |
                                (store_req_pulse_i & dmast_conditional_match_w & (mfifo_occupancy_i != 8'h00)) |
                                (dmastp_pulse_i & dmastp_match_w & (mfifo_occupancy_i != 8'h00)));
  // Wave E7 (TRM 4.3.7 DMALD / 4.3.16 DMAST): in the autonomous instruction-fetch
  // model the channel re-reads each instruction from its own CPCn. Every other
  // channel instruction already self-advances its CPCn on execute, but DMALD and
  // DMAST historically did not (in debug-issue mode the external debugger supplies
  // the next instruction, so they MUST NOT self-advance). Without an advance the
  // fetch engine re-presents the same DMALD forever, re-claims the MFIFO load-lock,
  // overcommits the shared store, and faults FTRn[12] mfifo_err; DMAST is never
  // reached. The advance fires ONLY for a fetch-issued (fetch_executed_i) DMALD
  // that genuinely issued its load (load_issue_w & !read_pending_q => the read AR
  // is launched and the data is captured into the MFIFO) or a fetch-issued DMAST
  // that genuinely issued its store (store_issue_w & !write_pending_q => the write
  // is issued and the MFIFO drain begins). Both DMALD and DMAST are unconditional
  // 1-byte opcodes here, so the PC advances by exactly 1 byte to the next program
  // instruction. Gating on fetch_executed_i keeps the debug-issue path untouched.
  assign fetch_ldst_advance_w = fetch_executed_i &
                                ((load_issue_w  & !read_pending_q) |
                                 (store_issue_w & !write_pending_q));
  assign channel_event_mask_w = 32'h00000001 << event_num_i;
  // DMARMB/DMAWMB barrier support (TRM 4.3.14 / 4.3.21, 2.3.6 At barrier):
  // a channel barrier is satisfied once that channel's outstanding AXI read
  // (DMARMB) or write (DMAWMB) transaction has been accepted/completed. The
  // model carries one in-flight read and one in-flight write tagged by
  // axi_channel_q; outstanding clears on the corresponding axi_*_accept_i.
  assign read_outstanding_next_w  = read_pending_q  & ~axi_read_accept_i;
  assign write_outstanding_next_w = write_pending_q & ~axi_write_accept_i;
  assign axi_channel_next_w       = axi_channel_q;
  assign selected_pc_w       = selected_pc_r;
  assign selected_sar_w      = selected_sar_r;
  assign selected_dar_w      = selected_dar_r;
  assign selected_ccr_w      = selected_ccr_r;
  assign selected_ns_w       = selected_ns_r;
  assign channel_status0_w   = channel_status_flat_o[3:0];
  assign channel_status1_w   = channel_status_flat_o[7:4];
  assign channel_status2_w   = channel_status_flat_o[11:8];
  assign channel_status3_w   = channel_status_flat_o[15:12];
  assign channel_status4_w   = channel_status_flat_o[19:16];
  assign channel_status5_w   = channel_status_flat_o[23:20];
  assign channel_status6_w   = channel_status_flat_o[27:24];
  assign channel_status7_w   = channel_status_flat_o[31:28];
  // Wave E6: per-channel EXECUTING qualifier for the autonomous fetch engine.
  assign channel_executing_o = {(channel_status7_w == PL330_STATE_EXECUTING),
                                (channel_status6_w == PL330_STATE_EXECUTING),
                                (channel_status5_w == PL330_STATE_EXECUTING),
                                (channel_status4_w == PL330_STATE_EXECUTING),
                                (channel_status3_w == PL330_STATE_EXECUTING),
                                (channel_status2_w == PL330_STATE_EXECUTING),
                                (channel_status1_w == PL330_STATE_EXECUTING),
                                (channel_status0_w == PL330_STATE_EXECUTING)};
  assign wait_event0_w       = wait_event_num_flat_q[4:0];
  assign wait_event1_w       = wait_event_num_flat_q[9:5];
  assign wait_event2_w       = wait_event_num_flat_q[14:10];
  assign wait_event3_w       = wait_event_num_flat_q[19:15];
  assign wait_event4_w       = wait_event_num_flat_q[24:20];
  assign wait_event5_w       = wait_event_num_flat_q[29:25];
  assign wait_event6_w       = wait_event_num_flat_q[34:30];
  assign wait_event7_w       = wait_event_num_flat_q[39:35];

  // Wave E3: the arbiter grant for the channel that owns the in-flight AXI
  // transaction (axi_channel_q). With one outstanding transaction the owning
  // channel is granted whenever the manager is not requesting, so gating the
  // AXI request presentation by the grant serializes threads (TRM 2.10.1)
  // without altering single-transaction behavior.
  assign axi_pending_grant_w = channel_grant_i[axi_channel_q];
  assign axi_read_req_o      = read_pending_q  & axi_pending_grant_w;
  assign axi_write_req_o     = write_pending_q & axi_pending_grant_w;
  assign axi_addr_o          = axi_addr_q;
  assign axi_ccr_o           = axi_ccr_q;
  assign axi_channel_o       = axi_channel_q;
  assign axi_channel_ns_o    = axi_channel_ns_q;
  assign axi_store_zero_o    = axi_store_zero_q;
  assign channel_req_o       = channel_req_r;

  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAWFP_9D50C8
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAFLUSHP_CC569F
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALDP_S_B_E7556F
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMASTP_S_B_A3B784
  // OAG_CONTRACT: CONTRACT_PL330_PERIPHERAL_CHANNEL_MAPPING_C9476F
  // Wave E2 peripheral-request control outputs to periph_req. A DMAWFP that
  // "continues" pops its head entry the same cycle the channel latches the
  // request_type/request_last flags (both modules clock the same head value).
  assign wfp_pop_valid_o  = channel_debug_w & dmawfp_pulse_i & dmawfp_continue_w;
  assign wfp_peripheral_o = dmawfp_periph_i;
  assign wfp_mode_o       = dmawfp_mode_w;
  // DMAFLUSHP resets the request FIFO and drives a Flush on datype (TRM 2.6.5).
  assign dmaflushp_o      = channel_debug_w & dmaflushp_pulse_i;
  // DMALDP/DMASTP transfer-acknowledge to the peripheral fires on the matching
  // AXI completion (TRM 2.6.5 L1226-L1235): read ack on rvalid&rlast, write ack
  // on bvalid. ack_type encodes the acknowledged request type (single/burst).
  assign dmaldp_ack_o     = ldp_ack_pending_q & read_resp_done_i  & (read_resp_channel_i  == ldp_ack_channel_q);
  assign dmastp_ack_o     = stp_ack_pending_q & write_resp_done_i & (write_resp_channel_i == stp_ack_channel_q);
  // ack_peripheral / ack_type: flush takes the flushed peripheral; otherwise the
  // acknowledging LDP/STP peripheral. datype value: 0b10 = Flush, else the
  // request type (0=Single ack, 1=Burst ack mapped onto datype[0]).
  assign ack_peripheral_o = dmaflushp_o ? dmaflushp_periph_i :
                            dmaldp_ack_o ? ldp_ack_periph_q   : stp_ack_periph_q;
  assign ack_type_o       = dmaflushp_o ? 2'b10 :
                            dmaldp_ack_o ? {1'b0, request_type_q[ldp_ack_channel_q]} :
                                           {1'b0, request_type_q[stp_ack_channel_q]};

  // OAG_CONTRACT: CONTRACT_PL330_CHANNEL_SECURITY_USAGE_A69731
  // OAG_BEHAVIOR_REF: behavior_model.requirements.channel_security_usage_a69731
  // OAG_CONTRACT: CONTRACT_PL330_ENDIAN_SWAP_RESTRICTIONS_36843B
  // OAG_CONTRACT: CONTRACT_PL330_FIXED_UNALIGNED_RESTRICTIONS_41ED98
  // OAG_CONTRACT: CONTRACT_PL330_AXI_TRANSFER_SIZE_LIMITS_DEE51C
  // Wave E4 (additive): per-channel security/operand fault classification
  // (TRM 2.9.4 L1694-L1771). The offending instruction is detected this cycle
  // (channel_debug_w gates that the channel is executing) and the FTRn cause is
  // reported to fault_abort, which moves the channel to Faulting-completing and
  // raises irq_abort. The pl330_security classifier supplies the CNS/PNS/INS
  // gating; prot_secure_violation_i comes from pl330_axi_master.
  wire ch_periph_instr_w;
  wire ch_event_instr_w;
  assign ch_periph_instr_w = channel_debug_w &
                             (dmawfp_pulse_i | dmaldp_pulse_i |
                              dmastp_pulse_i | dmaflushp_pulse_i);
  assign ch_event_instr_w  = channel_debug_w & dmawfe_pulse_i;

  // Wave E4e (TRM 2.9.4 / 2.10.4 / 2.11.1 / 2.11.2): GLITCH-FREE REGISTERED
  // FAULT-COMMIT. The AXI-derived fault qualifiers (secure-prot, AXI
  // transfer-size limit, fixed-unaligned, endian-swap restriction) from
  // pl330_axi_master / pl330_mfifo_datapath are COMBINATIONAL functions of
  // command-register fields (axi_ccr_q / axi_addr_q) that, while a command is
  // merely PENDING on the bus, can momentarily glitch as those fields settle.
  // The E4d level qualifier (axi_read_req_o | axi_write_req_o) is high for the
  // entire pending window, so a settling glitch on a LEGAL program leaked into
  // the FTRn latch (regression REG-1: legal endian.good false-faulted FTRn[1]).
  //
  // Fix: build a single one-cycle command-commit strobe per channel that fires
  // ONLY at the cycle the presented AXI command is genuinely ACCEPTED by the bus
  // (axi_read_req_o & axi_read_accept_i, axi_write_req_o & axi_write_accept_i).
  // This is exactly one cycle per command, occurs when axi_ccr_q / axi_addr_q /
  // axi_channel_q are stable, and never overlaps a mid-settling pending window.
  // The violation is sampled at this stable commit cycle, so a transient glitch
  // that is not true at the accept cycle CANNOT assert a fault. The committed
  // fault report is then REGISTERED into channel_sec_fault_* so the fault_abort
  // level-latch only ever sees a clean one-cycle pulse.
  wire axi_read_commit_w;
  wire axi_write_commit_w;
  wire axi_cmd_commit_w;
  assign axi_read_commit_w  = axi_read_req_o  & axi_read_accept_i;
  assign axi_write_commit_w = axi_write_req_o & axi_write_accept_i;
  assign axi_cmd_commit_w   = axi_read_commit_w | axi_write_commit_w;

  // AXI-command-issue faults, evaluated ONLY at the stable accept/commit cycle.
  // ch_rdwr_err: NS channel secure AXI prot (FTRn[7]). ch_operand_err:
  // operand_invalid (FTRn[1]) aggregating the illegal CCR operand / endian-swap
  // restriction (TRM 2.11.2), the AXI transfer-size limit (TRM 2.10.4), and the
  // fixed-unaligned burst (TRM 2.11.1). Distinguishing legal-vs-illegal size
  // lives in pl330_axi_master (legal sizes still clip; only > AXI_SIZE_MAX
  // faults), so a legal aligned program presents NO violation at the commit
  // cycle and is never faulted.
  wire ch_rdwr_err_commit_w;
  wire ch_operand_err_commit_w;
  assign ch_rdwr_err_commit_w    = axi_cmd_commit_w & prot_secure_violation_i;
  assign ch_operand_err_commit_w = axi_cmd_commit_w &
                                   (ccr_operand_invalid_i |
                                    burst_size_violation_i |
                                    fixed_unaligned_violation_i);

  // Event/peripheral security faults already fire on a single-cycle decode pulse
  // (channel_debug_w-gated), so they are inherently glitch-free; they are
  // registered through the same commit path to keep the whole fault report a
  // clean registered one-cycle pulse with a single, stable owner channel.
  wire ch_evnt_err_commit_w;
  wire ch_periph_err_commit_w;
  assign ch_evnt_err_commit_w   = ch_event_instr_w  & sec_channel_event_violation_i;
  assign ch_periph_err_commit_w = ch_periph_instr_w & sec_channel_periph_violation_i;

  // The two fault classes occupy mutually exclusive cycles (AXI faults at the
  // bus-accept cycle tagged by the in-flight command owner axi_channel_q;
  // event/peripheral faults at the decode cycle tagged by decoded_debug_channel_i).
  wire        fault_commit_w;
  wire [2:0]  fault_commit_channel_w;
  wire [31:0] fault_commit_ftr_w;
  assign fault_commit_w         = ch_rdwr_err_commit_w | ch_operand_err_commit_w |
                                  ch_evnt_err_commit_w | ch_periph_err_commit_w;
  assign fault_commit_channel_w = (ch_rdwr_err_commit_w | ch_operand_err_commit_w) ?
                                  axi_channel_q : decoded_debug_channel_i;
  assign fault_commit_ftr_w     = {24'h000000,
                                   ch_rdwr_err_commit_w,    // [7] ch_rdwr_err
                                   ch_periph_err_commit_w,  // [6] ch_periph_err
                                   ch_evnt_err_commit_w,    // [5] ch_evnt_err
                                   3'b000,
                                   ch_operand_err_commit_w, // [1] operand_invalid
                                   1'b0};                   // [0]

  // Registered one-cycle fault-commit pulse. fault_abort latches FTRn/FSRC from
  // this registered valid+type, so it can never capture a combinational glitch.
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      channel_sec_fault_valid_o   <= 1'b0;
      channel_sec_fault_channel_o <= 3'b000;
      channel_sec_fault_ftr_o     <= 32'h00000000;
    end else begin
      channel_sec_fault_valid_o   <= fault_commit_w;
      channel_sec_fault_channel_o <= fault_commit_channel_w;
      channel_sec_fault_ftr_o     <= fault_commit_w ? fault_commit_ftr_w : 32'h00000000;
    end
  end

  // OAG_CONTRACT: CONTRACT_PL330_MFIFO_RESOURCE_SHARING_AE83E1
  // OAG_CONTRACT: CONTRACT_PL330_MFIFO_ALIGNED_TRANSFERS_6C42C3
  // OAG_CONTRACT: CONTRACT_PL330_MFIFO_UNALIGNED_TRANSFERS_9CADD2
  // OAG_CONTRACT: CONTRACT_PL330_MFIFO_FIXED_TRANSFERS_CDE6F5
  // Wave E3 MFIFO controls. The load-lock is claimed when a DMALD/DMALDP is
  // attempted (TRM 2.11.4 L1925-1927) and released by a store / barrier / wait /
  // end / kill on the same channel (L1928-1933). The byte-lane realignment
  // inputs (TRM B.1) come from the live selected SAR/DAR/CCR of the issuing
  // channel: SS=CCR[3:1], DS=CCR[17:15], DAF = dest non-incrementing (CCR[14]=0).
  assign load_instr_channel_o = decoded_debug_channel_i;
  assign ld_claim_o      = load_attempt_w;
  assign lock_release_o  = channel_debug_w &
                           (store_req_pulse_i | store_zero_pulse_i | dmastp_pulse_i |
                            dmarmb_pulse_i | dmawmb_pulse_i | dmawfp_pulse_i |
                            dmawfe_pulse_i | dmaend_pulse_i | dmakill_pulse_i);
  assign mfifo_src_offset_o    = selected_sar_w[2:0];
  assign mfifo_dst_offset_o    = selected_dar_w[2:0];
  assign mfifo_ss_size_o       = selected_ccr_w[3:1];
  assign mfifo_ds_size_o       = selected_ccr_w[17:15];
  assign mfifo_daf_o           = ~selected_ccr_w[14];
  assign mfifo_store_channel_o = decoded_debug_channel_i;

  always @(*) begin
    case (decoded_debug_channel_i)
      3'd0: begin
        selected_pc_r  = channel_pc_flat_o[31:0];
        selected_sar_r = source_addr_flat_o[31:0];
        selected_dar_r = dest_addr_flat_o[31:0];
        selected_ccr_r = channel_control_flat_o[31:0];
        selected_ns_r  = channel_ns_o[0];
        selected_lc0_r = loop_counter0_flat_o[31:0];
        selected_lc1_r = loop_counter1_flat_o[31:0];
      end
      3'd1: begin
        selected_pc_r  = channel_pc_flat_o[63:32];
        selected_sar_r = source_addr_flat_o[63:32];
        selected_dar_r = dest_addr_flat_o[63:32];
        selected_ccr_r = channel_control_flat_o[63:32];
        selected_ns_r  = channel_ns_o[1];
        selected_lc0_r = loop_counter0_flat_o[63:32];
        selected_lc1_r = loop_counter1_flat_o[63:32];
      end
      3'd2: begin
        selected_pc_r  = channel_pc_flat_o[95:64];
        selected_sar_r = source_addr_flat_o[95:64];
        selected_dar_r = dest_addr_flat_o[95:64];
        selected_ccr_r = channel_control_flat_o[95:64];
        selected_ns_r  = channel_ns_o[2];
        selected_lc0_r = loop_counter0_flat_o[95:64];
        selected_lc1_r = loop_counter1_flat_o[95:64];
      end
      3'd3: begin
        selected_pc_r  = channel_pc_flat_o[127:96];
        selected_sar_r = source_addr_flat_o[127:96];
        selected_dar_r = dest_addr_flat_o[127:96];
        selected_ccr_r = channel_control_flat_o[127:96];
        selected_ns_r  = channel_ns_o[3];
        selected_lc0_r = loop_counter0_flat_o[127:96];
        selected_lc1_r = loop_counter1_flat_o[127:96];
      end
      3'd4: begin
        selected_pc_r  = channel_pc_flat_o[159:128];
        selected_sar_r = source_addr_flat_o[159:128];
        selected_dar_r = dest_addr_flat_o[159:128];
        selected_ccr_r = channel_control_flat_o[159:128];
        selected_ns_r  = channel_ns_o[4];
        selected_lc0_r = loop_counter0_flat_o[159:128];
        selected_lc1_r = loop_counter1_flat_o[159:128];
      end
      3'd5: begin
        selected_pc_r  = channel_pc_flat_o[191:160];
        selected_sar_r = source_addr_flat_o[191:160];
        selected_dar_r = dest_addr_flat_o[191:160];
        selected_ccr_r = channel_control_flat_o[191:160];
        selected_ns_r  = channel_ns_o[5];
        selected_lc0_r = loop_counter0_flat_o[191:160];
        selected_lc1_r = loop_counter1_flat_o[191:160];
      end
      3'd6: begin
        selected_pc_r  = channel_pc_flat_o[223:192];
        selected_sar_r = source_addr_flat_o[223:192];
        selected_dar_r = dest_addr_flat_o[223:192];
        selected_ccr_r = channel_control_flat_o[223:192];
        selected_ns_r  = channel_ns_o[6];
        selected_lc0_r = loop_counter0_flat_o[223:192];
        selected_lc1_r = loop_counter1_flat_o[223:192];
      end
      default: begin
        selected_pc_r  = channel_pc_flat_o[255:224];
        selected_sar_r = source_addr_flat_o[255:224];
        selected_dar_r = dest_addr_flat_o[255:224];
        selected_ccr_r = channel_control_flat_o[255:224];
        selected_ns_r  = channel_ns_o[7];
        selected_lc0_r = loop_counter0_flat_o[255:224];
        selected_lc1_r = loop_counter1_flat_o[255:224];
      end
    endcase
  end

  // DMALPEND (TRM 4.3.10): select Loop Counter 0/1 by the lc operand bit.
  assign dmalpend_lc_value_w = dmalpend_lc_sel_i ? selected_lc1_r : selected_lc0_r;

  always @(*) begin
    if (read_pending_q | write_pending_q) begin
      case (axi_channel_q)
        3'd0: channel_req_r = 8'b00000001;
        3'd1: channel_req_r = 8'b00000010;
        3'd2: channel_req_r = 8'b00000100;
        3'd3: channel_req_r = 8'b00001000;
        3'd4: channel_req_r = 8'b00010000;
        3'd5: channel_req_r = 8'b00100000;
        3'd6: channel_req_r = 8'b01000000;
        default: channel_req_r = 8'b10000000;
      endcase
    end else begin
      channel_req_r = 8'h00;
    end
  end

  // OAG_CONTRACT: CONTRACT_PL330_MANAGER_CHANNEL_STATES_1E515F
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAGO_C8BF71
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAMOV_6F7465
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAEND_AB1F8B
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAKILL_BC113A
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAWFE_8D599D
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALP_63C1AD
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAADDH_DE60F0
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAADNH_0FA24A
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_SOURCE_ADDRESS_REGISTERS_F1C2C7
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_DESTINATION_ADDRESS_REGISTERS_742675
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_CHANNEL_CONTROL_REGISTERS_615B74
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_LOOP_COUNTER_0_REGISTERS_BE34BB
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_LOOP_COUNTER_1_REGISTERS_2E15F5
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALPEND_S_B_4E0950
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMARMB_7FFB20
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAWMB_E3B3DA
  // OAG_BEHAVIOR_REF: behavior_model.requirements.manager_channel_states_1e515f
  // OAG_CYCLE_REF: cycle_rules.pl330_channel_thread.manager_channel_states_1e515f
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      channel_status_flat_o  <= 32'h00000000;
      channel_pc_flat_o      <= 256'h0;
      source_addr_flat_o     <= 256'h0;
      dest_addr_flat_o       <= 256'h0;
      channel_control_flat_o <= {8{32'h00800200}};
      loop_counter0_flat_o   <= 256'h0;
      loop_counter1_flat_o   <= 256'h0;
      channel_ns_o           <= 8'h00;
      event_wait_clear_o     <= 32'h00000000;
      load_req_o             <= 1'b0;
      store_req_o            <= 1'b0;
      read_pending_q         <= 1'b0;
      write_pending_q        <= 1'b0;
      axi_addr_q             <= 32'h00000000;
      axi_ccr_q              <= 32'h00800200;
      axi_channel_q          <= 3'b000;
      axi_channel_ns_q       <= 1'b0;
      axi_store_zero_q       <= 1'b0;
      wait_event_active_q    <= 8'h00;
      wait_event_num_flat_q  <= 40'h0000000000;
      kill_pending_q         <= 8'h00;
      barrier_active_q       <= 8'h00;
      barrier_is_write_q     <= 8'h00;
      request_type_q         <= 8'h00;
      request_last_q         <= 8'h00;
      wait_periph_q          <= 8'h00;
      ldp_ack_pending_q      <= 1'b0;
      ldp_ack_channel_q      <= 3'b000;
      ldp_ack_periph_q       <= 5'b00000;
      stp_ack_pending_q      <= 1'b0;
      stp_ack_channel_q      <= 3'b000;
      stp_ack_periph_q       <= 5'b00000;
    end else begin
      event_wait_clear_o <= 32'h00000000;
      load_req_o         <= 1'b0;
      store_req_o        <= 1'b0;

      if (axi_read_accept_i) begin
        read_pending_q <= 1'b0;
      end
      if (axi_write_accept_i) begin
        write_pending_q <= 1'b0;
      end

      // Wave E2: clear DMALDP/DMASTP ack-pending once the peripheral
      // acknowledge has been driven on its matching AXI completion.
      if (dmaldp_ack_o) begin
        ldp_ack_pending_q <= 1'b0;
      end
      if (dmastp_ack_o) begin
        stp_ack_pending_q <= 1'b0;
      end

      if (wait_event_active_q[0] & event_raw_status_i[wait_event0_w]) begin
        channel_status_flat_o[3:0] <= PL330_STATE_EXECUTING;
        event_wait_clear_o <= 32'h00000001 << wait_event0_w;
        wait_event_active_q[0] <= 1'b0;
      end
      if (wait_event_active_q[1] & event_raw_status_i[wait_event1_w]) begin
        channel_status_flat_o[7:4] <= PL330_STATE_EXECUTING;
        event_wait_clear_o <= 32'h00000001 << wait_event1_w;
        wait_event_active_q[1] <= 1'b0;
      end
      if (wait_event_active_q[2] & event_raw_status_i[wait_event2_w]) begin
        channel_status_flat_o[11:8] <= PL330_STATE_EXECUTING;
        event_wait_clear_o <= 32'h00000001 << wait_event2_w;
        wait_event_active_q[2] <= 1'b0;
      end
      if (wait_event_active_q[3] & event_raw_status_i[wait_event3_w]) begin
        channel_status_flat_o[15:12] <= PL330_STATE_EXECUTING;
        event_wait_clear_o <= 32'h00000001 << wait_event3_w;
        wait_event_active_q[3] <= 1'b0;
      end
      if (wait_event_active_q[4] & event_raw_status_i[wait_event4_w]) begin
        channel_status_flat_o[19:16] <= PL330_STATE_EXECUTING;
        event_wait_clear_o <= 32'h00000001 << wait_event4_w;
        wait_event_active_q[4] <= 1'b0;
      end
      if (wait_event_active_q[5] & event_raw_status_i[wait_event5_w]) begin
        channel_status_flat_o[23:20] <= PL330_STATE_EXECUTING;
        event_wait_clear_o <= 32'h00000001 << wait_event5_w;
        wait_event_active_q[5] <= 1'b0;
      end
      if (wait_event_active_q[6] & event_raw_status_i[wait_event6_w]) begin
        channel_status_flat_o[27:24] <= PL330_STATE_EXECUTING;
        event_wait_clear_o <= 32'h00000001 << wait_event6_w;
        wait_event_active_q[6] <= 1'b0;
      end
      if (wait_event_active_q[7] & event_raw_status_i[wait_event7_w]) begin
        channel_status_flat_o[31:28] <= PL330_STATE_EXECUTING;
        event_wait_clear_o <= 32'h00000001 << wait_event7_w;
        wait_event_active_q[7] <= 1'b0;
      end

      if (kill_pending_q[0]) begin channel_status_flat_o[3:0] <= PL330_STATE_STOPPED; kill_pending_q[0] <= 1'b0; end
      if (kill_pending_q[1]) begin channel_status_flat_o[7:4] <= PL330_STATE_STOPPED; kill_pending_q[1] <= 1'b0; end
      if (kill_pending_q[2]) begin channel_status_flat_o[11:8] <= PL330_STATE_STOPPED; kill_pending_q[2] <= 1'b0; end
      if (kill_pending_q[3]) begin channel_status_flat_o[15:12] <= PL330_STATE_STOPPED; kill_pending_q[3] <= 1'b0; end
      if (kill_pending_q[4]) begin channel_status_flat_o[19:16] <= PL330_STATE_STOPPED; kill_pending_q[4] <= 1'b0; end
      if (kill_pending_q[5]) begin channel_status_flat_o[23:20] <= PL330_STATE_STOPPED; kill_pending_q[5] <= 1'b0; end
      if (kill_pending_q[6]) begin channel_status_flat_o[27:24] <= PL330_STATE_STOPPED; kill_pending_q[6] <= 1'b0; end
      if (kill_pending_q[7]) begin channel_status_flat_o[31:28] <= PL330_STATE_STOPPED; kill_pending_q[7] <= 1'b0; end

      // DMARMB/DMAWMB barrier release (TRM 2.3.6 At barrier): a channel parked
      // in AT_BARRIER returns to Executing once its outstanding read (DMARMB)
      // or write (DMAWMB) transaction has drained. PC already advanced past the
      // 1-byte barrier instruction when the barrier was entered.
      if (barrier_active_q[0] & !(barrier_is_write_q[0] ? (write_outstanding_next_w & (axi_channel_next_w == 3'd0))
                                                         : (read_outstanding_next_w  & (axi_channel_next_w == 3'd0)))) begin
        channel_status_flat_o[3:0] <= PL330_STATE_EXECUTING; barrier_active_q[0] <= 1'b0;
      end
      if (barrier_active_q[1] & !(barrier_is_write_q[1] ? (write_outstanding_next_w & (axi_channel_next_w == 3'd1))
                                                         : (read_outstanding_next_w  & (axi_channel_next_w == 3'd1)))) begin
        channel_status_flat_o[7:4] <= PL330_STATE_EXECUTING; barrier_active_q[1] <= 1'b0;
      end
      if (barrier_active_q[2] & !(barrier_is_write_q[2] ? (write_outstanding_next_w & (axi_channel_next_w == 3'd2))
                                                         : (read_outstanding_next_w  & (axi_channel_next_w == 3'd2)))) begin
        channel_status_flat_o[11:8] <= PL330_STATE_EXECUTING; barrier_active_q[2] <= 1'b0;
      end
      if (barrier_active_q[3] & !(barrier_is_write_q[3] ? (write_outstanding_next_w & (axi_channel_next_w == 3'd3))
                                                         : (read_outstanding_next_w  & (axi_channel_next_w == 3'd3)))) begin
        channel_status_flat_o[15:12] <= PL330_STATE_EXECUTING; barrier_active_q[3] <= 1'b0;
      end
      if (barrier_active_q[4] & !(barrier_is_write_q[4] ? (write_outstanding_next_w & (axi_channel_next_w == 3'd4))
                                                         : (read_outstanding_next_w  & (axi_channel_next_w == 3'd4)))) begin
        channel_status_flat_o[19:16] <= PL330_STATE_EXECUTING; barrier_active_q[4] <= 1'b0;
      end
      if (barrier_active_q[5] & !(barrier_is_write_q[5] ? (write_outstanding_next_w & (axi_channel_next_w == 3'd5))
                                                         : (read_outstanding_next_w  & (axi_channel_next_w == 3'd5)))) begin
        channel_status_flat_o[23:20] <= PL330_STATE_EXECUTING; barrier_active_q[5] <= 1'b0;
      end
      if (barrier_active_q[6] & !(barrier_is_write_q[6] ? (write_outstanding_next_w & (axi_channel_next_w == 3'd6))
                                                         : (read_outstanding_next_w  & (axi_channel_next_w == 3'd6)))) begin
        channel_status_flat_o[27:24] <= PL330_STATE_EXECUTING; barrier_active_q[6] <= 1'b0;
      end
      if (barrier_active_q[7] & !(barrier_is_write_q[7] ? (write_outstanding_next_w & (axi_channel_next_w == 3'd7))
                                                         : (read_outstanding_next_w  & (axi_channel_next_w == 3'd7)))) begin
        channel_status_flat_o[31:28] <= PL330_STATE_EXECUTING; barrier_active_q[7] <= 1'b0;
      end

      if (channel_start_valid_i) begin
        case (channel_start_channel_i)
          3'd0: begin
            if (channel_status0_w == PL330_STATE_STOPPED) begin
              channel_status_flat_o[3:0] <= PL330_STATE_EXECUTING;
              channel_pc_flat_o[31:0] <= channel_start_pc_i;
              channel_ns_o[0] <= channel_start_ns_i;
            end
          end
          3'd1: begin
            if (channel_status1_w == PL330_STATE_STOPPED) begin
              channel_status_flat_o[7:4] <= PL330_STATE_EXECUTING;
              channel_pc_flat_o[63:32] <= channel_start_pc_i;
              channel_ns_o[1] <= channel_start_ns_i;
            end
          end
          3'd2: begin
            if (channel_status2_w == PL330_STATE_STOPPED) begin
              channel_status_flat_o[11:8] <= PL330_STATE_EXECUTING;
              channel_pc_flat_o[95:64] <= channel_start_pc_i;
              channel_ns_o[2] <= channel_start_ns_i;
            end
          end
          3'd3: begin
            if (channel_status3_w == PL330_STATE_STOPPED) begin
              channel_status_flat_o[15:12] <= PL330_STATE_EXECUTING;
              channel_pc_flat_o[127:96] <= channel_start_pc_i;
              channel_ns_o[3] <= channel_start_ns_i;
            end
          end
          3'd4: begin
            if (channel_status4_w == PL330_STATE_STOPPED) begin
              channel_status_flat_o[19:16] <= PL330_STATE_EXECUTING;
              channel_pc_flat_o[159:128] <= channel_start_pc_i;
              channel_ns_o[4] <= channel_start_ns_i;
            end
          end
          3'd5: begin
            if (channel_status5_w == PL330_STATE_STOPPED) begin
              channel_status_flat_o[23:20] <= PL330_STATE_EXECUTING;
              channel_pc_flat_o[191:160] <= channel_start_pc_i;
              channel_ns_o[5] <= channel_start_ns_i;
            end
          end
          3'd6: begin
            if (channel_status6_w == PL330_STATE_STOPPED) begin
              channel_status_flat_o[27:24] <= PL330_STATE_EXECUTING;
              channel_pc_flat_o[223:192] <= channel_start_pc_i;
              channel_ns_o[6] <= channel_start_ns_i;
            end
          end
          default: begin
            if (channel_status7_w == PL330_STATE_STOPPED) begin
              channel_status_flat_o[31:28] <= PL330_STATE_EXECUTING;
              channel_pc_flat_o[255:224] <= channel_start_pc_i;
              channel_ns_o[7] <= channel_start_ns_i;
            end
          end
        endcase
      end

      if (channel_debug_w) begin
        // OAG_CONTRACT: CONTRACT_PL330_AXI_MASTER_TRANSFER_CONTROL_6073CD
        // DMAMOV mid-transfer (MID_CYCLE_REGISTER_UPDATE, TRM 4.3.13 / 2.x): a
        // DMAMOV to SAR/DAR/CCR updates the architectural register immediately
        // at the channel thread. An AXI transaction already in flight is
        // unaffected because the AXI master captured its address/CCR at issue
        // (axi_addr_q/axi_ccr_q); only subsequent DMALD/DMAST use the new value.
        // The MFIFO byte-lane offsets (mfifo_src_offset_o/mfifo_dst_offset_o)
        // are sourced from the live selected SAR/DAR so a post-DMAMOV load is
        // realigned against the updated address.
        if (dmamov_pulse_i) begin
          case (decoded_debug_channel_i)
            3'd0: begin
              if (dmamov_rd_i == 3'b000) source_addr_flat_o[31:0] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b001) channel_control_flat_o[31:0] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b010) dest_addr_flat_o[31:0] <= dmamov_imm_i;
              channel_pc_flat_o[31:0] <= selected_pc_w + 32'd6;
            end
            3'd1: begin
              if (dmamov_rd_i == 3'b000) source_addr_flat_o[63:32] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b001) channel_control_flat_o[63:32] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b010) dest_addr_flat_o[63:32] <= dmamov_imm_i;
              channel_pc_flat_o[63:32] <= selected_pc_w + 32'd6;
            end
            3'd2: begin
              if (dmamov_rd_i == 3'b000) source_addr_flat_o[95:64] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b001) channel_control_flat_o[95:64] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b010) dest_addr_flat_o[95:64] <= dmamov_imm_i;
              channel_pc_flat_o[95:64] <= selected_pc_w + 32'd6;
            end
            3'd3: begin
              if (dmamov_rd_i == 3'b000) source_addr_flat_o[127:96] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b001) channel_control_flat_o[127:96] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b010) dest_addr_flat_o[127:96] <= dmamov_imm_i;
              channel_pc_flat_o[127:96] <= selected_pc_w + 32'd6;
            end
            3'd4: begin
              if (dmamov_rd_i == 3'b000) source_addr_flat_o[159:128] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b001) channel_control_flat_o[159:128] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b010) dest_addr_flat_o[159:128] <= dmamov_imm_i;
              channel_pc_flat_o[159:128] <= selected_pc_w + 32'd6;
            end
            3'd5: begin
              if (dmamov_rd_i == 3'b000) source_addr_flat_o[191:160] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b001) channel_control_flat_o[191:160] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b010) dest_addr_flat_o[191:160] <= dmamov_imm_i;
              channel_pc_flat_o[191:160] <= selected_pc_w + 32'd6;
            end
            3'd6: begin
              if (dmamov_rd_i == 3'b000) source_addr_flat_o[223:192] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b001) channel_control_flat_o[223:192] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b010) dest_addr_flat_o[223:192] <= dmamov_imm_i;
              channel_pc_flat_o[223:192] <= selected_pc_w + 32'd6;
            end
            default: begin
              if (dmamov_rd_i == 3'b000) source_addr_flat_o[255:224] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b001) channel_control_flat_o[255:224] <= dmamov_imm_i;
              if (dmamov_rd_i == 3'b010) dest_addr_flat_o[255:224] <= dmamov_imm_i;
              channel_pc_flat_o[255:224] <= selected_pc_w + 32'd6;
            end
          endcase
        end

        if (dmalp_pulse_i) begin
          case (decoded_debug_channel_i)
            3'd0: begin
              if (dmalp_lc_sel_i) loop_counter1_flat_o[31:0] <= {24'h000000, dmalp_iterations_i};
              else loop_counter0_flat_o[31:0] <= {24'h000000, dmalp_iterations_i};
              channel_pc_flat_o[31:0] <= selected_pc_w + 32'd2;
            end
            3'd1: begin
              if (dmalp_lc_sel_i) loop_counter1_flat_o[63:32] <= {24'h000000, dmalp_iterations_i};
              else loop_counter0_flat_o[63:32] <= {24'h000000, dmalp_iterations_i};
              channel_pc_flat_o[63:32] <= selected_pc_w + 32'd2;
            end
            3'd2: begin
              if (dmalp_lc_sel_i) loop_counter1_flat_o[95:64] <= {24'h000000, dmalp_iterations_i};
              else loop_counter0_flat_o[95:64] <= {24'h000000, dmalp_iterations_i};
              channel_pc_flat_o[95:64] <= selected_pc_w + 32'd2;
            end
            3'd3: begin
              if (dmalp_lc_sel_i) loop_counter1_flat_o[127:96] <= {24'h000000, dmalp_iterations_i};
              else loop_counter0_flat_o[127:96] <= {24'h000000, dmalp_iterations_i};
              channel_pc_flat_o[127:96] <= selected_pc_w + 32'd2;
            end
            3'd4: begin
              if (dmalp_lc_sel_i) loop_counter1_flat_o[159:128] <= {24'h000000, dmalp_iterations_i};
              else loop_counter0_flat_o[159:128] <= {24'h000000, dmalp_iterations_i};
              channel_pc_flat_o[159:128] <= selected_pc_w + 32'd2;
            end
            3'd5: begin
              if (dmalp_lc_sel_i) loop_counter1_flat_o[191:160] <= {24'h000000, dmalp_iterations_i};
              else loop_counter0_flat_o[191:160] <= {24'h000000, dmalp_iterations_i};
              channel_pc_flat_o[191:160] <= selected_pc_w + 32'd2;
            end
            3'd6: begin
              if (dmalp_lc_sel_i) loop_counter1_flat_o[223:192] <= {24'h000000, dmalp_iterations_i};
              else loop_counter0_flat_o[223:192] <= {24'h000000, dmalp_iterations_i};
              channel_pc_flat_o[223:192] <= selected_pc_w + 32'd2;
            end
            default: begin
              if (dmalp_lc_sel_i) loop_counter1_flat_o[255:224] <= {24'h000000, dmalp_iterations_i};
              else loop_counter0_flat_o[255:224] <= {24'h000000, dmalp_iterations_i};
              channel_pc_flat_o[255:224] <= selected_pc_w + 32'd2;
            end
          endcase
        end

        if (dmaaddh_pulse_i | dmaadnh_pulse_i) begin
          case (decoded_debug_channel_i)
            3'd0: begin
              if (dmaadd_ra_i) dest_addr_flat_o[31:0] <= dest_addr_flat_o[31:0] + dmaadd_value_i;
              else source_addr_flat_o[31:0] <= source_addr_flat_o[31:0] + dmaadd_value_i;
              channel_pc_flat_o[31:0] <= selected_pc_w + 32'd3;
            end
            3'd1: begin
              if (dmaadd_ra_i) dest_addr_flat_o[63:32] <= dest_addr_flat_o[63:32] + dmaadd_value_i;
              else source_addr_flat_o[63:32] <= source_addr_flat_o[63:32] + dmaadd_value_i;
              channel_pc_flat_o[63:32] <= selected_pc_w + 32'd3;
            end
            3'd2: begin
              if (dmaadd_ra_i) dest_addr_flat_o[95:64] <= dest_addr_flat_o[95:64] + dmaadd_value_i;
              else source_addr_flat_o[95:64] <= source_addr_flat_o[95:64] + dmaadd_value_i;
              channel_pc_flat_o[95:64] <= selected_pc_w + 32'd3;
            end
            3'd3: begin
              if (dmaadd_ra_i) dest_addr_flat_o[127:96] <= dest_addr_flat_o[127:96] + dmaadd_value_i;
              else source_addr_flat_o[127:96] <= source_addr_flat_o[127:96] + dmaadd_value_i;
              channel_pc_flat_o[127:96] <= selected_pc_w + 32'd3;
            end
            3'd4: begin
              if (dmaadd_ra_i) dest_addr_flat_o[159:128] <= dest_addr_flat_o[159:128] + dmaadd_value_i;
              else source_addr_flat_o[159:128] <= source_addr_flat_o[159:128] + dmaadd_value_i;
              channel_pc_flat_o[159:128] <= selected_pc_w + 32'd3;
            end
            3'd5: begin
              if (dmaadd_ra_i) dest_addr_flat_o[191:160] <= dest_addr_flat_o[191:160] + dmaadd_value_i;
              else source_addr_flat_o[191:160] <= source_addr_flat_o[191:160] + dmaadd_value_i;
              channel_pc_flat_o[191:160] <= selected_pc_w + 32'd3;
            end
            3'd6: begin
              if (dmaadd_ra_i) dest_addr_flat_o[223:192] <= dest_addr_flat_o[223:192] + dmaadd_value_i;
              else source_addr_flat_o[223:192] <= source_addr_flat_o[223:192] + dmaadd_value_i;
              channel_pc_flat_o[223:192] <= selected_pc_w + 32'd3;
            end
            default: begin
              if (dmaadd_ra_i) dest_addr_flat_o[255:224] <= dest_addr_flat_o[255:224] + dmaadd_value_i;
              else source_addr_flat_o[255:224] <= source_addr_flat_o[255:224] + dmaadd_value_i;
              channel_pc_flat_o[255:224] <= selected_pc_w + 32'd3;
            end
          endcase
        end

        // DMALPEND[S|B] loop end for DMALP-started loops (TRM 4.3.10, nf=1).
        // Read the selected Loop Counter: if zero, exit the loop (PC advances
        // past the 2-byte DMALPEND); if non-zero, decrement the counter and
        // rewind the PC to the first loop instruction (PC -= backwards_jump).
        // The DMALPFE/loop-forever (nf=0) and S/B request_type gating paths
        // depend on peripheral request_last/request_type and are out of scope
        // for this wave (peripheral-request feature, Wave E2).
        if (dmalpend_pulse_i & dmalpend_nf_i) begin
          case (decoded_debug_channel_i)
            3'd0: begin
              if (dmalpend_lc_value_w == 32'h00000000) begin
                channel_pc_flat_o[31:0] <= selected_pc_w + 32'd2;
              end else begin
                if (dmalpend_lc_sel_i) loop_counter1_flat_o[31:0] <= dmalpend_lc_value_w - 32'd1;
                else loop_counter0_flat_o[31:0] <= dmalpend_lc_value_w - 32'd1;
                channel_pc_flat_o[31:0] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
              end
            end
            3'd1: begin
              if (dmalpend_lc_value_w == 32'h00000000) begin
                channel_pc_flat_o[63:32] <= selected_pc_w + 32'd2;
              end else begin
                if (dmalpend_lc_sel_i) loop_counter1_flat_o[63:32] <= dmalpend_lc_value_w - 32'd1;
                else loop_counter0_flat_o[63:32] <= dmalpend_lc_value_w - 32'd1;
                channel_pc_flat_o[63:32] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
              end
            end
            3'd2: begin
              if (dmalpend_lc_value_w == 32'h00000000) begin
                channel_pc_flat_o[95:64] <= selected_pc_w + 32'd2;
              end else begin
                if (dmalpend_lc_sel_i) loop_counter1_flat_o[95:64] <= dmalpend_lc_value_w - 32'd1;
                else loop_counter0_flat_o[95:64] <= dmalpend_lc_value_w - 32'd1;
                channel_pc_flat_o[95:64] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
              end
            end
            3'd3: begin
              if (dmalpend_lc_value_w == 32'h00000000) begin
                channel_pc_flat_o[127:96] <= selected_pc_w + 32'd2;
              end else begin
                if (dmalpend_lc_sel_i) loop_counter1_flat_o[127:96] <= dmalpend_lc_value_w - 32'd1;
                else loop_counter0_flat_o[127:96] <= dmalpend_lc_value_w - 32'd1;
                channel_pc_flat_o[127:96] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
              end
            end
            3'd4: begin
              if (dmalpend_lc_value_w == 32'h00000000) begin
                channel_pc_flat_o[159:128] <= selected_pc_w + 32'd2;
              end else begin
                if (dmalpend_lc_sel_i) loop_counter1_flat_o[159:128] <= dmalpend_lc_value_w - 32'd1;
                else loop_counter0_flat_o[159:128] <= dmalpend_lc_value_w - 32'd1;
                channel_pc_flat_o[159:128] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
              end
            end
            3'd5: begin
              if (dmalpend_lc_value_w == 32'h00000000) begin
                channel_pc_flat_o[191:160] <= selected_pc_w + 32'd2;
              end else begin
                if (dmalpend_lc_sel_i) loop_counter1_flat_o[191:160] <= dmalpend_lc_value_w - 32'd1;
                else loop_counter0_flat_o[191:160] <= dmalpend_lc_value_w - 32'd1;
                channel_pc_flat_o[191:160] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
              end
            end
            3'd6: begin
              if (dmalpend_lc_value_w == 32'h00000000) begin
                channel_pc_flat_o[223:192] <= selected_pc_w + 32'd2;
              end else begin
                if (dmalpend_lc_sel_i) loop_counter1_flat_o[223:192] <= dmalpend_lc_value_w - 32'd1;
                else loop_counter0_flat_o[223:192] <= dmalpend_lc_value_w - 32'd1;
                channel_pc_flat_o[223:192] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
              end
            end
            default: begin
              if (dmalpend_lc_value_w == 32'h00000000) begin
                channel_pc_flat_o[255:224] <= selected_pc_w + 32'd2;
              end else begin
                if (dmalpend_lc_sel_i) loop_counter1_flat_o[255:224] <= dmalpend_lc_value_w - 32'd1;
                else loop_counter0_flat_o[255:224] <= dmalpend_lc_value_w - 32'd1;
                channel_pc_flat_o[255:224] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
              end
            end
          endcase
        end

        // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALPFE_6D04B4
        // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALPEND_S_B_4E0950
        // DMALPEND with nf=0 (DMALPFE, TRM 4.3.10 L4070-L4075, L4128-L4130):
        // the loop is request_last controlled, not counter controlled. The DMAC
        // executes a DMANOP (exits the loop, PC += 2) when request_last is set;
        // otherwise it rewinds the PC by backwards_jump to re-execute the loop.
        // Separate from the E1-owned nf=1 counted-loop block above.
        if (dmalpend_pulse_i & !dmalpend_nf_i) begin
          case (decoded_debug_channel_i)
            3'd0: begin
              if (request_last_q[0]) channel_pc_flat_o[31:0]   <= selected_pc_w + 32'd2;
              else                   channel_pc_flat_o[31:0]   <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
            end
            3'd1: begin
              if (request_last_q[1]) channel_pc_flat_o[63:32]  <= selected_pc_w + 32'd2;
              else                   channel_pc_flat_o[63:32]  <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
            end
            3'd2: begin
              if (request_last_q[2]) channel_pc_flat_o[95:64]  <= selected_pc_w + 32'd2;
              else                   channel_pc_flat_o[95:64]  <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
            end
            3'd3: begin
              if (request_last_q[3]) channel_pc_flat_o[127:96] <= selected_pc_w + 32'd2;
              else                   channel_pc_flat_o[127:96] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
            end
            3'd4: begin
              if (request_last_q[4]) channel_pc_flat_o[159:128] <= selected_pc_w + 32'd2;
              else                   channel_pc_flat_o[159:128] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
            end
            3'd5: begin
              if (request_last_q[5]) channel_pc_flat_o[191:160] <= selected_pc_w + 32'd2;
              else                   channel_pc_flat_o[191:160] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
            end
            3'd6: begin
              if (request_last_q[6]) channel_pc_flat_o[223:192] <= selected_pc_w + 32'd2;
              else                   channel_pc_flat_o[223:192] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
            end
            default: begin
              if (request_last_q[7]) channel_pc_flat_o[255:224] <= selected_pc_w + 32'd2;
              else                   channel_pc_flat_o[255:224] <= selected_pc_w - {24'h000000, dmalpend_backjump_i};
            end
          endcase
        end

        // DMARMB / DMAWMB memory barriers (TRM 4.3.14 / 4.3.21, 2.3.6).
        // The 1-byte barrier instruction advances the PC by 1 and, if the
        // channel still has an outstanding read (DMARMB) or write (DMAWMB)
        // transaction, parks the channel in the At-barrier state until that
        // transaction drains (released by the barrier-release logic above).
        if (dmarmb_pulse_i | dmawmb_pulse_i) begin
          case (decoded_debug_channel_i)
            3'd0: begin
              channel_pc_flat_o[31:0] <= selected_pc_w + 32'd1;
              if (dmawmb_pulse_i ? (write_pending_q & (axi_channel_q == 3'd0))
                                 : (read_pending_q  & (axi_channel_q == 3'd0))) begin
                channel_status_flat_o[3:0] <= PL330_STATE_AT_BARRIER;
                barrier_active_q[0]   <= 1'b1;
                barrier_is_write_q[0] <= dmawmb_pulse_i;
              end
            end
            3'd1: begin
              channel_pc_flat_o[63:32] <= selected_pc_w + 32'd1;
              if (dmawmb_pulse_i ? (write_pending_q & (axi_channel_q == 3'd1))
                                 : (read_pending_q  & (axi_channel_q == 3'd1))) begin
                channel_status_flat_o[7:4] <= PL330_STATE_AT_BARRIER;
                barrier_active_q[1]   <= 1'b1;
                barrier_is_write_q[1] <= dmawmb_pulse_i;
              end
            end
            3'd2: begin
              channel_pc_flat_o[95:64] <= selected_pc_w + 32'd1;
              if (dmawmb_pulse_i ? (write_pending_q & (axi_channel_q == 3'd2))
                                 : (read_pending_q  & (axi_channel_q == 3'd2))) begin
                channel_status_flat_o[11:8] <= PL330_STATE_AT_BARRIER;
                barrier_active_q[2]   <= 1'b1;
                barrier_is_write_q[2] <= dmawmb_pulse_i;
              end
            end
            3'd3: begin
              channel_pc_flat_o[127:96] <= selected_pc_w + 32'd1;
              if (dmawmb_pulse_i ? (write_pending_q & (axi_channel_q == 3'd3))
                                 : (read_pending_q  & (axi_channel_q == 3'd3))) begin
                channel_status_flat_o[15:12] <= PL330_STATE_AT_BARRIER;
                barrier_active_q[3]   <= 1'b1;
                barrier_is_write_q[3] <= dmawmb_pulse_i;
              end
            end
            3'd4: begin
              channel_pc_flat_o[159:128] <= selected_pc_w + 32'd1;
              if (dmawmb_pulse_i ? (write_pending_q & (axi_channel_q == 3'd4))
                                 : (read_pending_q  & (axi_channel_q == 3'd4))) begin
                channel_status_flat_o[19:16] <= PL330_STATE_AT_BARRIER;
                barrier_active_q[4]   <= 1'b1;
                barrier_is_write_q[4] <= dmawmb_pulse_i;
              end
            end
            3'd5: begin
              channel_pc_flat_o[191:160] <= selected_pc_w + 32'd1;
              if (dmawmb_pulse_i ? (write_pending_q & (axi_channel_q == 3'd5))
                                 : (read_pending_q  & (axi_channel_q == 3'd5))) begin
                channel_status_flat_o[23:20] <= PL330_STATE_AT_BARRIER;
                barrier_active_q[5]   <= 1'b1;
                barrier_is_write_q[5] <= dmawmb_pulse_i;
              end
            end
            3'd6: begin
              channel_pc_flat_o[223:192] <= selected_pc_w + 32'd1;
              if (dmawmb_pulse_i ? (write_pending_q & (axi_channel_q == 3'd6))
                                 : (read_pending_q  & (axi_channel_q == 3'd6))) begin
                channel_status_flat_o[27:24] <= PL330_STATE_AT_BARRIER;
                barrier_active_q[6]   <= 1'b1;
                barrier_is_write_q[6] <= dmawmb_pulse_i;
              end
            end
            default: begin
              channel_pc_flat_o[255:224] <= selected_pc_w + 32'd1;
              if (dmawmb_pulse_i ? (write_pending_q & (axi_channel_q == 3'd7))
                                 : (read_pending_q  & (axi_channel_q == 3'd7))) begin
                channel_status_flat_o[31:28] <= PL330_STATE_AT_BARRIER;
                barrier_active_q[7]   <= 1'b1;
                barrier_is_write_q[7] <= dmawmb_pulse_i;
              end
            end
          endcase
        end

        // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAWFP_9D50C8
        // OAG_CONTRACT: CONTRACT_PL330_PERIPHERAL_CHANNEL_MAPPING_C9476F
        // OAG_CONTRACT: CONTRACT_PL330_PERIPHERAL_LENGTH_MANAGEMENT_47AA47
        // OAG_CONTRACT: CONTRACT_PL330_DMAC_LENGTH_MANAGEMENT_E6D879
        // DMAWFP (TRM 4.3.20 / 2.6.4): map the channel to its peripheral via the
        // periph[4:0] operand, then evaluate the request-FIFO head. When the
        // request is satisfiable for the requested mode (single/burst/periph),
        // latch request_type/request_last, advance the PC by 2, and remain
        // Executing (the same-cycle wfp_pop_valid_o pops the head). Otherwise the
        // channel enters WAIT_PERIPH (0x7) with the PC held so a re-issued
        // DMAWFP re-evaluates the head. (The debug-issue execution model has no
        // autonomous instruction re-fetch; WAIT_PERIPH is an observable parked
        // state and the restart occurs on the next DMAWFP issue, consistent with
        // the Wave E1 debug-issue state model.)
        if (dmawfp_pulse_i) begin
          case (decoded_debug_channel_i)
            3'd0: begin
              if (dmawfp_continue_w) begin
                request_type_q[0] <= request_type_flat_i[dmawfp_periph_i];
                request_last_q[0] <= request_last_flat_i[dmawfp_periph_i];
                channel_pc_flat_o[31:0] <= selected_pc_w + 32'd2;
                channel_status_flat_o[3:0] <= PL330_STATE_EXECUTING;
                wait_periph_q[0] <= 1'b0;
              end else begin
                channel_status_flat_o[3:0] <= PL330_STATE_WAIT_PERIPH;
                wait_periph_q[0] <= 1'b1;
              end
            end
            3'd1: begin
              if (dmawfp_continue_w) begin
                request_type_q[1] <= request_type_flat_i[dmawfp_periph_i];
                request_last_q[1] <= request_last_flat_i[dmawfp_periph_i];
                channel_pc_flat_o[63:32] <= selected_pc_w + 32'd2;
                channel_status_flat_o[7:4] <= PL330_STATE_EXECUTING;
                wait_periph_q[1] <= 1'b0;
              end else begin
                channel_status_flat_o[7:4] <= PL330_STATE_WAIT_PERIPH;
                wait_periph_q[1] <= 1'b1;
              end
            end
            3'd2: begin
              if (dmawfp_continue_w) begin
                request_type_q[2] <= request_type_flat_i[dmawfp_periph_i];
                request_last_q[2] <= request_last_flat_i[dmawfp_periph_i];
                channel_pc_flat_o[95:64] <= selected_pc_w + 32'd2;
                channel_status_flat_o[11:8] <= PL330_STATE_EXECUTING;
                wait_periph_q[2] <= 1'b0;
              end else begin
                channel_status_flat_o[11:8] <= PL330_STATE_WAIT_PERIPH;
                wait_periph_q[2] <= 1'b1;
              end
            end
            3'd3: begin
              if (dmawfp_continue_w) begin
                request_type_q[3] <= request_type_flat_i[dmawfp_periph_i];
                request_last_q[3] <= request_last_flat_i[dmawfp_periph_i];
                channel_pc_flat_o[127:96] <= selected_pc_w + 32'd2;
                channel_status_flat_o[15:12] <= PL330_STATE_EXECUTING;
                wait_periph_q[3] <= 1'b0;
              end else begin
                channel_status_flat_o[15:12] <= PL330_STATE_WAIT_PERIPH;
                wait_periph_q[3] <= 1'b1;
              end
            end
            3'd4: begin
              if (dmawfp_continue_w) begin
                request_type_q[4] <= request_type_flat_i[dmawfp_periph_i];
                request_last_q[4] <= request_last_flat_i[dmawfp_periph_i];
                channel_pc_flat_o[159:128] <= selected_pc_w + 32'd2;
                channel_status_flat_o[19:16] <= PL330_STATE_EXECUTING;
                wait_periph_q[4] <= 1'b0;
              end else begin
                channel_status_flat_o[19:16] <= PL330_STATE_WAIT_PERIPH;
                wait_periph_q[4] <= 1'b1;
              end
            end
            3'd5: begin
              if (dmawfp_continue_w) begin
                request_type_q[5] <= request_type_flat_i[dmawfp_periph_i];
                request_last_q[5] <= request_last_flat_i[dmawfp_periph_i];
                channel_pc_flat_o[191:160] <= selected_pc_w + 32'd2;
                channel_status_flat_o[23:20] <= PL330_STATE_EXECUTING;
                wait_periph_q[5] <= 1'b0;
              end else begin
                channel_status_flat_o[23:20] <= PL330_STATE_WAIT_PERIPH;
                wait_periph_q[5] <= 1'b1;
              end
            end
            3'd6: begin
              if (dmawfp_continue_w) begin
                request_type_q[6] <= request_type_flat_i[dmawfp_periph_i];
                request_last_q[6] <= request_last_flat_i[dmawfp_periph_i];
                channel_pc_flat_o[223:192] <= selected_pc_w + 32'd2;
                channel_status_flat_o[27:24] <= PL330_STATE_EXECUTING;
                wait_periph_q[6] <= 1'b0;
              end else begin
                channel_status_flat_o[27:24] <= PL330_STATE_WAIT_PERIPH;
                wait_periph_q[6] <= 1'b1;
              end
            end
            default: begin
              if (dmawfp_continue_w) begin
                request_type_q[7] <= request_type_flat_i[dmawfp_periph_i];
                request_last_q[7] <= request_last_flat_i[dmawfp_periph_i];
                channel_pc_flat_o[255:224] <= selected_pc_w + 32'd2;
                channel_status_flat_o[31:28] <= PL330_STATE_EXECUTING;
                wait_periph_q[7] <= 1'b0;
              end else begin
                channel_status_flat_o[31:28] <= PL330_STATE_WAIT_PERIPH;
                wait_periph_q[7] <= 1'b1;
              end
            end
          endcase
        end

        // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAFLUSHP_CC569F
        // DMAFLUSHP (TRM 4.3.4 / 2.6.5): 2-byte instruction; resets the request
        // FIFO for the mapped peripheral (driven via dmaflushp_o to periph_req)
        // and clears the channel's latched request flags. PC advances by 2.
        if (dmaflushp_pulse_i) begin
          case (decoded_debug_channel_i)
            3'd0: begin channel_pc_flat_o[31:0]    <= selected_pc_w + 32'd2; request_type_q[0] <= 1'b0; request_last_q[0] <= 1'b0; end
            3'd1: begin channel_pc_flat_o[63:32]   <= selected_pc_w + 32'd2; request_type_q[1] <= 1'b0; request_last_q[1] <= 1'b0; end
            3'd2: begin channel_pc_flat_o[95:64]   <= selected_pc_w + 32'd2; request_type_q[2] <= 1'b0; request_last_q[2] <= 1'b0; end
            3'd3: begin channel_pc_flat_o[127:96]  <= selected_pc_w + 32'd2; request_type_q[3] <= 1'b0; request_last_q[3] <= 1'b0; end
            3'd4: begin channel_pc_flat_o[159:128] <= selected_pc_w + 32'd2; request_type_q[4] <= 1'b0; request_last_q[4] <= 1'b0; end
            3'd5: begin channel_pc_flat_o[191:160] <= selected_pc_w + 32'd2; request_type_q[5] <= 1'b0; request_last_q[5] <= 1'b0; end
            3'd6: begin channel_pc_flat_o[223:192] <= selected_pc_w + 32'd2; request_type_q[6] <= 1'b0; request_last_q[6] <= 1'b0; end
            default: begin channel_pc_flat_o[255:224] <= selected_pc_w + 32'd2; request_type_q[7] <= 1'b0; request_last_q[7] <= 1'b0; end
          endcase
        end

        if (load_attempt_w) begin
          load_req_o <= 1'b1;
        end

        if (load_issue_w & !read_pending_q) begin
          read_pending_q   <= 1'b1;
          axi_addr_q       <= selected_sar_w;
          axi_ccr_q        <= selected_ccr_w;
          axi_channel_q    <= decoded_debug_channel_i;
          axi_channel_ns_q <= selected_ns_w;
          axi_store_zero_q <= 1'b0;
          load_req_o       <= 1'b1;
          // DMALDP issue: register the read-completion ack to the peripheral
          // (TRM 2.6.5 L1226-L1235, datype Ack on rvalid&rlast).
          if (dmaldp_pulse_i & dmaldp_match_w) begin
            ldp_ack_pending_q <= 1'b1;
            ldp_ack_channel_q <= decoded_debug_channel_i;
            ldp_ack_periph_q  <= dmaldp_periph_i;
          end
        end

        if (store_issue_w & !write_pending_q) begin
          write_pending_q   <= 1'b1;
          axi_addr_q        <= selected_dar_w;
          axi_ccr_q         <= selected_ccr_w;
          axi_channel_q     <= decoded_debug_channel_i;
          axi_channel_ns_q  <= selected_ns_w;
          axi_store_zero_q  <= store_zero_pulse_i;
          store_req_o       <= (store_req_pulse_i | dmastp_pulse_i) & (mfifo_occupancy_i != 8'h00);
          // DMASTP issue: register the write-completion ack to the peripheral
          // (TRM 2.6.5 L1233-L1235, datype Ack on bvalid).
          if (dmastp_pulse_i & dmastp_match_w) begin
            stp_ack_pending_q <= 1'b1;
            stp_ack_channel_q <= decoded_debug_channel_i;
            stp_ack_periph_q  <= dmastp_periph_i;
          end
        end

        // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALD_S_B_B1A653
        // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAST_S_B_5C652C
        // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_PROGRAMMED_DMA_ENGINE_329A4D
        // Wave E7 autonomous-fetch DMALD/DMAST CPCn advance (TRM 4.3.7 / 4.3.16).
        // Only for a fetch-issued DMALD/DMAST whose AXI command actually issued
        // (fetch_ldst_advance_w). The +1 advance steps the channel to the next
        // program instruction so the fetch engine stops re-presenting the same
        // DMALD (which previously looped and false-faulted FTRn[12] mfifo_err).
        // Debug-issued DMALD/DMAST keep fetch_executed_i LOW, so this block is
        // dormant and the debug path is bit-identical.
        if (fetch_ldst_advance_w) begin
          case (decoded_debug_channel_i)
            3'd0:    channel_pc_flat_o[31:0]    <= selected_pc_w + 32'd1;
            3'd1:    channel_pc_flat_o[63:32]   <= selected_pc_w + 32'd1;
            3'd2:    channel_pc_flat_o[95:64]   <= selected_pc_w + 32'd1;
            3'd3:    channel_pc_flat_o[127:96]  <= selected_pc_w + 32'd1;
            3'd4:    channel_pc_flat_o[159:128] <= selected_pc_w + 32'd1;
            3'd5:    channel_pc_flat_o[191:160] <= selected_pc_w + 32'd1;
            3'd6:    channel_pc_flat_o[223:192] <= selected_pc_w + 32'd1;
            default: channel_pc_flat_o[255:224] <= selected_pc_w + 32'd1;
          endcase
        end

        if (dmawfe_pulse_i) begin
          case (decoded_debug_channel_i)
            3'd0: begin
              wait_event_num_flat_q[4:0] <= event_num_i;
              if ((event_raw_status_i & channel_event_mask_w) != 32'h00000000) begin
                channel_status_flat_o[3:0] <= PL330_STATE_EXECUTING;
                event_wait_clear_o <= channel_event_mask_w;
                wait_event_active_q[0] <= 1'b0;
              end else begin
                channel_status_flat_o[3:0] <= PL330_STATE_WAIT_EVENT;
                wait_event_active_q[0] <= 1'b1;
              end
            end
            3'd1: begin
              wait_event_num_flat_q[9:5] <= event_num_i;
              if ((event_raw_status_i & channel_event_mask_w) != 32'h00000000) begin
                channel_status_flat_o[7:4] <= PL330_STATE_EXECUTING;
                event_wait_clear_o <= channel_event_mask_w;
                wait_event_active_q[1] <= 1'b0;
              end else begin
                channel_status_flat_o[7:4] <= PL330_STATE_WAIT_EVENT;
                wait_event_active_q[1] <= 1'b1;
              end
            end
            3'd2: begin
              wait_event_num_flat_q[14:10] <= event_num_i;
              if ((event_raw_status_i & channel_event_mask_w) != 32'h00000000) begin
                channel_status_flat_o[11:8] <= PL330_STATE_EXECUTING;
                event_wait_clear_o <= channel_event_mask_w;
                wait_event_active_q[2] <= 1'b0;
              end else begin
                channel_status_flat_o[11:8] <= PL330_STATE_WAIT_EVENT;
                wait_event_active_q[2] <= 1'b1;
              end
            end
            3'd3: begin
              wait_event_num_flat_q[19:15] <= event_num_i;
              if ((event_raw_status_i & channel_event_mask_w) != 32'h00000000) begin
                channel_status_flat_o[15:12] <= PL330_STATE_EXECUTING;
                event_wait_clear_o <= channel_event_mask_w;
                wait_event_active_q[3] <= 1'b0;
              end else begin
                channel_status_flat_o[15:12] <= PL330_STATE_WAIT_EVENT;
                wait_event_active_q[3] <= 1'b1;
              end
            end
            3'd4: begin
              wait_event_num_flat_q[24:20] <= event_num_i;
              if ((event_raw_status_i & channel_event_mask_w) != 32'h00000000) begin
                channel_status_flat_o[19:16] <= PL330_STATE_EXECUTING;
                event_wait_clear_o <= channel_event_mask_w;
                wait_event_active_q[4] <= 1'b0;
              end else begin
                channel_status_flat_o[19:16] <= PL330_STATE_WAIT_EVENT;
                wait_event_active_q[4] <= 1'b1;
              end
            end
            3'd5: begin
              wait_event_num_flat_q[29:25] <= event_num_i;
              if ((event_raw_status_i & channel_event_mask_w) != 32'h00000000) begin
                channel_status_flat_o[23:20] <= PL330_STATE_EXECUTING;
                event_wait_clear_o <= channel_event_mask_w;
                wait_event_active_q[5] <= 1'b0;
              end else begin
                channel_status_flat_o[23:20] <= PL330_STATE_WAIT_EVENT;
                wait_event_active_q[5] <= 1'b1;
              end
            end
            3'd6: begin
              wait_event_num_flat_q[34:30] <= event_num_i;
              if ((event_raw_status_i & channel_event_mask_w) != 32'h00000000) begin
                channel_status_flat_o[27:24] <= PL330_STATE_EXECUTING;
                event_wait_clear_o <= channel_event_mask_w;
                wait_event_active_q[6] <= 1'b0;
              end else begin
                channel_status_flat_o[27:24] <= PL330_STATE_WAIT_EVENT;
                wait_event_active_q[6] <= 1'b1;
              end
            end
            default: begin
              wait_event_num_flat_q[39:35] <= event_num_i;
              if ((event_raw_status_i & channel_event_mask_w) != 32'h00000000) begin
                channel_status_flat_o[31:28] <= PL330_STATE_EXECUTING;
                event_wait_clear_o <= channel_event_mask_w;
                wait_event_active_q[7] <= 1'b0;
              end else begin
                channel_status_flat_o[31:28] <= PL330_STATE_WAIT_EVENT;
                wait_event_active_q[7] <= 1'b1;
              end
            end
          endcase
        end

        if (dmaend_pulse_i) begin
          case (decoded_debug_channel_i)
            3'd0: channel_status_flat_o[3:0] <= PL330_STATE_STOPPED;
            3'd1: channel_status_flat_o[7:4] <= PL330_STATE_STOPPED;
            3'd2: channel_status_flat_o[11:8] <= PL330_STATE_STOPPED;
            3'd3: channel_status_flat_o[15:12] <= PL330_STATE_STOPPED;
            3'd4: channel_status_flat_o[19:16] <= PL330_STATE_STOPPED;
            3'd5: channel_status_flat_o[23:20] <= PL330_STATE_STOPPED;
            3'd6: channel_status_flat_o[27:24] <= PL330_STATE_STOPPED;
            default: channel_status_flat_o[31:28] <= PL330_STATE_STOPPED;
          endcase
        end

        if (dmakill_pulse_i) begin
          case (decoded_debug_channel_i)
            3'd0: begin channel_status_flat_o[3:0] <= PL330_STATE_KILLING; kill_pending_q[0] <= 1'b1; end
            3'd1: begin channel_status_flat_o[7:4] <= PL330_STATE_KILLING; kill_pending_q[1] <= 1'b1; end
            3'd2: begin channel_status_flat_o[11:8] <= PL330_STATE_KILLING; kill_pending_q[2] <= 1'b1; end
            3'd3: begin channel_status_flat_o[15:12] <= PL330_STATE_KILLING; kill_pending_q[3] <= 1'b1; end
            3'd4: begin channel_status_flat_o[19:16] <= PL330_STATE_KILLING; kill_pending_q[4] <= 1'b1; end
            3'd5: begin channel_status_flat_o[23:20] <= PL330_STATE_KILLING; kill_pending_q[5] <= 1'b1; end
            3'd6: begin channel_status_flat_o[27:24] <= PL330_STATE_KILLING; kill_pending_q[6] <= 1'b1; end
            default: begin channel_status_flat_o[31:28] <= PL330_STATE_KILLING; kill_pending_q[7] <= 1'b1; end
          endcase
        end
      end

      if (channel_fault_i) begin
        case (channel_fault_channel_i)
          3'd0: channel_status_flat_o[3:0] <= PL330_STATE_FAULTING;
          3'd1: channel_status_flat_o[7:4] <= PL330_STATE_FAULTING;
          3'd2: channel_status_flat_o[11:8] <= PL330_STATE_FAULTING;
          3'd3: channel_status_flat_o[15:12] <= PL330_STATE_FAULTING;
          3'd4: channel_status_flat_o[19:16] <= PL330_STATE_FAULTING;
          3'd5: channel_status_flat_o[23:20] <= PL330_STATE_FAULTING;
          3'd6: channel_status_flat_o[27:24] <= PL330_STATE_FAULTING;
          default: channel_status_flat_o[31:28] <= PL330_STATE_FAULTING;
        endcase
      end

      // OAG_CONTRACT: CONTRACT_PL330_ABORT_HANDLING_8B8D7F
      // OAG_CONTRACT: CONTRACT_PL330_CHANNEL_SECURITY_USAGE_A69731
      // OAG_CONTRACT: CONTRACT_PL330_AXI_TRANSFER_SIZE_LIMITS_DEE51C
      // OAG_CONTRACT: CONTRACT_PL330_FIXED_UNALIGNED_RESTRICTIONS_41ED98
      // OAG_CONTRACT: CONTRACT_PL330_ENDIAN_SWAP_RESTRICTIONS_36843B
      // OAG_BEHAVIOR_REF: behavior_model.requirements.abort_handling_8b8d7f
      // OAG_CYCLE_REF: cycle_rules.pl330_channel_thread.manager_channel_states_1e515f
      //
      // Wave E4b precise-abort fault-entry + CPCn latch (TRM 2.8.2/2.8.4 Fig
      // 2-12, TRM 3.3.11 CSRn). channel_fault_entry_i is the registered
      // per-channel abort pulse produced by pl330_fault_abort once an E4 fault
      // source (security/operand/burst-size/fixed-unaligned/endian/resource) is
      // captured into FTRn/FSRC. On that pulse the channel moves to FAULTING so
      // the CSRn[3:0] observable matches the FTRn/FSRC observable.
      //
      // CPCn latch: TRM 2.8.2 - "When the DMAC signals a precise abort, the
      // instruction that triggers the abort is not executed. Instead, the DMAC
      // executes a DMANOP." The offending instruction is NOPed (no execute side
      // effect, no PC advance), so channel_pc_flat_o is NOT advanced this cycle
      // and therefore already holds the faulting-instruction PC = CPCn. This
      // block deliberately leaves channel_pc_flat_o untouched to latch CPCn at
      // the faulting instruction. This is additive to the FSM next-state: it
      // only fires on the fault pulse and never alters a non-fault transition.
      if (channel_fault_entry_i[0]) channel_status_flat_o[3:0]   <= PL330_STATE_FAULTING;
      if (channel_fault_entry_i[1]) channel_status_flat_o[7:4]   <= PL330_STATE_FAULTING;
      if (channel_fault_entry_i[2]) channel_status_flat_o[11:8]  <= PL330_STATE_FAULTING;
      if (channel_fault_entry_i[3]) channel_status_flat_o[15:12] <= PL330_STATE_FAULTING;
      if (channel_fault_entry_i[4]) channel_status_flat_o[19:16] <= PL330_STATE_FAULTING;
      if (channel_fault_entry_i[5]) channel_status_flat_o[23:20] <= PL330_STATE_FAULTING;
      if (channel_fault_entry_i[6]) channel_status_flat_o[27:24] <= PL330_STATE_FAULTING;
      if (channel_fault_entry_i[7]) channel_status_flat_o[31:28] <= PL330_STATE_FAULTING;
    end
  end

endmodule
