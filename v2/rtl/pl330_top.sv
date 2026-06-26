module pl330_top #(
  parameter DATA_WIDTH = 32,
  parameter AXI_ID_WIDTH = 4,
  parameter ICACHE_LINES = 4,
  parameter ICACHE_LINE_BYTES = 16,
  parameter READ_QUEUE_DEPTH = 2,
  parameter WRITE_QUEUE_DEPTH = 2,
  parameter READ_ISSUING_CAP = 1,
  parameter WRITE_ISSUING_CAP = 1,
  parameter DATA_BUFFER_DEPTH = 4
) (
  input  logic                    aclk,
  input  logic                    aresetn,
  input  logic                    pclken,
  // Wave E6 (additive): autonomous instruction-fetch enable. This input gates
  // the entire pl330_instr_fetch engine. It defaults LOW; every existing
  // debug-issue harness leaves it undriven (so the simulator ties it to 0),
  // which holds the fetch engine fully dormant: it presents NO autonomous issue
  // and asserts NO AR. With the engine dormant, the instr_frontend MUX selects
  // the debug bundle, the AXI master fetch client never grants, and the prior
  // closures are bit-identical. Only the new autonomous-fetch tests drive it
  // HIGH. Placed last in the autonomous-control group so it is purely additive
  // to the existing port semantics.
  input  logic                    ifetch_en_i,
  input  logic                    boot_from_pc,
  input  logic [31:0]             boot_addr,
  input  logic                    boot_manager_ns,
  input  logic [31:0]             boot_irq_ns,
  input  logic [31:0]             boot_periph_ns,
  input  logic [2:0]              channel,
  input  logic                    corresponding,
  input  logic                    r0p0,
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
  input  logic [31:0]             paddr,
  input  logic                    penable,
  output logic [31:0]             prdata,
  output logic                    pready,
  input  logic                    psel,
  input  logic [31:0]             pwdata,
  input  logic                    pwrite,
  input  logic [31:0]             spaddr,
  input  logic                    spenable,
  output logic [31:0]             sprdata,
  output logic                    spready,
  input  logic                    spsel,
  input  logic [31:0]             spwdata,
  input  logic                    spwrite,
  input  logic [31:0]             drvalid,
  input  logic [63:0]             drtype,
  input  logic [31:0]             daready,
  output logic [31:0]             drready,
  output logic [31:0]             davalid,
  output logic [63:0]             datype,
  output logic [31:0]             drlast,
  output logic [31:0]             irq,
  output logic                    irq_abort
);

  // OAG_REQUIREMENT: REQ_PL330_PRODUCT_DDI0424D_R1P2
  // OAG_OBLIGATION: OBL_PL330_PRODUCT_DDI0424D_R1P2_A4D5C9
  // OAG_CONTRACT: CONTRACT_PL330_PRODUCT_DDI0424D_R1P2_A4D5C9
  // OAG_BEHAVIOR_REF: behavior_model.requirements.product_ddi0424d_r1p2_a4d5c9
  // OAG_CYCLE_REF: cycle_rules.pl330_top.product_ddi0424d_r1p2_a4d5c9
  // OAG_REQUIREMENT: REQ_PL330_CONFIGURABLE_RTL_OPTIONS
  // OAG_OBLIGATION: OBL_PL330_CONFIGURABLE_RTL_OPTIONS_8A8EAA
  // OAG_CONTRACT: CONTRACT_PL330_CONFIGURABLE_RTL_OPTIONS_8A8EAA
  // OAG_BEHAVIOR_REF: behavior_model.requirements.configurable_rtl_options_8a8eaa
  // OAG_CYCLE_REF: cycle_rules.pl330_top.configurable_rtl_options_8a8eaa
  // OAG_REQUIREMENT: REQ_PL330_TEST_FEATURES
  // OAG_OBLIGATION: OBL_PL330_TEST_FEATURES_5AC5E3
  // OAG_CONTRACT: CONTRACT_PL330_TEST_FEATURES_5AC5E3
  // OAG_BEHAVIOR_REF: behavior_model.requirements.test_features_5ac5e3
  // OAG_CYCLE_REF: cycle_rules.pl330_top.test_features_5ac5e3
  wire        init_done_w;
  wire        boot_from_pc_q_w;
  wire [31:0] boot_addr_q_w;
  wire        manager_ns_q_w;
  wire [31:0] irq_ns_q_w;
  wire [31:0] periph_ns_q_w;
  wire [2:0]  channel_q_w;
  wire        corresponding_q_w;
  wire        r0p0_q_w;
  wire [3:0]  boot_manager_state_w;
  wire [31:0] boot_manager_pc_w;
  wire        nonsecure_manager_visible_w;
  wire [31:0] nonsecure_irq_visible_w;
  wire [31:0] nonsecure_periph_visible_w;
  wire        secure_access_w;
  wire        nonsecure_access_w;
  wire [3:0]  manager_state_w;
  wire [31:0] manager_pc_w;
  wire [4:0]  manager_wakeup_event_w;
  wire [31:0] channel_status_flat_w;
  wire [255:0] channel_pc_flat_w;
  wire [255:0] source_addr_flat_w;
  wire [255:0] dest_addr_flat_w;
  wire [255:0] channel_control_flat_w;
  wire [255:0] loop_counter0_flat_w;
  wire [255:0] loop_counter1_flat_w;
  wire [7:0]  channel_ns_w;
  wire [31:0] int_enable_w;
  wire [31:0] int_clear_pulse_w;
  wire [31:0] event_raw_status_w;
  wire [31:0] irq_status_w;
  wire [31:0] event_pending_w;
  wire [31:0] debug_inst0_w;
  wire [31:0] debug_inst1_w;
  wire        debug_cmd_valid_w;
  wire        debug_cmd_secure_w;
  wire [1:0]  debug_cmd_w;
  wire        watchdog_irq_only_w;
  wire        debug_busy_w;
  wire        debug_accept_pulse_w;
  // Wave E7 (additive): registered fetch-issued qualifier from instr_frontend to
  // channel_thread (autonomous DMALD/DMAST PC advance; debug path bit-identical).
  wire        fetch_executed_w;
  wire [31:0] last_debug_inst0_w;
  wire [31:0] last_debug_inst1_w;
  wire        decoded_valid_w;
  wire        decoded_manager_thread_w;
  wire [2:0]  decoded_debug_channel_w;
  wire        dmago_pulse_w;
  wire [2:0]  dmago_channel_w;
  wire        dmago_ns_w;
  wire [31:0] dmago_pc_w;
  wire        dmaend_pulse_w;
  wire        dmakill_pulse_w;
  wire        dmasev_pulse_w;
  wire        dmawfe_pulse_w;
  wire [4:0]  decoded_event_num_w;
  wire        dmamov_pulse_w;
  wire [2:0]  dmamov_rd_w;
  wire [31:0] dmamov_imm_w;
  wire        dmalp_pulse_w;
  wire        dmalp_lc_sel_w;
  wire [7:0]  dmalp_iterations_w;
  wire        dmaaddh_pulse_w;
  wire        dmaadnh_pulse_w;
  wire        dmaadd_ra_w;
  wire [31:0] dmaadd_value_w;
  // Wave E1 integration: DMALPEND loop-back + DMARMB/DMAWMB barrier pulses
  // from instr_frontend decode stage to channel_thread execution stage.
  wire        dmalpend_pulse_w;
  wire        dmalpend_lc_sel_w;
  wire        dmalpend_nf_w;
  wire        dmalpend_bs_w;
  wire        dmalpend_x_w;
  wire [7:0]  dmalpend_backjump_w;
  wire        dmarmb_pulse_w;
  wire        dmawmb_pulse_w;
  // Wave E2 peripheral-instruction decode pulses + operands.
  wire        dmawfp_pulse_w;
  wire        dmawfp_bs_w;
  wire        dmawfp_p_w;
  wire [4:0]  dmawfp_periph_w;
  wire        dmaldp_pulse_w;
  wire        dmaldp_bs_w;
  wire [4:0]  dmaldp_periph_w;
  wire        dmastp_pulse_w;
  wire        dmastp_bs_w;
  wire [4:0]  dmastp_periph_w;
  wire        dmaflushp_pulse_w;
  wire [4:0]  dmaflushp_periph_w;
  wire        dmald_bs_w;
  wire        dmald_x_w;
  wire        dmast_bs_w;
  wire        dmast_x_w;
  // Wave E2 periph_req <-> channel_thread flag/control nets.
  wire [31:0] request_type_flat_w;
  wire [31:0] request_last_flat_w;
  wire [31:0] request_present_flat_w;
  wire        wfp_pop_valid_w;
  wire [4:0]  wfp_peripheral_w;
  wire [1:0]  wfp_mode_w;
  wire        dmaldp_ack_w;
  wire        dmastp_ack_w;
  wire        dmaflushp_w;
  wire [4:0]  ack_peripheral_w;
  wire [1:0]  ack_type_w;
  // Wave E2 axi_master channel-tagged completion strobes.
  wire        read_resp_done_w;
  wire [2:0]  read_resp_channel_w;
  wire        write_resp_done_w;
  wire [2:0]  write_resp_channel_w;
  wire        decoded_load_pulse_w;
  wire        decoded_store_pulse_w;
  wire        decoded_store_zero_pulse_w;
  wire [31:0] instr_event_set_w;
  wire        unsupported_instr_fault_w;
  wire        unsupported_instr_manager_w;
  wire [2:0]  unsupported_instr_channel_w;
  wire [31:0] manager_event_wait_clear_w;
  wire [31:0] channel_event_wait_clear_w;
  wire        channel_start_valid_w;
  wire [2:0]  channel_start_channel_w;
  wire        channel_start_ns_w;
  wire [31:0] channel_start_pc_w;
  wire        axi_resp_error_w;
  wire        axi_read_req_w;
  wire        axi_write_req_w;
  wire        axi_read_accept_w;
  wire        axi_write_accept_w;
  wire [31:0] axi_cmd_addr_w;
  wire [31:0] axi_cmd_ccr_w;
  wire [2:0]  axi_cmd_channel_w;
  wire        axi_cmd_channel_ns_w;
  wire        axi_store_zero_w;
  wire [3:0]  outstanding_reads_w;
  wire [3:0]  outstanding_writes_w;
  wire [31:0] fault_status_manager_w;
  wire [31:0] fault_status_channel_w;
  wire [31:0] fault_type_manager_w;
  wire [255:0] fault_type_channel_flat_w;
  wire        abort_irq_w;
  wire [31:0] periph_request_seen_w;
  wire [7:0]  mfifo_occupancy_w;
  wire        mfifo_load_req_w;
  wire        mfifo_store_req_w;
  wire [DATA_WIDTH-1:0] mfifo_store_data_w;
  wire        load_lock_w;
  wire        mfifo_ready_w;
  wire        manager_grant_w;
  wire        manager_req_w;
  wire [7:0]  channel_req_w;
  wire [7:0]  channel_grant_w;
  wire [2:0]  channel_grant_index_w;
  // Wave E6 autonomous instruction-fetch / i-cache engine nets (additive).
  wire        manager_executing_w;
  wire [7:0]  channel_executing_w;
  // Wave E6b: dedicated autonomous-fetch grant generator (separate from the
  // shared data/debug arbiter so the proven data/debug path is never perturbed).
  // The fetch-request inputs are gated by ifetch_en_i, so when autonomous fetch
  // is disabled every fetch_*_req_w is 0, the fetch arbiter grants nothing, and
  // pl330_instr_fetch stays fully dormant (bit-identical to the prior closures).
  wire        fetch_manager_req_w;
  wire [7:0]  fetch_channel_req_w;
  wire        fetch_manager_grant_w;
  wire [7:0]  fetch_channel_grant_w;
  // Observability anchor for the autonomous-fetch arbitration order (which
  // EXECUTING channel won the fetch port this cycle). pl330_instr_fetch derives
  // its own index from the one-hot grant, so this net is intentionally only an
  // observation hook (verilator UNUSEDSIGNAL is expected, like the prior E6 hooks).
  wire [2:0]  fetch_channel_grant_index_w;
  // An EXECUTING thread with autonomous fetch enabled requests the fetch port
  // directly, independent of any debug-accept pulse or pending AXI data transfer.
  assign fetch_manager_req_w  = ifetch_en_i & manager_executing_w;
  assign fetch_channel_req_w  = {8{ifetch_en_i}} & channel_executing_w;
  wire        fetch_issue_valid_w;
  wire [31:0] fetch_inst0_w;
  wire [31:0] fetch_inst1_w;
  wire        fetch_thread_is_manager_w;
  wire [2:0]  fetch_channel_w;
  wire [2:0]  fetch_instr_len_w;
  wire [2:0]  manager_fetch_instr_len_w;
  assign manager_fetch_instr_len_w = fetch_instr_len_w;
  wire        fetch_issue_accept_w;
  wire        fetch_decoded_valid_w;
  wire        fetch_read_valid_w;
  wire [31:0] fetch_addr_w;
  wire [AXI_ID_WIDTH-1:0] fetch_arid_w;
  wire [3:0]  fetch_arcache_w;
  wire [2:0]  fetch_arprot_w;
  wire [3:0]  fetch_arlen_w;
  wire [2:0]  fetch_arsize_w;
  wire [1:0]  fetch_arburst_w;
  wire [1:0]  fetch_arlock_w;
  wire        fetch_read_accept_w;
  wire [DATA_WIDTH-1:0] fetch_rdata_w;
  wire        fetch_rvalid_w;
  wire        fetch_rlast_w;
  wire        fetch_rresp_err_w;
  wire        fetch_instr_err_w;
  wire        fetch_instr_err_manager_w;
  wire [2:0]  fetch_instr_err_channel_w;
  wire        fetch_cache_miss_w;
  wire        fetch_updating_pc_w;
  // CR1 i-cache geometry fields (TRM L3376-L3390): num_i-cache_lines-1 in
  // CR1[7:4], i-cache_len code in CR1[2:0]. Driven from the same parameters the
  // apb_regblock reports, used by the fetch engine as the oracle geometry anchor.
  wire [3:0]  icache_lines_cr1_w;
  wire [2:0]  icache_len_cr1_w;
  assign icache_lines_cr1_w = (ICACHE_LINES - 1);
  assign icache_len_cr1_w   = (ICACHE_LINE_BYTES == 4)   ? 3'b010 :
                              (ICACHE_LINE_BYTES == 8)   ? 3'b011 :
                              (ICACHE_LINE_BYTES == 16)  ? 3'b100 :
                              (ICACHE_LINE_BYTES == 32)  ? 3'b101 :
                              (ICACHE_LINE_BYTES == 64)  ? 3'b110 :
                              (ICACHE_LINE_BYTES == 128) ? 3'b111 : 3'b100;
  // Wave E3 read->MFIFO->write data loop + load-lock + realignment nets.
  wire [DATA_WIDTH-1:0] axi_read_data_w;
  wire        axi_read_data_valid_w;
  wire [2:0]  axi_read_data_channel_w;
  wire        axi_store_data_req_w;
  wire        mfifo_store_data_valid_w;
  wire [2:0]  mfifo_load_lock_owner_w;
  wire        mfifo_load_lock_busy_w;
  wire        mfifo_resource_overcommit_w;
  wire [2:0]  mfifo_head_dst_size_w;
  wire        mfifo_head_daf_w;
  wire [2:0]  mfifo_load_src_size_w;
  wire [2:0]  ct_load_instr_channel_w;
  wire        ct_ld_claim_w;
  wire        ct_lock_release_w;
  wire [2:0]  ct_mfifo_src_offset_w;
  wire [2:0]  ct_mfifo_dst_offset_w;
  wire [2:0]  ct_mfifo_ss_size_w;
  wire [2:0]  ct_mfifo_ds_size_w;
  wire        ct_mfifo_daf_w;
  wire [2:0]  ct_mfifo_store_channel_w;
  wire [31:0] event_wait_clear_w;
  wire        load_blocked_decode_w;
  wire        watchdog_starve_active_w;
  wire        watchdog_fault_w;
  wire [2:0]  fault_channel_w;
  wire        manager_fault_w;
  wire        channel_fault_w;

  // Wave E4 security/fault/abort nets.
  wire        sec_manager_dmago_violation_w;
  wire        sec_manager_event_violation_w;
  wire        sec_channel_event_violation_w;
  wire        sec_channel_periph_violation_w;
  wire [4:0]  channel_periph_id_w;
  wire        channel_event_pulse_w;
  wire        channel_periph_pulse_w;
  wire        prot_secure_violation_w;
  wire        mgr_sec_fault_valid_w;
  wire        mgr_dmago_err_w;
  wire        mgr_evnt_err_w;
  wire        ch_sec_fault_valid_w;
  wire [2:0]  ch_sec_fault_channel_w;
  wire [31:0] ch_sec_fault_ftr_w;
  wire        endian_restriction_violation_w;
  // Wave E4b observable-fault nets.
  wire        burst_size_violation_w;          // TRM 2.10.4 AXI transfer-size limit
  wire        fixed_unaligned_violation_w;      // TRM 2.11.1 fixed-unaligned burst
  wire        resource_share_violation_w;       // TRM 2.11.4 resource-sharing (mfifo_err)
  wire [2:0]  resource_share_channel_w;
  wire [7:0]  mfifo_resource_err_flat_w;        // one-hot mfifo_err by blocked channel
  wire [7:0]  channel_fault_entry_w;            // fault_abort -> channel FSM (FAULTING/CPCn)
  // Per-channel security-fault expansion (one-hot by reported channel).
  wire [7:0]  ch_evnt_err_flat_w;
  wire [7:0]  ch_periph_err_flat_w;
  wire [7:0]  ch_rdwr_err_flat_w;
  wire [7:0]  ch_operand_err_flat_w;
  // Manager faulting / channel faulting state (TRM 2.8.4 Fig 2-12).
  wire        mgr_faulting_completing_w;
  wire        mgr_faulting_w;
  wire [7:0]  ch_faulting_completing_w;
  wire [7:0]  ch_faulting_w;
  wire        mgr_precise_abort_w;
  wire [7:0]  ch_precise_abort_w;
  // AXI drain-complete handshake for the abort sequence (TRM 2.8.4). In this
  // single-issue build the AXI master reports aggregate outstanding counts; a
  // thread's outstanding AXI is drained when both counts are zero. The aggregate
  // pulse is applied to every thread (single in-flight transaction at a time).
  wire        axi_drain_complete_w;
  assign axi_drain_complete_w = (outstanding_reads_w == 4'h0) &
                                (outstanding_writes_w == 4'h0);

  localparam [3:0] WATCHDOG_FAULT_COUNT = 4'hF;
  localparam [7:0] WATCHDOG_MFIFO_DEPTH = DATA_BUFFER_DEPTH[7:0];

  logic        watchdog_starve_seen_q;
  logic [3:0]  watchdog_counter_q;
  logic        watchdog_fault_q;
  logic [2:0]  watchdog_channel_q;

  assign event_wait_clear_w = manager_event_wait_clear_w | channel_event_wait_clear_w;
  assign load_blocked_decode_w = debug_accept_pulse_w & decoded_valid_w & !decoded_manager_thread_w & decoded_load_pulse_w & !mfifo_ready_w;
  // Wave E4d (TRM 2.8.3): the DMAC lockup condition is detected when ALL of:
  //  * Load queue empty   -> no read data is currently landing into the MFIFO,
  //    i.e. no read response is completing/draining (read_resp_done_w idle). The
  //    TRM "Load queue" is the DMAC's internal MFIFO load-data queue, NOT the AXI
  //    outstanding-read counter. A stuck/non-completing AXI read (a read accepted
  //    on the bus whose data can never land because the MFIFO is full) is a
  //    CONTRIBUTOR to the lockup, not a reason to suppress detection; gating on
  //    outstanding_reads==0 wrongly held the lockup off forever whenever a read
  //    was stranded by the full MFIFO, so the watchdog never armed.
  //  * Store queue empty   -> no store is draining the MFIFO (outstanding_writes
  //    == 0 and no store beat being sourced this cycle).
  //  * All running channels prevented from DMALD -> the MFIFO has no free space
  //    (full), so a running channel cannot allocate a DMALD beat.
  // This is a SUSTAINED state, not a single-cycle event: it does NOT require a
  // fresh load_req pulse each cycle. The FSM previously disarmed itself whenever
  // the momentary trigger pulse dropped (see the clear path below), so the timer
  // never reached timeout under a genuine sustained lockup. The lockup-resolved
  // condition is the MFIFO regaining free space (a store drained it) or a read
  // response landing data into the MFIFO again.
  wire watchdog_lockup_cond_w;
  assign watchdog_lockup_cond_w = !read_resp_done_w &
                                  (outstanding_writes_w == 4'h0) &
                                  !mfifo_store_data_valid_w &
                                  (mfifo_occupancy_w >= WATCHDOG_MFIFO_DEPTH);
  assign watchdog_starve_active_w = watchdog_starve_seen_q & watchdog_lockup_cond_w;
  assign watchdog_fault_w = watchdog_fault_q;
  assign manager_fault_w = unsupported_instr_fault_w & unsupported_instr_manager_w;
  assign channel_fault_w = (unsupported_instr_fault_w & !unsupported_instr_manager_w) |
                           (watchdog_fault_w & !watchdog_irq_only_w);
  assign fault_channel_w = unsupported_instr_fault_w ? unsupported_instr_channel_w : watchdog_channel_q;

  // Wave E4: channel-side peripheral instruction id + pulse for the security
  // classifier (TRM 2.9.4). The peripheral operand depends on which peripheral
  // instruction is decoding this cycle.
  assign channel_periph_pulse_w = dmawfp_pulse_w | dmaldp_pulse_w |
                                  dmastp_pulse_w | dmaflushp_pulse_w;
  assign channel_event_pulse_w  = dmawfe_pulse_w | dmasev_pulse_w;
  assign channel_periph_id_w = dmawfp_pulse_w   ? dmawfp_periph_w   :
                               dmaldp_pulse_w   ? dmaldp_periph_w   :
                               dmastp_pulse_w   ? dmastp_periph_w   :
                               dmaflushp_pulse_w ? dmaflushp_periph_w : 5'b00000;

  // Wave E4: expand the single channel_sec_fault report into per-channel
  // FTRn-cause vectors for fault_abort (one-hot by reported channel).
  genvar gch;
  generate
    for (gch = 0; gch < 8; gch = gch + 1) begin : g_chsecfault
      wire sel_w;
      assign sel_w = ch_sec_fault_valid_w & (ch_sec_fault_channel_w == gch[2:0]);
      assign ch_evnt_err_flat_w[gch]    = sel_w & ch_sec_fault_ftr_w[5];
      assign ch_periph_err_flat_w[gch]  = sel_w & ch_sec_fault_ftr_w[6];
      assign ch_rdwr_err_flat_w[gch]    = sel_w & ch_sec_fault_ftr_w[7];
      assign ch_operand_err_flat_w[gch] = sel_w & ch_sec_fault_ftr_w[1];
      // Wave E4b: expand the resource-sharing violation into a one-hot mfifo_err
      // vector keyed by the blocked requester channel (TRM 2.11.4). This drives
      // FTRn[12] in fault_abort, kept separate from the watchdog lockup_err path.
      assign mfifo_resource_err_flat_w[gch] = resource_share_violation_w &
                                              (resource_share_channel_w == gch[2:0]);
    end
  endgenerate

  // OAG_CONTRACT: CONTRACT_PL330_WATCHDOG_ABORT_011C9B
  // OAG_CONTRACT: CONTRACT_PL330_MFIFO_RESOURCE_SHARING_AE83E1
  // OAG_BEHAVIOR_REF: behavior_model.requirements.watchdog_abort_011c9b
  // OAG_CYCLE_REF: cycle_rules.pl330_top.watchdog_abort_011c9b
  // Wave E4e (TRM 2.8.3 vs 2.11.4): glitch-free watchdog-lockup commit qualifier
  // that does NOT contaminate the resource-sharing observable. The cross-channel
  // single-owner resource-share contention (load-lock held by another channel)
  // is an IMPRECISE mfifo_err (FTRn[12]) that RESOLVES when the owner releases
  // the lock; it is NOT a sustained deadlock and must not, by itself, sustain the
  // watchdog timer to the FTRn[31] lockup_err timeout (regression REG-2: the
  // channel-5 resource-share scenario was timing the watchdog out and latching
  // FTRn[31] on top of the FTRn[12]-only canonical observation, 0x80001000 vs
  // 0x00001000). The genuine watchdog lockup is the sustained, NON-RESOLVING
  // condition watchdog_lockup_cond_w (MFIFO full, no store draining, no read
  // response landing). Arm and sustain the watchdog ONLY while that genuine
  // lockup condition is actually present; a momentary load block or a
  // resolving resource-share contention can no longer drive the timer.
  wire watchdog_arm_trigger_w;
  assign watchdog_arm_trigger_w = (load_blocked_decode_w | load_lock_w) &
                                  watchdog_lockup_cond_w;
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      watchdog_starve_seen_q <= 1'b0;
      watchdog_counter_q     <= 4'h0;
      watchdog_fault_q       <= 1'b0;
      watchdog_channel_q     <= 3'b000;
    end else begin
      watchdog_fault_q <= 1'b0;
      // Arm only when a load-blocking starvation coincides with the genuine
      // sustained lockup condition (MFIFO full + no drain progress). The
      // resource-overcommit pulse is a SUBSET of load_lock_w and its own
      // FTRn[12] observable; it no longer independently arms the lockup timer,
      // so a resolving resource-share contention cannot reach FTRn[31].
      if (watchdog_arm_trigger_w) begin
        watchdog_starve_seen_q <= 1'b1;
        watchdog_channel_q     <= decoded_debug_channel_w;
      end
      if (watchdog_starve_active_w) begin
        if (watchdog_counter_q == WATCHDOG_FAULT_COUNT) begin
          watchdog_fault_q       <= 1'b1;
          watchdog_counter_q     <= 4'h0;
          watchdog_starve_seen_q <= 1'b0;
        end else begin
          watchdog_counter_q <= watchdog_counter_q + 4'h1;
        end
      // Wave E4d/E4e (TRM 2.8.3): DISARM when the genuine lockup has resolved,
      // i.e. the sustained lockup condition is gone (MFIFO regained free space or
      // AXI is in flight again). watchdog_starve_active_w already requires
      // watchdog_lockup_cond_w to advance the timer, so once the lockup clears
      // the counter stops; clearing the arm here drops a stale arm so a brief,
      // resolving block (resource-share contention) never accumulates toward the
      // FTRn[31] timeout.
      end else if (!watchdog_lockup_cond_w) begin
        watchdog_counter_q     <= 4'h0;
        watchdog_starve_seen_q <= 1'b0;
      end
    end
  end

  // OAG_CONTRACT: CONTRACT_PL330_EXTERNAL_INTERFACES_0E941A
  // OAG_CONTRACT: CONTRACT_PL330_AMBA_AXI3_APB3_COMPLIANCE_5A7490
  pl330_reset_boot u_reset_boot (
    .aclk(aclk),
    .aresetn(aresetn),
    .boot_from_pc(boot_from_pc),
    .boot_addr(boot_addr),
    .boot_manager_ns(boot_manager_ns),
    .boot_irq_ns(boot_irq_ns),
    .boot_periph_ns(boot_periph_ns),
    .channel(channel),
    .corresponding(corresponding),
    .r0p0(r0p0),
    .init_done(init_done_w),
    .boot_from_pc_q(boot_from_pc_q_w),
    .boot_addr_q(boot_addr_q_w),
    .manager_ns_q(manager_ns_q_w),
    .irq_ns_q(irq_ns_q_w),
    .periph_ns_q(periph_ns_q_w),
    .channel_q(channel_q_w),
    .corresponding_q(corresponding_q_w),
    .r0p0_q(r0p0_q_w),
    .boot_manager_state_q(boot_manager_state_w),
    .boot_manager_pc_q(boot_manager_pc_w)
  );

  pl330_security u_security (
    .manager_ns_q(manager_ns_q_w),
    .irq_ns_q(irq_ns_q_w),
    .periph_ns_q(periph_ns_q_w),
    .nonsecure_apb_sel_i(psel),
    .secure_apb_sel_i(spsel),
    // Wave E4 TrustZone restriction classifier inputs.
    .dmago_pulse_i(dmago_pulse_w),
    .dmago_ns_i(dmago_ns_w),
    .dmasev_pulse_i(dmasev_pulse_w),
    .dmawfe_pulse_i(dmawfe_pulse_w),
    .event_num_i(decoded_event_num_w),
    .channel_ns_i(channel_ns_w),
    .channel_instr_channel_i(decoded_debug_channel_w),
    .channel_event_pulse_i(channel_event_pulse_w),
    .channel_periph_pulse_i(channel_periph_pulse_w),
    .channel_periph_id_i(channel_periph_id_w),
    .nonsecure_manager_visible_o(nonsecure_manager_visible_w),
    .nonsecure_irq_visible_o(nonsecure_irq_visible_w),
    .nonsecure_periph_visible_o(nonsecure_periph_visible_w),
    .secure_access_o(secure_access_w),
    .nonsecure_access_o(nonsecure_access_w),
    .manager_dmago_secure_violation_o(sec_manager_dmago_violation_w),
    .manager_event_secure_violation_o(sec_manager_event_violation_w),
    .channel_event_secure_violation_o(sec_channel_event_violation_w),
    .channel_periph_secure_violation_o(sec_channel_periph_violation_w)
  );

  pl330_apb_regblock #(
    .DATA_WIDTH(DATA_WIDTH),
    .ICACHE_LINES(ICACHE_LINES),
    .ICACHE_LINE_BYTES(ICACHE_LINE_BYTES),
    .READ_QUEUE_DEPTH(READ_QUEUE_DEPTH),
    .WRITE_QUEUE_DEPTH(WRITE_QUEUE_DEPTH),
    .READ_ISSUING_CAP(READ_ISSUING_CAP),
    .WRITE_ISSUING_CAP(WRITE_ISSUING_CAP),
    .DATA_BUFFER_DEPTH(DATA_BUFFER_DEPTH)
  ) u_apb_regblock (
    .aclk(aclk),
    .aresetn(aresetn),
    .pclken(pclken),
    .paddr(paddr),
    .penable(penable),
    .prdata(prdata),
    .pready(pready),
    .psel(psel),
    .pwdata(pwdata),
    .pwrite(pwrite),
    .spaddr(spaddr),
    .spenable(spenable),
    .sprdata(sprdata),
    .spready(spready),
    .spsel(spsel),
    .spwdata(spwdata),
    .spwrite(spwrite),
    .manager_ns_q(manager_ns_q_w),
    .boot_from_pc_q(boot_from_pc_q_w),
    .boot_addr_q(boot_addr_q_w),
    .irq_ns_q(irq_ns_q_w),
    .periph_ns_q(periph_ns_q_w),
    .manager_state_i(manager_state_w),
    .manager_wakeup_event_i(manager_wakeup_event_w),
    .manager_pc_i(manager_pc_w),
    .channel_status_flat_i(channel_status_flat_w),
    .channel_pc_flat_i(channel_pc_flat_w),
    .source_addr_flat_i(source_addr_flat_w),
    .dest_addr_flat_i(dest_addr_flat_w),
    .channel_control_flat_i(channel_control_flat_w),
    .loop_counter0_flat_i(loop_counter0_flat_w),
    .loop_counter1_flat_i(loop_counter1_flat_w),
    .event_raw_status_i(event_raw_status_w),
    .irq_status_i(irq_status_w),
    .fault_status_manager_i(fault_status_manager_w),
    .fault_status_channel_i(fault_status_channel_w),
    .fault_type_manager_i(fault_type_manager_w),
    .fault_type_channel_flat_i(fault_type_channel_flat_w),
    .debug_busy_i(debug_busy_w),
    .int_enable_q(int_enable_w),
    .int_clear_pulse_q(int_clear_pulse_w),
    .debug_inst0_q(debug_inst0_w),
    .debug_inst1_q(debug_inst1_w),
    .debug_cmd_valid_q(debug_cmd_valid_w),
    .debug_cmd_secure_q(debug_cmd_secure_w),
    .debug_cmd_q(debug_cmd_w),
    .watchdog_irq_only_q(watchdog_irq_only_w)
  );

  pl330_instr_frontend u_instr_frontend (
    .aclk(aclk),
    .aresetn(aresetn),
    .debug_issue_valid_i(debug_cmd_valid_w),
    .debug_issue_cmd_i(debug_cmd_w),
    .debug_inst0_i(debug_inst0_w),
    .debug_inst1_i(debug_inst1_w),
    // Wave E6 autonomous-fetch MUX-peer input (debug-issue retains priority).
    .fetch_issue_valid_i(fetch_issue_valid_w),
    .fetch_inst0_i(fetch_inst0_w),
    .fetch_inst1_i(fetch_inst1_w),
    .fetch_thread_is_manager_i(fetch_thread_is_manager_w),
    .fetch_channel_i(fetch_channel_w),
    .fetch_issue_accept_o(fetch_issue_accept_w),
    .fetch_decoded_valid_o(fetch_decoded_valid_w),
    .fetch_executed_o(fetch_executed_w),
    .debug_busy_o(debug_busy_w),
    .debug_accept_pulse_o(debug_accept_pulse_w),
    .last_debug_inst0_o(last_debug_inst0_w),
    .last_debug_inst1_o(last_debug_inst1_w),
    .decoded_valid_o(decoded_valid_w),
    .decoded_manager_thread_o(decoded_manager_thread_w),
    .decoded_debug_channel_o(decoded_debug_channel_w),
    .dmago_pulse_o(dmago_pulse_w),
    .dmago_channel_o(dmago_channel_w),
    .dmago_ns_o(dmago_ns_w),
    .dmago_pc_o(dmago_pc_w),
    .dmaend_pulse_o(dmaend_pulse_w),
    .dmakill_pulse_o(dmakill_pulse_w),
    .dmasev_pulse_o(dmasev_pulse_w),
    .dmawfe_pulse_o(dmawfe_pulse_w),
    .event_num_o(decoded_event_num_w),
    .dmamov_pulse_o(dmamov_pulse_w),
    .dmamov_rd_o(dmamov_rd_w),
    .dmamov_imm_o(dmamov_imm_w),
    .dmalp_pulse_o(dmalp_pulse_w),
    .dmalp_lc_sel_o(dmalp_lc_sel_w),
    .dmalp_iterations_o(dmalp_iterations_w),
    .dmaaddh_pulse_o(dmaaddh_pulse_w),
    .dmaadnh_pulse_o(dmaadnh_pulse_w),
    .dmaadd_ra_o(dmaadd_ra_w),
    .dmaadd_value_o(dmaadd_value_w),
    .dmalpend_pulse_o(dmalpend_pulse_w),
    .dmalpend_lc_sel_o(dmalpend_lc_sel_w),
    .dmalpend_nf_o(dmalpend_nf_w),
    .dmalpend_bs_o(dmalpend_bs_w),
    .dmalpend_x_o(dmalpend_x_w),
    .dmalpend_backjump_o(dmalpend_backjump_w),
    .dmarmb_pulse_o(dmarmb_pulse_w),
    .dmawmb_pulse_o(dmawmb_pulse_w),
    .dmawfp_pulse_o(dmawfp_pulse_w),
    .dmawfp_bs_o(dmawfp_bs_w),
    .dmawfp_p_o(dmawfp_p_w),
    .dmawfp_periph_o(dmawfp_periph_w),
    .dmaldp_pulse_o(dmaldp_pulse_w),
    .dmaldp_bs_o(dmaldp_bs_w),
    .dmaldp_periph_o(dmaldp_periph_w),
    .dmastp_pulse_o(dmastp_pulse_w),
    .dmastp_bs_o(dmastp_bs_w),
    .dmastp_periph_o(dmastp_periph_w),
    .dmaflushp_pulse_o(dmaflushp_pulse_w),
    .dmaflushp_periph_o(dmaflushp_periph_w),
    .dmald_bs_o(dmald_bs_w),
    .dmald_x_o(dmald_x_w),
    .dmast_bs_o(dmast_bs_w),
    .dmast_x_o(dmast_x_w),
    .dmanop_pulse_o(),
    .load_req_pulse_o(decoded_load_pulse_w),
    .store_req_pulse_o(decoded_store_pulse_w),
    .store_zero_pulse_o(decoded_store_zero_pulse_w),
    .event_set_o(instr_event_set_w),
    .unsupported_instr_fault_o(unsupported_instr_fault_w),
    .unsupported_instr_manager_o(unsupported_instr_manager_w),
    .unsupported_instr_channel_o(unsupported_instr_channel_w)
  );

  pl330_manager_thread u_manager_thread (
    .aclk(aclk),
    .aresetn(aresetn),
    .boot_init_done_i(init_done_w),
    .boot_manager_state_i(boot_manager_state_w),
    .boot_manager_pc_i(boot_manager_pc_w),
    .debug_accept_pulse_i(debug_accept_pulse_w),
    .decoded_manager_thread_i(decoded_manager_thread_w),
    .dmago_pulse_i(dmago_pulse_w),
    .dmago_channel_i(dmago_channel_w),
    .dmago_ns_i(dmago_ns_w),
    .dmago_pc_i(dmago_pc_w),
    .dmaend_pulse_i(dmaend_pulse_w),
    .dmakill_pulse_i(dmakill_pulse_w),
    .dmawfe_pulse_i(dmawfe_pulse_w),
    .event_num_i(decoded_event_num_w),
    .event_raw_status_i(event_raw_status_w),
    .manager_fault_i(manager_fault_w),
    .manager_dmago_secure_violation_i(sec_manager_dmago_violation_w),
    .manager_event_secure_violation_i(sec_manager_event_violation_w),
    .manager_state_o(manager_state_w),
    .manager_pc_o(manager_pc_w),
    // Wave E6 autonomous-fetch hooks (additive).
    .manager_executing_o(manager_executing_w),
    .manager_fetch_accept_i(fetch_issue_accept_w & fetch_thread_is_manager_w),
    .manager_fetch_instr_len_i(manager_fetch_instr_len_w),
    .manager_wakeup_event_o(manager_wakeup_event_w),
    .event_wait_clear_o(manager_event_wait_clear_w),
    .channel_start_valid_o(channel_start_valid_w),
    .channel_start_channel_o(channel_start_channel_w),
    .channel_start_ns_o(channel_start_ns_w),
    .channel_start_pc_o(channel_start_pc_w),
    .manager_req_o(manager_req_w),
    .manager_sec_fault_valid_o(mgr_sec_fault_valid_w),
    .manager_dmago_err_o(mgr_dmago_err_w),
    .manager_evnt_err_o(mgr_evnt_err_w)
  );

  pl330_channel_thread u_channel_thread (
    .aclk(aclk),
    .aresetn(aresetn),
    .debug_accept_pulse_i(debug_accept_pulse_w),
    .fetch_executed_i(fetch_executed_w),
    .decoded_manager_thread_i(decoded_manager_thread_w),
    .decoded_debug_channel_i(decoded_debug_channel_w),
    .channel_start_valid_i(channel_start_valid_w),
    .channel_start_channel_i(channel_start_channel_w),
    .channel_start_ns_i(channel_start_ns_w),
    .channel_start_pc_i(channel_start_pc_w),
    .dmaend_pulse_i(dmaend_pulse_w),
    .dmakill_pulse_i(dmakill_pulse_w),
    .dmawfe_pulse_i(dmawfe_pulse_w),
    .event_num_i(decoded_event_num_w),
    .event_raw_status_i(event_raw_status_w),
    .dmamov_pulse_i(dmamov_pulse_w),
    .dmamov_rd_i(dmamov_rd_w),
    .dmamov_imm_i(dmamov_imm_w),
    .dmalp_pulse_i(dmalp_pulse_w),
    .dmalp_lc_sel_i(dmalp_lc_sel_w),
    .dmalp_iterations_i(dmalp_iterations_w),
    .dmaaddh_pulse_i(dmaaddh_pulse_w),
    .dmaadnh_pulse_i(dmaadnh_pulse_w),
    .dmaadd_ra_i(dmaadd_ra_w),
    .dmaadd_value_i(dmaadd_value_w),
    .dmalpend_pulse_i(dmalpend_pulse_w),
    .dmalpend_lc_sel_i(dmalpend_lc_sel_w),
    .dmalpend_nf_i(dmalpend_nf_w),
    .dmalpend_bs_i(dmalpend_bs_w),
    .dmalpend_x_i(dmalpend_x_w),
    .dmalpend_backjump_i(dmalpend_backjump_w),
    .dmarmb_pulse_i(dmarmb_pulse_w),
    .dmawmb_pulse_i(dmawmb_pulse_w),
    .dmawfp_pulse_i(dmawfp_pulse_w),
    .dmawfp_bs_i(dmawfp_bs_w),
    .dmawfp_p_i(dmawfp_p_w),
    .dmawfp_periph_i(dmawfp_periph_w),
    .dmaldp_pulse_i(dmaldp_pulse_w),
    .dmaldp_bs_i(dmaldp_bs_w),
    .dmaldp_periph_i(dmaldp_periph_w),
    .dmastp_pulse_i(dmastp_pulse_w),
    .dmastp_bs_i(dmastp_bs_w),
    .dmastp_periph_i(dmastp_periph_w),
    .dmaflushp_pulse_i(dmaflushp_pulse_w),
    .dmaflushp_periph_i(dmaflushp_periph_w),
    .dmald_bs_i(dmald_bs_w),
    .dmald_x_i(dmald_x_w),
    .dmast_bs_i(dmast_bs_w),
    .dmast_x_i(dmast_x_w),
    .request_type_flat_i(request_type_flat_w),
    .request_last_flat_i(request_last_flat_w),
    .request_present_flat_i(request_present_flat_w),
    .read_resp_done_i(read_resp_done_w),
    .read_resp_channel_i(read_resp_channel_w),
    .write_resp_done_i(write_resp_done_w),
    .write_resp_channel_i(write_resp_channel_w),
    .load_req_pulse_i(decoded_load_pulse_w),
    .store_req_pulse_i(decoded_store_pulse_w),
    .store_zero_pulse_i(decoded_store_zero_pulse_w),
    .mfifo_ready_i(mfifo_ready_w),
    .mfifo_occupancy_i(mfifo_occupancy_w),
    .channel_grant_i(channel_grant_w),
    .load_lock_owner_i(mfifo_load_lock_owner_w),
    .load_lock_busy_i(mfifo_load_lock_busy_w),
    .axi_read_accept_i(axi_read_accept_w),
    .axi_write_accept_i(axi_write_accept_w),
    .channel_fault_i(channel_fault_w),
    .channel_fault_channel_i(fault_channel_w),
    // Wave E4 (additive) channel security/operand fault classification.
    .sec_channel_event_violation_i(sec_channel_event_violation_w),
    .sec_channel_periph_violation_i(sec_channel_periph_violation_w),
    .prot_secure_violation_i(prot_secure_violation_w),
    .ccr_operand_invalid_i(endian_restriction_violation_w),
    // Wave E4b additive precise-abort operand sources + fault-entry feedback.
    .burst_size_violation_i(burst_size_violation_w),
    .fixed_unaligned_violation_i(fixed_unaligned_violation_w),
    .channel_fault_entry_i(channel_fault_entry_w),
    .channel_status_flat_o(channel_status_flat_w),
    .channel_executing_o(channel_executing_w),
    .channel_pc_flat_o(channel_pc_flat_w),
    .source_addr_flat_o(source_addr_flat_w),
    .dest_addr_flat_o(dest_addr_flat_w),
    .channel_control_flat_o(channel_control_flat_w),
    .loop_counter0_flat_o(loop_counter0_flat_w),
    .loop_counter1_flat_o(loop_counter1_flat_w),
    .channel_ns_o(channel_ns_w),
    .event_wait_clear_o(channel_event_wait_clear_w),
    .load_req_o(mfifo_load_req_w),
    .store_req_o(mfifo_store_req_w),
    .axi_read_req_o(axi_read_req_w),
    .axi_write_req_o(axi_write_req_w),
    .axi_addr_o(axi_cmd_addr_w),
    .axi_ccr_o(axi_cmd_ccr_w),
    .axi_channel_o(axi_cmd_channel_w),
    .axi_channel_ns_o(axi_cmd_channel_ns_w),
    .axi_store_zero_o(axi_store_zero_w),
    .channel_req_o(channel_req_w),
    .wfp_pop_valid_o(wfp_pop_valid_w),
    .wfp_peripheral_o(wfp_peripheral_w),
    .wfp_mode_o(wfp_mode_w),
    .dmaldp_ack_o(dmaldp_ack_w),
    .dmastp_ack_o(dmastp_ack_w),
    .dmaflushp_o(dmaflushp_w),
    .ack_peripheral_o(ack_peripheral_w),
    .ack_type_o(ack_type_w),
    .load_instr_channel_o(ct_load_instr_channel_w),
    .ld_claim_o(ct_ld_claim_w),
    .lock_release_o(ct_lock_release_w),
    .mfifo_src_offset_o(ct_mfifo_src_offset_w),
    .mfifo_dst_offset_o(ct_mfifo_dst_offset_w),
    .mfifo_ss_size_o(ct_mfifo_ss_size_w),
    .mfifo_ds_size_o(ct_mfifo_ds_size_w),
    .mfifo_daf_o(ct_mfifo_daf_w),
    .mfifo_store_channel_o(ct_mfifo_store_channel_w),
    .channel_sec_fault_valid_o(ch_sec_fault_valid_w),
    .channel_sec_fault_channel_o(ch_sec_fault_channel_w),
    .channel_sec_fault_ftr_o(ch_sec_fault_ftr_w)
  );

  pl330_axi_master #(
    .DATA_WIDTH(DATA_WIDTH),
    .AXI_ID_WIDTH(AXI_ID_WIDTH),
    .READ_ISSUING_CAP(READ_ISSUING_CAP),
    .WRITE_ISSUING_CAP(WRITE_ISSUING_CAP)
  ) u_axi_master (
    .aclk(aclk),
    .aresetn(aresetn),
    .cmd_read_valid_i(axi_read_req_w),
    .cmd_write_valid_i(axi_write_req_w),
    .cmd_addr_i(axi_cmd_addr_w),
    .cmd_ccr_i(axi_cmd_ccr_w),
    .cmd_channel_i(axi_cmd_channel_w),
    .cmd_channel_ns_i(axi_cmd_channel_ns_w),
    .cmd_store_zero_i(axi_store_zero_w),
    .cmd_wdata_i(mfifo_store_data_w),
    .cmd_read_accept_o(axi_read_accept_w),
    .cmd_write_accept_o(axi_write_accept_w),
    .awaddr(awaddr),
    .awburst(awburst),
    .awcache(awcache),
    .awid(awid),
    .awlen(awlen),
    .awprot(awprot),
    .awready(awready),
    .awsize(awsize),
    .awvalid(awvalid),
    .wdata(wdata),
    .wid(wid),
    .wlast(wlast),
    .wready(wready),
    .wstrb(wstrb),
    .wvalid(wvalid),
    .bid(bid),
    .bready(bready),
    .bresp(bresp),
    .bvalid(bvalid),
    .araddr(araddr),
    .arburst(arburst),
    .arcache(arcache),
    .arid(arid),
    .arlen(arlen),
    .arprot(arprot),
    .arready(arready),
    .arsize(arsize),
    .arvalid(arvalid),
    .rdata(rdata),
    .rid(rid),
    .rlast(rlast),
    .rready(rready),
    .rresp(rresp),
    .rvalid(rvalid),
    .axi_resp_error_o(axi_resp_error_w),
    .outstanding_reads_o(outstanding_reads_w),
    .outstanding_writes_o(outstanding_writes_w),
    .read_resp_done_o(read_resp_done_w),
    .read_resp_channel_o(read_resp_channel_w),
    .write_resp_done_o(write_resp_done_w),
    .write_resp_channel_o(write_resp_channel_w),
    .read_data_o(axi_read_data_w),
    .read_data_valid_o(axi_read_data_valid_w),
    .read_data_channel_o(axi_read_data_channel_w),
    .store_data_i(mfifo_store_data_w),
    .store_data_valid_i(mfifo_store_data_valid_w),
    .store_data_req_o(axi_store_data_req_w),
    .prot_secure_violation_o(prot_secure_violation_w),
    // Wave E4b: AXI transfer-size limit precise-abort (TRM 2.10.4).
    .burst_size_violation_o(burst_size_violation_w),
    // Wave E6: instruction-fetch read client (shared AR/R, data-priority).
    .fetch_read_valid_i(fetch_read_valid_w),
    .fetch_addr_i(fetch_addr_w),
    .fetch_arid_i(fetch_arid_w),
    .fetch_arcache_i(fetch_arcache_w),
    .fetch_arprot_i(fetch_arprot_w),
    .fetch_arlen_i(fetch_arlen_w),
    .fetch_arsize_i(fetch_arsize_w),
    .fetch_arburst_i(fetch_arburst_w),
    .fetch_read_accept_o(fetch_read_accept_w),
    .fetch_rdata_o(fetch_rdata_w),
    .fetch_rvalid_o(fetch_rvalid_w),
    .fetch_rlast_o(fetch_rlast_w),
    .fetch_rresp_err_o(fetch_rresp_err_w)
  );

  pl330_mfifo_datapath #(
    .DATA_WIDTH(DATA_WIDTH),
    .DATA_BUFFER_DEPTH(DATA_BUFFER_DEPTH)
  ) u_mfifo_datapath (
    .aclk(aclk),
    .aresetn(aresetn),
    .load_req_i(mfifo_load_req_w),
    // Read beats from the AXI master are the source of MFIFO content; tagged by
    // the read response channel so the shared store keeps per-channel ordering.
    .load_data_valid_i(axi_read_data_valid_w),
    .load_data_i(axi_read_data_w),
    .load_channel_i(axi_read_data_channel_w),
    .src_offset_i(ct_mfifo_src_offset_w),
    .dst_offset_i(ct_mfifo_dst_offset_w),
    .ss_size_i(ct_mfifo_ss_size_w),
    .ds_size_i(ct_mfifo_ds_size_w),
    .daf_i(ct_mfifo_daf_w),
    // Wave E4 endian-swap restriction inputs (TRM 2.11.2). ES = CCR[30:28],
    // SAF = ~src_inc (CCR[0]=0), dst_burst_len = CCR[21:18]. The address checked
    // is the issued AXI command address (SAR for reads / DAR for writes); the
    // alignment restriction applies to both, so the active issue address is used.
    .endian_swap_size_i(axi_cmd_ccr_w[30:28]),
    .src_addr_i(axi_cmd_addr_w),
    .dst_addr_i(axi_cmd_addr_w),
    .saf_i(~axi_cmd_ccr_w[0]),
    .endian_check_valid_i(axi_read_req_w | axi_write_req_w),
    .dst_burst_len_i(axi_cmd_ccr_w[21:18]),
    // Wave E4e: command-coherent SS/DS/DAF for the endian/fixed restriction
    // check, taken from the SAME registered AXI command CCR (axi_cmd_ccr_w) as
    // endian_swap_size/saf/dst_burst_len, so no live per-channel field can
    // glitch the precise-abort qualifier. SS=CCR[3:1], DS=CCR[17:15],
    // DAF = dst non-incrementing (CCR[14]=0).
    .chk_ss_size_i(axi_cmd_ccr_w[3:1]),
    .chk_ds_size_i(axi_cmd_ccr_w[17:15]),
    .chk_daf_i(~axi_cmd_ccr_w[14]),
    .store_req_i(mfifo_store_req_w),
    .store_channel_i(ct_mfifo_store_channel_w),
    .store_beat_ack_i(axi_store_data_req_w),
    .store_data_o(mfifo_store_data_w),
    .store_data_valid_o(mfifo_store_data_valid_w),
    .head_dst_size_o(mfifo_head_dst_size_w),
    .head_daf_o(mfifo_head_daf_w),
    .load_src_size_o(mfifo_load_src_size_w),
    .load_instr_channel_i(ct_load_instr_channel_w),
    .ld_claim_i(ct_ld_claim_w),
    .lock_release_i(ct_lock_release_w),
    .load_lock_owner_o(mfifo_load_lock_owner_w),
    .load_lock_busy_o(mfifo_load_lock_busy_w),
    .resource_overcommit_o(mfifo_resource_overcommit_w),
    // Wave E4b: separate resource-sharing observable (TRM 2.11.4) + fixed
    // unaligned restriction (TRM 2.11.1). resource_overcommit_o continues to
    // feed the watchdog timeout path; resource_share_violation_o is the distinct
    // single-owner observable (mfifo_err), not conflated with watchdog lockup.
    .resource_share_violation_o(resource_share_violation_w),
    .resource_share_channel_o(resource_share_channel_w),
    .fixed_unaligned_violation_o(fixed_unaligned_violation_w),
    .endian_restriction_violation_o(endian_restriction_violation_w),
    .mfifo_occupancy_o(mfifo_occupancy_w),
    .load_lock_o(load_lock_w),
    .mfifo_ready_o(mfifo_ready_w)
  );

  pl330_periph_req u_periph_req (
    .aclk(aclk),
    .aresetn(aresetn),
    .drvalid(drvalid),
    .drtype(drtype),
    .daready(daready),
    .drready(drready),
    .davalid(davalid),
    .datype(datype),
    .drlast(drlast),
    .request_seen_o(periph_request_seen_w),
    .wfp_pop_valid_i(wfp_pop_valid_w),
    .wfp_peripheral_i(wfp_peripheral_w),
    .wfp_mode_i(wfp_mode_w),
    .dmaldp_ack_i(dmaldp_ack_w),
    .dmastp_ack_i(dmastp_ack_w),
    .dmaflushp_i(dmaflushp_w),
    .ack_peripheral_i(ack_peripheral_w),
    .ack_type_i(ack_type_w),
    .request_type_flat_o(request_type_flat_w),
    .request_last_flat_o(request_last_flat_w),
    .request_present_flat_o(request_present_flat_w)
  );

  pl330_event_irq u_event_irq (
    .aclk(aclk),
    .aresetn(aresetn),
    .int_enable_i(int_enable_w),
    .event_set_i(instr_event_set_w),
    .event_wait_clear_i(event_wait_clear_w),
    .int_clear_i(int_clear_pulse_w),
    .abort_irq_i(abort_irq_w),
    .event_raw_status_o(event_raw_status_w),
    .irq_status_o(irq_status_w),
    .event_pending_o(event_pending_w),
    .irq(irq),
    .irq_abort(irq_abort)
  );

  pl330_fault_abort u_fault_abort (
    .aclk(aclk),
    .aresetn(aresetn),
    .axi_resp_error_i(axi_resp_error_w),
    .watchdog_fault_i(watchdog_fault_w),
    .watchdog_channel_i(watchdog_channel_q),
    .watchdog_irq_only_i(watchdog_irq_only_w),
    .instr_fault_i(unsupported_instr_fault_w),
    .instr_fault_manager_i(unsupported_instr_manager_w),
    .instr_fault_channel_i(unsupported_instr_channel_w),
    // Wave E4 manager security/operand fault sources.
    .dmago_err_i(mgr_dmago_err_w),
    .mgr_evnt_err_i(mgr_evnt_err_w),
    .operand_invalid_mgr_i(1'b0),
    .undef_instr_mgr_i(1'b0),
    // Wave E4 per-channel security/operand fault sources.
    .ch_evnt_err_i(ch_evnt_err_flat_w),
    .ch_periph_err_i(ch_periph_err_flat_w),
    .ch_rdwr_err_i(ch_rdwr_err_flat_w),
    .operand_invalid_ch_i(ch_operand_err_flat_w),
    .undef_instr_ch_i(8'h00),
    // Wave E4b: resource-sharing mfifo_err FTRn[12] (TRM 2.11.4), distinct from
    // the watchdog lockup_err FTRn[31] path.
    .mfifo_resource_err_i(mfifo_resource_err_flat_w),
    // Wave E6: instruction-fetch AXI ERROR is a PRECISE abort (TRM FTRD[16]/
    // FTRn[16], L2608/L2703), sourced from the new fetch engine with kind=0
    // (instr_fetch). The coarse data-side axi_resp_error_i path is unchanged.
    .axi_err_valid_i(fetch_instr_err_w),
    .axi_err_manager_i(fetch_instr_err_manager_w),
    .axi_err_channel_i(fetch_instr_err_channel_w),
    .axi_err_kind_i(2'b00),
    // Abort-drain handshake (TRM 2.8.4): aggregate AXI drain applied per thread.
    .axi_outstanding_complete_mgr_i(axi_drain_complete_w),
    .axi_outstanding_complete_ch_i({8{axi_drain_complete_w}}),
    .fault_status_manager_o(fault_status_manager_w),
    .fault_status_channel_o(fault_status_channel_w),
    .fault_type_manager_o(fault_type_manager_w),
    .fault_type_channel_flat_o(fault_type_channel_flat_w),
    .manager_faulting_completing_o(mgr_faulting_completing_w),
    .manager_faulting_o(mgr_faulting_w),
    .channel_faulting_completing_o(ch_faulting_completing_w),
    .channel_faulting_o(ch_faulting_w),
    .manager_precise_abort_o(mgr_precise_abort_w),
    .channel_precise_abort_o(ch_precise_abort_w),
    // Wave E4b: per-channel fault-entry pulse -> channel FSM FAULTING + CPCn latch.
    .channel_fault_entry_o(channel_fault_entry_w),
    .irq_abort_o(abort_irq_w)
  );

  pl330_arbiter u_arbiter (
    .aclk(aclk),
    .aresetn(aresetn),
    .manager_req_i(manager_req_w),
    .channel_req_i(channel_req_w),
    .manager_grant_o(manager_grant_w),
    .channel_grant_o(channel_grant_w),
    .channel_grant_index_o(channel_grant_index_w)
  );

  // Wave E6b: dedicated autonomous-fetch arbiter. Reuses the proven manager-
  // first + round-robin policy (TRM 2.10.1/2.10.2) to grant the single fetch
  // port to one EXECUTING thread per cycle, completely independent of the data/
  // debug u_arbiter above. Its requests are ifetch_en_i-gated, so with
  // autonomous fetch disabled it grants nothing and the engine is dormant; the
  // data/debug arbiter is never touched, so the data path is bit-identical.
  pl330_arbiter u_fetch_arbiter (
    .aclk(aclk),
    .aresetn(aresetn),
    .manager_req_i(fetch_manager_req_w),
    .channel_req_i(fetch_channel_req_w),
    .manager_grant_o(fetch_manager_grant_w),
    .channel_grant_o(fetch_channel_grant_w),
    .channel_grant_index_o(fetch_channel_grant_index_w)
  );

  // Wave E6: autonomous instruction-fetch / i-cache engine. Purely additive
  // MUX-peer producer of the instr_frontend issue bundle and a second AR client
  // on the AXI master. Dormant (no AR, fetch_issue_valid LOW) in every existing
  // debug-issue scenario, so the prior closures are bit-identical.
  pl330_instr_fetch #(
    .DATA_WIDTH(DATA_WIDTH),
    .AXI_ID_WIDTH(AXI_ID_WIDTH),
    .ICACHE_LINES(ICACHE_LINES),
    .ICACHE_LINE_BYTES(ICACHE_LINE_BYTES),
    .NUM_CHANNELS(8)
  ) u_instr_fetch (
    .aclk(aclk),
    .aresetn(aresetn),
    .engine_enable_i(ifetch_en_i),
    .icache_lines_i(icache_lines_cr1_w),
    .icache_len_i(icache_len_cr1_w),
    .manager_executing_i(manager_executing_w),
    .manager_ns_i(manager_ns_q_w),
    .manager_pc_i(manager_pc_w),
    .channel_executing_i(channel_executing_w),
    .channel_ns_i(channel_ns_w),
    .channel_pc_flat_i(channel_pc_flat_w),
    .manager_grant_i(fetch_manager_grant_w),
    .channel_grant_i(fetch_channel_grant_w),
    .fetch_issue_valid_o(fetch_issue_valid_w),
    .fetch_inst0_o(fetch_inst0_w),
    .fetch_inst1_o(fetch_inst1_w),
    .fetch_thread_is_manager_o(fetch_thread_is_manager_w),
    .fetch_channel_o(fetch_channel_w),
    .fetch_instr_len_o(fetch_instr_len_w),
    .fetch_issue_accept_i(fetch_issue_accept_w),
    .fetch_read_valid_o(fetch_read_valid_w),
    .fetch_addr_o(fetch_addr_w),
    .fetch_arid_o(fetch_arid_w),
    .fetch_arcache_o(fetch_arcache_w),
    .fetch_arprot_o(fetch_arprot_w),
    .fetch_arlen_o(fetch_arlen_w),
    .fetch_arsize_o(fetch_arsize_w),
    .fetch_arburst_o(fetch_arburst_w),
    .fetch_arlock_o(fetch_arlock_w),
    .fetch_read_accept_i(fetch_read_accept_w),
    .fetch_rdata_i(fetch_rdata_w),
    .fetch_rvalid_i(fetch_rvalid_w),
    .fetch_rlast_i(fetch_rlast_w),
    .fetch_rresp_err_i(fetch_rresp_err_w),
    .fetch_instr_err_o(fetch_instr_err_w),
    .fetch_instr_err_manager_o(fetch_instr_err_manager_w),
    .fetch_instr_err_channel_o(fetch_instr_err_channel_w),
    .fetch_cache_miss_o(fetch_cache_miss_w),
    .fetch_updating_pc_o(fetch_updating_pc_w)
  );

endmodule
