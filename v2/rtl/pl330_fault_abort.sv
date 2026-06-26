module pl330_fault_abort (
  input  logic        aclk,
  input  logic        aresetn,
  // Legacy aggregate AXI error (kept for back-compat). When the split
  // axi_err_*_i inputs are used the kind drives the precise FTRn bit; this
  // coarse input still raises a data-read fault on the reported channel.
  input  logic        axi_resp_error_i,
  input  logic        watchdog_fault_i,
  input  logic [2:0]  watchdog_channel_i,
  input  logic        watchdog_irq_only_i,
  input  logic        instr_fault_i,
  input  logic        instr_fault_manager_i,
  input  logic [2:0]  instr_fault_channel_i,
  // Wave E4 fault-source inputs (TRM 2.8 / 2.9 / Table 3-15 / Table 3-16).
  // Manager-thread security/operand faults.
  input  logic        dmago_err_i,             // FTRD[4]  NS manager DMAGO secure channel
  input  logic        mgr_evnt_err_i,          // FTRD[5]  NS manager DMASEV/DMAWFE secure event
  input  logic        operand_invalid_mgr_i,   // FTRD[1]
  input  logic        undef_instr_mgr_i,       // FTRD[0]
  // Per-channel security/operand faults (one bit per channel).
  input  logic [7:0]  ch_evnt_err_i,           // FTRn[5]  NS channel secure event
  input  logic [7:0]  ch_periph_err_i,         // FTRn[6]  NS channel secure peripheral
  input  logic [7:0]  ch_rdwr_err_i,           // FTRn[7]  NS channel secure AXI prot
  input  logic [7:0]  operand_invalid_ch_i,    // FTRn[1]  (incl. TRM 2.10.4/2.11.1/2.11.2)
  input  logic [7:0]  undef_instr_ch_i,        // FTRn[0]
  // Wave E4b: per-channel cross-channel resource-sharing (MFIFO too small /
  // load-lock single-owner) imprecise abort -> mfifo_err FTRn[12]. Kept SEPARATE
  // from the watchdog lockup_err (FTRn[31]) so the two observables do not merge.
  input  logic [7:0]  mfifo_resource_err_i,    // FTRn[12]
  // Split AXI error kind: instr fetch (FTRD[16]/FTRn[16]), data read
  // (FTRn[18]), data write (FTRn[17]). axi_err_manager_i routes a fetch error
  // to the manager FTRD; otherwise the per-channel FTRn is used.
  input  logic        axi_err_valid_i,
  input  logic        axi_err_manager_i,
  input  logic [2:0]  axi_err_channel_i,
  input  logic [1:0]  axi_err_kind_i,          // 0=instr_fetch 1=data_read 2=data_write
  // Abort-drain handshake (TRM 2.8.4). When a channel/manager is aborting it
  // first enters Faulting-completing; once outstanding AXI is drained it moves
  // to Faulting. axi_outstanding_complete_i pulses per thread when its
  // outstanding AXI has drained.
  input  logic        axi_outstanding_complete_mgr_i,
  input  logic [7:0]  axi_outstanding_complete_ch_i,
  output logic [31:0] fault_status_manager_o,
  output logic [31:0] fault_status_channel_o,
  output logic [31:0] fault_type_manager_o,
  output logic [255:0] fault_type_channel_flat_o,
  // Wave E4 abort-sequence state (TRM 2.8.4 Fig 2-12). For each thread:
  //   faulting_completing = the thread has faulted but outstanding AXI is still
  //                         draining; faulting = drain complete.
  output logic        manager_faulting_completing_o,
  output logic        manager_faulting_o,
  output logic [7:0]  channel_faulting_completing_o,
  output logic [7:0]  channel_faulting_o,
  output logic        manager_precise_abort_o,
  output logic [7:0]  channel_precise_abort_o,
  // Wave E4b: per-channel fault-entry pulse to the channel FSM. Registered so it
  // is coincident with the FTRn/FSRC observable becoming valid; the channel FSM
  // uses it to move the channel to FAULTING and latch CPCn at the faulting
  // instruction (TRM 2.8.2/2.8.4, CSRn 3.3.11).
  output logic [7:0]  channel_fault_entry_o,
  output logic        irq_abort_o
);

  // OAG_CONTRACT: CONTRACT_PL330_ABORT_TYPES_SOURCES_25EB4C
  // OAG_CONTRACT: CONTRACT_PL330_WATCHDOG_ABORT_011C9B
  // OAG_REQUIREMENT: REQ_PL330_ABORT_HANDLING
  // OAG_OBLIGATION: OBL_PL330_ABORT_HANDLING_8B8D7F
  // OAG_CONTRACT: CONTRACT_PL330_ABORT_HANDLING_8B8D7F
  // OAG_BEHAVIOR_REF: behavior_model.requirements.abort_handling_8b8d7f
  // OAG_CYCLE_REF: cycle_rules.pl330_fault_abort.abort_handling_8b8d7f
  // OAG_REQUIREMENT: REQ_PL330_FIXED_UNALIGNED_RESTRICTIONS
  // OAG_OBLIGATION: OBL_PL330_FIXED_UNALIGNED_RESTRICTIONS_41ED98
  // OAG_CONTRACT: CONTRACT_PL330_FIXED_UNALIGNED_RESTRICTIONS_41ED98
  // OAG_BEHAVIOR_REF: behavior_model.requirements.fixed_unaligned_restrictions_41ed98
  // OAG_CYCLE_REF: cycle_rules.pl330_fault_abort.fixed_unaligned_restrictions_41ed98
  //
  // FTRD bit map (TRM Table 3-15 L2600-L2631): [0]undef_instr, [1]operand_invalid,
  // [4]dmago_err, [5]mgr_evnt_err, [16]instr_fetch_err, [30]dbg_instr.
  // FTRn bit map (TRM Table 3-16 L2669-L2752): [0]undef_instr, [1]operand_invalid,
  // [5]ch_evnt_err, [6]ch_periph_err, [7]ch_rdwr_err, [12]mfifo_err,
  // [13]st_data_unavailable, [16]instr_fetch_err, [17]data_write_err,
  // [18]data_read_err, [30]dbg_instr, [31]lockup_err.
  // FSRD/FSRC carry the per-thread Faulting bit (TRM L2544/L2577).

  localparam [1:0] AXI_ERR_FETCH = 2'd0;
  localparam [1:0] AXI_ERR_READ  = 2'd1;
  localparam [1:0] AXI_ERR_WRITE = 2'd2;

  // ---- Manager fault aggregation -------------------------------------------
  wire mgr_axi_fetch_w;
  wire mgr_any_fault_w;
  wire mgr_precise_w;

  assign mgr_axi_fetch_w = axi_err_valid_i & axi_err_manager_i &
                           (axi_err_kind_i == AXI_ERR_FETCH);
  // Legacy aggregate AXI error preserved byte-equivalent to the prior closure:
  // when the split kind is not sourced, axi_resp_error_i raises the manager
  // FSRD[0]/FTRD[0] exactly as the previous implementation did.
  wire mgr_legacy_axi_w;
  assign mgr_legacy_axi_w = axi_resp_error_i & !axi_err_valid_i;
  // Precise sources for the manager: undef instr, invalid operand, dmago_err,
  // mgr_evnt_err, instr fetch error (TRM 2.8.1 + Table 3-15 notes). All current
  // manager faults are precise; an AXI fetch error is imprecise per note but
  // the manager has no outstanding data AXI to drain, so it is reported as a
  // single-step Faulting.
  assign mgr_any_fault_w = undef_instr_mgr_i | operand_invalid_mgr_i |
                           dmago_err_i | mgr_evnt_err_i | mgr_axi_fetch_w |
                           mgr_legacy_axi_w |
                           (instr_fault_i & instr_fault_manager_i);
  assign mgr_precise_w   = undef_instr_mgr_i | operand_invalid_mgr_i |
                           dmago_err_i | mgr_evnt_err_i |
                           (instr_fault_i & instr_fault_manager_i);

  assign manager_precise_abort_o = mgr_precise_w;

  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      fault_status_manager_o        <= 32'h00000000;
      fault_type_manager_o          <= 32'h00000000;
      manager_faulting_completing_o <= 1'b0;
      manager_faulting_o            <= 1'b0;
    end else begin
      if (undef_instr_mgr_i)                            fault_type_manager_o[0]  <= 1'b1;
      if (operand_invalid_mgr_i)                        fault_type_manager_o[1]  <= 1'b1;
      if (dmago_err_i)                                  fault_type_manager_o[4]  <= 1'b1;
      if (mgr_evnt_err_i)                               fault_type_manager_o[5]  <= 1'b1;
      if (mgr_axi_fetch_w)                              fault_type_manager_o[16] <= 1'b1;
      // Legacy aggregate AXI error: preserve manager FTRD[0] (prior closure).
      if (mgr_legacy_axi_w)                             fault_type_manager_o[0]  <= 1'b1;
      if (instr_fault_i & instr_fault_manager_i)        fault_type_manager_o[0]  <= 1'b1;

      if (mgr_any_fault_w) begin
        fault_status_manager_o[0]     <= 1'b1;
        // Precise faults complete immediately (no outstanding manager AXI data
        // to drain): go straight to Faulting. An imprecise fetch error also
        // single-steps as the manager has no data queue.
        manager_faulting_completing_o <= 1'b0;
        manager_faulting_o            <= 1'b1;
      end else if (manager_faulting_completing_o & axi_outstanding_complete_mgr_i) begin
        manager_faulting_completing_o <= 1'b0;
        manager_faulting_o            <= 1'b1;
      end
    end
  end

  // ---- Per-channel fault aggregation (static generate) ---------------------
  // Each channel owns a 32-bit FTRn slice fault_type_channel_flat_o[ch*32 +: 32]
  // and a fault_status_channel_o[ch] Faulting bit, plus a two-step
  // Faulting-completing -> Faulting abort sequence gated on the per-channel AXI
  // drain handshake (TRM 2.8.4 Fig 2-12).
  wire [7:0] ch_legacy_instr_w;     // legacy unsupported-instruction fault per channel
  wire [7:0] ch_axi_read_w;
  wire [7:0] ch_axi_write_w;
  wire [7:0] ch_watchdog_w;
  wire [7:0] ch_any_fault_w;
  wire [7:0] ch_precise_w;
  wire [7:0] ch_imprecise_w;

  genvar c;
  generate
    for (c = 0; c < 8; c = c + 1) begin : g_channel_fault
      assign ch_legacy_instr_w[c] = instr_fault_i & !instr_fault_manager_i &
                                    (instr_fault_channel_i == c[2:0]);
      assign ch_axi_read_w[c]     = axi_err_valid_i & !axi_err_manager_i &
                                    (axi_err_channel_i == c[2:0]) &
                                    (axi_err_kind_i == AXI_ERR_READ);
      assign ch_axi_write_w[c]    = axi_err_valid_i & !axi_err_manager_i &
                                    (axi_err_channel_i == c[2:0]) &
                                    (axi_err_kind_i == AXI_ERR_WRITE);
      // Watchdog lockup only faults the channel when wd_irq_only=0.
      assign ch_watchdog_w[c]     = watchdog_fault_i & !watchdog_irq_only_i &
                                    (watchdog_channel_i == c[2:0]);

      // Precise channel sources (TRM 2.8.1 + Table 3-16 notes L2675-L2752):
      // undef_instr, operand_invalid, ch_evnt_err, ch_periph_err, ch_rdwr_err.
      assign ch_precise_w[c]   = undef_instr_ch_i[c] | operand_invalid_ch_i[c] |
                                 ch_evnt_err_i[c] | ch_periph_err_i[c] | ch_rdwr_err_i[c] |
                                 ch_legacy_instr_w[c];
      // Imprecise channel sources: data read/write AXI error, watchdog lockup,
      // and the cross-channel resource-sharing mfifo_err (TRM 2.8.2). The
      // resource-sharing mfifo_err FTRn[12] is kept distinct from the watchdog
      // lockup_err FTRn[31] so the two observables never merge.
      assign ch_imprecise_w[c] = ch_axi_read_w[c] | ch_axi_write_w[c] |
                                 ch_watchdog_w[c] | mfifo_resource_err_i[c];
      assign ch_any_fault_w[c] = ch_precise_w[c] | ch_imprecise_w[c];

      assign channel_precise_abort_o[c] = ch_precise_w[c];

      always @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
          fault_status_channel_o[c]            <= 1'b0;
          fault_type_channel_flat_o[c*32 +: 32] <= 32'h00000000;
          channel_faulting_completing_o[c]     <= 1'b0;
          channel_faulting_o[c]                <= 1'b0;
          channel_fault_entry_o[c]             <= 1'b0;
        end else begin
          // Default: the fault-entry pulse is one cycle wide; deassert unless a
          // new fault is captured this cycle below.
          channel_fault_entry_o[c] <= 1'b0;

          if (undef_instr_ch_i[c] | ch_legacy_instr_w[c])
            fault_type_channel_flat_o[c*32 + 0]  <= 1'b1;
          if (operand_invalid_ch_i[c])  fault_type_channel_flat_o[c*32 + 1]  <= 1'b1;
          if (ch_evnt_err_i[c])         fault_type_channel_flat_o[c*32 + 5]  <= 1'b1;
          if (ch_periph_err_i[c])       fault_type_channel_flat_o[c*32 + 6]  <= 1'b1;
          if (ch_rdwr_err_i[c])         fault_type_channel_flat_o[c*32 + 7]  <= 1'b1;
          // Wave E4b: resource-sharing mfifo_err FTRn[12] (TRM 2.8.2 imprecise).
          if (mfifo_resource_err_i[c])  fault_type_channel_flat_o[c*32 + 12] <= 1'b1;
          if (ch_axi_write_w[c])        fault_type_channel_flat_o[c*32 + 17] <= 1'b1;
          if (ch_axi_read_w[c])         fault_type_channel_flat_o[c*32 + 18] <= 1'b1;
          if (ch_watchdog_w[c])         fault_type_channel_flat_o[c*32 + 31] <= 1'b1;

          if (ch_any_fault_w[c]) begin
            fault_status_channel_o[c] <= 1'b1;
            // Wave E4b: pulse the channel FSM fault-entry on the cycle the fault
            // is captured into FTRn/FSRC, so the CSRn FAULTING state and the
            // CPCn latch in the channel thread are coincident with the
            // FTRn/FSRC observable.
            channel_fault_entry_o[c] <= 1'b1;
            // Enter Faulting-completing first (TRM 2.8.4): outstanding AXI is
            // allowed to complete, then the channel moves to Faulting once the
            // per-channel drain handshake pulses.
            if (axi_outstanding_complete_ch_i[c]) begin
              channel_faulting_completing_o[c] <= 1'b0;
              channel_faulting_o[c]            <= 1'b1;
            end else begin
              channel_faulting_completing_o[c] <= 1'b1;
            end
          end else if (channel_faulting_completing_o[c] & axi_outstanding_complete_ch_i[c]) begin
            channel_faulting_completing_o[c] <= 1'b0;
            channel_faulting_o[c]            <= 1'b1;
          end
        end
      end
    end
  endgenerate

  // ---- Watchdog irq-only vs fault-state distinction (TRM 2.8.3) ------------
  // wd_irq_only=1 -> ONLY irq_abort (no FSRC/FTRn lockup_err, no Faulting): the
  // channel FTRn/FSRC writes above are masked by !watchdog_irq_only_i so the
  // irq-only path leaves channel fault state untouched.
  // wd_irq_only=0 -> irq_abort AND FSRC[ch] AND FTRn[31]lockup_err AND Faulting
  // (handled by ch_watchdog_w above).

  // ---- irq_abort: any fault raises the abort interrupt (TRM 2.9) -----------
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      irq_abort_o <= 1'b0;
    end else begin
      if (mgr_any_fault_w | (|ch_any_fault_w) | watchdog_fault_i | axi_resp_error_i) begin
        irq_abort_o <= 1'b1;
      end
    end
  end

endmodule
