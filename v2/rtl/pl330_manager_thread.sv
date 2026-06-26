module pl330_manager_thread (
  input  logic        aclk,
  input  logic        aresetn,
  input  logic        boot_init_done_i,
  input  logic [3:0]  boot_manager_state_i,
  input  logic [31:0] boot_manager_pc_i,
  input  logic        debug_accept_pulse_i,
  input  logic        decoded_manager_thread_i,
  input  logic        dmago_pulse_i,
  input  logic [2:0]  dmago_channel_i,
  input  logic        dmago_ns_i,
  input  logic [31:0] dmago_pc_i,
  input  logic        dmaend_pulse_i,
  input  logic        dmakill_pulse_i,
  input  logic        dmawfe_pulse_i,
  input  logic [4:0]  event_num_i,
  input  logic [31:0] event_raw_status_i,
  input  logic        manager_fault_i,
  // Wave E4: manager NS security restrictions (TRM 2.9.2 L1627-L1667). A NS
  // manager (manager_ns_q=1) that issues DMAGO ns=0 (secure channel) or
  // DMASEV/DMAWFE to a Secure event must NOP the instruction, fault, and move
  // to Faulting. The violation classification is computed in pl330_security.
  input  logic        manager_dmago_secure_violation_i,
  input  logic        manager_event_secure_violation_i,
  output logic [3:0]  manager_state_o,
  output logic [31:0] manager_pc_o,
  // Wave E6 (additive): autonomous instruction-fetch hooks. manager_executing_o
  // exposes the EXECUTING condition to the fetch engine; on an accepted
  // autonomous issue (manager_fetch_accept_i) the DPC advances by the decoded
  // instruction length. These are purely additive; the proven DMAGO/DMAEND/
  // DMAKILL/DMAWFE handling and the debug-issue path are unchanged.
  output logic        manager_executing_o,
  input  logic        manager_fetch_accept_i,
  input  logic [2:0]  manager_fetch_instr_len_i,
  output logic [4:0]  manager_wakeup_event_o,
  output logic [31:0] event_wait_clear_o,
  output logic        channel_start_valid_o,
  output logic [2:0]  channel_start_channel_o,
  output logic        channel_start_ns_o,
  output logic [31:0] channel_start_pc_o,
  output logic        manager_req_o,
  // Wave E4: manager security-fault report to fault_abort (FTRD[4]dmago_err /
  // FTRD[5]mgr_evnt_err, TRM L2613-L2623).
  output logic        manager_sec_fault_valid_o,
  output logic        manager_dmago_err_o,
  output logic        manager_evnt_err_o
);

  localparam [3:0] PL330_STATE_STOPPED    = 4'h0;
  localparam [3:0] PL330_STATE_EXECUTING  = 4'h1;
  localparam [3:0] PL330_STATE_WAIT_EVENT = 4'h4;
  localparam [3:0] PL330_STATE_FAULTING   = 4'hF;

  logic boot_loaded_q;
  wire  manager_debug_w;
  wire  manager_wait_event_seen_w;
  wire [31:0] manager_event_mask_w;

  assign manager_debug_w           = debug_accept_pulse_i & decoded_manager_thread_i;
  assign manager_event_mask_w      = 32'h00000001 << event_num_i;
  assign manager_wait_event_seen_w = (event_raw_status_i & (32'h00000001 << manager_wakeup_event_o)) != 32'h00000000;
  assign manager_req_o             = manager_debug_w;
  assign manager_executing_o       = (manager_state_o == PL330_STATE_EXECUTING);

  // Wave E4: manager security violations only matter while the manager is
  // actually executing the offending instruction this cycle.
  wire dmago_violation_w;
  wire event_violation_w;
  assign dmago_violation_w = manager_debug_w & dmago_pulse_i &
                             manager_dmago_secure_violation_i;
  assign event_violation_w = manager_debug_w & dmawfe_pulse_i &
                             manager_event_secure_violation_i;
  assign manager_sec_fault_valid_o = dmago_violation_w | event_violation_w;
  assign manager_dmago_err_o       = dmago_violation_w;
  assign manager_evnt_err_o        = event_violation_w;

  // OAG_CONTRACT: CONTRACT_PL330_DMAC_BLOCK_OVERVIEW_B14F56
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_PROGRAMMED_DMA_ENGINE_329A4D
  // OAG_CONTRACT: CONTRACT_PL330_TRANSFER_CLASSES_754C0A
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAGO_C8BF71
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAEND_AB1F8B
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAKILL_BC113A
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAWFE_8D599D
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      boot_loaded_q           <= 1'b0;
      manager_state_o         <= PL330_STATE_STOPPED;
      manager_pc_o            <= 32'h00000000;
      manager_wakeup_event_o  <= 5'b00000;
      event_wait_clear_o      <= 32'h00000000;
      channel_start_valid_o   <= 1'b0;
      channel_start_channel_o <= 3'b000;
      channel_start_ns_o      <= 1'b0;
      channel_start_pc_o      <= 32'h00000000;
    end else if (boot_init_done_i & !boot_loaded_q) begin
      boot_loaded_q          <= 1'b1;
      manager_state_o        <= boot_manager_state_i;
      manager_pc_o           <= boot_manager_pc_i;
      event_wait_clear_o     <= 32'h00000000;
      channel_start_valid_o  <= 1'b0;
    end else begin
      event_wait_clear_o    <= 32'h00000000;
      channel_start_valid_o <= 1'b0;

      if ((manager_state_o == PL330_STATE_WAIT_EVENT) & manager_wait_event_seen_w) begin
        manager_state_o    <= PL330_STATE_EXECUTING;
        event_wait_clear_o <= 32'h00000001 << manager_wakeup_event_o;
      end

      // DMAGO: a NS manager creating a Secure channel NOPs (no channel start)
      // and faults to Faulting (TRM 2.9.2). Legal DMAGO starts the channel.
      if (manager_debug_w & dmago_pulse_i & !dmago_violation_w) begin
        channel_start_valid_o   <= 1'b1;
        channel_start_channel_o <= dmago_channel_i;
        channel_start_ns_o      <= dmago_ns_i;
        channel_start_pc_o      <= dmago_pc_i;
      end

      if (manager_debug_w & (dmaend_pulse_i | dmakill_pulse_i)) begin
        manager_state_o <= PL330_STATE_STOPPED;
      end else if (manager_debug_w & dmawfe_pulse_i & !event_violation_w) begin
        // DMAWFE to a Secure event from a NS manager is a violation: NOP the
        // wait side-effect (handled by the !event_violation_w guard) and fault.
        manager_wakeup_event_o <= event_num_i;
        if ((event_raw_status_i & manager_event_mask_w) != 32'h00000000) begin
          manager_state_o    <= PL330_STATE_EXECUTING;
          event_wait_clear_o <= manager_event_mask_w;
        end else begin
          manager_state_o <= PL330_STATE_WAIT_EVENT;
        end
      end

      // Wave E6 (additive): on an accepted autonomous instruction issue, advance
      // the DPC by the decoded instruction length (1..6 bytes, TRM L560). A
      // DMAGO/DMAEND reloads/stops via the existing handlers above; for ordinary
      // sequential fetch the PC simply advances. The DMAEND/DMAKILL handler
      // above takes priority (state -> STOPPED), so PC advance here does not
      // affect a stopping manager. Debug-issue scenarios never assert
      // manager_fetch_accept_i, so this branch is dormant for the prior closures.
      if (manager_fetch_accept_i & !dmaend_pulse_i & !dmakill_pulse_i) begin
        manager_pc_o <= manager_pc_o + {29'h0, manager_fetch_instr_len_i};
      end

      // Manager security violation -> Faulting (TRM 2.9.2). Also covers the
      // external manager_fault_i (unsupported instruction) path.
      if (manager_fault_i | dmago_violation_w | event_violation_w) begin
        manager_state_o <= PL330_STATE_FAULTING;
      end
    end
  end

endmodule
