module pl330_event_irq (
  input  logic        aclk,
  input  logic        aresetn,
  input  logic [31:0] int_enable_i,
  input  logic [31:0] event_set_i,
  input  logic [31:0] event_wait_clear_i,
  input  logic [31:0] int_clear_i,
  input  logic        abort_irq_i,
  output logic [31:0] event_raw_status_o,
  output logic [31:0] irq_status_o,
  output logic [31:0] event_pending_o,
  output logic [31:0] irq,
  output logic        irq_abort
);

  logic [31:0] event_status_q;

  // INTEN-gated clear masks (TRM 3.3.4 INT_EVENT_RIS clear rules L2455-L2469,
  // 3.3.6 INTCLR L2500-L2526, 2.7 events/interrupts L1376-L1452).
  //
  // Per event-interrupt resource N:
  //   * DMASEV (event_set_i[N]) SETS INT_EVENT_RIS[N] regardless of INTEN[N].
  //   * DMAWFE (event_wait_clear_i[N]) clears INT_EVENT_RIS[N] ONLY when
  //     INTEN[N]=0 (event mode); "Executing DMAWFE does not clear an interrupt"
  //     (TRM L1441), so in interrupt mode (INTEN[N]=1) DMAWFE must not clear.
  //   * INTCLR (int_clear_i[N]) clears irq[N]/INT_EVENT_RIS[N] ONLY when
  //     INTEN[N]=1 (interrupt mode); in event mode INTCLR has no effect.
  //   * SET has same-cycle priority over clear: a bit set by DMASEV this cycle
  //     stays set even if a clear source also asserts (clear of a *previously*
  //     set bit takes effect this cycle, matching the one-aclk DMASEV->clear
  //     latency described in TRM 2.7.1 L1411-L1430).
  wire [31:0] wfe_clear_w   = event_wait_clear_i & ~int_enable_i; // event mode only
  wire [31:0] intclr_clear_w = int_clear_i       &  int_enable_i; // interrupt mode only
  wire [31:0] clear_mask_w   = wfe_clear_w | intclr_clear_w;

  // OAG_CONTRACT: CONTRACT_PL330_INTERRUPT_INTERFACE_366E85
  // OAG_CONTRACT: CONTRACT_PL330_INTERRUPT_EVENT_SELECTION_43DDF6
  // OAG_REQUIREMENT: REQ_PL330_EVENT_RESTART
  // OAG_OBLIGATION: OBL_PL330_EVENT_RESTART_0592AC
  // OAG_CONTRACT: CONTRACT_PL330_EVENT_RESTART_0592AC
  // OAG_BEHAVIOR_REF: behavior_model.requirements.event_restart_0592ac
  // OAG_CYCLE_REF: cycle_rules.pl330_event_irq.event_restart_0592ac
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      event_status_q <= 32'h00000000;
    end else begin
      // (status & ~clear) | set : clear first, then SET wins same-cycle.
      event_status_q <= (event_status_q & ~clear_mask_w) | event_set_i;
    end
  end

  assign event_raw_status_o = event_status_q;
  assign irq_status_o       = event_status_q & int_enable_i;
  assign event_pending_o    = event_status_q & ~int_enable_i;
  // OAG_REQUIREMENT: REQ_PL330_SIGNAL_GROUP_A_5_A_5_INTERRUPT_SIGNALS_A_8_SIGNALS
  // OAG_OBLIGATION: OBL_PL330_SIGNAL_GROUP_A_5_A_5_INTERRUPT_SIGNALS_A_8_SIGNALS_3E5D41
  // OAG_CONTRACT: CONTRACT_PL330_SIGNAL_GROUP_A_5_A_5_INTERRUPT_SIGNALS_A_8_SIGNALS_3E5D41
  // OAG_BEHAVIOR_REF: behavior_model.requirements.signal_group_a_5_a_5_interrupt_signals_a_8_signals_3e5d41
  // OAG_CYCLE_REF: cycle_rules.pl330_event_irq.signal_group_a_5_a_5_interrupt_signals_a_8_signals_3e5d41
  assign irq                = event_status_q & int_enable_i;
  assign irq_abort          = abort_irq_i;

endmodule
