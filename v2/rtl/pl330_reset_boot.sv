module pl330_reset_boot (
  input  logic        aclk,
  input  logic        aresetn,
  input  logic        boot_from_pc,
  input  logic [31:0] boot_addr,
  input  logic        boot_manager_ns,
  input  logic [31:0] boot_irq_ns,
  input  logic [31:0] boot_periph_ns,
  input  logic [2:0]  channel,
  input  logic        corresponding,
  input  logic        r0p0,
  output logic        init_done,
  output logic        boot_from_pc_q,
  output logic [31:0] boot_addr_q,
  output logic        manager_ns_q,
  output logic [31:0] irq_ns_q,
  output logic [31:0] periph_ns_q,
  output logic [2:0]  channel_q,
  output logic        corresponding_q,
  output logic        r0p0_q,
  output logic [3:0]  boot_manager_state_q,
  output logic [31:0] boot_manager_pc_q
);

  localparam [3:0] PL330_STATE_STOPPED   = 4'h0;
  localparam [3:0] PL330_STATE_EXECUTING = 4'h1;

  // OAG_CONTRACT: CONTRACT_PL330_RESET_INITIALIZATION_INTERFACE_5182C3
  // OAG_CONTRACT: CONTRACT_PL330_SIGNAL_GROUP_A_6_A_6_TIE_OFF_SIGNALS_A_9_SIGNALS_8EB0AA
  // OAG_REQUIREMENT: REQ_PL330_INITIALIZATION_SEQUENCE
  // OAG_OBLIGATION: OBL_PL330_INITIALIZATION_SEQUENCE_716CFC
  // OAG_CONTRACT: CONTRACT_PL330_INITIALIZATION_SEQUENCE_716CFC
  // OAG_BEHAVIOR_REF: behavior_model.requirements.initialization_sequence_716cfc
  // OAG_CYCLE_REF: cycle_rules.pl330_reset_boot.initialization_sequence_716cfc
  // OAG_REQUIREMENT: REQ_PL330_SIGNAL_GROUP_A_1_A_1_CLOCKS_AND_RESETS_A_2_SIGNALS
  // OAG_OBLIGATION: OBL_PL330_SIGNAL_GROUP_A_1_A_1_CLOCKS_AND_RESETS_A_2_SIGNALS_CE5D3A
  // OAG_CONTRACT: CONTRACT_PL330_SIGNAL_GROUP_A_1_A_1_CLOCKS_AND_RESETS_A_2_SIGNALS_CE5D3A
  // OAG_BEHAVIOR_REF: behavior_model.requirements.signal_group_a_1_a_1_clocks_and_resets_a_2_signals_ce5d3a
  // OAG_CYCLE_REF: cycle_rules.pl330_reset_boot.signal_group_a_1_a_1_clocks_and_resets_a_2_signals_ce5d3a
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      init_done            <= 1'b0;
      boot_from_pc_q       <= 1'b0;
      boot_addr_q          <= 32'h00000000;
      manager_ns_q         <= 1'b0;
      irq_ns_q             <= 32'h00000000;
      periph_ns_q          <= 32'h00000000;
      channel_q            <= 3'b000;
      corresponding_q      <= 1'b0;
      r0p0_q               <= 1'b0;
      boot_manager_state_q <= PL330_STATE_STOPPED;
      boot_manager_pc_q    <= 32'h00000000;
    end else if (!init_done) begin
      init_done            <= 1'b1;
      boot_from_pc_q       <= boot_from_pc;
      boot_addr_q          <= boot_addr;
      manager_ns_q         <= boot_manager_ns;
      irq_ns_q             <= boot_irq_ns;
      periph_ns_q          <= boot_periph_ns;
      channel_q            <= channel;
      corresponding_q      <= corresponding;
      r0p0_q               <= r0p0;
      boot_manager_state_q <= boot_from_pc ? PL330_STATE_EXECUTING : PL330_STATE_STOPPED;
      boot_manager_pc_q    <= boot_from_pc ? boot_addr : 32'h00000000;
    end
  end

endmodule
