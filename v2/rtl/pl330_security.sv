module pl330_security (
  input  logic        manager_ns_q,
  input  logic [31:0] irq_ns_q,
  input  logic [31:0] periph_ns_q,
  input  logic        nonsecure_apb_sel_i,
  input  logic        secure_apb_sel_i,
  // Wave E4: TrustZone restriction classifier inputs (TRM 2.9). Manager/channel
  // instruction pulses and their operands are presented combinationally so the
  // classifier can flag a security violation on the same cycle the offending
  // instruction is decoded. channel_ns_i is the per-channel CNS state.
  input  logic        dmago_pulse_i,
  input  logic        dmago_ns_i,
  input  logic        dmasev_pulse_i,
  input  logic        dmawfe_pulse_i,
  input  logic [4:0]  event_num_i,
  input  logic [7:0]  channel_ns_i,
  input  logic [2:0]  channel_instr_channel_i,
  input  logic        channel_event_pulse_i,   // channel DMASEV/DMAWFE
  input  logic        channel_periph_pulse_i,  // channel DMAWFP/DMALDP/DMASTP/DMAFLUSHP
  input  logic [4:0]  channel_periph_id_i,
  output logic        nonsecure_manager_visible_o,
  output logic [31:0] nonsecure_irq_visible_o,
  output logic [31:0] nonsecure_periph_visible_o,
  output logic        secure_access_o,
  output logic        nonsecure_access_o,
  // Wave E4: restriction-violation outputs (TRM 2.9.1-2.9.4).
  output logic        manager_dmago_secure_violation_o,
  output logic        manager_event_secure_violation_o,
  output logic        channel_event_secure_violation_o,
  output logic        channel_periph_secure_violation_o
);

  // OAG_CONTRACT: CONTRACT_PL330_TRUSTZONE_MODEL_EBE87D
  // OAG_CONTRACT: CONTRACT_PL330_MANAGER_SECURITY_USAGE_7D5DAD
  // OAG_CONTRACT: CONTRACT_PL330_CHANNEL_SECURITY_USAGE_A69731
  // OAG_BEHAVIOR_REF: behavior_model.requirements.manager_security_usage_7d5dad
  // OAG_BEHAVIOR_REF: behavior_model.requirements.channel_security_usage_a69731
  //
  // Visibility model (TRUSTZONE_MODEL_EBE87D) preserved byte-equivalent so the
  // existing closure does not regress. The classifier additions are pure new
  // outputs that do not feed the visibility assigns.
  assign nonsecure_manager_visible_o = manager_ns_q;
  assign nonsecure_irq_visible_o     = irq_ns_q;
  assign nonsecure_periph_visible_o  = periph_ns_q;
  assign secure_access_o             = secure_apb_sel_i;
  assign nonsecure_access_o          = nonsecure_apb_sel_i & manager_ns_q;

  // Per-bit security state selects. INS = irq_ns_q[event], PNS = periph_ns_q[id].
  // A bit clear means the resource is Secure (TRM 2.9 L1602-L1615).
  wire        manager_event_secure_w;
  wire        channel_event_secure_w;
  wire        channel_periph_secure_w;
  wire        offending_channel_ns_w;

  assign manager_event_secure_w  = ~irq_ns_q[event_num_i];
  assign channel_event_secure_w  = ~irq_ns_q[event_num_i];
  assign channel_periph_secure_w = ~periph_ns_q[channel_periph_id_i];
  assign offending_channel_ns_w  = channel_ns_i[channel_instr_channel_i];

  // Manager NS (manager_ns_q=1) restrictions (TRM 2.9.2 L1627-L1667):
  //  - DMAGO ns=0 (creating a Secure channel) -> violation.
  //  - DMASEV/DMAWFE to a Secure event (INS=0) -> violation.
  assign manager_dmago_secure_violation_o =
           manager_ns_q & dmago_pulse_i & ~dmago_ns_i;
  assign manager_event_secure_violation_o =
           manager_ns_q & (dmasev_pulse_i | dmawfe_pulse_i) & manager_event_secure_w;

  // Channel NS (CNS=1) restrictions (TRM 2.9.4 L1694-L1771):
  //  - DMASEV/DMAWFE to a Secure event (INS=0) -> violation.
  //  - DMAWFP/DMALDP/DMASTP/DMAFLUSHP to a Secure peripheral (PNS=0) -> violation.
  assign channel_event_secure_violation_o =
           offending_channel_ns_w & channel_event_pulse_i & channel_event_secure_w;
  assign channel_periph_secure_violation_o =
           offending_channel_ns_w & channel_periph_pulse_i & channel_periph_secure_w;

endmodule
