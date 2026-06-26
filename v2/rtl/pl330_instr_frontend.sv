module pl330_instr_frontend (
  input  logic        aclk,
  input  logic        aresetn,
  input  logic        debug_issue_valid_i,
  input  logic [1:0]  debug_issue_cmd_i,
  input  logic [31:0] debug_inst0_i,
  input  logic [31:0] debug_inst1_i,
  // Wave E6 (additive): autonomous instruction-fetch issue input. This is a
  // strict MUX PEER of the debug-issue path at the decode INPUT. The debug path
  // retains priority (a debug issue always wins this cycle), so when no
  // autonomous fetch is active (fetch_issue_valid_i LOW) every decode input is
  // bit-identical to the debug-only design and all prior debug-issue closures
  // reproduce byte-for-byte. NO decode_* assign and NO registered output is
  // changed; only the SOURCE of instr_byte0_w/instr_byte1_w/instr_imm32_w plus
  // the thread/channel/valid steering is muxed.
  input  logic        fetch_issue_valid_i,
  input  logic [31:0] fetch_inst0_i,
  input  logic [31:0] fetch_inst1_i,
  input  logic        fetch_thread_is_manager_i,
  input  logic [2:0]  fetch_channel_i,
  output logic        fetch_issue_accept_o,
  output logic        fetch_decoded_valid_o,
  // Wave E7 (additive): registered "the instruction accepted this cycle was
  // sourced from the autonomous fetch engine" qualifier, aligned with the
  // registered decode pulses (dma*_pulse_o, load_req_pulse_o, store_req_pulse_o)
  // so the channel thread can advance its CPCn past DMALD/DMAST in fetch mode
  // WITHOUT touching the debug-issue path. In every debug-only scenario
  // use_fetch_w is LOW, so this output is constant 0 and the channel-thread
  // fetch-advance block is dormant (bit-identical to the prior closures).
  output logic        fetch_executed_o,
  output logic        debug_busy_o,
  output logic        debug_accept_pulse_o,
  output logic [31:0] last_debug_inst0_o,
  output logic [31:0] last_debug_inst1_o,
  output logic        decoded_valid_o,
  output logic        decoded_manager_thread_o,
  output logic [2:0]  decoded_debug_channel_o,
  output logic        dmago_pulse_o,
  output logic [2:0]  dmago_channel_o,
  output logic        dmago_ns_o,
  output logic [31:0] dmago_pc_o,
  output logic        dmaend_pulse_o,
  output logic        dmakill_pulse_o,
  output logic        dmasev_pulse_o,
  output logic        dmawfe_pulse_o,
  output logic [4:0]  event_num_o,
  output logic        dmamov_pulse_o,
  output logic [2:0]  dmamov_rd_o,
  output logic [31:0] dmamov_imm_o,
  output logic        dmalp_pulse_o,
  output logic        dmalp_lc_sel_o,
  output logic [7:0]  dmalp_iterations_o,
  output logic        dmaaddh_pulse_o,
  output logic        dmaadnh_pulse_o,
  output logic        dmaadd_ra_o,
  output logic [31:0] dmaadd_value_o,
  output logic        dmalpend_pulse_o,
  output logic        dmalpend_lc_sel_o,
  output logic        dmalpend_nf_o,
  output logic        dmalpend_bs_o,
  output logic        dmalpend_x_o,
  output logic [7:0]  dmalpend_backjump_o,
  output logic        dmarmb_pulse_o,
  output logic        dmawmb_pulse_o,
  // Wave E2 peripheral-instruction decode outputs (additive; the E1-owned
  // DMALPEND/DMARMB/DMAWMB decode is untouched).
  output logic        dmawfp_pulse_o,
  output logic        dmawfp_bs_o,
  output logic        dmawfp_p_o,
  output logic [4:0]  dmawfp_periph_o,
  output logic        dmaldp_pulse_o,
  output logic        dmaldp_bs_o,
  output logic [4:0]  dmaldp_periph_o,
  output logic        dmastp_pulse_o,
  output logic        dmastp_bs_o,
  output logic [4:0]  dmastp_periph_o,
  output logic        dmaflushp_pulse_o,
  output logic [4:0]  dmaflushp_periph_o,
  output logic        dmald_bs_o,
  output logic        dmald_x_o,
  output logic        dmast_bs_o,
  output logic        dmast_x_o,
  output logic        dmanop_pulse_o,
  output logic        load_req_pulse_o,
  output logic        store_req_pulse_o,
  output logic        store_zero_pulse_o,
  output logic [31:0] event_set_o,
  output logic        unsupported_instr_fault_o,
  output logic        unsupported_instr_manager_o,
  output logic [2:0]  unsupported_instr_channel_o
);

  localparam [7:0] OPC_DMAEND = 8'h00;
  localparam [7:0] OPC_DMAKILL = 8'h01;
  localparam [7:0] OPC_DMASTZ = 8'h0C;
  localparam [7:0] OPC_DMARMB = 8'h12;
  localparam [7:0] OPC_DMAWMB = 8'h13;
  localparam [7:0] OPC_DMANOP = 8'h18;
  localparam [7:0] OPC_DMASEV = 8'h34;
  localparam [7:0] OPC_DMAFLUSHP = 8'h35;
  localparam [7:0] OPC_DMAWFE = 8'h36;
  localparam [7:0] OPC_DMAMOV = 8'hBC;

  wire        debug_execute_w;
  wire        accept_w;
  wire        debug_thread_channel_w;
  wire [2:0]  debug_channel_w;
  wire [7:0]  instr_byte0_w;
  wire [7:0]  instr_byte1_w;
  wire [31:0] instr_imm32_w;
  wire        decode_dmago_w;
  wire        decode_dmalp_w;
  wire        decode_dmasev_w;
  wire        decode_dmawfe_w;
  wire        decode_dmamov_w;
  wire        decode_dmaend_w;
  wire        decode_dmakill_w;
  wire        decode_dmaaddh_w;
  wire        decode_dmaadnh_w;
  wire        decode_dmald_w;
  wire        decode_dmaldp_w;
  wire        decode_dmast_w;
  wire        decode_dmastp_w;
  wire        decode_dmastz_w;
  wire        decode_dmaflushp_w;
  wire        decode_dmalpend_w;
  wire        decode_dmanop_w;
  wire        decode_dmarmb_w;
  wire        decode_dmawfp_w;
  wire        decode_dmawmb_w;
  wire        supported_thread_w;
  wire        defined_instr_w;
  wire        unsupported_thread_w;
  wire [4:0]  decoded_event_w;
  wire [31:0] decoded_event_mask_w;
  wire [31:0] dmaadd_positive_value_w;
  wire [31:0] dmaadd_negative_value_w;

  // Wave E6 MUX-peer source select. Debug-issue keeps strict priority: a debug
  // issue (debug_issue_valid_i) always wins, so use_fetch_w is HIGH only when
  // the debug port is idle and an autonomous fetch is presenting an instruction.
  // When use_fetch_w is LOW (every debug-only scenario) all *_src wires equal
  // the original debug-sourced values, so the decode is bit-identical.
  wire        use_fetch_w;
  wire [31:0] inst0_src_w;
  wire [31:0] inst1_src_w;
  wire        issue_valid_src_w;
  wire        thread_channel_src_w;
  wire [2:0]  channel_src_w;
  assign use_fetch_w          = fetch_issue_valid_i & !debug_issue_valid_i;
  assign inst0_src_w          = use_fetch_w ? fetch_inst0_i : debug_inst0_i;
  assign inst1_src_w          = use_fetch_w ? fetch_inst1_i : debug_inst1_i;
  // For an autonomous fetch the issue is always an "execute" of a valid
  // instruction word; the debug command code path is bypassed.
  assign issue_valid_src_w    = use_fetch_w ? 1'b1 : debug_issue_valid_i;
  // Manager/channel steering: debug uses inst0[0]=channel-bit and inst0[10:8]=
  // channel id; the fetch path carries them explicitly from the owning thread.
  assign thread_channel_src_w = use_fetch_w ? !fetch_thread_is_manager_i : debug_inst0_i[0];
  assign channel_src_w        = use_fetch_w ? fetch_channel_i : debug_inst0_i[10:8];

  assign debug_execute_w        = use_fetch_w ? 1'b1 : (debug_issue_cmd_i == 2'b00);
  assign accept_w               = issue_valid_src_w & debug_execute_w & !debug_busy_o;
  assign debug_thread_channel_w = thread_channel_src_w;
  assign debug_channel_w        = channel_src_w;
  assign instr_byte0_w          = inst0_src_w[23:16];
  assign instr_byte1_w          = inst0_src_w[31:24];
  assign instr_imm32_w          = inst1_src_w;
  // Autonomous-fetch handshake: accept the presented instruction this cycle.
  assign fetch_issue_accept_o   = use_fetch_w & debug_execute_w & !debug_busy_o;
  assign fetch_decoded_valid_o  = decoded_valid_o & use_fetch_w;
  assign decode_dmago_w         = (instr_byte0_w[7:2] == 6'b101000) & (instr_byte0_w[0] == 1'b0) & (instr_byte1_w[7:3] == 5'b00000);
  assign decode_dmalp_w         = (instr_byte0_w[7:2] == 6'b001000) & (instr_byte0_w[0] == 1'b0);
  assign decode_dmasev_w        = (instr_byte0_w == OPC_DMASEV) & (instr_byte1_w[2:0] == 3'b000);
  assign decode_dmawfe_w        = (instr_byte0_w == OPC_DMAWFE) & (instr_byte1_w[2] == 1'b0) & (instr_byte1_w[0] == 1'b0);
  assign decode_dmamov_w        = (instr_byte0_w == OPC_DMAMOV) & (instr_byte1_w[7:3] == 5'b00000);
  assign decode_dmaend_w        = (instr_byte0_w == OPC_DMAEND);
  assign decode_dmakill_w       = (instr_byte0_w == OPC_DMAKILL);
  assign decode_dmaaddh_w       = (instr_byte0_w[7:2] == 6'b010101) & (instr_byte0_w[0] == 1'b0);
  assign decode_dmaadnh_w       = (instr_byte0_w[7:2] == 6'b010111) & (instr_byte0_w[0] == 1'b0);
  assign decode_dmald_w         = (instr_byte0_w[7:3] == 5'b00000) & (instr_byte0_w[2] == 1'b1);
  assign decode_dmaldp_w        = (instr_byte0_w[7:2] == 6'b001001) & (instr_byte0_w[0] == 1'b1);
  assign decode_dmast_w         = (instr_byte0_w[7:3] == 5'b00001) & (instr_byte0_w[2] == 1'b0);
  assign decode_dmastp_w        = (instr_byte0_w[7:2] == 6'b001010) & (instr_byte0_w[0] == 1'b1);
  assign decode_dmastz_w        = (instr_byte0_w == OPC_DMASTZ);
  assign decode_dmaflushp_w     = (instr_byte0_w == OPC_DMAFLUSHP);
  assign decode_dmalpend_w      = (instr_byte0_w[7:5] == 3'b001) & (instr_byte0_w[3] == 1'b1);
  assign decode_dmanop_w        = (instr_byte0_w == OPC_DMANOP);
  assign decode_dmarmb_w        = (instr_byte0_w == OPC_DMARMB);
  assign decode_dmawfp_w        = (instr_byte0_w[7:2] == 6'b001100);
  assign decode_dmawmb_w        = (instr_byte0_w == OPC_DMAWMB);
  assign supported_thread_w     = (decode_dmago_w & !debug_thread_channel_w) |
                                  decode_dmaend_w |
                                  decode_dmakill_w |
                                  decode_dmasev_w |
                                  decode_dmawfe_w |
                                  decode_dmanop_w |
                                  (debug_thread_channel_w & (decode_dmamov_w |
                                                             decode_dmalp_w |
                                                             decode_dmalpend_w |
                                                             decode_dmaaddh_w |
                                                             decode_dmaadnh_w |
                                                             decode_dmald_w |
                                                             decode_dmast_w |
                                                             decode_dmastz_w |
                                                             decode_dmarmb_w |
                                                             decode_dmawmb_w |
                                                             // Wave E2 peripheral instructions
                                                             // are valid channel-thread ops
                                                             // (TRM 4.3.4/4.3.8/4.3.17/4.3.20).
                                                             decode_dmawfp_w |
                                                             decode_dmaldp_w |
                                                             decode_dmastp_w |
                                                             decode_dmaflushp_w));
  assign defined_instr_w        = supported_thread_w |
                                  decode_dmaflushp_w |
                                  decode_dmaldp_w |
                                  decode_dmalpend_w |
                                  decode_dmarmb_w |
                                  decode_dmastp_w |
                                  decode_dmawfp_w |
                                  decode_dmawmb_w;
  assign unsupported_thread_w   = (defined_instr_w & !supported_thread_w) | !defined_instr_w;
  assign decoded_event_w        = instr_byte1_w[7:3];
  assign decoded_event_mask_w   = 32'h00000001 << decoded_event_w;
  // Wave E6: source the DMAADDH/DMAADNH 16-bit immediate from the muxed
  // instruction word (inst1_src_w == debug_inst1_i when no autonomous fetch is
  // active, so debug behavior is bit-identical).
  assign dmaadd_positive_value_w = {16'h0000, inst1_src_w[7:0], instr_byte1_w};
  assign dmaadd_negative_value_w = {16'hFFFF, inst1_src_w[7:0], instr_byte1_w};

  // OAG_CONTRACT: CONTRACT_PL330_APB_DEBUG_INSTRUCTION_ISSUE_64CE94
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAADDH_DE60F0
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAADNH_0FA24A
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAGO_C8BF71
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAEND_AB1F8B
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAFLUSHP_CC569F
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAKILL_BC113A
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAMOV_6F7465
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMASEV_1BFDD3
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAWFE_8D599D
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALP_63C1AD
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALD_S_B_B1A653
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALDP_S_B_E7556F
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALPEND_S_B_4E0950
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMALPFE_6D04B4
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMANOP_25126A
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMARMB_7FFB20
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAST_S_B_5C652C
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMASTP_S_B_A3B784
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMASTZ_A8527D
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAWFP_9D50C8
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAWMB_E3B3DA
  // OAG_CONTRACT: CONTRACT_PL330_ASSEMBLER_DIRECTIVE_DCD_206D95
  // OAG_CONTRACT: CONTRACT_PL330_ASSEMBLER_DIRECTIVE_DCB_28E85D
  // OAG_CONTRACT: CONTRACT_PL330_ASSEMBLER_DIRECTIVE_DMALP_512A72
  // OAG_CONTRACT: CONTRACT_PL330_ASSEMBLER_DIRECTIVE_DMALPFE_B40584
  // OAG_CONTRACT: CONTRACT_PL330_ASSEMBLER_DIRECTIVE_DMAMOV_CCR_4E281F
  // OAG_REQUIREMENT: REQ_PL330_INSTRUCTION_CACHE_LATENCY
  // OAG_OBLIGATION: OBL_PL330_INSTRUCTION_CACHE_LATENCY_5E8D2A
  // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_CACHE_LATENCY_5E8D2A
  // OAG_BEHAVIOR_REF: behavior_model.requirements.instruction_cache_latency_5e8d2a
  // OAG_CYCLE_REF: cycle_rules.pl330_instr_frontend.instruction_cache_latency_5e8d2a
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      debug_busy_o         <= 1'b0;
      debug_accept_pulse_o <= 1'b0;
      fetch_executed_o     <= 1'b0;
      last_debug_inst0_o   <= 32'h00000000;
      last_debug_inst1_o   <= 32'h00000000;
      decoded_valid_o      <= 1'b0;
      decoded_manager_thread_o <= 1'b0;
      decoded_debug_channel_o  <= 3'b000;
      dmago_pulse_o        <= 1'b0;
      dmago_channel_o      <= 3'b000;
      dmago_ns_o           <= 1'b0;
      dmago_pc_o           <= 32'h00000000;
      dmaend_pulse_o       <= 1'b0;
      dmakill_pulse_o      <= 1'b0;
      dmasev_pulse_o       <= 1'b0;
      dmawfe_pulse_o       <= 1'b0;
      event_num_o          <= 5'b00000;
      dmamov_pulse_o       <= 1'b0;
      dmamov_rd_o          <= 3'b000;
      dmamov_imm_o         <= 32'h00000000;
      dmalp_pulse_o        <= 1'b0;
      dmalp_lc_sel_o       <= 1'b0;
      dmalp_iterations_o   <= 8'h00;
      dmaaddh_pulse_o      <= 1'b0;
      dmaadnh_pulse_o      <= 1'b0;
      dmaadd_ra_o          <= 1'b0;
      dmaadd_value_o       <= 32'h00000000;
      dmalpend_pulse_o     <= 1'b0;
      dmalpend_lc_sel_o    <= 1'b0;
      dmalpend_nf_o        <= 1'b0;
      dmalpend_bs_o        <= 1'b0;
      dmalpend_x_o         <= 1'b0;
      dmalpend_backjump_o  <= 8'h00;
      dmarmb_pulse_o       <= 1'b0;
      dmawmb_pulse_o       <= 1'b0;
      dmawfp_pulse_o       <= 1'b0;
      dmawfp_bs_o          <= 1'b0;
      dmawfp_p_o           <= 1'b0;
      dmawfp_periph_o      <= 5'b00000;
      dmaldp_pulse_o       <= 1'b0;
      dmaldp_bs_o          <= 1'b0;
      dmaldp_periph_o      <= 5'b00000;
      dmastp_pulse_o       <= 1'b0;
      dmastp_bs_o          <= 1'b0;
      dmastp_periph_o      <= 5'b00000;
      dmaflushp_pulse_o    <= 1'b0;
      dmaflushp_periph_o   <= 5'b00000;
      dmald_bs_o           <= 1'b0;
      dmald_x_o            <= 1'b0;
      dmast_bs_o           <= 1'b0;
      dmast_x_o            <= 1'b0;
      dmanop_pulse_o       <= 1'b0;
      load_req_pulse_o     <= 1'b0;
      store_req_pulse_o    <= 1'b0;
      store_zero_pulse_o   <= 1'b0;
      event_set_o          <= 32'h00000000;
      unsupported_instr_fault_o   <= 1'b0;
      unsupported_instr_manager_o <= 1'b0;
      unsupported_instr_channel_o <= 3'b000;
    end else begin
      debug_accept_pulse_o <= accept_w;
      debug_busy_o         <= accept_w;
      // Wave E7 (additive): register whether the accepted instruction came from
      // the autonomous fetch engine, aligned with the decode pulses below. LOW
      // for every debug-issue (use_fetch_w LOW), so debug behavior is unchanged.
      fetch_executed_o     <= accept_w & use_fetch_w;
      decoded_valid_o      <= accept_w & !unsupported_thread_w;
      dmago_pulse_o        <= 1'b0;
      dmaend_pulse_o       <= 1'b0;
      dmakill_pulse_o      <= 1'b0;
      dmasev_pulse_o       <= 1'b0;
      dmawfe_pulse_o       <= 1'b0;
      dmamov_pulse_o       <= 1'b0;
      dmalp_pulse_o        <= 1'b0;
      dmaaddh_pulse_o      <= 1'b0;
      dmaadnh_pulse_o      <= 1'b0;
      dmalpend_pulse_o     <= 1'b0;
      dmarmb_pulse_o       <= 1'b0;
      dmawmb_pulse_o       <= 1'b0;
      dmawfp_pulse_o       <= 1'b0;
      dmaldp_pulse_o       <= 1'b0;
      dmastp_pulse_o       <= 1'b0;
      dmaflushp_pulse_o    <= 1'b0;
      dmanop_pulse_o       <= 1'b0;
      load_req_pulse_o     <= 1'b0;
      store_req_pulse_o    <= 1'b0;
      store_zero_pulse_o   <= 1'b0;
      event_set_o          <= 32'h00000000;
      unsupported_instr_fault_o <= 1'b0;

      if (accept_w) begin
        last_debug_inst0_o <= debug_inst0_i;
        last_debug_inst1_o <= debug_inst1_i;
        decoded_manager_thread_o <= !debug_thread_channel_w;
        decoded_debug_channel_o  <= debug_channel_w;
        dmago_channel_o          <= instr_byte1_w[2:0];
        dmago_ns_o               <= instr_byte0_w[1];
        dmago_pc_o               <= instr_imm32_w;
        event_num_o              <= decoded_event_w;
        dmamov_rd_o              <= instr_byte1_w[2:0];
        dmamov_imm_o             <= instr_imm32_w;
        dmalp_lc_sel_o           <= instr_byte0_w[1];
        dmalp_iterations_o       <= instr_byte1_w;
        dmaadd_ra_o              <= instr_byte0_w[1];
        dmaadd_value_o           <= decode_dmaadnh_w ? dmaadd_negative_value_w : dmaadd_positive_value_w;
        dmalpend_lc_sel_o        <= instr_byte0_w[2];
        dmalpend_nf_o            <= instr_byte0_w[4];
        dmalpend_bs_o            <= instr_byte0_w[1];
        dmalpend_x_o             <= instr_byte0_w[0];
        dmalpend_backjump_o      <= instr_byte1_w;
        unsupported_instr_manager_o <= !debug_thread_channel_w;
        unsupported_instr_channel_o <= debug_channel_w;
        unsupported_instr_fault_o   <= unsupported_thread_w;
        dmago_pulse_o            <= decode_dmago_w & !debug_thread_channel_w & !unsupported_thread_w;
        dmaend_pulse_o           <= decode_dmaend_w & !unsupported_thread_w;
        dmakill_pulse_o          <= decode_dmakill_w & !unsupported_thread_w;
        dmasev_pulse_o           <= decode_dmasev_w & !unsupported_thread_w;
        dmawfe_pulse_o           <= decode_dmawfe_w & !unsupported_thread_w;
        dmamov_pulse_o           <= decode_dmamov_w & debug_thread_channel_w & !unsupported_thread_w;
        dmalp_pulse_o            <= decode_dmalp_w & debug_thread_channel_w & !unsupported_thread_w;
        dmaaddh_pulse_o          <= decode_dmaaddh_w & debug_thread_channel_w & !unsupported_thread_w;
        dmaadnh_pulse_o          <= decode_dmaadnh_w & debug_thread_channel_w & !unsupported_thread_w;
        dmalpend_pulse_o         <= decode_dmalpend_w & debug_thread_channel_w & !unsupported_thread_w;
        dmarmb_pulse_o           <= decode_dmarmb_w & debug_thread_channel_w & !unsupported_thread_w;
        dmawmb_pulse_o           <= decode_dmawmb_w & debug_thread_channel_w & !unsupported_thread_w;
        // Wave E2 peripheral-instruction decode (TRM Fig 4-4/4-8/4-16/4-19).
        // periph[4:0] = instr_byte1_w[7:3] for all four; bs/p/x from byte0.
        dmawfp_pulse_o           <= decode_dmawfp_w & debug_thread_channel_w & !unsupported_thread_w;
        dmawfp_bs_o              <= instr_byte0_w[1];
        dmawfp_p_o               <= instr_byte0_w[0];
        dmawfp_periph_o          <= instr_byte1_w[7:3];
        dmaldp_pulse_o           <= decode_dmaldp_w & debug_thread_channel_w & !unsupported_thread_w;
        dmaldp_bs_o              <= instr_byte0_w[1];
        dmaldp_periph_o          <= instr_byte1_w[7:3];
        dmastp_pulse_o           <= decode_dmastp_w & debug_thread_channel_w & !unsupported_thread_w;
        dmastp_bs_o              <= instr_byte0_w[1];
        dmastp_periph_o          <= instr_byte1_w[7:3];
        dmaflushp_pulse_o        <= decode_dmaflushp_w & debug_thread_channel_w & !unsupported_thread_w;
        dmaflushp_periph_o       <= instr_byte1_w[7:3];
        // DMALD/DMAST conditional-suffix bits (TRM Fig 4-7/4-15 byte0[1]=bs,[0]=x)
        dmald_bs_o               <= instr_byte0_w[1];
        dmald_x_o                <= instr_byte0_w[0];
        dmast_bs_o               <= instr_byte0_w[1];
        dmast_x_o                <= instr_byte0_w[0];
        dmanop_pulse_o           <= decode_dmanop_w & !unsupported_thread_w;
        load_req_pulse_o         <= decode_dmald_w & debug_thread_channel_w & !unsupported_thread_w;
        store_req_pulse_o        <= decode_dmast_w & debug_thread_channel_w & !unsupported_thread_w;
        store_zero_pulse_o       <= decode_dmastz_w & debug_thread_channel_w & !unsupported_thread_w;
        if (decode_dmasev_w & !unsupported_thread_w) begin
          event_set_o <= decoded_event_mask_w;
        end
      end
    end
  end

endmodule
