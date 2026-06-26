module pl330_apb_regblock #(
  parameter DATA_WIDTH = 32,
  parameter ICACHE_LINES = 4,
  parameter ICACHE_LINE_BYTES = 16,
  parameter READ_QUEUE_DEPTH = 2,
  parameter WRITE_QUEUE_DEPTH = 2,
  parameter READ_ISSUING_CAP = 1,
  parameter WRITE_ISSUING_CAP = 1,
  parameter DATA_BUFFER_DEPTH = 4
) (
  input  logic        aclk,
  input  logic        aresetn,
  input  logic        pclken,
  input  logic [31:0] paddr,
  input  logic        penable,
  output logic [31:0] prdata,
  output logic        pready,
  input  logic        psel,
  input  logic [31:0] pwdata,
  input  logic        pwrite,
  input  logic [31:0] spaddr,
  input  logic        spenable,
  output logic [31:0] sprdata,
  output logic        spready,
  input  logic        spsel,
  input  logic [31:0] spwdata,
  input  logic        spwrite,
  input  logic        manager_ns_q,
  input  logic        boot_from_pc_q,
  input  logic [31:0] boot_addr_q,
  input  logic [31:0] irq_ns_q,
  input  logic [31:0] periph_ns_q,
  input  logic [3:0]  manager_state_i,
  input  logic [4:0]  manager_wakeup_event_i,
  input  logic [31:0] manager_pc_i,
  input  logic [31:0] channel_status_flat_i,
  input  logic [255:0] channel_pc_flat_i,
  input  logic [255:0] source_addr_flat_i,
  input  logic [255:0] dest_addr_flat_i,
  input  logic [255:0] channel_control_flat_i,
  input  logic [255:0] loop_counter0_flat_i,
  input  logic [255:0] loop_counter1_flat_i,
  input  logic [31:0] event_raw_status_i,
  input  logic [31:0] irq_status_i,
  input  logic [31:0] fault_status_manager_i,
  input  logic [31:0] fault_status_channel_i,
  input  logic [31:0] fault_type_manager_i,
  input  logic [255:0] fault_type_channel_flat_i,
  input  logic        debug_busy_i,
  output logic [31:0] int_enable_q,
  output logic [31:0] int_clear_pulse_q,
  output logic [31:0] debug_inst0_q,
  output logic [31:0] debug_inst1_q,
  output logic        debug_cmd_valid_q,
  output logic        debug_cmd_secure_q,
  output logic [1:0]  debug_cmd_q,
  output logic        watchdog_irq_only_q
);

  localparam [11:0] ADDR_DSR       = 12'h000;
  localparam [11:0] ADDR_DPC       = 12'h004;
  localparam [11:0] ADDR_INTEN     = 12'h020;
  localparam [11:0] ADDR_INT_RIS   = 12'h024;
  localparam [11:0] ADDR_INTMIS    = 12'h028;
  localparam [11:0] ADDR_INTCLR    = 12'h02C;
  localparam [11:0] ADDR_FSRD      = 12'h030;
  localparam [11:0] ADDR_FSRC      = 12'h034;
  localparam [11:0] ADDR_FTRD      = 12'h038;
  localparam [11:0] ADDR_DBGSTATUS = 12'hD00;
  localparam [11:0] ADDR_DBGCMD    = 12'hD04;
  localparam [11:0] ADDR_DBGINST0  = 12'hD08;
  localparam [11:0] ADDR_DBGINST1  = 12'hD0C;
  localparam [11:0] ADDR_CR0       = 12'hE00;
  localparam [11:0] ADDR_CR1       = 12'hE04;
  localparam [11:0] ADDR_CR2       = 12'hE08;
  localparam [11:0] ADDR_CR3       = 12'hE0C;
  localparam [11:0] ADDR_CR4       = 12'hE10;
  localparam [11:0] ADDR_CRD       = 12'hE14;
  localparam [11:0] ADDR_WD        = 12'hE80;

  localparam [4:0] NUM_EVENTS_M1 = 5'd31;
  localparam [4:0] NUM_PERIPH_M1 = 5'd31;
  localparam [2:0] NUM_CHNLS_M1  = 3'd7;
  localparam [2:0] DATA_WIDTH_CODE = (DATA_WIDTH == 128) ? 3'b100 :
                                     (DATA_WIDTH == 64)  ? 3'b011 :
                                     (DATA_WIDTH == 32)  ? 3'b010 : 3'b000;
  localparam [2:0] ICACHE_LEN_CODE = (ICACHE_LINE_BYTES == 32) ? 3'b101 :
                                     (ICACHE_LINE_BYTES == 16) ? 3'b100 :
                                     (ICACHE_LINE_BYTES == 8)  ? 3'b011 :
                                     (ICACHE_LINE_BYTES == 4)  ? 3'b010 : 3'b000;
  localparam [3:0] ICACHE_LINES_M1 = ICACHE_LINES[3:0] - 4'd1;
  localparam [9:0] DATA_BUFFER_M1  = DATA_BUFFER_DEPTH[9:0] - 10'd1;
  localparam [3:0] RD_QUEUE_M1     = READ_QUEUE_DEPTH[3:0] - 4'd1;
  localparam [3:0] WR_QUEUE_M1     = WRITE_QUEUE_DEPTH[3:0] - 4'd1;
  localparam [2:0] RD_CAP_M1       = READ_ISSUING_CAP[2:0] - 3'd1;
  localparam [2:0] WR_CAP_M1       = WRITE_ISSUING_CAP[2:0] - 3'd1;

  wire secure_write;
  wire nonsecure_write;
  logic [31:0] p_read_csr_r;
  logic [31:0] sp_read_csr_r;

  // OAG_REQUIREMENT: REQ_PL330_SIGNAL_GROUP_A_3_1_A_3_1_NON_SECURE_APB_INTERFACE_SIGNALS
  // OAG_OBLIGATION: OBL_PL330_SIGNAL_GROUP_A_3_1_A_3_1_NON_SECURE_APB_INTERFACE_SIGN_4E333F
  // OAG_CONTRACT: CONTRACT_PL330_SIGNAL_GROUP_A_3_1_A_3_1_NON_SECURE_APB_INTERFACE_SIGN_4E333F
  // OAG_BEHAVIOR_REF: behavior_model.requirements.signal_group_a_3_1_a_3_1_non_secure_apb_interface_sign_4e333f
  // OAG_CYCLE_REF: cycle_rules.pl330_apb_regblock.signal_group_a_3_1_a_3_1_non_secure_apb_interface_sign_4e333f
  // OAG_REQUIREMENT: REQ_PL330_SIGNAL_GROUP_A_3_2_A_3_2_SECURE_APB_INTERFACE_SIGNALS
  // OAG_OBLIGATION: OBL_PL330_SIGNAL_GROUP_A_3_2_A_3_2_SECURE_APB_INTERFACE_SIGNALS_1BF506
  // OAG_CONTRACT: CONTRACT_PL330_SIGNAL_GROUP_A_3_2_A_3_2_SECURE_APB_INTERFACE_SIGNALS_1BF506
  // OAG_BEHAVIOR_REF: behavior_model.requirements.signal_group_a_3_2_a_3_2_secure_apb_interface_signals_1bf506
  // OAG_CYCLE_REF: cycle_rules.pl330_apb_regblock.signal_group_a_3_2_a_3_2_secure_apb_interface_signals_1bf506
  assign secure_write    = spsel & spenable & spwrite & pclken;
  assign nonsecure_write = psel & penable & pwrite & pclken & manager_ns_q;
  assign pready          = pclken;
  assign spready         = pclken;
  assign prdata          = (psel & !pwrite & manager_ns_q) ? p_read_csr_r : 32'h00000000;
  assign sprdata         = (spsel & !spwrite) ? sp_read_csr_r : 32'h00000000;

  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_MAP_SECTIONS_DB7287
  // OAG_CONTRACT: CONTRACT_PL330_PROGRAMMER_MODEL_GENERAL_BA0ABA
  // OAG_CONTRACT: CONTRACT_PL330_APB_SECURE_NONSECURE_ACCESS_7F1914
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_DMA_MANAGER_STATUS_REGISTER_34297B
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_DMA_PROGRAM_COUNTER_REGISTER_76A5B3
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_INTERRUPT_ENABLE_REGISTER_9485CA
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_EVENT_INTERRUPT_RAW_STATUS_REGISTER_B505D1
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_INTERRUPT_STATUS_REGISTER_7BCC15
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_INTERRUPT_CLEAR_REGISTER_C74593
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_FAULT_STATUS_DMA_MANAGER_REGISTER_D15251
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_FAULT_STATUS_DMA_CHANNEL_REGISTER_4E40B5
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_FAULT_TYPE_DMA_MANAGER_REGISTER_C9AE8A
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_FAULT_TYPE_DMA_CHANNEL_REGISTERS_29E199
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_CHANNEL_STATUS_REGISTERS_AD488B
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_CHANNEL_PROGRAM_COUNTER_REGISTERS_077487
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_SOURCE_ADDRESS_REGISTERS_F1C2C7
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_DESTINATION_ADDRESS_REGISTERS_742675
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_CHANNEL_CONTROL_REGISTERS_615B74
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_LOOP_COUNTER_0_REGISTERS_BE34BB
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_LOOP_COUNTER_1_REGISTERS_2E15F5
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_DMA_CONFIGURATION_REGISTER_86E525
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_WATCHDOG_REGISTER_6B5B71
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_DEBUG_STATUS_REGISTER_2C8492
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_DEBUG_COMMAND_REGISTER_5783CD
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_DEBUG_INSTRUCTION_0_REGISTER_15E69F
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_DEBUG_INSTRUCTION_1_REGISTER_74B7B2
  // OAG_CONTRACT: CONTRACT_PL330_APB_DEBUG_INSTRUCTION_ISSUE_64CE94
  // OAG_REQUIREMENT: REQ_PL330_MID_CYCLE_REGISTER_UPDATE
  // OAG_OBLIGATION: OBL_PL330_MID_CYCLE_REGISTER_UPDATE_C98848
  // OAG_CONTRACT: CONTRACT_PL330_MID_CYCLE_REGISTER_UPDATE_C98848
  // OAG_BEHAVIOR_REF: behavior_model.requirements.mid_cycle_register_update_c98848
  // OAG_CYCLE_REF: cycle_rules.pl330_apb_regblock.mid_cycle_register_update_c98848
  // OAG_REQUIREMENT: REQ_PL330_REGISTER_PERIPHERAL_IDENTIFICATION_REGISTERS
  // OAG_OBLIGATION: OBL_PL330_REGISTER_PERIPHERAL_IDENTIFICATION_REGISTERS_EB0960
  // OAG_CONTRACT: CONTRACT_PL330_REGISTER_PERIPHERAL_IDENTIFICATION_REGISTERS_EB0960
  // OAG_BEHAVIOR_REF: behavior_model.requirements.register_peripheral_identification_registers_eb0960
  // OAG_CYCLE_REF: cycle_rules.pl330_apb_regblock.register_peripheral_identification_registers_eb0960
  wire [7:0] p_fault_channel_bit_w;
  wire [7:0] sp_fault_channel_bit_w;
  wire [4:0] p_channel_status_bit_w;
  wire [4:0] sp_channel_status_bit_w;
  wire [7:0] p_channel_word_bit_w;
  wire [7:0] sp_channel_word_bit_w;
  wire       p_fault_channel_read_w;
  wire       sp_fault_channel_read_w;
  wire       p_channel_status_read_w;
  wire       sp_channel_status_read_w;
  wire       p_channel_reg_read_w;
  wire       sp_channel_reg_read_w;

  assign p_fault_channel_bit_w = {paddr[4:2], 5'b00000};
  assign sp_fault_channel_bit_w = {spaddr[4:2], 5'b00000};
  assign p_channel_status_bit_w = {paddr[5:3], 2'b00};
  assign sp_channel_status_bit_w = {spaddr[5:3], 2'b00};
  assign p_channel_word_bit_w = {paddr[7:5], 5'b00000};
  assign sp_channel_word_bit_w = {spaddr[7:5], 5'b00000};
  assign p_fault_channel_read_w = (paddr[1:0] == 2'b00) & (paddr[11:5] == 7'b0000010);
  assign sp_fault_channel_read_w = (spaddr[1:0] == 2'b00) & (spaddr[11:5] == 7'b0000010);
  assign p_channel_status_read_w = (paddr[1:0] == 2'b00) & (paddr[11:6] == 6'b000100);
  assign sp_channel_status_read_w = (spaddr[1:0] == 2'b00) & (spaddr[11:6] == 6'b000100);
  assign p_channel_reg_read_w = (paddr[1:0] == 2'b00) & (paddr[11:8] == 4'h4);
  assign sp_channel_reg_read_w = (spaddr[1:0] == 2'b00) & (spaddr[11:8] == 4'h4);

  always @(*) begin
    p_read_csr_r = 32'h00000000;
    if (p_fault_channel_read_w) begin
      p_read_csr_r = fault_type_channel_flat_i[p_fault_channel_bit_w +: 32];
    end else if (p_channel_status_read_w) begin
      if (paddr[2]) begin
        p_read_csr_r = channel_pc_flat_i[p_channel_word_bit_w +: 32];
      end else begin
        p_read_csr_r = {28'h0000000, channel_status_flat_i[p_channel_status_bit_w +: 4]};
      end
    end else if (p_channel_reg_read_w) begin
      case (paddr[4:2])
        3'd0: p_read_csr_r = source_addr_flat_i[p_channel_word_bit_w +: 32];
        3'd1: p_read_csr_r = dest_addr_flat_i[p_channel_word_bit_w +: 32];
        3'd2: p_read_csr_r = channel_control_flat_i[p_channel_word_bit_w +: 32];
        3'd3: p_read_csr_r = loop_counter0_flat_i[p_channel_word_bit_w +: 32];
        3'd4: p_read_csr_r = loop_counter1_flat_i[p_channel_word_bit_w +: 32];
        default: p_read_csr_r = 32'h00000000;
      endcase
    end else begin
      case (paddr[11:0])
        ADDR_DSR:       p_read_csr_r = {22'h000000, manager_ns_q, manager_wakeup_event_i, manager_state_i};
        ADDR_DPC:       p_read_csr_r = manager_pc_i;
        ADDR_INTEN:     p_read_csr_r = int_enable_q;
        ADDR_INT_RIS:   p_read_csr_r = event_raw_status_i;
        ADDR_INTMIS:    p_read_csr_r = irq_status_i;
        ADDR_INTCLR:    p_read_csr_r = 32'h00000000;
        ADDR_FSRD:      p_read_csr_r = fault_status_manager_i;
        ADDR_FSRC:      p_read_csr_r = fault_status_channel_i;
        ADDR_FTRD:      p_read_csr_r = fault_type_manager_i;
        ADDR_DBGSTATUS: p_read_csr_r = {31'h00000000, debug_busy_i};
        ADDR_DBGCMD:    p_read_csr_r = 32'h00000000;
        ADDR_DBGINST0:  p_read_csr_r = debug_inst0_q;
        ADDR_DBGINST1:  p_read_csr_r = debug_inst1_q;
        ADDR_CR0:       p_read_csr_r = {10'h000, NUM_EVENTS_M1, NUM_PERIPH_M1, 5'h00, NUM_CHNLS_M1, 1'b0, manager_ns_q, boot_from_pc_q, 1'b1};
        ADDR_CR1:       p_read_csr_r = {24'h000000, ICACHE_LINES_M1, 1'b0, ICACHE_LEN_CODE};
        ADDR_CR2:       p_read_csr_r = boot_addr_q;
        ADDR_CR3:       p_read_csr_r = irq_ns_q;
        ADDR_CR4:       p_read_csr_r = periph_ns_q;
        ADDR_CRD:       p_read_csr_r = {2'b00, DATA_BUFFER_M1, RD_QUEUE_M1, 1'b0, RD_CAP_M1, WR_QUEUE_M1, 1'b0, WR_CAP_M1, 1'b0, DATA_WIDTH_CODE};
        ADDR_WD:        p_read_csr_r = {31'h00000000, watchdog_irq_only_q};
        12'hFE0:        p_read_csr_r = 32'h00000030;
        12'hFE4:        p_read_csr_r = 32'h00000013;
        12'hFE8:        p_read_csr_r = 32'h00000034;
        12'hFEC:        p_read_csr_r = 32'h00000000;
        12'hFF0:        p_read_csr_r = 32'h0000000D;
        12'hFF4:        p_read_csr_r = 32'h000000F0;
        12'hFF8:        p_read_csr_r = 32'h00000005;
        12'hFFC:        p_read_csr_r = 32'h000000B1;
        default:        p_read_csr_r = 32'h00000000;
      endcase
    end
  end

  always @(*) begin
    sp_read_csr_r = 32'h00000000;
    if (sp_fault_channel_read_w) begin
      sp_read_csr_r = fault_type_channel_flat_i[sp_fault_channel_bit_w +: 32];
    end else if (sp_channel_status_read_w) begin
      if (spaddr[2]) begin
        sp_read_csr_r = channel_pc_flat_i[sp_channel_word_bit_w +: 32];
      end else begin
        sp_read_csr_r = {28'h0000000, channel_status_flat_i[sp_channel_status_bit_w +: 4]};
      end
    end else if (sp_channel_reg_read_w) begin
      case (spaddr[4:2])
        3'd0: sp_read_csr_r = source_addr_flat_i[sp_channel_word_bit_w +: 32];
        3'd1: sp_read_csr_r = dest_addr_flat_i[sp_channel_word_bit_w +: 32];
        3'd2: sp_read_csr_r = channel_control_flat_i[sp_channel_word_bit_w +: 32];
        3'd3: sp_read_csr_r = loop_counter0_flat_i[sp_channel_word_bit_w +: 32];
        3'd4: sp_read_csr_r = loop_counter1_flat_i[sp_channel_word_bit_w +: 32];
        default: sp_read_csr_r = 32'h00000000;
      endcase
    end else begin
      case (spaddr[11:0])
        ADDR_DSR:       sp_read_csr_r = {22'h000000, manager_ns_q, manager_wakeup_event_i, manager_state_i};
        ADDR_DPC:       sp_read_csr_r = manager_pc_i;
        ADDR_INTEN:     sp_read_csr_r = int_enable_q;
        ADDR_INT_RIS:   sp_read_csr_r = event_raw_status_i;
        ADDR_INTMIS:    sp_read_csr_r = irq_status_i;
        ADDR_INTCLR:    sp_read_csr_r = 32'h00000000;
        ADDR_FSRD:      sp_read_csr_r = fault_status_manager_i;
        ADDR_FSRC:      sp_read_csr_r = fault_status_channel_i;
        ADDR_FTRD:      sp_read_csr_r = fault_type_manager_i;
        ADDR_DBGSTATUS: sp_read_csr_r = {31'h00000000, debug_busy_i};
        ADDR_DBGCMD:    sp_read_csr_r = 32'h00000000;
        ADDR_DBGINST0:  sp_read_csr_r = debug_inst0_q;
        ADDR_DBGINST1:  sp_read_csr_r = debug_inst1_q;
        ADDR_CR0:       sp_read_csr_r = {10'h000, NUM_EVENTS_M1, NUM_PERIPH_M1, 5'h00, NUM_CHNLS_M1, 1'b0, manager_ns_q, boot_from_pc_q, 1'b1};
        ADDR_CR1:       sp_read_csr_r = {24'h000000, ICACHE_LINES_M1, 1'b0, ICACHE_LEN_CODE};
        ADDR_CR2:       sp_read_csr_r = boot_addr_q;
        ADDR_CR3:       sp_read_csr_r = irq_ns_q;
        ADDR_CR4:       sp_read_csr_r = periph_ns_q;
        ADDR_CRD:       sp_read_csr_r = {2'b00, DATA_BUFFER_M1, RD_QUEUE_M1, 1'b0, RD_CAP_M1, WR_QUEUE_M1, 1'b0, WR_CAP_M1, 1'b0, DATA_WIDTH_CODE};
        ADDR_WD:        sp_read_csr_r = {31'h00000000, watchdog_irq_only_q};
        12'hFE0:        sp_read_csr_r = 32'h00000030;
        12'hFE4:        sp_read_csr_r = 32'h00000013;
        12'hFE8:        sp_read_csr_r = 32'h00000034;
        12'hFEC:        sp_read_csr_r = 32'h00000000;
        12'hFF0:        sp_read_csr_r = 32'h0000000D;
        12'hFF4:        sp_read_csr_r = 32'h000000F0;
        12'hFF8:        sp_read_csr_r = 32'h00000005;
        12'hFFC:        sp_read_csr_r = 32'h000000B1;
        default:        sp_read_csr_r = 32'h00000000;
      endcase
    end
  end

  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      int_enable_q        <= 32'h00000000;
      int_clear_pulse_q   <= 32'h00000000;
      debug_inst0_q       <= 32'h00000000;
      debug_inst1_q       <= 32'h00000000;
      debug_cmd_valid_q   <= 1'b0;
      debug_cmd_secure_q  <= 1'b0;
      debug_cmd_q         <= 2'b00;
      watchdog_irq_only_q <= 1'b0;
    end else begin
      int_clear_pulse_q <= 32'h00000000;
      debug_cmd_valid_q <= 1'b0;
      if (secure_write) begin
        case (spaddr[11:0])
          ADDR_INTEN: begin
            int_enable_q <= spwdata;
          end
          ADDR_INTCLR: begin
            int_clear_pulse_q <= spwdata;
          end
          ADDR_DBGINST0: begin
            debug_inst0_q <= spwdata;
          end
          ADDR_DBGINST1: begin
            debug_inst1_q <= spwdata;
          end
          ADDR_DBGCMD: begin
            if (!debug_busy_i) begin
              debug_cmd_valid_q  <= 1'b1;
              debug_cmd_secure_q <= 1'b1;
              debug_cmd_q        <= spwdata[1:0];
            end
          end
          ADDR_WD: begin
            watchdog_irq_only_q <= spwdata[0];
          end
          default: begin
            int_enable_q <= int_enable_q;
          end
        endcase
      end else if (nonsecure_write) begin
        case (paddr[11:0])
          ADDR_INTEN: begin
            int_enable_q <= pwdata;
          end
          ADDR_INTCLR: begin
            int_clear_pulse_q <= pwdata;
          end
          ADDR_DBGINST0: begin
            debug_inst0_q <= pwdata;
          end
          ADDR_DBGINST1: begin
            debug_inst1_q <= pwdata;
          end
          ADDR_DBGCMD: begin
            if (!debug_busy_i) begin
              debug_cmd_valid_q  <= 1'b1;
              debug_cmd_secure_q <= 1'b0;
              debug_cmd_q        <= pwdata[1:0];
            end
          end
          ADDR_WD: begin
            watchdog_irq_only_q <= pwdata[0];
          end
          default: begin
            int_enable_q <= int_enable_q;
          end
        endcase
      end
    end
  end

endmodule
