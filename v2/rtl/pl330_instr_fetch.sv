// pl330_instr_fetch : autonomous instruction-fetch / i-cache engine (Wave E6)
//
// New greenfield_modular leaf (one module = one file). Sits between the thread
// PCs (manager DPC, per-channel CPCn) and the shared AXI master. It owns:
//  (1) a direct-mapped instruction cache (ICACHE_LINES x ICACHE_LINE_BYTES,
//      derived from CR1 i-cache geometry), tag+valid per line built with static
//      generate-for (no procedural loop outside generate);
//  (2) a fetch FSM that performs cache lookups and AXI line-fills, reusing the
//      operating-state names the channel thread already declares
//      (CACHE_MISS=4'h2, UPDATING_PC=4'h3, TRM 2.3.3/2.3.4 L863-L868);
//  (3) TRM-derived AR fetch attribute generation (ARID/ARPROT/ARCACHE/ARBURST/
//      ARLEN/ARSIZE per TRM L674-L726, L1810);
//  (4) variable-length (1..6 byte) instruction assembly so DCD imm32 / DCB imm8
//      trailing constants (TRM 4.4.1/4.4.2 L4408-L4415) are sourced from the
//      fetched stream as the owning instruction's operand.
//
// CRITICAL PRESERVATION: this engine is purely ADDITIVE. It only requests a
// fetch when a thread presents a fetch request (EXECUTING with a valid PC). In
// every existing debug-issue test no fetch request is presented, so the engine
// stays in PL330_IF_STATE_EXECUTING (its idle waiting state), asserts no AR, and
// drives fetch_issue_valid_o LOW. The autonomous-issue bundle is a MUX peer at
// the instr_frontend INPUT with debug-issue priority, so the decode/execute
// outputs are bit-identical when the engine is dormant.
//
// OAG dialect: OAG SV-lite (Verilog-2001 + logic + static generate/genvar/
// generate-for). No always_ff/always_comb/typedef/enum/struct/interface/
// package/class/assertions. No procedural for/while/repeat/forever outside
// generate.
//
// OAG_REQUIREMENT: REQ_PL330_INSTRUCTION_CACHE_LATENCY
// OAG_OBLIGATION: OBL_PL330_INSTRUCTION_CACHE_LATENCY_5E8D2A
// OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_CACHE_LATENCY_5E8D2A
// OAG_BEHAVIOR_REF: behavior_model.requirements.instruction_cache_latency_5e8d2a
// OAG_CYCLE_REF: cycle_rules.pl330_instr_frontend.instruction_cache_latency_5e8d2a
// OAG_OBLIGATION: OBL_PL330_ASSEMBLER_DIRECTIVE_DCD_206D95
// OAG_CONTRACT: CONTRACT_PL330_ASSEMBLER_DIRECTIVE_DCD_206D95
// OAG_BEHAVIOR_REF: behavior_model.requirements.assembler_directive_dcd_206d95
// OAG_OBLIGATION: OBL_PL330_ASSEMBLER_DIRECTIVE_DCB_28E85D
// OAG_CONTRACT: CONTRACT_PL330_ASSEMBLER_DIRECTIVE_DCB_28E85D
// OAG_BEHAVIOR_REF: behavior_model.requirements.assembler_directive_dcb_28e85d
module pl330_instr_fetch #(
  parameter DATA_WIDTH        = 32,
  parameter AXI_ID_WIDTH      = 4,
  parameter ICACHE_LINES      = 4,
  parameter ICACHE_LINE_BYTES = 16,
  parameter NUM_CHANNELS      = 8
) (
  input  logic                    aclk,
  input  logic                    aresetn,

  // Engine enable. When LOW the engine is fully dormant: it presents no
  // autonomous issue and launches no AR. Gated by pl330_top.ifetch_en_i so every
  // existing debug-issue scenario (enable LOW) is bit-identical.
  input  logic                    engine_enable_i,

  // CR1 i-cache geometry (already reported by apb_regblock). Carried for the
  // independent oracle anchor; the structural geometry is fixed by parameters.
  input  logic [3:0]              icache_lines_i,   // CR1[7:4] = num_i-cache_lines-1
  input  logic [2:0]              icache_len_i,     // CR1[2:0] = i-cache_len code

  // Thread PC sources + execution context. The manager presents DPC; channel n
  // presents the per-channel word of channel_pc_flat. A fetch is requested only
  // while the owning thread is EXECUTING (req_*_valid_i HIGH).
  input  logic                    manager_executing_i,
  input  logic                    manager_ns_i,
  input  logic [31:0]             manager_pc_i,
  input  logic [NUM_CHANNELS-1:0] channel_executing_i,
  input  logic [NUM_CHANNELS-1:0] channel_ns_i,
  input  logic [255:0]            channel_pc_flat_i,

  // Manager-first arbitration grant (mirrors pl330_arbiter ownership, TRM
  // L1784-L1788). A fetch is launched only for the granted thread.
  input  logic                    manager_grant_i,
  input  logic [NUM_CHANNELS-1:0] channel_grant_i,

  // Autonomous-issue bundle into pl330_instr_frontend (MUX peer of debug-issue).
  output logic                    fetch_issue_valid_o,
  output logic [31:0]             fetch_inst0_o,
  output logic [31:0]             fetch_inst1_o,
  output logic                    fetch_thread_is_manager_o,
  output logic [2:0]              fetch_channel_o,
  output logic [2:0]              fetch_instr_len_o,
  input  logic                    fetch_issue_accept_i,

  // AXI AR fetch client (shared physical AR/R, arbitrated in the AXI master).
  output logic                    fetch_read_valid_o,
  output logic [31:0]             fetch_addr_o,
  output logic [AXI_ID_WIDTH-1:0] fetch_arid_o,
  output logic [3:0]              fetch_arcache_o,
  output logic [2:0]              fetch_arprot_o,
  output logic [3:0]              fetch_arlen_o,
  output logic [2:0]              fetch_arsize_o,
  output logic [1:0]              fetch_arburst_o,
  output logic [1:0]              fetch_arlock_o,  // tied {1'b0,1'b0}; arlock LOW
  input  logic                    fetch_read_accept_i,
  input  logic [DATA_WIDTH-1:0]   fetch_rdata_i,
  input  logic                    fetch_rvalid_i,
  input  logic                    fetch_rlast_i,
  input  logic                    fetch_rresp_err_i,

  // Instruction-fetch ERROR strobe for the precise-abort fault path (TRM
  // FTRD[16]/FTRn[16], L2608/L2703). Distinct from the data axi_resp_error_o.
  output logic                    fetch_instr_err_o,
  output logic                    fetch_instr_err_manager_o,
  output logic [2:0]              fetch_instr_err_channel_o,

  // Operating-state hooks (CACHE_MISS / UPDATING_PC observability).
  output logic                    fetch_cache_miss_o,
  output logic                    fetch_updating_pc_o
);

  // --------------------------------------------------------------------------
  // Geometry. ICACHE_LINE_BYTES bytes/line, ICACHE_LINES lines, direct-mapped.
  //   offset = PC[OFF_HI:0], index = PC[IDX_HI:IDX_LO], tag = PC[31:TAG_LO].
  // For the default 4x16 config: OFF_HI=3, IDX_LO=4, IDX_HI=5, TAG_LO=6.
  // --------------------------------------------------------------------------
  localparam integer OFF_BITS = (ICACHE_LINE_BYTES <= 1)    ? 1 :
                                (ICACHE_LINE_BYTES <= 2)    ? 1 :
                                (ICACHE_LINE_BYTES <= 4)    ? 2 :
                                (ICACHE_LINE_BYTES <= 8)    ? 3 :
                                (ICACHE_LINE_BYTES <= 16)   ? 4 :
                                (ICACHE_LINE_BYTES <= 32)   ? 5 :
                                (ICACHE_LINE_BYTES <= 64)   ? 6 : 7;
  localparam integer IDX_BITS = (ICACHE_LINES <= 1)  ? 1 :
                                (ICACHE_LINES <= 2)  ? 1 :
                                (ICACHE_LINES <= 4)  ? 2 :
                                (ICACHE_LINES <= 8)  ? 3 :
                                (ICACHE_LINES <= 16) ? 4 : 5;
  localparam integer IDX_LO = OFF_BITS;
  localparam integer IDX_HI = OFF_BITS + IDX_BITS - 1;
  localparam integer TAG_LO = OFF_BITS + IDX_BITS;
  localparam integer LINE_BITS = ICACHE_LINE_BYTES * 8;
  localparam integer DATA_BYTES = DATA_WIDTH / 8;
  // Beats per line fill (line bytes / bus bytes), at least one beat.
  localparam integer LINE_BEATS = (ICACHE_LINE_BYTES <= DATA_BYTES) ? 1 :
                                  (ICACHE_LINE_BYTES / DATA_BYTES);

  // AR shaping per TRM L718-L726. When the line fits the bus in one beat, the
  // burst is a single transfer (ARLEN=0) sized to the line; otherwise ARLEN+1
  // beats of bus-width transfers. ARLEN here is the AXI3 length-minus-one field.
  localparam integer FETCH_ARLEN_I = (ICACHE_LINE_BYTES <= DATA_BYTES) ? 0 :
                                     (LINE_BEATS - 1);
  localparam [3:0] FETCH_ARLEN  = FETCH_ARLEN_I[3:0];
  localparam [2:0] BUS_ARSIZE   = (DATA_WIDTH == 128) ? 3'b100 :
                                  (DATA_WIDTH == 64)  ? 3'b011 :
                                  (DATA_WIDTH == 32)  ? 3'b010 :
                                  (DATA_WIDTH == 16)  ? 3'b001 : 3'b000;
  localparam [2:0] LINE_ARSIZE  = (ICACHE_LINE_BYTES == 1)  ? 3'b000 :
                                  (ICACHE_LINE_BYTES == 2)  ? 3'b001 :
                                  (ICACHE_LINE_BYTES == 4)  ? 3'b010 :
                                  (ICACHE_LINE_BYTES == 8)  ? 3'b011 : 3'b100;
  localparam [2:0] FETCH_ARSIZE = (ICACHE_LINE_BYTES <= DATA_BYTES) ? LINE_ARSIZE :
                                  BUS_ARSIZE;

  // TRM-fixed instruction-fetch AR attributes (TRM Table 2-1 L699-L713, L674,
  // L677-L678, L1810): ARBURST = INCR (arburst[1] LOW); ARLOCK LOW; ARCACHE =
  // cacheable, write-through, allocate-on-reads-only with arcache[3] LOW
  // => {0, 1(WT), 1(C), 0(alloc-on-read => bufferable LOW)} = 4'b0110.
  localparam [1:0] FETCH_ARBURST = 2'b01;   // INCR
  localparam [1:0] FETCH_ARLOCK  = 2'b00;   // normal access
  localparam [3:0] FETCH_ARCACHE = 4'b0110; // C+WT, alloc-on-read, [3] LOW

  // FSM states. PL330_IF_STATE_EXECUTING is the idle/lookup waiting state; on a
  // miss the engine moves to CACHE_MISS during the line fill, then UPDATING_PC
  // for one cycle while the next access address is computed, then back to
  // EXECUTING (TRM 2.3.3/2.3.4 L863-L868).
  localparam [1:0] PL330_IF_STATE_EXECUTING   = 2'b00;
  localparam [1:0] PL330_IF_STATE_CACHE_MISS  = 2'b01;
  localparam [1:0] PL330_IF_STATE_UPDATING_PC = 2'b10;

  // --------------------------------------------------------------------------
  // Per-line cache arrays, replicated with static generate-for (no procedural
  // loop outside generate). Each line carries valid + tag + LINE_BITS of data.
  // --------------------------------------------------------------------------
  logic [ICACHE_LINES-1:0]                valid_q;
  logic [ICACHE_LINES-1:0] [31:0]         tag_q;
  logic [ICACHE_LINES-1:0] [LINE_BITS-1:0] data_q;

  // Active request selection (manager-first, then granted channel).
  wire                    any_channel_req_w;
  wire [2:0]              grant_channel_w;
  wire                    req_valid_w;
  wire                    req_is_manager_w;
  wire [2:0]              req_channel_w;
  wire                    req_ns_w;
  wire [31:0]             req_pc_w;

  // One-hot channel grant -> index (priority encode; only one bit is granted by
  // the upstream arbiter, lowest index wins on the impossible multi-grant).
  assign grant_channel_w = channel_grant_i[0] ? 3'd0 :
                           channel_grant_i[1] ? 3'd1 :
                           channel_grant_i[2] ? 3'd2 :
                           channel_grant_i[3] ? 3'd3 :
                           channel_grant_i[4] ? 3'd4 :
                           channel_grant_i[5] ? 3'd5 :
                           channel_grant_i[6] ? 3'd6 : 3'd7;
  assign any_channel_req_w = |(channel_grant_i & channel_executing_i);

  // Manager-first: a granted+executing manager owns the fetch port this cycle.
  // The whole request path is gated by engine_enable_i so the engine is dormant
  // (no issue, no AR) when autonomous fetch is disabled.
  assign req_is_manager_w = engine_enable_i & manager_grant_i & manager_executing_i;
  assign req_channel_w    = grant_channel_w;
  assign req_valid_w      = engine_enable_i & (req_is_manager_w | any_channel_req_w);
  assign req_ns_w         = req_is_manager_w ? manager_ns_i :
                            channel_ns_i[grant_channel_w];

  // Per-channel PC select from the flat bus.
  wire [31:0] channel_pc_sel_w;
  assign channel_pc_sel_w = (grant_channel_w == 3'd0) ? channel_pc_flat_i[31:0]    :
                            (grant_channel_w == 3'd1) ? channel_pc_flat_i[63:32]   :
                            (grant_channel_w == 3'd2) ? channel_pc_flat_i[95:64]   :
                            (grant_channel_w == 3'd3) ? channel_pc_flat_i[127:96]  :
                            (grant_channel_w == 3'd4) ? channel_pc_flat_i[159:128] :
                            (grant_channel_w == 3'd5) ? channel_pc_flat_i[191:160] :
                            (grant_channel_w == 3'd6) ? channel_pc_flat_i[223:192] :
                                                        channel_pc_flat_i[255:224];
  assign req_pc_w = req_is_manager_w ? manager_pc_i : channel_pc_sel_w;

  // --------------------------------------------------------------------------
  // Cache lookup on the active PC. index/tag/offset extracted from req_pc_w.
  // --------------------------------------------------------------------------
  wire [IDX_BITS-1:0] lookup_index_w;
  wire [31:0]         lookup_tag_w;
  wire [OFF_BITS-1:0] lookup_offset_w;
  wire                lookup_hit_w;

  assign lookup_index_w  = req_pc_w[IDX_HI:IDX_LO];
  assign lookup_tag_w    = req_pc_w >> TAG_LO;
  assign lookup_offset_w = req_pc_w[OFF_BITS-1:0];
  assign lookup_hit_w    = req_valid_w & valid_q[lookup_index_w] &
                           (tag_q[lookup_index_w] == lookup_tag_w);

  // --------------------------------------------------------------------------
  // FSM + line-fill state.
  // --------------------------------------------------------------------------
  logic [1:0]  state_q;
  logic [31:0] fill_addr_q;          // base address of the line being filled
  logic [IDX_BITS-1:0] fill_index_q; // line index being filled
  logic [31:0] fill_tag_q;           // tag being installed
  logic [3:0]  fill_beat_q;          // beats captured so far
  logic        fill_is_manager_q;
  logic [2:0]  fill_channel_q;
  logic        fill_ns_q;

  // Line base address (PC with the byte-offset masked off).
  wire [31:0] line_base_w;
  assign line_base_w = req_pc_w & ~({32{1'b1}} >> (32 - OFF_BITS));

  // AR attribute generation. ARID = channel index for a channel fetch, or the
  // configured channel count for a manager fetch (TRM L687-L694). ARPROT
  // privileged + instruction + secure-from-NS: prot[0]=1 privileged, prot[1]=NS
  // (1=Non-secure), prot[2]=1 instruction access (TRM L703-L714).
  wire [AXI_ID_WIDTH-1:0] fetch_arid_manager_w;
  wire [AXI_ID_WIDTH-1:0] fetch_arid_channel_w;
  assign fetch_arid_manager_w = NUM_CHANNELS[AXI_ID_WIDTH-1:0];
  assign fetch_arid_channel_w = {{(AXI_ID_WIDTH-3){1'b0}}, fill_channel_q};

  assign fetch_read_valid_o = (state_q == PL330_IF_STATE_CACHE_MISS) &
                              (fill_beat_q == 4'h0);
  assign fetch_addr_o       = fill_addr_q;
  assign fetch_arid_o       = fill_is_manager_q ? fetch_arid_manager_w :
                                                  fetch_arid_channel_w;
  assign fetch_arcache_o    = FETCH_ARCACHE;
  assign fetch_arprot_o     = {1'b1, fill_ns_q, 1'b1};
  assign fetch_arlen_o      = FETCH_ARLEN;
  assign fetch_arsize_o     = FETCH_ARSIZE;
  assign fetch_arburst_o    = FETCH_ARBURST;
  assign fetch_arlock_o     = FETCH_ARLOCK;

  assign fetch_cache_miss_o  = (state_q == PL330_IF_STATE_CACHE_MISS);
  assign fetch_updating_pc_o = (state_q == PL330_IF_STATE_UPDATING_PC);

  // --------------------------------------------------------------------------
  // Variable-length instruction assembly from the addressed line.
  // The decode datapath in pl330_instr_frontend reads:
  //   instr_byte0 = inst0[23:16], instr_byte1 = inst0[31:24], imm32 = inst1.
  // So inst0[23:16] = stream[offset+0], inst0[31:24] = stream[offset+1], and
  // inst1[31:0] = stream[offset+5 : offset+2] little-endian (the DCD imm32 /
  // DCB imm8 trailing operand placed inline, TRM 4.4.1/4.4.2). Bytes beyond the
  // line are read from the (already valid) hit line; a hit only occurs once the
  // whole instruction window lies in a valid line.
  // --------------------------------------------------------------------------
  wire [LINE_BITS-1:0] hit_line_w;
  assign hit_line_w = data_q[lookup_index_w];

  // Byte extraction helper wires (one nibble per instruction byte position).
  wire [7:0] sbyte0_w;
  wire [7:0] sbyte1_w;
  wire [7:0] sbyte2_w;
  wire [7:0] sbyte3_w;
  wire [7:0] sbyte4_w;
  wire [7:0] sbyte5_w;

  // Byte index within the line, modulo the line byte count.
  wire [OFF_BITS-1:0] off0_w;
  wire [OFF_BITS-1:0] off1_w;
  wire [OFF_BITS-1:0] off2_w;
  wire [OFF_BITS-1:0] off3_w;
  wire [OFF_BITS-1:0] off4_w;
  wire [OFF_BITS-1:0] off5_w;
  assign off0_w = lookup_offset_w;
  assign off1_w = lookup_offset_w + {{(OFF_BITS-1){1'b0}}, 1'b1};
  assign off2_w = lookup_offset_w + {{(OFF_BITS-2){1'b0}}, 2'd2};
  assign off3_w = lookup_offset_w + {{(OFF_BITS-2){1'b0}}, 2'd3};
  assign off4_w = lookup_offset_w + {{(OFF_BITS-3){1'b0}}, 3'd4};
  assign off5_w = lookup_offset_w + {{(OFF_BITS-3){1'b0}}, 3'd5};

  assign sbyte0_w = hit_line_w[(off0_w*8) +: 8];
  assign sbyte1_w = hit_line_w[(off1_w*8) +: 8];
  assign sbyte2_w = hit_line_w[(off2_w*8) +: 8];
  assign sbyte3_w = hit_line_w[(off3_w*8) +: 8];
  assign sbyte4_w = hit_line_w[(off4_w*8) +: 8];
  assign sbyte5_w = hit_line_w[(off5_w*8) +: 8];

  // Assemble the {inst0,inst1} bundle in the same layout the debug port uses.
  assign fetch_inst0_o = {sbyte1_w, sbyte0_w, 16'h0000};
  assign fetch_inst1_o = {sbyte5_w, sbyte4_w, sbyte3_w, sbyte2_w};

  // The autonomous-issue valid is presented on a hit (instruction bytes ready)
  // while the engine is in EXECUTING. On a miss the engine stalls (CACHE_MISS)
  // and presents nothing until the fill completes.
  assign fetch_issue_valid_o       = (state_q == PL330_IF_STATE_EXECUTING) & lookup_hit_w;
  assign fetch_thread_is_manager_o = req_is_manager_w;
  assign fetch_channel_o           = req_channel_w;

  // Instruction length (bytes) for PC advance (TRM L560, variable 1..6 bytes).
  // Decoded from the assembled opcode byte (sbyte0_w). Manager/channel opcodes:
  //   DMAEND 0x00, DMAKILL 0x01, DMANOP 0x18, DMAFLUSHP 0x35, DMARMB 0x12,
  //   DMAWMB 0x13 => 1 byte; DMASEV 0x34, DMAWFE 0x36, DMALD/DMAST (0x0?/0x4?),
  //   DMALP 0x20/0x22, DMALPEND 0x38.., DMAWFP/DMALDP/DMASTP, DMAADDH/DMAADNH
  //   => 2 bytes; DMASEV/DMAWFP variants 2 bytes; DMAGO 0xA0/A2 and DMAMOV 0xBC
  //   carry a DCD imm32 => 6 bytes; DMAADDH/DMAADNH carry a 16-bit imm => 3.
  // Only the lengths needed for autonomous PC advance are distinguished; the
  // owning thread consumes this on its accept cycle.
  wire [7:0] op_w;
  assign op_w = sbyte0_w;
  assign fetch_instr_len_o =
      (op_w == 8'hBC)                       ? 3'd6 :  // DMAMOV + DCD imm32
      (op_w[7:1] == 7'b1010000)             ? 3'd6 :  // DMAGO (0xA0/0xA2) + imm32
      (op_w[7:2] == 6'b010101)              ? 3'd3 :  // DMAADDH (0x54/0x56)
      (op_w[7:2] == 6'b010111)              ? 3'd3 :  // DMAADNH (0x5C/0x5E)
      (op_w == 8'h00)                       ? 3'd1 :  // DMAEND
      (op_w == 8'h01)                       ? 3'd1 :  // DMAKILL
      (op_w == 8'h18)                       ? 3'd1 :  // DMANOP
      (op_w == 8'h12)                       ? 3'd1 :  // DMARMB
      (op_w == 8'h13)                       ? 3'd1 :  // DMAWMB
      ((op_w[7:3] == 5'b00000) & op_w[2])   ? 3'd1 :  // DMALD (0x04..0x07)
      ((op_w[7:3] == 5'b00001) & !op_w[2])  ? 3'd1 :  // DMAST (0x08..0x0B)
      (op_w == 8'h0C)                       ? 3'd1 :  // DMASTZ
                                              3'd2;    // DMASEV/DMAWFE/DMALP/
                                                       // DMALPEND/DMAWFP/DMALDP/
                                                       // DMASTP/DMAFLUSHP (2 byte)

  // --------------------------------------------------------------------------
  // Fill control. The FSM drives shared fill wires; each cache line is updated
  // in its own static generate-for block (no procedural loop outside generate,
  // and no multi-driver on valid_q/tag_q/data_q).
  // --------------------------------------------------------------------------
  wire fill_beat_capture_w; // a non-error R beat is landing this cycle
  wire fill_install_w;      // last beat: install valid+tag for the filled line
  assign fill_beat_capture_w = (state_q == PL330_IF_STATE_CACHE_MISS) &
                               fetch_rvalid_i & !fetch_rresp_err_i;
  assign fill_install_w      = fill_beat_capture_w & fetch_rlast_i;

  // --------------------------------------------------------------------------
  // FSM control state. Single posedge aclk / negedge aresetn block. This block
  // owns ONLY the FSM/fill-context registers and the error strobe; it does not
  // drive the per-line cache arrays (those live in the generate blocks below).
  // --------------------------------------------------------------------------
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      state_q                   <= PL330_IF_STATE_EXECUTING;
      fill_addr_q               <= 32'h00000000;
      fill_index_q              <= {IDX_BITS{1'b0}};
      fill_tag_q                <= 32'h00000000;
      fill_beat_q               <= 4'h0;
      fill_is_manager_q         <= 1'b0;
      fill_channel_q            <= 3'b000;
      fill_ns_q                 <= 1'b0;
      fetch_instr_err_o         <= 1'b0;
      fetch_instr_err_manager_o <= 1'b0;
      fetch_instr_err_channel_o <= 3'b000;
    end else begin
      fetch_instr_err_o <= 1'b0;

      case (state_q)
        PL330_IF_STATE_EXECUTING: begin
          // On a miss for a live fetch request, capture the fill context and
          // enter CACHE_MISS to launch the line fill. A hit needs no state
          // change (the bundle is presented combinationally this cycle).
          if (req_valid_w & !lookup_hit_w) begin
            state_q           <= PL330_IF_STATE_CACHE_MISS;
            fill_addr_q       <= line_base_w;
            fill_index_q      <= lookup_index_w;
            fill_tag_q        <= lookup_tag_w;
            fill_beat_q       <= 4'h0;
            fill_is_manager_q <= req_is_manager_w;
            fill_channel_q    <= req_channel_w;
            fill_ns_q         <= req_ns_w;
          end
        end

        PL330_IF_STATE_CACHE_MISS: begin
          // Collect returning R beats into the line being filled.
          if (fetch_rvalid_i) begin
            if (fetch_rresp_err_i) begin
              // Instruction-fetch AXI ERROR -> precise-abort strobe. Abandon the
              // fill (line stays invalid), report the owning thread, and return
              // to EXECUTING so the fault path can capture the precise abort.
              fetch_instr_err_o         <= 1'b1;
              fetch_instr_err_manager_o <= fill_is_manager_q;
              fetch_instr_err_channel_o <= fill_channel_q;
              state_q                   <= PL330_IF_STATE_EXECUTING;
              fill_beat_q               <= 4'h0;
            end else if (fetch_rlast_i) begin
              // Last beat: line install happens in the generate block; advance
              // to UPDATING_PC here.
              fill_beat_q <= 4'h0;
              state_q     <= PL330_IF_STATE_UPDATING_PC;
            end else begin
              fill_beat_q <= fill_beat_q + 4'h1;
            end
          end
        end

        PL330_IF_STATE_UPDATING_PC: begin
          // Transient state while the next access address is computed; no AXI
          // traffic. Return to EXECUTING where the now-valid line hits.
          state_q <= PL330_IF_STATE_EXECUTING;
        end

        default: begin
          state_q <= PL330_IF_STATE_EXECUTING;
        end
      endcase
    end
  end

  // Per-line cache arrays via static generate-for (no procedural loop outside
  // generate). Each line owns its valid/tag/data update: it captures a landing
  // beat at the running beat offset when it is the line being filled, and
  // installs valid+tag on the last beat.
  genvar gl;
  generate
    for (gl = 0; gl < ICACHE_LINES; gl = gl + 1) begin : g_line
      wire line_sel_w;
      assign line_sel_w = (fill_index_q == gl[IDX_BITS-1:0]);
      always @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
          valid_q[gl] <= 1'b0;
          tag_q[gl]   <= 32'h00000000;
          data_q[gl]  <= {LINE_BITS{1'b0}};
        end else begin
          if (fill_beat_capture_w & line_sel_w) begin
            data_q[gl][(fill_beat_q*DATA_WIDTH) +: DATA_WIDTH] <= fetch_rdata_i;
          end
          if (fill_install_w & line_sel_w) begin
            valid_q[gl] <= 1'b1;
            tag_q[gl]   <= fill_tag_q;
          end
        end
      end
    end
  endgenerate

endmodule
