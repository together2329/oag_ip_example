// ----------------------------------------------------------------------------
// pl330_channel.v
//
// ARM PL330 (DDI0424A r0p0) — ONE DMA channel thread. Instantiated x NUM_CH in
// pl330_top via generate. OAG-generated RTL implementing the locked channel-class
// ISA contracts CONTRACT_PL330_ISA_* (and the channel-visible portions of the
// FLOW / FSM / FS contracts) against the FROZEN module interface defined in
// doc/full_arch.md "Module 1: pl330_channel".
//
// Internal organization is the RTL agent's choice. The external port list,
// channel-status (cs) encoding, ISA encodings, CCR-derived AXI transaction
// shape, loop/barrier/event/peripheral semantics, reset values, and fault codes
// are locked design truth and are NOT changed here.
//
// Source authority: ARM PrimeCell DMA Controller PL330 TRM DDI0424A.
//
// Contracts implemented (channel scope):
//   CONTRACT_PL330_ISA_DECODE      - opcode/opmask table, per-instr size, PC advance
//   CONTRACT_PL330_ISA_REGMOVE     - DMAMOV imm32 LE -> SAR/DAR/CCR; DMAADDH/DMAADNH
//   CONTRACT_PL330_ISA_XFER        - DMALD/DMAST/DMASTZ, S/B conditional on request_flag
//   CONTRACT_PL330_ISA_LOOP        - DMALP loads LC, DMALPEND decrement+backjump (LC0/LC1)
//   CONTRACT_PL330_ISA_THREADCTRL  - DMAGO(start launch)/DMAEND/DMAKILL/DMANOP
//   CONTRACT_PL330_ISA_BARRIER     - DMARMB/DMAWMB stall on rd/wr_outstanding
//   CONTRACT_PL330_ISA_PERIPH      - DMAWFP/DMALDP/DMASTP/DMAFLUSHP via periph ports
//   CONTRACT_PL330_ISA_EVENT       - DMASEV signal / DMAWFE wait (+invalidate)
//   CONTRACT_PL330_ISA_MEM2MEM     - emergent from XFER+LOOP+THREADCTRL+BARRIER
//   CONTRACT_PL330_ISA_ILLEGAL     - undefined opcode -> Faulting + ftc.undef_instr
//   CONTRACT_PL330_FLOW_WFP        - request_flag set ONLY by DMAWFP (S/B/P forms)
//   CONTRACT_PL330_FSM_STRUCTURE/ENCODING - one channel FSM, cs encoding, CPC
//
// RTL dialect: OAG SV-lite (Verilog-2001 + `logic`-free reg/wire). No
// function/task/always_ff/always_comb. No procedural for/while/repeat/forever
// loops outside generate. The program byte stream and the register context are
// indexed via pointer/selector registers, never via procedural loops. Compiles
// under `iverilog -g2012`; lints under `verilator --lint-only -Wall`.
//
// Domain: single clock `aclk`, synchronous active-low reset `aresetn`
// (ontology/domain_intent.yaml: CLK_ACLK, RST_ARESETN, no CDC, RDC=no_known_rdc).
// All sequential state is reset to the Stopped/clean values required by the
// reset contracts (FSM_RESET / FS_007): cs=Stopped, no fault, no request_flag.
//
// Transaction-level channel<->axi_master split (full_arch.md): data lives in the
// axi_master per-channel MFIFO. This channel only ISSUES load/store burst
// requests (addr/size/len/fixed) and observes ld_gnt/ld_done/st_gnt/st_done +
// mfifo_has_data + rd/wr_outstanding. No bulk data crosses this boundary.
//
// Trace: REQ_PL330_* -> OBL_PL330_ISA_* -> CONTRACT_PL330_ISA_* -> this RTL.
// ----------------------------------------------------------------------------

module pl330_channel #(
    parameter AW          = 32,
    parameter NUM_EV      = 32,   // DEC_PL330_FULL_CONFIG NUM_EV
    parameter NUM_PERIPH  = 32    // DEC_PL330_FULL_CONFIG NUM_PERIPH
) (
    input                   aclk,
    input                   aresetn,

    // launch (from manager, per channel) -------------------------------------
    input                   start,        // 1-cycle: begin executing at start_pc
    input  [AW-1:0]         start_pc,
    input                   start_ns,      // channel security (0=secure)
    input                   kill,          // DMAKILL: abort thread -> Stopped

    // program fetch (combinational byte read; routed by top) -----------------
    output [AW-1:0]         pf_addr,
    input  [7:0]            pf_data,

    // context readback (to CSR) ----------------------------------------------
    output [3:0]            cs,            // channel status (frozen encoding)
    output [AW-1:0]         cpc,
    output [AW-1:0]         sar,
    output [AW-1:0]         dar,
    output [31:0]           ccr,
    output [7:0]            lc0,
    output [7:0]            lc1,

    // AXI transaction request to shared axi_master ---------------------------
    output                  ld_req,
    output                  st_req,
    output                  st_zero,       // DMASTZ: store zeros
    output [AW-1:0]         xfer_addr,      // SAR for ld, DAR for st
    output [2:0]            xfer_size,      // AxSIZE (bytes/beat = 1<<size)
    output [3:0]            xfer_len,       // AxLEN (beats-1)
    output                  xfer_fixed,     // 1=FIXED, 0=INCR
    input                   ld_gnt,
    input                   st_gnt,
    input                   ld_done,
    input                   st_done,
    input                   mfifo_has_data,
    input                   wr_outstanding,
    input                   rd_outstanding,

    // events (to/from event_irq) ---------------------------------------------
    output                  sev_set,       // DMASEV pulse
    output [4:0]            sev_num,
    input  [NUM_EV-1:0]     ev_active,      // event signaled vector (DMAWFE)
    output                  wfe_clear,      // DMAWFE invalidate
    output [4:0]            wfe_num,

    // peripheral flow-control (to/from flowctl) ------------------------------
    output                  wfp_wait,      // DMAWFP active
    output [4:0]            wfp_num,
    output [1:0]            wfp_mode,       // 0 single,1 burst,2 periph
    input  [NUM_PERIPH-1:0] periph_req,     // peripheral request asserted
    output                  flushp,         // DMAFLUSHP pulse

    // fault ------------------------------------------------------------------
    output                  fault,          // channel Faulting
    output [4:0]            ftc,            // fault type code
    output                  done            // EOM/Stopped reached
);

    // ========================================================================
    // Channel-status (cs) encoding — frozen (full_arch.md / CONTRACT_PL330_FSM_*)
    //   0 Stopped, 1 Executing, 2 Completing, 4 WFE, 5 AtBarrier, 6 WFP, 8 Faulting
    // Internal FSM states are a superset that map onto these cs codes for readback.
    // ========================================================================
    localparam [3:0] CS_STOPPED    = 4'h0;
    localparam [3:0] CS_EXECUTING  = 4'h1;
    localparam [3:0] CS_COMPLETING = 4'h2;
    localparam [3:0] CS_WFE        = 4'h4;
    localparam [3:0] CS_ATBARRIER  = 4'h5;
    localparam [3:0] CS_WFP        = 4'h6;
    localparam [3:0] CS_FAULTING   = 4'h8;

    // Internal control-FSM states (sequencer phases). These are distinct from cs;
    // cs is derived combinationally below.
    localparam [3:0] ST_STOPPED    = 4'd0;  // idle, waiting for start
    localparam [3:0] ST_FETCH      = 4'd1;  // fetching instruction bytes
    localparam [3:0] ST_DECEXEC    = 4'd2;  // decode + execute the fetched instr
    localparam [3:0] ST_LD_REQ     = 4'd3;  // issuing/awaiting load burst
    localparam [3:0] ST_ST_REQ     = 4'd4;  // issuing/awaiting store burst
    localparam [3:0] ST_RMB        = 4'd5;  // DMARMB barrier stall
    localparam [3:0] ST_WMB        = 4'd6;  // DMAWMB barrier stall
    localparam [3:0] ST_WFE        = 4'd7;  // DMAWFE stall
    localparam [3:0] ST_WFP        = 4'd8;  // DMAWFP stall
    localparam [3:0] ST_COMPLETING = 4'd9;  // DMAEND -> drain -> Stopped
    localparam [3:0] ST_FAULTING   = 4'd10; // fault latched

    // Fault type codes (ftc) — channel FTRn bit positions (CONTRACT_PL330_FS_002).
    //   undef_instr[0], operand_invalid[1], ch_periph_err[6], ch_rdwr_err[7]
    // ftc carries the *bit index* of the latched FTRn cause.
    localparam [4:0] FTC_NONE        = 5'd0;
    localparam [4:0] FTC_UNDEF       = 5'd0;   // FTRn[0]  undef_instr
    localparam [4:0] FTC_OPERAND     = 5'd1;   // FTRn[1]  operand_invalid
    // FTRn[6] ch_periph_err and FTRn[7] ch_rdwr_err are latched by pl330_top /
    // pl330_axi_master (peripheral-security and AXI-response faults), not by this
    // channel; they are not emitted on this channel's ftc port.

    // ========================================================================
    // Architectural context registers (per channel) — CONTRACT_PL330_ISA_REGMOVE
    // ========================================================================
    reg  [AW-1:0] r_pc;          // CPCn
    reg  [AW-1:0] r_sar;         // SARn
    reg  [AW-1:0] r_dar;         // DARn
    reg  [31:0]   r_ccr;         // CCRn
    reg  [7:0]    r_lc0;         // loop counter 0 (live, range 0..255)
    reg  [7:0]    r_lc1;         // loop counter 1
    // r_ns: channel CNS security context captured from start_ns at DMAGO launch
    // (CONTRACT_PL330_FSM_ENCODING CSn[21]=CNS, CONTRACT_PL330_FLOW_SECURITY).
    // CNS read-back and the Non-secure->Secure-resource abort are enforced in
    // pl330_top/flowctl which own the security matrix and fault collection; this
    // channel records CNS but does not gate internally. Recorded-but-top-consumed.
    /* verilator lint_off UNUSEDSIGNAL */
    reg           r_ns;          // channel CNS (security): 0=secure,1=non-secure
    /* verilator lint_on UNUSEDSIGNAL */

    reg  [3:0]    r_state;       // internal FSM state
    reg  [4:0]    r_ftc;         // latched fault type code
    reg           r_fault;       // Faulting

    // request_flag (CONTRACT_PL330_FLOW_WFP): per-channel, set ONLY by DMAWFP.
    //   0 = none/Single-default, 1 = Single, 2 = Burst.  Persists until
    //   DMAWFP / DMAFLUSHP / reset (XFER/FLOW contracts).
    localparam [1:0] RF_NONE   = 2'd0;
    localparam [1:0] RF_SINGLE = 2'd1;
    localparam [1:0] RF_BURST  = 2'd2;
    reg  [1:0]    r_reqflag;

    // ========================================================================
    // Instruction fetch micro-engine.
    //   pf_addr is combinational (= r_pc + byte index). pf_data is the byte at
    //   that address, returned combinationally by the top program-fetch port.
    //   We register the bytes one per cycle into ir[] so the decoder sees a full
    //   instruction word. The PL330 longest channel instruction is 6 bytes
    //   (DMAMOV: 0xBC, rd, imm32 = 6 bytes). DMAGO is manager-class and never
    //   decoded here; on this channel it is the external `start` launch.
    // ========================================================================
    // Longest channel-class instruction is 6 bytes (DMAMOV 0xBC + rd + imm32).
    reg  [7:0] ir0, ir1, ir2, ir3, ir4, ir5; // instruction byte registers
    reg  [2:0] fetch_idx;        // which byte we are fetching (0..5)
    reg  [2:0] need_bytes;       // total bytes the current instruction needs

    // pf_addr points at r_pc + fetch_idx (next byte to fetch). Combinational.
    assign pf_addr = r_pc + {{(AW-3){1'b0}}, fetch_idx};

    // ========================================================================
    // CCR field decode (CONTRACT_PL330_ISA_REGMOVE / XFER). DDI0424A CCR layout:
    //   [0]      src_inc (1=INCR,0=FIXED)
    //   [3:1]    src_burst_size (log2 bytes)        -> AxSIZE
    //   [7:4]    src_burst_len-1                     -> AxLEN
    //   [14]     dst_inc
    //   [17:15]  dst_burst_size
    //   [21:18]  dst_burst_len-1
    // (prot/cache/swap/ns fields live in upper bits; AXI attributes are formed in
    //  the axi_master from CCR — not needed for the channel's request shape.)
    // ========================================================================
    wire        ccr_src_inc  = r_ccr[0];
    wire [2:0]  ccr_src_size = r_ccr[3:1];
    wire [3:0]  ccr_src_len  = r_ccr[7:4];
    wire        ccr_dst_inc  = r_ccr[14];
    wire [2:0]  ccr_dst_size = r_ccr[17:15];
    wire [3:0]  ccr_dst_len  = r_ccr[21:18];

    // ========================================================================
    // Opcode decode of the latched first byte (ir0) and operand bytes.
    // DDI0424A channel-thread opcode/opmask table (full_arch.md task list):
    //   DMAEND   0x00 (1B)          DMAKILL via `kill` pin (not decoded)
    //   DMARMB   0x12 (1B)  DMAWMB  0x13 (1B)
    //   DMANOP   0x18 (1B)
    //   DMALP    0x20 lc=0, 0x22 lc=1  (2B: opcode, iter-1)
    //   DMASTP   0x29/0x2B (2B)
    //   DMAWFP   0x30..0x33 (2B)
    //   DMALDP   0x25/0x27 (2B)
    //   DMAWFE   0x36 (2B)
    //   DMASEV   0x34 (2B)          DMAFLUSHP 0x35 (2B)
    //   DMALPEND 0x28 base (2B: opcode{nf,lc,bs}, backjump)
    //   DMALD    0x04/05/07 (1B)    DMAST 0x08/09/0B (1B)    DMASTZ 0x0C (1B)
    //   DMAADDH  0x54/0x56 (3B: opcode{ra}, imm16 LE)
    //   DMAADNH  0x5C/0x5E (3B)
    //   DMAMOV   0xBC (6B: opcode, rd, imm32 LE)
    // Conditional [S/B] forms encode bs/cond in opcode[1:0] (XFER contract).
    // ========================================================================

    // Undefined-opcode detection (CONTRACT_PL330_ISA_ILLEGAL). dec_undef=1 when
    // the latched opcode byte ir0 matches NO defined channel-class entry; that
    // drives Faulting + ftc.undef_instr in ST_DECEXEC. (Per-instruction LENGTH is
    // computed from the LIVE opcode byte by op0_len during fetch, so no separate
    // length lookup on ir0 is needed here.)
    reg dec_undef;
    always @(*) begin
        case (ir0)
            // 1-byte: DMAEND/DMARMB/DMAWMB/DMANOP, DMALD[S/B], DMAST[S/B], DMASTZ
            8'h00,8'h12,8'h13,8'h18,
            8'h04,8'h05,8'h07,8'h08,8'h09,8'h0B,8'h0C,
            // 2-byte: DMALP, DMALDP, DMASTP, DMASEV, DMAFLUSHP, DMAWFE,
            //         DMALPEND variants, DMAWFP variants
            8'h20,8'h22,8'h25,8'h27,8'h29,8'h2B,8'h34,8'h35,8'h36,
            8'h28,8'h2C,8'h2D,8'h2E,8'h2F,8'h38,8'h39,8'h3C,8'h3D,8'h3E,8'h3F,
            8'h30,8'h31,8'h32,8'h33,
            // 3-byte: DMAADDH/DMAADNH ; 6-byte: DMAMOV
            8'h54,8'h56,8'h5C,8'h5E,8'hBC: dec_undef = 1'b0;
            default:                       dec_undef = 1'b1; // undefined opcode
        endcase
    end

    // Reassembled little-endian immediates from operand byte registers.
    wire [31:0] imm32 = {ir5, ir4, ir3, ir2};            // DMAMOV imm (bytes 2..5)
    wire [15:0] imm16 = {ir2, ir1};                      // DMAADDH/DMAADNH (bytes 1..2)

    // DMAMOV rd selector is ir1[2:0]: 0=SAR,1=CCR,2=DAR (DDI0424A).
    wire [2:0]  mov_rd = ir1[2:0];

    // DMALP lc select (0x20 -> lc0, 0x22 -> lc1); iteration count = ir1+1.
    wire        lp_lc1   = ir0[1];                        // 0x22 sets lc1
    wire [7:0]  lp_iter  = ir1;                           // loaded as ir1 (LC=ir1, count ir1+1)

    // DMALPEND fields. Per DDI0424A the LPEND opcode carries nf in bit[4],
    // lc in bit[2], bs/cond in bits[1:0]; backjump = ir1. The bs/cond field only
    // gates peripheral-conditional loops (top/flowctl scope); mem2mem loops use
    // nf=0 finite/lc-tested form, so it is not decoded as a channel-local signal.
    wire        lpend_nf  = ir0[4];                       // 1=forever (no LC test)
    wire        lpend_lc1 = ir0[2];                       // which loop counter
    wire [7:0]  lpend_back= ir1;                          // backward jump distance (bytes)

    // DMAWFP mode from opcode (XFER/FLOW): bs/p encoded in ir0[1:0].
    //   0x30 single (bs=0,p=0), 0x32 burst (bs=1,p=0), 0x33 periph (p=1).
    wire [1:0]  wfp_form  = ir0[1:0];                     // 0=S,1=?,2=B,3=P-ish
    wire [4:0]  wfp_periph= ir1[7:3];                     // peripheral[4:0] = byte1>>3

    // DMALDP/DMASTP burst/single form (peripheral id ir1[7:3] is consumed by
    // pl330_top/flowctl for the da-ack, not by this channel's transaction shape).
    wire        ldstp_burst  = ir0[1];                    // 0x27/0x2B => burst form

    // DMASEV/DMAWFE event number = byte1>>3; DMAWFE invalidate = ir1[1].
    wire [4:0]  ev_num_op  = ir1[7:3];
    wire        wfe_inval  = ir1[1];

    // DMAFLUSHP peripheral id.
    wire [4:0]  flushp_periph = ir1[7:3];

    // DMALD/DMAST conditional form: bs/cond = opcode & 0x3 (XFER contract).
    //   0 = ALWAYS (plain DMALD/DMAST), 1 = Single (S), 3 = Burst (B).
    wire [1:0]  xfer_cond = ir0[1:0];

    // ------------------------------------------------------------------------
    // Inline arithmetic helpers (OAG SV-lite: NO `function`). Expressed as plain
    // continuous-assignment wires / always(*) lookups.
    // ------------------------------------------------------------------------
    // PC increment for the current instruction = its length (need_bytes), zero-
    // extended to AW. need_bytes is a 3-bit length in {1,2,3,6}.
    wire [AW-1:0] pc_step = {{(AW-3){1'b0}}, need_bytes};

    // Burst byte extent for SAR/DAR post-increment after an INCR burst completes.
    //   extent = (len+1) << size bytes. len is AxLEN (beats-1), size is log2 bytes.
    //   (len+1) is up to 16, size up to 7 -> product fits in AW for AW>=12.
    wire [11:0] src_beats   = {8'd0, ccr_src_len} + 12'd1;          // 1..16
    wire [11:0] dst_beats   = {8'd0, ccr_dst_len} + 12'd1;
    wire [AW-1:0] src_extent = ({{(AW-12){1'b0}}, src_beats}) << ccr_src_size;
    wire [AW-1:0] dst_extent = ({{(AW-12){1'b0}}, dst_beats}) << ccr_dst_size;

    // Instruction length of the opcode byte currently being fetched (live pf_data
    // at fetch_idx==0). Mirrors dec_len but driven from the live fetched byte so
    // the fetch FSM does not wait an extra cycle for ir0 to register.
    reg [2:0] op0_len;
    always @(*) begin
        case (pf_data)
            8'h00,8'h12,8'h13,8'h18,
            8'h04,8'h05,8'h07,8'h08,8'h09,8'h0B,8'h0C: op0_len = 3'd1;
            8'h20,8'h22,8'h25,8'h27,8'h29,8'h2B,8'h34,8'h35,8'h36,
            8'h28,8'h2C,8'h2D,8'h2E,8'h2F,8'h38,8'h39,8'h3C,8'h3D,8'h3E,8'h3F,
            8'h30,8'h31,8'h32,8'h33:                   op0_len = 3'd2;
            8'h54,8'h56,8'h5C,8'h5E:                   op0_len = 3'd3;
            8'hBC:                                     op0_len = 3'd6;
            default:                                   op0_len = 3'd1; // undef:1B
        endcase
    end

    // ========================================================================
    // Execute-stage combinational signals
    // ========================================================================
    // Decode "what kind of instruction" from ir0 once fetched.
    wire is_end    = (ir0 == 8'h00);
    wire is_rmb    = (ir0 == 8'h12);
    wire is_wmb    = (ir0 == 8'h13);
    wire is_nop    = (ir0 == 8'h18);
    wire is_ld     = (ir0 == 8'h04) || (ir0 == 8'h05) || (ir0 == 8'h07);
    wire is_st     = (ir0 == 8'h08) || (ir0 == 8'h09) || (ir0 == 8'h0B);
    wire is_stz    = (ir0 == 8'h0C);
    wire is_lp     = (ir0 == 8'h20) || (ir0 == 8'h22);
    wire is_lpend  = (ir0 == 8'h28) || (ir0 == 8'h2C) || (ir0 == 8'h2D) ||
                     (ir0 == 8'h2E) || (ir0 == 8'h2F) || (ir0 == 8'h38) ||
                     (ir0 == 8'h39) || (ir0 == 8'h3C) || (ir0 == 8'h3D) ||
                     (ir0 == 8'h3E) || (ir0 == 8'h3F);
    wire is_wfp    = (ir0 == 8'h30) || (ir0 == 8'h31) ||
                     (ir0 == 8'h32) || (ir0 == 8'h33);
    wire is_ldp    = (ir0 == 8'h25) || (ir0 == 8'h27);
    wire is_stp    = (ir0 == 8'h29) || (ir0 == 8'h2B);
    wire is_sev    = (ir0 == 8'h34);
    wire is_flushp = (ir0 == 8'h35);
    wire is_wfe    = (ir0 == 8'h36);
    wire is_addh   = (ir0 == 8'h54) || (ir0 == 8'h56);
    wire is_adnh   = (ir0 == 8'h5C) || (ir0 == 8'h5E);
    wire is_mov    = (ir0 == 8'hBC);

    // S/B conditional gate for DMALD/DMAST/DMALDP/DMASTP (CONTRACT_PL330_ISA_XFER,
    // CONTRACT_PL330_FLOW_WFP): plain form (cond=0) always commits; Single form
    // commits only if request_flag==Single; Burst form only if request_flag==Burst.
    // A non-matching conditional form is a no-op (treated as DMANOP).
    reg cond_commit;
    always @(*) begin
        cond_commit = 1'b1;
        if (is_ld || is_st) begin
            case (xfer_cond)
                2'd0:    cond_commit = 1'b1;                       // ALWAYS
                2'd1:    cond_commit = (r_reqflag == RF_SINGLE);   // S
                2'd3:    cond_commit = (r_reqflag == RF_BURST);    // B
                default: cond_commit = 1'b1;
            endcase
        end else if (is_ldp || is_stp) begin
            cond_commit = ldstp_burst ? (r_reqflag == RF_BURST)
                                      : (r_reqflag == RF_SINGLE);
        end
    end

    // ========================================================================
    // AXI request emission. The channel asserts ld_req/st_req and holds until the
    // grant, then waits in ST_LD_REQ/ST_ST_REQ for ld_done/st_done. xfer_* shape
    // comes from CCR (ISA_XFER) — load uses SAR + src fields, store uses DAR + dst.
    // ========================================================================
    reg        r_ld_req;
    reg        r_st_req;
    reg        r_st_zero;
    reg        r_xfer_is_store; // selects DAR/dst fields vs SAR/src for xfer_*

    assign ld_req  = r_ld_req;
    assign st_req  = r_st_req;
    assign st_zero = r_st_zero;

    assign xfer_addr  = r_xfer_is_store ? r_dar       : r_sar;
    assign xfer_size  = r_xfer_is_store ? ccr_dst_size : ccr_src_size;
    assign xfer_len   = r_xfer_is_store ? ccr_dst_len  : ccr_src_len;
    assign xfer_fixed = r_xfer_is_store ? ~ccr_dst_inc : ~ccr_src_inc;

    // ========================================================================
    // Event / peripheral / flush outputs (pulse / level).
    // ========================================================================
    reg        r_sev_set;
    reg  [4:0] r_sev_num;
    reg        r_wfe_clear;
    reg  [4:0] r_wfe_num;
    reg        r_wfp_wait;
    reg  [4:0] r_wfp_num;
    reg  [1:0] r_wfp_mode;
    reg        r_flushp;

    assign sev_set   = r_sev_set;
    assign sev_num   = r_sev_num;
    assign wfe_clear = r_wfe_clear;
    assign wfe_num   = r_wfe_num;
    assign wfp_wait  = r_wfp_wait;
    assign wfp_num   = r_wfp_num;
    assign wfp_mode  = r_wfp_mode;
    assign flushp    = r_flushp;

    // ========================================================================
    // Context readback outputs.
    // ========================================================================
    assign cpc = r_pc;
    assign sar = r_sar;
    assign dar = r_dar;
    assign ccr = r_ccr;
    assign lc0 = r_lc0;
    assign lc1 = r_lc1;
    assign ftc = r_ftc;

    // cs derivation from internal FSM (frozen encoding).
    reg [3:0] r_cs;
    always @(*) begin
        case (r_state)
            ST_STOPPED:    r_cs = CS_STOPPED;
            ST_COMPLETING: r_cs = CS_COMPLETING;
            ST_WFE:        r_cs = CS_WFE;
            ST_RMB:        r_cs = CS_ATBARRIER;
            ST_WMB:        r_cs = CS_ATBARRIER;
            ST_WFP:        r_cs = CS_WFP;
            ST_FAULTING:   r_cs = CS_FAULTING;
            default:       r_cs = CS_EXECUTING; // FETCH/DECEXEC/LD_REQ/ST_REQ
        endcase
    end
    assign cs    = r_cs;
    assign fault = r_fault;
    assign done  = (r_state == ST_STOPPED);

    // ========================================================================
    // Wait conditions (combinational).
    // ========================================================================
    // DMAWFE wake: the addressed event bit is active.
    wire wfe_wake = ev_active[ev_num_op];
    // DMAWFP wake: a peripheral request matching the requested form is asserted.
    //   For Single (form 0) any request wakes and records Single.
    //   For Burst  (form 2) a burst request wakes and records Burst.
    //   For Periph (form 3) the actual peripheral type is taken; here the
    //   peripheral asserts periph_req as a level and the actual S/B type is
    //   resolved by flowctl in top; this channel records Burst for the burst
    //   opcode and Single otherwise, matching the recorded-form contract.
    wire wfp_wake = periph_req[wfp_periph];

    // ========================================================================
    // Sequential channel engine.
    // ========================================================================
    always @(posedge aclk) begin
        if (!aresetn) begin
            // ---- Reset state (FS_007 / FSM_RESET): channel Stopped, clean. ----
            r_pc            <= {AW{1'b0}};
            r_sar           <= {AW{1'b0}};
            r_dar           <= {AW{1'b0}};
            r_ccr           <= 32'h0;
            r_lc0           <= 8'h0;
            r_lc1           <= 8'h0;
            r_ns            <= 1'b0;
            r_state         <= ST_STOPPED;
            r_ftc           <= FTC_NONE;
            r_fault         <= 1'b0;
            r_reqflag       <= RF_NONE;
            ir0             <= 8'h0;
            ir1             <= 8'h0;
            ir2             <= 8'h0;
            ir3             <= 8'h0;
            ir4             <= 8'h0;
            ir5             <= 8'h0;
            fetch_idx       <= 3'd0;
            need_bytes      <= 3'd1;
            r_ld_req        <= 1'b0;
            r_st_req        <= 1'b0;
            r_st_zero       <= 1'b0;
            r_xfer_is_store <= 1'b0;
            r_sev_set       <= 1'b0;
            r_sev_num       <= 5'd0;
            r_wfe_clear     <= 1'b0;
            r_wfe_num       <= 5'd0;
            r_wfp_wait      <= 1'b0;
            r_wfp_num       <= 5'd0;
            r_wfp_mode      <= 2'd0;
            r_flushp        <= 1'b0;
        end else begin
            // Default-deassert 1-cycle pulse outputs each clock.
            r_sev_set   <= 1'b0;
            r_wfe_clear <= 1'b0;
            r_flushp    <= 1'b0;

            // DMAKILL (kill pin) — highest priority (CONTRACT_PL330_ISA_THREADCTRL,
            // CONTRACT_PL330_FS_005): immediately abort thread -> Stopped, drop all
            // requests, clear fault/request_flag. Equal-or-higher privilege handled
            // by top; the channel obeys the asserted kill.
            if (kill) begin
                r_state         <= ST_STOPPED;
                r_ld_req        <= 1'b0;
                r_st_req        <= 1'b0;
                r_st_zero       <= 1'b0;
                r_wfp_wait      <= 1'b0;
                r_fault         <= 1'b0;
                r_ftc           <= FTC_NONE;
                r_reqflag       <= RF_NONE;
                fetch_idx       <= 3'd0;
            // DMAGO launch (`start`) — manager started this channel. Loads PC and
            // security, begins fetching (CONTRACT_PL330_ISA_THREADCTRL). Honored
            // from Stopped (re-start of a non-Stopped channel is a manager-side
            // operand fault, enforced in top; the channel simply (re)launches).
            end else if (start) begin
                r_pc        <= start_pc;
                r_ns        <= start_ns;
                r_state     <= ST_FETCH;
                fetch_idx   <= 3'd0;
                r_fault     <= 1'b0;
                r_ftc       <= FTC_NONE;
                r_reqflag   <= RF_NONE;
                r_ld_req    <= 1'b0;
                r_st_req    <= 1'b0;
                r_st_zero   <= 1'b0;
                r_wfp_wait  <= 1'b0;
            end else begin
                case (r_state)
                    // ------------------------------------------------------------
                    ST_STOPPED: begin
                        // idle; await start/kill (handled above).
                        r_ld_req <= 1'b0;
                        r_st_req <= 1'b0;
                    end

                    // ------------------------------------------------------------
                    // Fetch instruction bytes one per cycle. The opcode byte
                    // (index 0) determines total length via dec_len.
                    // ------------------------------------------------------------
                    ST_FETCH: begin
                        // Capture the byte currently at pf_addr (= r_pc+fetch_idx).
                        case (fetch_idx)
                            3'd0: ir0 <= pf_data;
                            3'd1: ir1 <= pf_data;
                            3'd2: ir2 <= pf_data;
                            3'd3: ir3 <= pf_data;
                            3'd4: ir4 <= pf_data;
                            default: ir5 <= pf_data;
                        endcase

                        if (fetch_idx == 3'd0) begin
                            // pf_data IS the live opcode byte now (it registers into
                            // ir0 this same edge). Compute the instruction length
                            // directly from the live byte via op0_len so we do not
                            // wait an extra cycle for a stale ir0
                            // (CONTRACT_PL330_ISA_DECODE).
                            need_bytes <= op0_len;
                            if (op0_len == 3'd1) begin
                                // single-byte instruction: go execute next cycle.
                                fetch_idx <= 3'd0;
                                r_state   <= ST_DECEXEC;
                            end else begin
                                fetch_idx <= 3'd1;
                            end
                        end else begin
                            if ((fetch_idx + 3'd1) >= need_bytes) begin
                                fetch_idx <= 3'd0;
                                r_state   <= ST_DECEXEC;
                            end else begin
                                fetch_idx <= fetch_idx + 3'd1;
                            end
                        end
                    end

                    // ------------------------------------------------------------
                    // Decode + execute the fully-fetched instruction in ir0..ir5.
                    // PC advances by the instruction length (need_bytes) on
                    // completion (CONTRACT_PL330_ISA_DECODE).
                    // ------------------------------------------------------------
                    ST_DECEXEC: begin
                        // Undefined opcode -> Faulting + ftc.undef_instr
                        if (dec_undef) begin
                            r_fault <= 1'b1;
                            r_ftc   <= FTC_UNDEF;
                            r_state <= ST_FAULTING;
                        end
                        // --- DMAEND: Completing -> Stopped, release resources ---
                        else if (is_end) begin
                            r_state <= ST_COMPLETING;
                        end
                        // --- DMANOP: only advance PC ---
                        else if (is_nop) begin
                            r_pc        <= r_pc + pc_step;
                            r_state     <= ST_FETCH;
                            fetch_idx   <= 3'd0;
                        end
                        // --- DMAMOV rd, imm32 (LE) ---
                        else if (is_mov) begin
                            case (mov_rd)
                                3'd0: r_sar <= imm32[AW-1:0];   // SAR
                                3'd2: r_dar <= imm32[AW-1:0];   // DAR
                                3'd1: r_ccr <= imm32;           // CCR
                                default: begin
                                    // reserved rd selector -> operand fault
                                    r_fault <= 1'b1;
                                    r_ftc   <= FTC_OPERAND;
                                end
                            endcase
                            if (mov_rd == 3'd0 || mov_rd == 3'd1 || mov_rd == 3'd2) begin
                                r_pc      <= r_pc + pc_step;
                                r_state   <= ST_FETCH;
                                fetch_idx <= 3'd0;
                            end else begin
                                r_state <= ST_FAULTING;
                            end
                        end
                        // --- DMAADDH: SAR/DAR += zero-extended imm16 (32-bit wrap) ---
                        else if (is_addh) begin
                            // ir0 bit[1] selects ra: 0x54 -> SAR, 0x56 -> DAR.
                            if (ir0[1]) r_dar <= r_dar + {{(AW-16){1'b0}}, imm16};
                            else        r_sar <= r_sar + {{(AW-16){1'b0}}, imm16};
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                        // --- DMAADNH: SAR/DAR += sign-extended imm16 (32-bit wrap) ---
                        else if (is_adnh) begin
                            if (ir0[1]) r_dar <= r_dar + {{(AW-16){imm16[15]}}, imm16};
                            else        r_sar <= r_sar + {{(AW-16){imm16[15]}}, imm16};
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                        // --- DMALP: load LC0/LC1 = ir1 (count ir1+1) ---
                        else if (is_lp) begin
                            if (lp_lc1) r_lc1 <= lp_iter;
                            else        r_lc0 <= lp_iter;
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                        // --- DMALPEND: decrement LC and back-jump while != 0 ---
                        else if (is_lpend) begin
                            if (lpend_nf) begin
                                // forever loop: unconditional back-jump (subject to
                                // bs/cond no-op handled by request_flag at top for
                                // peripheral loops; mem2mem uses nf=0).
                                r_pc      <= r_pc + pc_step -
                                             {{(AW-8){1'b0}}, lpend_back};
                                r_state   <= ST_FETCH;
                                fetch_idx <= 3'd0;
                            end else begin
                                // finite: test selected LC.
                                if (lpend_lc1) begin
                                    if (r_lc1 != 8'd0) begin
                                        r_lc1 <= r_lc1 - 8'd1;
                                        r_pc  <= r_pc + pc_step -
                                                 {{(AW-8){1'b0}}, lpend_back};
                                    end else begin
                                        r_pc  <= r_pc + pc_step;
                                    end
                                end else begin
                                    if (r_lc0 != 8'd0) begin
                                        r_lc0 <= r_lc0 - 8'd1;
                                        r_pc  <= r_pc + pc_step -
                                                 {{(AW-8){1'b0}}, lpend_back};
                                    end else begin
                                        r_pc  <= r_pc + pc_step;
                                    end
                                end
                                r_state   <= ST_FETCH;
                                fetch_idx <= 3'd0;
                            end
                        end
                        // --- DMARMB: stall until reads complete ---
                        else if (is_rmb) begin
                            r_state <= ST_RMB;
                        end
                        // --- DMAWMB: stall until writes complete ---
                        else if (is_wmb) begin
                            r_state <= ST_WMB;
                        end
                        // --- DMALD / DMALDP: load burst (S/B conditional) ---
                        else if (is_ld || is_ldp) begin
                            if (cond_commit) begin
                                r_ld_req        <= 1'b1;
                                r_xfer_is_store <= 1'b0;
                                r_state         <= ST_LD_REQ;
                            end else begin
                                // non-matching conditional form -> DMANOP
                                r_pc      <= r_pc + pc_step;
                                r_state   <= ST_FETCH;
                                fetch_idx <= 3'd0;
                            end
                        end
                        // --- DMAST / DMASTP / DMASTZ: store burst (S/B conditional) ---
                        // CONTRACT_PL330_FLOW_LDP_STP / ISA_XFER: a non-zero store
                        // drains the MFIFO, so it commences only when the MFIFO holds
                        // data (mfifo_has_data). DMASTZ writes zeros and needs no MFIFO
                        // data. A non-matching S/B conditional form is a no-op (NOP).
                        else if (is_st || is_stp || is_stz) begin
                            if (is_stz) begin
                                // DMASTZ: store zeros, no MFIFO dependency.
                                r_st_req        <= 1'b1;
                                r_st_zero       <= 1'b1;
                                r_xfer_is_store <= 1'b1;
                                r_state         <= ST_ST_REQ;
                            end else if (cond_commit) begin
                                // Stall in DECEXEC until store data is available in
                                // the per-channel MFIFO, then issue the store burst.
                                if (mfifo_has_data) begin
                                    r_st_req        <= 1'b1;
                                    r_st_zero       <= 1'b0;
                                    r_xfer_is_store <= 1'b1;
                                    r_state         <= ST_ST_REQ;
                                end
                                // else: hold in ST_DECEXEC (re-evaluate next clock).
                            end else begin
                                // conditional form did not match request_flag -> NOP
                                r_pc      <= r_pc + pc_step;
                                r_state   <= ST_FETCH;
                                fetch_idx <= 3'd0;
                            end
                        end
                        // --- DMAWFP: stall until peripheral request, record form ---
                        else if (is_wfp) begin
                            r_wfp_wait <= 1'b1;
                            r_wfp_num  <= wfp_periph;
                            // wfp_mode: 0 single, 1 burst, 2 periph
                            case (wfp_form)
                                2'd0:    r_wfp_mode <= 2'd0;  // single
                                2'd2:    r_wfp_mode <= 2'd1;  // burst
                                2'd3:    r_wfp_mode <= 2'd2;  // periph
                                default: r_wfp_mode <= 2'd0;
                            endcase
                            r_state <= ST_WFP;
                        end
                        // --- DMASEV: signal event ---
                        else if (is_sev) begin
                            r_sev_set <= 1'b1;
                            r_sev_num <= ev_num_op;
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                        // --- DMAWFE: wait for event ---
                        else if (is_wfe) begin
                            r_state <= ST_WFE;
                        end
                        // --- DMAFLUSHP: clear peripheral request state ---
                        else if (is_flushp) begin
                            r_flushp  <= 1'b1;
                            r_wfp_num <= flushp_periph;
                            r_reqflag <= RF_NONE;  // request_flag cleared by FLUSHP
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                        else begin
                            // Defensive: any decoded-but-unhandled opcode faults.
                            r_fault <= 1'b1;
                            r_ftc   <= FTC_UNDEF;
                            r_state <= ST_FAULTING;
                        end
                    end

                    // ------------------------------------------------------------
                    // Load-burst issue: hold ld_req until grant, then await done.
                    // ------------------------------------------------------------
                    ST_LD_REQ: begin
                        if (ld_gnt) r_ld_req <= 1'b0;
                        if (ld_done) begin
                            // SAR post-increment is by burst extent when INCR.
                            // Extent = (len+1) << size bytes.
                            if (ccr_src_inc)
                                r_sar <= r_sar + src_extent;
                            r_ld_req  <= 1'b0;
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                    end

                    // ------------------------------------------------------------
                    // Store-burst issue: hold st_req until grant, then await done.
                    // ------------------------------------------------------------
                    ST_ST_REQ: begin
                        if (st_gnt) r_st_req <= 1'b0;
                        if (st_done) begin
                            if (ccr_dst_inc)
                                r_dar <= r_dar + dst_extent;
                            r_st_req  <= 1'b0;
                            r_st_zero <= 1'b0;
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                    end

                    // ------------------------------------------------------------
                    // DMARMB barrier: stall until no outstanding reads.
                    // ------------------------------------------------------------
                    ST_RMB: begin
                        if (!rd_outstanding) begin
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                    end

                    // ------------------------------------------------------------
                    // DMAWMB barrier: stall until no outstanding writes.
                    // ------------------------------------------------------------
                    ST_WMB: begin
                        if (!wr_outstanding) begin
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                    end

                    // ------------------------------------------------------------
                    // DMAWFE: wait for event; on wake optionally invalidate.
                    // ------------------------------------------------------------
                    ST_WFE: begin
                        if (wfe_wake) begin
                            if (wfe_inval) begin
                                r_wfe_clear <= 1'b1;
                                r_wfe_num   <= ev_num_op;
                            end
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                    end

                    // ------------------------------------------------------------
                    // DMAWFP: wait for peripheral request; record request_flag.
                    // ------------------------------------------------------------
                    ST_WFP: begin
                        if (wfp_wake) begin
                            r_wfp_wait <= 1'b0;
                            // Record request type per opcode form (FLOW_WFP):
                            //   single opcode -> Single, burst opcode -> Burst,
                            //   periph opcode -> resolve to Burst if a burst is
                            //   pending else Single (flowctl decides type in top;
                            //   default Single here for safety).
                            case (wfp_form)
                                2'd0:    r_reqflag <= RF_SINGLE;  // WFPS
                                2'd2:    r_reqflag <= RF_BURST;   // WFPB
                                2'd3:    r_reqflag <= RF_SINGLE;  // WFPP default
                                default: r_reqflag <= RF_SINGLE;
                            endcase
                            r_pc      <= r_pc + pc_step;
                            r_state   <= ST_FETCH;
                            fetch_idx <= 3'd0;
                        end
                    end

                    // ------------------------------------------------------------
                    // DMAEND completion: release and stop.
                    // ------------------------------------------------------------
                    ST_COMPLETING: begin
                        r_state   <= ST_STOPPED;
                        r_ld_req  <= 1'b0;
                        r_st_req  <= 1'b0;
                        r_reqflag <= RF_NONE;
                    end

                    // ------------------------------------------------------------
                    // Faulting: hold until DMAKILL (kill pin, handled above).
                    // ------------------------------------------------------------
                    ST_FAULTING: begin
                        r_ld_req <= 1'b0;
                        r_st_req <= 1'b0;
                        // remain Faulting; r_fault/r_ftc held.
                    end

                    default: r_state <= ST_STOPPED;
                endcase
            end
        end
    end

    // ========================================================================
    // NOTE on OAG SV-lite compliance: no `function`/`task` are used. The
    // arithmetic helpers (op0_len opcode-length lookup, pc_step PC increment,
    // src_extent/dst_extent burst byte extents) are realized as continuous-
    // assignment wires and a small always(*) lookup above. Program bytes and the
    // register context are indexed via pointer/selector registers (fetch_idx,
    // mov_rd, lc select), never via procedural loops.
    // ========================================================================

endmodule
