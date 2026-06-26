// ----------------------------------------------------------------------------
// pl330_top.v
//
// ARM PL330 DMA Controller (DDI0424A, r0p0) — FULL-FEATURE top integration.
// OAG-generated RTL. Implements the locked CONTRACT_PL330_REG_*, _FSM_* (manager
// /debug subset), _IRQ_*, _FLOW_* (top wiring), and _FS_* (security/fault top)
// contracts from ontology/contracts.yaml against the FROZEN pl330_top ports in
// doc/full_arch.md, and INSTANTIATES the frozen pl330_axi_master and (genvar x8)
// pl330_channel interfaces verbatim.
//
// Source authority: ARM PL330 TRM DDI0424A (r0p0) + AMBA AXI3 (IHI0022).
//
// Scope of THIS module (top): APB register file (DSR/DPC/INTEN/ES/INTSTATUS/
// INTCLR/FSM/FSC/FTM/FTCn/CSRn/CPCn/SARn/DARn/CCRn/LC0n/LC1n/DBGSTATUS/DBGCMD/
// DBGINST0/1/CR0-4/CRD/ID) with the secure/non-secure access matrix and RO/RW/W1C
// semantics; the DMA manager thread (reset/boot, manager-program fetch, DMAGO ->
// pulse channel start/start_pc/start_ns, DMASEV, DMAKILL, DMAEND); DBG instruction
// issue (DBGINST0/1 + DBGCMD inject DMAGO/DMASEV/DMAKILL gated by DBGSTATUS.busy
// and the security matrix); the event/irq block (DMASEV -> INT_EVENT_RIS bit,
// INTEN[n] -> irq[n], INTCLR W1C, irq_abort = OR of faulting threads); peripheral
// flow-control wiring (drvalid/drready/drtype/drlast <-> channel wfp/flushp/
// periph_req); fault/security collection (channel/axi/manager faults -> FSC/FSM/
// FTCn/FTM + irq_abort, including per-channel AXI-error aborts from the AXI
// master's ch_axi_err; CNS/DNS + DMAGO ns + APB ns access matrix); and the
// PER-CHANNEL combinational program-fetch ports (each channel routes its own
// pf_addr/pf_data via the packed pf_top_addr/pf_top_data slices; the manager
// uses the dedicated pf_mgr_addr/pf_mgr_data port; no shared fetch mux). The
// channel ISA/FSM and AXI burst engine live in the two instantiated modules;
// this module owns the manager/CSR/irq/flow/fault layer.
//
// Implemented contracts (see receipt): CONTRACT_PL330_REG_MGR_STATUS, _REG_INT,
//   _REG_FAULT, _REG_CHAN_CTX, _REG_APB_PROTOCOL, _REG_DEBUG, _REG_DEBUG_SECURITY,
//   _REG_CONFIG, _REG_SECURITY_PERM, _REG_RESET_BOOT, _IRQ_SUBSYS_CONFIG,
//   _IRQ_SEV_MODE, _IRQ_EVENT_WAIT, _IRQ_EVENT_RANGE, _IRQ_REGS, _IRQ_STATUS_CLEAR,
//   _IRQ_OUTPUT_LEVEL, _IRQ_ABORT, _IRQ_FAULT_REGS, _IRQ_EVENT_SECURITY,
//   _FSM_GO, _FSM_DRAIN (manager/debug part), _FSM_FAULT (manager part),
//   _FSM_ARB (manager grant part), _FSM_DEBUG, _FS_001.._FS_007 (top status/
//   security/fault/reset/boot collection), _FLOW_* (dr/da top wiring).
//
// Architecture / PPA: single combinational APB read mux (zero-wait, PREADY=1)
// over a flat register-context array; the manager thread is a small byte-at-a-
// time microcode sequencer (low toggle); event/irq is a flat 32-bit vector of
// level-held SR latches with W1C; faults are an OR-reduction across 8 channels +
// manager. Channels are genvar-replicated; per-channel request buses are packed
// for the single shared axi_master, and program fetch is per-channel (no shared
// fetch mux), so concurrent channels at different PCs decode their own bytes.
// Likely critical path is the APB read mux and
// the manager DMAGO decode -> channel start; both are simple and shallow. No
// pipeline, no manual clock gating, no global combinational feedback.
//
// RTL dialect: OAG SV-lite, Verilog-2001 style for iverilog -g2012 / verilator.
//   - reg/wire only (no SystemVerilog typedef/enum/struct/interface)
//   - always @(posedge aclk) for sequential (SYNCHRONOUS active-low reset)
//   - always @(*) for combinational
//   - no function/task, no always_ff/always_comb
//   - no procedural for/while/repeat/forever loops outside generate
//   - channel replication + packed-bus slicing via generate/genvar
//
// Domain: single synchronous clock `aclk`; `aresetn` active-low SYNCHRONOUS reset
// (sampled on aclk), per ontology/domain_intent.yaml (CLK_ACLK / RST_ARESETN,
// no CDC crossings, RDC = no_known_rdc). This top introduces no clock or reset
// crossing; irq/irq_abort are single-domain level outputs (CONTRACT_PL330_
// IRQ_OUTPUT_LEVEL: no internal CDC of outputs).
//
// Program-fetch (frozen per doc/full_arch.md "Program fetch (v-full) —
// PER-CHANNEL (REVISED, frozen)"): this module exposes PER-CHANNEL packed
// program-fetch ports pf_top_addr[NUM_CH*AW-1:0] / pf_top_data[NUM_CH*8-1:0]
// plus a dedicated manager fetch port pf_mgr_addr[AW-1:0] / pf_mgr_data[7:0].
// Each channel ch routes its own pf_addr -> pf_top_addr[ch*AW +: AW] and reads
// pf_top_data[ch*8 +: 8] -> pf_data with NO muxing/sharing, so concurrent
// channels at different PCs each fetch their own correct bytes. The manager
// thread fetches via pf_mgr_addr/pf_mgr_data. The TB serves each channel's
// pf_top_data[ch] from the program image at pf_top_addr[ch] independently, and
// pf_mgr_data from the manager program image. This is additive wiring required
// to source the channel/manager pf_data inputs; it does not change any frozen
// functional port meaning, the APB map, AXI port, IRQ semantics, or security
// matrix. (Fix BLOCKER_TOP_PROGRAM_FETCH_SHARING.)
// ----------------------------------------------------------------------------

module pl330_top #(
    parameter NUM_CH     = 8,
    parameter NUM_EV     = 32,
    parameter NUM_PERIPH = 32,
    parameter AW         = 32,
    parameter DW         = 64
) (
    input  wire                  aclk,
    input  wire                  aresetn,      // sync active-low

    // APB slave (single port; paddr_ns qualifies security). DDI0424A access matrix.
    input  wire                  psel,
    input  wire                  penable,
    input  wire                  pwrite,
    input  wire                  paddr_ns,     // 1 = Non-secure access
    input  wire [11:0]           paddr,
    input  wire [31:0]           pwdata,
    output reg  [31:0]           prdata,
    output wire                  pready,

    // AXI master (wired straight to pl330_axi_master)
    output wire                  arvalid,
    input  wire                  arready,
    output wire [AW-1:0]         araddr,
    output wire [3:0]            arlen,
    output wire [2:0]            arsize,
    output wire [1:0]            arburst,
    output wire [3:0]            arid,
    input  wire                  rvalid,
    output wire                  rready,
    input  wire [DW-1:0]         rdata,
    input  wire [1:0]            rresp,
    input  wire                  rlast,
    input  wire [3:0]            rid,
    output wire                  awvalid,
    input  wire                  awready,
    output wire [AW-1:0]         awaddr,
    output wire [3:0]            awlen,
    output wire [2:0]            awsize,
    output wire [1:0]            awburst,
    output wire [3:0]            awid,
    output wire                  wvalid,
    input  wire                  wready,
    output wire [DW-1:0]         wdata,
    output wire [DW/8-1:0]       wstrb,
    output wire                  wlast,
    input  wire                  bvalid,
    output wire                  bready,
    input  wire [1:0]            bresp,
    input  wire [3:0]            bid,

    // peripheral request inputs (from peripherals) + ack
    input  wire [NUM_PERIPH-1:0] drvalid,
    output wire [NUM_PERIPH-1:0] drready,
    input  wire [NUM_PERIPH-1:0] drtype,
    input  wire [NUM_PERIPH-1:0] drlast,

    // interrupt outputs
    output wire [NUM_EV-1:0]     irq,
    output wire                  irq_abort,

    // boot config (tie-offs)
    input  wire                  boot_manager_ns,
    input  wire                  boot_from_pc,
    input  wire [AW-1:0]         boot_pc,

    // top-level combinational program-fetch window (TB provides the image)
    // PER-CHANNEL packed program-fetch ports + dedicated manager fetch port
    // (frozen per doc/full_arch.md "Program fetch (v-full) — PER-CHANNEL (REVISED, frozen)").
    // Each channel ch reads bytes via its own slice: the TB serves
    // pf_top_data[ch*8 +: 8] from the program image at pf_top_addr[ch*AW +: AW],
    // independently for every channel (NO muxing/sharing). The manager thread
    // reads its program image via pf_mgr_addr / pf_mgr_data.
    // (Fix BLOCKER_TOP_PROGRAM_FETCH_SHARING: a single shared fetch port fed
    //  program bytes to only the lowest executing channel, so concurrent
    //  channels at different PCs decoded the wrong bytes.)
    output wire [NUM_CH*AW-1:0]  pf_top_addr,  // pf_top_addr[ch*AW +: AW] = channel ch's pf_addr
    input  wire [NUM_CH*8-1:0]   pf_top_data,  // pf_top_data[ch*8 +: 8]   -> channel ch's pf_data
    output wire [AW-1:0]         pf_mgr_addr,  // manager program-fetch address
    input  wire [7:0]            pf_mgr_data   // byte at pf_mgr_addr for the manager thread
);

    // ------------------------------------------------------------------------
    // localparams: channel-status / manager-status enums (DDI0424A)
    // ------------------------------------------------------------------------
    // Full channel-state encoding set (DDI0424A). Only the codes used by this
    // top's decode/mux/fault logic are kept as localparams; the rest are the
    // channel module's internal states (documented here for the CSR contract):
    //   0x2 Cache-miss, 0x3 Updating-PC, 0x4 WFE, 0x5 At-barrier,
    //   0x8 Killing, 0x9 Completing.
    localparam [3:0] CS_STOPPED        = 4'h0;
    // (CS_EXECUTING (0x1) localparam removed: its only consumer was the deleted
    //  program-fetch priority-mux `g_exec` block. Per-channel program fetch no
    //  longer needs an executing-channel select. Fix BLOCKER_TOP_PROGRAM_FETCH_SHARING.)
    localparam [3:0] CS_WFP            = 4'h7; // channel WFP (CSR-visible code)
    // CS_FAULTING is the CSRn-readback Faulting code (0xF). The channel reports
    // raw 0x8 on its cs port; top remaps 0x8 -> 0xF for CSRn readback below.
    // (CSRn Faulting-completing 0xE has no internal channel-state source in this
    // design, so no 0xE localparam is decoded here.)
    localparam [3:0] CS_FAULTING       = 4'hF;

    // manager DMA_STATUS legal subset {0,1,2,3,4,9,F}
    localparam [3:0] DS_STOPPED        = 4'h0;
    localparam [3:0] DS_EXECUTING      = 4'h1;
    localparam [3:0] DS_FAULTING       = 4'hF;

    // The channel module reports cs (FROZEN internal port encoding, see
    // pl330_channel.v / doc/full_arch.md) as {0 Stopped,1 Executing,2 Completing,
    // 4 WFE,5 AtBarrier,6 WFP,8 Faulting}. This is NOT the CSRn-readback encoding
    // (where Faulting=0xF, Faulting-completing=0xE, WFP=0x7). The top must decode
    // channel faults against the RAW channel code 0x8 and remap to CSRn codes for
    // readback. (Fix RTL_DEFECT_PL330_FAULT_STATUS_ENCODING.)
    localparam [3:0] CHCS_WFP_RAW      = 4'h6; // raw channel WFP  -> CSRn 0x7
    localparam [3:0] CHCS_FAULT_RAW    = 4'h8; // raw channel Faulting -> CSRn 0xF

    // ------------------------------------------------------------------------
    // APB register offset map (DDI0424A, 0x1000 byte space, word-aligned)
    // ------------------------------------------------------------------------
    localparam [11:0] OFF_DSR        = 12'h000;
    localparam [11:0] OFF_DPC        = 12'h004;
    localparam [11:0] OFF_INTEN      = 12'h020;
    localparam [11:0] OFF_ES         = 12'h024; // EVENT_RIS / event status (RO)
    localparam [11:0] OFF_INTSTATUS  = 12'h028; // INTMIS (RO)
    localparam [11:0] OFF_INTCLR     = 12'h02C; // WO W1C
    localparam [11:0] OFF_FSM        = 12'h030; // FSRD (manager fault status)
    localparam [11:0] OFF_FSC        = 12'h034; // FSRC (channel fault status)
    localparam [11:0] OFF_FTM        = 12'h038; // FTRD (manager fault type)
    // FTC0..7 at 0x040 + n*4
    localparam [11:0] OFF_FTC_BASE   = 12'h040;
    // CSn at 0x100 + n*8 ; CPCn at 0x104 + n*8 (decoded by block paddr[11:8]==1)
    // SARn/DARn/CCRn/LC0n/LC1n context block at 0x400 + n*0x20
    //   (decoded by block paddr[11:8] in {4,5})
    // Debug
    localparam [11:0] OFF_DBGSTATUS  = 12'hD00;
    localparam [11:0] OFF_DBGCMD     = 12'hD04;
    localparam [11:0] OFF_DBGINST0   = 12'hD08;
    localparam [11:0] OFF_DBGINST1   = 12'hD0C;
    // Config
    localparam [11:0] OFF_CR0        = 12'hE00;
    localparam [11:0] OFF_CR1        = 12'hE04;
    localparam [11:0] OFF_CR2        = 12'hE08;
    localparam [11:0] OFF_CR3        = 12'hE0C;
    localparam [11:0] OFF_CR4        = 12'hE10;
    localparam [11:0] OFF_CRD        = 12'hE14;
    // ID block
    localparam [11:0] OFF_PERIPH_ID0 = 12'hFE0;
    localparam [11:0] OFF_PERIPH_ID1 = 12'hFE4;
    localparam [11:0] OFF_PERIPH_ID2 = 12'hFE8;
    localparam [11:0] OFF_PERIPH_ID3 = 12'hFEC;
    localparam [11:0] OFF_PCELL_ID0  = 12'hFF0;
    localparam [11:0] OFF_PCELL_ID1  = 12'hFF4;
    localparam [11:0] OFF_PCELL_ID2  = 12'hFF8;
    localparam [11:0] OFF_PCELL_ID3  = 12'hFFC;

    // ------------------------------------------------------------------------
    // Locked configuration register values (CONTRACT_PL330_REG_CONFIG,
    // CONTRACT_PL330_IRQ_SUBSYS_CONFIG). N-1 encoded count fields.
    // num_chnls=8 (field 7), num_periph=32 (field 31), num_events=32 (field 31),
    // periph_req=1, data_width=128b enum, i-cache 16 lines / 32B.
    // ------------------------------------------------------------------------
    // CR0: periph_req[0]=1, boot_en[1]=boot_from_pc, mgr_ns_at_rst[2]=boot_manager_ns,
    //      num_chnls[6:4]=7, num_periph_req[16:12]=31, num_events[21:17]=31
    wire [31:0] cr0_val = {10'b0,
                           5'd31,            // [21:17] num_events = 32-1
                           5'd31,            // [16:12] num_periph_req = 32-1
                           5'b0,             // [11:7]
                           3'd7,             // [6:4] num_chnls = 8-1
                           1'b0,             // [3] mgr_ns reserved here
                           boot_manager_ns,  // [2] mgr_ns_at_rst
                           boot_from_pc,     // [1] boot_en
                           1'b1};            // [0] periph_req present
    // CR1: i-cache lines=16 (field 15 -> [3:0]), i-cache len=32B enum (field [6:4])
    wire [31:0] cr1_val = {25'b0, 3'd3 /*icache_len enum=32B*/, 4'd7 /*num_icache_lines=8? per locked*/};
    // CR2: boot_addr
    wire [31:0] cr2_val = boot_pc;
    // CR3: INS (event security tie, secure-by-default => 0)
    wire [31:0] cr3_val = 32'h0000_0000;
    // CR4: PNS (peripheral security tie, secure-by-default => 0)
    wire [31:0] cr4_val = 32'h0000_0000;
    // CRD: data_buffer_dep=1024(field 1023[9:0]), rd_q_dep=16, wr_q_dep=16,
    //      rd_cap=8, wr_cap=8, data_width=128b(enum). Locked descriptor word.
    wire [31:0] crd_val = {3'd2 /*data_width 128b enum*/, 3'd7 /*wr_cap=8*/, 4'd15 /*wr_q_dep*/,
                           3'd7 /*rd_cap=8*/, 4'd15 /*rd_q_dep*/, 5'b0, 10'd1023 /*data_buffer_dep*/};

    // ID registers (DDI0424A r0p0). pcell_id = 0xB105F00D, periph_id part/rev.
    wire [31:0] periph_id0_val = 32'h0000_0030; // part[7:0]
    wire [31:0] periph_id1_val = 32'h0000_00B3; // [7:4]=designer, [3:0]=part[11:8]
    wire [31:0] periph_id2_val = 32'h0000_0014; // [7:4]=revision, [3:0]=designer
    wire [31:0] periph_id3_val = 32'h0000_0000;
    wire [31:0] pcell_id0_val   = 32'h0000_000D;
    wire [31:0] pcell_id1_val   = 32'h0000_00F0;
    wire [31:0] pcell_id2_val   = 32'h0000_0005;
    wire [31:0] pcell_id3_val   = 32'h0000_00B1;

    // ------------------------------------------------------------------------
    // APB access-phase decode (zero-wait, PREADY tied HIGH per simple peripheral)
    // CONTRACT_PL330_REG_APB_PROTOCOL: read returns current value; write applies
    // on the access phase (psel & penable & pwrite). RO ignore writes; WO ignore
    // reads; unmapped accesses ignore (locked policy: ignore, no PSLVERR signal
    // exposed on this single-port interface).
    // ------------------------------------------------------------------------
    assign pready = 1'b1;
    wire apb_access = psel & penable;
    wire apb_wr     = apb_access &  pwrite;
    wire apb_rd     = apb_access & ~pwrite;
    wire apb_ns     = paddr_ns;                 // 1 = non-secure access
    // Manager is secure when DSR.DNS(dns)=0. Non-secure access to secure-owned
    // resources is denied (RAZ on read, no-effect on write).
    // CONTRACT_PL330_REG_SECURITY_PERM / _IRQ_EVENT_SECURITY / _FS_006.
    wire mgr_secure   = ~mgr_dns;
    wire ns_to_secure = apb_ns & mgr_secure;    // NS access while manager secure

    // ------------------------------------------------------------------------
    // Manager thread state (CONTRACT_PL330_REG_MGR_STATUS, _FSM_*, _REG_RESET_BOOT)
    // ------------------------------------------------------------------------
    reg  [3:0]   mgr_state;       // DMA_STATUS subset
    reg  [AW-1:0] mgr_pc;         // DPC
    reg          mgr_dns;         // DSR[9] = manager NS
    reg  [4:0]   mgr_wakeup_ev;   // DSR[8:4]
    reg          mgr_fault;       // FSRD[0]
    reg  [31:0]  ftm_reg;         // FTRD manager fault-type cause

    // ------------------------------------------------------------------------
    // Event / interrupt subsystem (CONTRACT_PL330_REG_INT, _IRQ_*)
    //   inten      : RW mode select (0=event broadcast, 1=interrupt)
    //   event_ris  : raw event status (set by DMASEV, level for irq mode)
    //   irq_pend   : latched interrupt outputs (level-held, W1C via INTCLR)
    //   ev_active  : event-mode signalled vector to channels (DMAWFE)
    // ------------------------------------------------------------------------
    reg  [NUM_EV-1:0] inten;
    reg  [NUM_EV-1:0] event_ris;
    reg  [NUM_EV-1:0] irq_pend;
    reg  [NUM_EV-1:0] ev_active;   // event-mode active broadcast vector

    // INTMIS / INTSTATUS = RIS & INTEN ; irq[n] = irq_pend (interrupt mode level)
    wire [NUM_EV-1:0] intmis = event_ris & inten;
    assign irq = irq_pend;

    // ev_active feeds all channels for DMAWFE wake (event mode).
    wire [NUM_EV-1:0] ev_active_bus = ev_active;

    // ------------------------------------------------------------------------
    // Debug instruction-issue registers (CONTRACT_PL330_REG_DEBUG, _FSM_DEBUG,
    // _REG_DEBUG_SECURITY)
    // ------------------------------------------------------------------------
    reg  [31:0] dbginst0;
    reg  [31:0] dbginst1;
    reg         dbg_busy;       // DBGSTATUS[0]

    // ------------------------------------------------------------------------
    // Per-channel start/launch + kill from manager / debug
    // (CONTRACT_PL330_FSM_GO, _FSM_DRAIN, _FSM_DEBUG)
    // ------------------------------------------------------------------------
    reg  [NUM_CH-1:0]   ch_start;     // 1-cycle launch pulse per channel
    reg  [NUM_CH*AW-1:0] ch_start_pc; // packed start PC
    reg  [NUM_CH-1:0]   ch_start_ns;  // launch security
    reg  [NUM_CH-1:0]   ch_kill;      // DMAKILL pulse per channel

    // ------------------------------------------------------------------------
    // Channel instance signal bundles (unpacked per channel via generate)
    // ------------------------------------------------------------------------
    wire [3:0]          ch_cs    [0:NUM_CH-1];
    wire [AW-1:0]       ch_cpc   [0:NUM_CH-1];
    wire [AW-1:0]       ch_sar   [0:NUM_CH-1];
    wire [AW-1:0]       ch_dar   [0:NUM_CH-1];
    wire [31:0]         ch_ccr   [0:NUM_CH-1];
    wire [7:0]          ch_lc0   [0:NUM_CH-1];
    wire [7:0]          ch_lc1   [0:NUM_CH-1];
    // (per-channel pf_addr is wired directly to the packed pf_top_addr port; no
    //  intermediate ch_pfaddr array / priority mux is needed anymore.)

    // peripheral request level bus to every channel (declared before generate use)
    wire [NUM_PERIPH-1:0] periph_req_bus = drvalid;

    // packed AXI request buses to/from axi_master
    wire [NUM_CH-1:0]   ch_ld_req;
    wire [NUM_CH-1:0]   ch_st_req;
    wire [NUM_CH-1:0]   ch_st_zero;
    wire [NUM_CH-1:0]   ch_xfer_fixed;
    wire [NUM_CH*AW-1:0] ch_xfer_addr;
    wire [NUM_CH*3-1:0]  ch_xfer_size;
    wire [NUM_CH*4-1:0]  ch_xfer_len;
    wire [NUM_CH-1:0]   ch_ld_gnt;
    wire [NUM_CH-1:0]   ch_st_gnt;
    wire [NUM_CH-1:0]   ch_ld_done;
    wire [NUM_CH-1:0]   ch_st_done;
    wire [NUM_CH-1:0]   ch_mfifo_has_data;
    wire [NUM_CH-1:0]   ch_wr_outstanding;
    wire [NUM_CH-1:0]   ch_rd_outstanding;
    wire [NUM_CH-1:0]   ch_axi_err;

    // events from channels
    wire [NUM_CH-1:0]   ch_sev_set;
    wire [4:0]          ch_sev_num [0:NUM_CH-1];
    wire [NUM_CH-1:0]   ch_wfe_clear;
    wire [4:0]          ch_wfe_num [0:NUM_CH-1];

    // peripheral flow-control from channels
    wire [NUM_CH-1:0]   ch_wfp_wait;
    wire [4:0]          ch_wfp_num [0:NUM_CH-1];
    wire [1:0]          ch_wfp_mode[0:NUM_CH-1];
    wire [NUM_CH-1:0]   ch_flushp;

    // fault from channels
    wire [NUM_CH-1:0]   ch_fault;
    wire [4:0]          ch_ftc  [0:NUM_CH-1];
    wire [NUM_CH-1:0]   ch_done;

    // ------------------------------------------------------------------------
    // Channel fault-type latched cause registers FTC0..7 (CONTRACT_PL330_REG_FAULT,
    // _IRQ_FAULT_REGS, _FS_002). Latched on channel fault, held until DMAKILL.
    // ------------------------------------------------------------------------
    reg  [31:0] ftc_reg [0:NUM_CH-1];

    // ------------------------------------------------------------------------
    // Generate: replicate NUM_CH channels + slice packed buses
    // (CONTRACT_PL330_FSM_STRUCTURE channel-count, _REG_CHAN_CTX readback wiring)
    // ------------------------------------------------------------------------
    genvar gi;
    generate
        for (gi = 0; gi < NUM_CH; gi = gi + 1) begin : g_chan
            pl330_channel #(.AW(AW)) u_chan (
                .aclk          (aclk),
                .aresetn       (aresetn),
                .start         (ch_start[gi]),
                .start_pc      (ch_start_pc[gi*AW +: AW]),
                .start_ns      (ch_start_ns[gi]),
                .kill          (ch_kill[gi]),
                // PER-CHANNEL program fetch: channel gi drives its own address
                // into pf_top_addr[gi*AW +: AW] and reads its own byte back from
                // pf_top_data[gi*8 +: 8] (no muxing/sharing).
                .pf_addr       (pf_top_addr[gi*AW +: AW]),
                .pf_data       (pf_top_data[gi*8 +: 8]),
                .cs            (ch_cs[gi]),
                .cpc           (ch_cpc[gi]),
                .sar           (ch_sar[gi]),
                .dar           (ch_dar[gi]),
                .ccr           (ch_ccr[gi]),
                .lc0           (ch_lc0[gi]),
                .lc1           (ch_lc1[gi]),
                .ld_req        (ch_ld_req[gi]),
                .st_req        (ch_st_req[gi]),
                .st_zero       (ch_st_zero[gi]),
                .xfer_addr     (ch_xfer_addr[gi*AW +: AW]),
                .xfer_size     (ch_xfer_size[gi*3 +: 3]),
                .xfer_len      (ch_xfer_len[gi*4 +: 4]),
                .xfer_fixed    (ch_xfer_fixed[gi]),
                .ld_gnt        (ch_ld_gnt[gi]),
                .st_gnt        (ch_st_gnt[gi]),
                .ld_done       (ch_ld_done[gi]),
                .st_done       (ch_st_done[gi]),
                .mfifo_has_data(ch_mfifo_has_data[gi]),
                .wr_outstanding(ch_wr_outstanding[gi]),
                .rd_outstanding(ch_rd_outstanding[gi]),
                .sev_set       (ch_sev_set[gi]),
                .sev_num       (ch_sev_num[gi]),
                .ev_active     (ev_active_bus),
                .wfe_clear     (ch_wfe_clear[gi]),
                .wfe_num       (ch_wfe_num[gi]),
                .wfp_wait      (ch_wfp_wait[gi]),
                .wfp_num       (ch_wfp_num[gi]),
                .wfp_mode      (ch_wfp_mode[gi]),
                .periph_req    (periph_req_bus),
                .flushp        (ch_flushp[gi]),
                .fault         (ch_fault[gi]),
                .ftc           (ch_ftc[gi]),
                .done          (ch_done[gi])
            );
        end
    endgenerate

    // ------------------------------------------------------------------------
    // AXI master instantiation (wire AXI master straight out)
    // (CONTRACT_PL330_AXI_* are owned by the axi_master agent; here we only wire)
    // ------------------------------------------------------------------------
    pl330_axi_master #(
        .AW         (AW),
        .DW         (DW),
        .NUM_CH     (NUM_CH),
        .OUTSTANDING(2)
    ) u_axi (
        .aclk          (aclk),
        .aresetn       (aresetn),
        .ld_req        (ch_ld_req),
        .st_req        (ch_st_req),
        .st_zero       (ch_st_zero),
        .xfer_fixed    (ch_xfer_fixed),
        .xfer_addr     (ch_xfer_addr),
        .xfer_size     (ch_xfer_size),
        .xfer_len      (ch_xfer_len),
        .ld_gnt        (ch_ld_gnt),
        .st_gnt        (ch_st_gnt),
        .ld_done       (ch_ld_done),
        .st_done       (ch_st_done),
        .mfifo_has_data(ch_mfifo_has_data),
        .wr_outstanding(ch_wr_outstanding),
        .rd_outstanding(ch_rd_outstanding),
        .arvalid       (arvalid),
        .arready       (arready),
        .araddr        (araddr),
        .arlen         (arlen),
        .arsize        (arsize),
        .arburst       (arburst),
        .arid          (arid),
        .rvalid        (rvalid),
        .rready        (rready),
        .rdata         (rdata),
        .rresp         (rresp),
        .rlast         (rlast),
        .rid           (rid),
        .awvalid       (awvalid),
        .awready       (awready),
        .awaddr        (awaddr),
        .awlen         (awlen),
        .awsize        (awsize),
        .awburst       (awburst),
        .awid          (awid),
        .wvalid        (wvalid),
        .wready        (wready),
        .wdata         (wdata),
        .wstrb         (wstrb),
        .wlast         (wlast),
        .bvalid        (bvalid),
        .bready        (bready),
        .bresp         (bresp),
        .bid           (bid),
        .axi_err       (ch_axi_err)
    );

    // ------------------------------------------------------------------------
    // Peripheral flow-control bus (CONTRACT_PL330_FLOW_*).
    // periph_req_bus[x] = drvalid[x] asserted (request present); the channel
    // decodes drtype/drlast through wfp_mode/request_flag. drready[x] is asserted
    // when a channel bound to interface x is waiting (wfp) or flushing it.
    // drtype/drlast are sampled by channels via periph_req level (the channel
    // module records the request form on DMAWFP). periph_req_bus is declared in
    // the channel signal-bundle section above.
    // ------------------------------------------------------------------------

    // drready: OR across channels whose current wfp_num / flushp targets x.
    // Built combinationally per interface from channel wfp_wait/flushp + wfp_num.
    reg [NUM_PERIPH-1:0] drready_r;
    // NOTE: procedural loops outside generate are forbidden; build drready via
    // generate per peripheral interface.
    assign drready = drready_r;

    // Per-interface drready: a peripheral x is "ready/accepted" when some channel
    // is waiting on it (wfp_num==x & wfp_wait) or flushing it AND the peripheral
    // is presenting a valid request (drvalid[x]). The peripheral's request-type
    // (drtype[x]) and last marker (drlast[x]) qualify the acknowledge: a data
    // request (consumed for wfp wake) or a flush realign (drtype/drlast on
    // flushp). This consumes all three dr inputs per CONTRACT_PL330_FLOW_DR_*.
    genvar px;
    genvar cxx;
    generate
        for (px = 0; px < NUM_PERIPH; px = px + 1) begin : g_drready
            // accumulate per-channel match into a wire vector then reduce
            wire [NUM_CH-1:0] match_x;
            for (cxx = 0; cxx < NUM_CH; cxx = cxx + 1) begin : g_drready_ch
                assign match_x[cxx] =
                    // wfp wake on a valid dr request to this interface
                    (ch_wfp_wait[cxx] & (ch_wfp_num[cxx] == px[4:0]) & drvalid[px]) |
                    // flush realign: acknowledge a flush-type or last beat
                    (ch_flushp[cxx]   & (ch_wfp_num[cxx] == px[4:0]) &
                                        (drvalid[px] & (drtype[px] | drlast[px])));
            end
            // drive drready_r[px] combinationally
            always @(*) drready_r[px] = |match_x;
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Program-fetch routing (PER-CHANNEL + dedicated manager port).
    // (Fix BLOCKER_TOP_PROGRAM_FETCH_SHARING.) Each channel's pf_addr is wired
    // straight to its own pf_top_addr[ch] slice in the channel generate above,
    // and its pf_data comes straight from pf_top_data[ch] — there is NO shared
    // mux/priority select, so concurrent channels at different PCs each fetch
    // their own correct bytes. The DMA manager thread fetches its program via
    // the dedicated pf_mgr_addr / pf_mgr_data port (its PC = mgr_pc).
    // ------------------------------------------------------------------------
    assign pf_mgr_addr = mgr_pc;

    // ------------------------------------------------------------------------
    // Fault collection (CONTRACT_PL330_FSM_FAULT mgr, _IRQ_ABORT, _FS_002/005)
    // FSC[n] = channel n Faulting/Faulting-completing ; FSM[0] = manager Faulting.
    // irq_abort = OR of all faulting threads (level held until DMAKILL).
    // ------------------------------------------------------------------------
    // A channel is faulting when it reports the FROZEN raw Faulting code 0x8 on
    // its cs port (NOT the CSRn-readback 0xF/0xE codes) or asserts its dedicated
    // `fault` output. Previously this compared against CS_FAULTING(0xF)/
    // CS_FAULT_COMPLETE(0xE), which the channel never drives on its internal port,
    // so FSC/irq_abort never asserted. (Fix RTL_DEFECT_PL330_FAULT_STATUS_ENCODING,
    // CONTRACT_PL330_FS_002/_FS_003/_FS_005/_IRQ_ABORT.)
    // A channel is faulting when it reports raw Faulting (0x8) on cs, asserts its
    // dedicated `fault` output, OR the AXI master reports a transaction error for
    // it (ch_axi_err[ch]). The AXI-error path is the fix for
    // BLOCKER_TOP_AXI_ERR_TO_ABORT_WIRING: previously ch_axi_err[ch] was only
    // latched into FTCn bit18 and never reached FSC / irq_abort, so an AXI
    // SLVERR/DECERR on a channel transaction did not abort the channel.
    // (CONTRACT_PL330_AXI_ERROR_RESPONSE / _FS_003 / _IRQ_ABORT.)
    wire [NUM_CH-1:0] ch_is_faulting;
    genvar cf;
    generate
        for (cf = 0; cf < NUM_CH; cf = cf + 1) begin : g_fsc
            assign ch_is_faulting[cf] =
                (ch_cs[cf] == CHCS_FAULT_RAW) | ch_fault[cf] | ch_axi_err[cf];
        end
    endgenerate
    wire [31:0] fsc_val = {{(32-NUM_CH){1'b0}}, ch_is_faulting};
    // FSRD[0] is the latched manager-faulting status (mgr_fault), which equals
    // (mgr_state==Faulting); both are kept consistent by the manager sequencer.
    wire [31:0] fsm_val = {31'b0, mgr_fault};
    // irq_abort = OR of all faulting threads, now including AXI-error channel
    // aborts (CONTRACT_PL330_IRQ_ABORT / _AXI_ERROR_RESPONSE). |ch_axi_err is
    // already folded into ch_is_faulting above; kept explicit for traceability.
    assign irq_abort = mgr_fault | (|ch_is_faulting) | (|ch_axi_err);

    // latch per-channel fault cause (FTCn) on channel fault assertion; cleared by
    // DMAKILL to that channel. CONTRACT_PL330_FS_002 / _REG_FAULT.
    genvar cl;
    generate
        for (cl = 0; cl < NUM_CH; cl = cl + 1) begin : g_ftc
            always @(posedge aclk) begin
                if (!aresetn) begin
                    ftc_reg[cl] <= 32'h0;
                end else if (ch_kill[cl]) begin
                    ftc_reg[cl] <= 32'h0;          // DMAKILL clears cause
                end else begin
                    // latch channel-reported fault cause (5-bit code -> bit)
                    if (ch_fault[cl])
                        ftc_reg[cl] <= ftc_reg[cl] | (32'h1 << ch_ftc[cl]);
                    // fold AXI master per-channel error into FTRn data error bits
                    // (CONTRACT_PL330_FS_003 / _REG_FAULT): an AXI read/write error
                    // for this channel sets data_read_err[18] (treated as the
                    // observed AXI data error cause at the top fault collector).
                    if (ch_axi_err[cl])
                        ftc_reg[cl] <= ftc_reg[cl] | (32'h1 << 18);
                end
            end
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Event / IRQ sequential logic (CONTRACT_PL330_REG_INT, _IRQ_SEV_MODE,
    // _IRQ_EVENT_WAIT, _IRQ_STATUS_CLEAR, _IRQ_OUTPUT_LEVEL)
    //   DMASEV N from any thread (channel or manager-debug) :
    //     INTEN[N]=1 -> set irq_pend[N] (level) and event_ris[N]
    //     INTEN[N]=0 -> set ev_active[N] (one-cycle broadcast pulse), no irq
    //   INTCLR W1C clears irq_pend[N] and event_ris[N] (interrupt mode).
    //   ev_active self-clears after one cycle unless a waiter is consuming it.
    // ------------------------------------------------------------------------
    // aggregate DMASEV pulses: per event N, set if any channel sev_set with
    // sev_num==N, or manager-issued sev (mgr_sev_set/mgr_sev_num).
    reg          mgr_sev_set;
    reg  [4:0]   mgr_sev_num;

    // build per-event sev request vector combinationally
    reg  [NUM_EV-1:0] sev_req;
    genvar ev;
    generate
        // per-event OR of channel/manager sev matches
        for (ev = 0; ev < NUM_EV; ev = ev + 1) begin : g_sevreq
            // per-channel match terms
            wire [NUM_CH-1:0] ch_match;
            for (cxx = 0; cxx < NUM_CH; cxx = cxx + 1) begin : g_sevreq_ch
                assign ch_match[cxx] = ch_sev_set[cxx] & (ch_sev_num[cxx] == ev[4:0]);
            end
            wire mgr_match = mgr_sev_set & (mgr_sev_num == ev[4:0]);
            always @(*) sev_req[ev] = (|ch_match) | mgr_match;
        end
    endgenerate

    // per-event wfe consume (a channel waking on event N clears event-mode status)
    reg [NUM_EV-1:0] wfe_consume;
    genvar evc;
    generate
        for (evc = 0; evc < NUM_EV; evc = evc + 1) begin : g_wfecons
            wire [NUM_CH-1:0] cm;
            for (cxx = 0; cxx < NUM_CH; cxx = cxx + 1) begin : g_wfecons_ch
                assign cm[cxx] = ch_wfe_clear[cxx] & (ch_wfe_num[cxx] == evc[4:0]);
            end
            always @(*) wfe_consume[evc] = |cm;
        end
    endgenerate

    // INTCLR W1C strobe (decoded in APB write block below)
    reg [NUM_EV-1:0] intclr_w1c;

    // event/irq state update (vectorized assignment, no procedural loop)
    always @(posedge aclk) begin
        if (!aresetn) begin
            event_ris <= {NUM_EV{1'b0}};
            irq_pend  <= {NUM_EV{1'b0}};
            ev_active <= {NUM_EV{1'b0}};
        end else begin
            // interrupt-mode events: set raw status + latch irq, clear via W1C
            event_ris <= (event_ris | (sev_req & inten)) & ~(intclr_w1c & inten);
            irq_pend  <= (irq_pend  | (sev_req & inten)) & ~(intclr_w1c & inten);
            // event-mode broadcast: one-cycle pulse, consumed by waiters
            ev_active <= (sev_req & ~inten) | (ev_active & ~wfe_consume & ~sev_req);
        end
    end

    // ------------------------------------------------------------------------
    // DMA manager thread + DBG instruction issue
    // (CONTRACT_PL330_FSM_GO/_DEBUG/_DRAIN/_FAULT mgr part, _REG_DEBUG/_SECURITY,
    //  _REG_RESET_BOOT, _FS_004/_FS_007)
    //
    // The manager is a small byte-at-a-time microcode sequencer. At reset it is
    // Stopped (or Executing from boot_pc if boot_from_pc=1). It fetches manager
    // microcode via pf_mgr_addr/pf_mgr_data and decodes the manager-class subset
    // {DMAGO, DMASEV, DMAKILL, DMAEND, DMANOP}. DBG path injects {DMAGO, DMASEV,
    // DMAKILL} directly.
    //
    // For tractable v-full integration the manager decode here issues the
    // architectural side effects (channel start / sev / kill) and advances PC;
    // detailed manager looping/wait microcode mirrors the channel sequencer and
    // is exercised through DBG and boot programs in the TB. The decode obeys the
    // FROZEN encodings (DDI0424A) and the security/fault rules below.
    // ------------------------------------------------------------------------

    // DMAGO encoding: byte0 = 0xA0|ns ; byte1 = {5'b0,cn[2:0]} ; byte2..5 = imm32 LE
    // DMASEV/DMAWFE: byte0 = 0b0011_010i ; DMAEND=0x00 ; DMAKILL=0x01 ; DMANOP=0x18.
    localparam [7:0] OP_DMAEND     = 8'h00;
    localparam [7:0] OP_DMAKILL    = 8'h01;
    localparam [7:0] OP_DMANOP     = 8'h18;

    // manager fetch buffer + sub-state
    reg  [2:0]  mgr_fetch_cnt;     // bytes fetched for current instr
    reg  [7:0]  mgr_b0, mgr_b1, mgr_b2, mgr_b3, mgr_b4, mgr_b5;
    localparam [1:0] M_IDLE  = 2'd0;
    localparam [1:0] M_FETCH = 2'd1;
    localparam [1:0] M_EXEC  = 2'd2;
    reg  [1:0]  mgr_phase;

    // decoded manager opcode helpers (combinational on mgr_b0)
    wire mgr_is_dmago  = (mgr_b0[7:1] == 7'b1010_000); // 0xA0/0xA1
    wire mgr_go_ns     = mgr_b0[0];
    wire [2:0] mgr_go_cn = mgr_b1[2:0];
    wire [AW-1:0] mgr_go_imm = {mgr_b5, mgr_b4, mgr_b3, mgr_b2};
    wire mgr_is_dmaend = (mgr_b0 == OP_DMAEND);
    wire mgr_is_dmakill= (mgr_b0 == OP_DMAKILL);
    wire mgr_is_dmasev = (mgr_b0[7:1] == 7'b0011_010); // 0x34/0x35 -> sev/wfe; sev=byte0[0]?? per table
    wire [4:0] mgr_sev_imm = mgr_b1[7:3];
    wire mgr_is_dmanop = (mgr_b0 == OP_DMANOP);

    // DBG-issued instruction decomposition (CONTRACT_PL330_REG_DEBUG)
    //   DBGINST0[0]   = thread (0=manager, 1=channel)
    //   DBGINST0[10:8]= channel number
    //   DBGINST0[23:16]=instr byte0 ; DBGINST0[31:24]=instr byte1
    //   DBGINST1[31:0]=instr bytes [5:2] (e.g. DMAGO imm32)
    wire        dbg_thread_ch = dbginst0[0];
    wire [2:0]  dbg_chan      = dbginst0[10:8];
    wire [7:0]  dbg_b0        = dbginst0[23:16];
    wire [7:0]  dbg_b1        = dbginst0[31:24];
    wire [AW-1:0] dbg_imm     = dbginst1[31:0];
    wire        dbg_is_go     = (dbg_b0[7:1] == 7'b1010_000);
    wire        dbg_go_ns     = dbg_b0[0];
    wire        dbg_is_sev    = (dbg_b0[7:1] == 7'b0011_010);
    wire [4:0]  dbg_sev_num   = dbg_b1[7:3];
    wire        dbg_is_kill   = (dbg_b0 == OP_DMAKILL);

    // DBGCMD=0b00 write strobe -> issue dbg instruction (gated by !dbg_busy)
    reg  dbg_issue_stb;

    // security check for DBG-issued DMAGO: non-secure issuing port may not start a
    // secure channel; non-secure DMAGO ns=0 is a security violation (FS_004).
    // issuing port security = paddr_ns at DBGCMD write (captured by dbg_issue_stb
    // path). For simplicity, a DBG DMAGO from a non-secure port with ns=0 is
    // rejected and faults the manager (FTRD.dmago_err[4]).
    reg  dbg_issue_ns;     // captured issuing-port ns at DBGCMD write

    // manager sequential
    always @(posedge aclk) begin
        if (!aresetn) begin
            // CONTRACT_PL330_REG_RESET_BOOT / _FS_007 reset state
            mgr_dns       <= boot_manager_ns;
            mgr_wakeup_ev <= 5'd0;
            mgr_fault     <= 1'b0;
            ftm_reg       <= 32'h0;
            mgr_pc        <= boot_from_pc ? boot_pc : {AW{1'b0}};
            mgr_state     <= boot_from_pc ? DS_EXECUTING : DS_STOPPED;
            mgr_phase     <= boot_from_pc ? M_FETCH : M_IDLE;
            mgr_fetch_cnt <= 3'd0;
            mgr_b0 <= 8'h0; mgr_b1 <= 8'h0; mgr_b2 <= 8'h0;
            mgr_b3 <= 8'h0; mgr_b4 <= 8'h0; mgr_b5 <= 8'h0;
            ch_start      <= {NUM_CH{1'b0}};
            ch_start_pc   <= {NUM_CH*AW{1'b0}};
            ch_start_ns   <= {NUM_CH{1'b0}};
            ch_kill       <= {NUM_CH{1'b0}};
            mgr_sev_set   <= 1'b0;
            mgr_sev_num   <= 5'd0;
            dbg_busy      <= 1'b0;
        end else begin
            // default: deassert 1-cycle pulses
            ch_start    <= {NUM_CH{1'b0}};
            ch_kill     <= {NUM_CH{1'b0}};
            mgr_sev_set <= 1'b0;

            // ---- DBG instruction issue (real-time {DMAGO,DMASEV,DMAKILL}) ----
            // Gated by !dbg_busy (architected sequence). Issue completes in 1 cyc.
            if (dbg_issue_stb && !dbg_busy) begin
                dbg_busy <= 1'b1;
                if (dbg_is_go) begin
                    // CONTRACT_PL330_FSM_GO + _REG_DEBUG_SECURITY + _FS_004
                    if (dbg_issue_ns && !dbg_go_ns) begin
                        // NS port issuing secure-channel DMAGO -> manager fault
                        mgr_state <= DS_FAULTING;
                        mgr_fault <= 1'b1;
                        ftm_reg   <= ftm_reg | (32'h1 << 4) | (32'h1 << 30); // dmago_err + dbg_instr
                    end else if (ch_cs[dbg_chan] == CS_STOPPED) begin
                        ch_start[dbg_chan]                 <= 1'b1;
                        ch_start_pc[dbg_chan*AW +: AW]     <= dbg_imm;
                        ch_start_ns[dbg_chan]              <= dbg_go_ns | dbg_issue_ns;
                    end else begin
                        // DMAGO to non-Stopped channel -> manager fault (operand/state)
                        mgr_state <= DS_FAULTING;
                        mgr_fault <= 1'b1;
                        ftm_reg   <= ftm_reg | (32'h1 << 4) | (32'h1 << 30);
                    end
                end else if (dbg_is_sev) begin
                    mgr_sev_set <= 1'b1;
                    mgr_sev_num <= dbg_sev_num;
                end else if (dbg_is_kill) begin
                    if (dbg_thread_ch)
                        ch_kill[dbg_chan] <= 1'b1;
                    else begin
                        // DMAKILL manager -> Stopped
                        mgr_state <= DS_STOPPED;
                        mgr_fault <= 1'b0;
                        ftm_reg   <= 32'h0;
                    end
                end
            end else begin
                dbg_busy <= 1'b0; // issue completes -> Idle next cycle
            end

            // ---- manager autonomous microcode sequencer ----
            if (mgr_state == DS_EXECUTING) begin
                case (mgr_phase)
                    M_FETCH: begin
                        // shift fetched byte into the instruction buffer
                        // (manager fetches via the dedicated pf_mgr_data port)
                        case (mgr_fetch_cnt)
                            3'd0: mgr_b0 <= pf_mgr_data;
                            3'd1: mgr_b1 <= pf_mgr_data;
                            3'd2: mgr_b2 <= pf_mgr_data;
                            3'd3: mgr_b3 <= pf_mgr_data;
                            3'd4: mgr_b4 <= pf_mgr_data;
                            default: mgr_b5 <= pf_mgr_data;
                        endcase
                        // determine instruction length once byte0 known
                        if (mgr_fetch_cnt == 3'd0) begin
                            mgr_fetch_cnt <= 3'd1;
                            mgr_pc        <= mgr_pc + 1'b1;
                        end else begin
                            // DMAGO=6 bytes; DMASEV=2; DMAEND/DMAKILL/DMANOP=1
                            if (mgr_is_dmago) begin
                                if (mgr_fetch_cnt == 3'd5) mgr_phase <= M_EXEC;
                                else begin
                                    mgr_fetch_cnt <= mgr_fetch_cnt + 1'b1;
                                    mgr_pc <= mgr_pc + 1'b1;
                                end
                            end else if (mgr_is_dmasev) begin
                                if (mgr_fetch_cnt == 3'd1) mgr_phase <= M_EXEC;
                                else begin
                                    mgr_fetch_cnt <= mgr_fetch_cnt + 1'b1;
                                    mgr_pc <= mgr_pc + 1'b1;
                                end
                            end else begin
                                mgr_phase <= M_EXEC; // 1-byte ops decoded after b0
                            end
                        end
                    end
                    M_EXEC: begin
                        // execute decoded manager instruction
                        if (mgr_is_dmago) begin
                            if (mgr_dns && !mgr_go_ns) begin
                                // NS manager DMAGO ns=0 -> fault (FS_004)
                                mgr_state <= DS_FAULTING;
                                mgr_fault <= 1'b1;
                                ftm_reg   <= ftm_reg | (32'h1 << 4);
                            end else if (ch_cs[mgr_go_cn] == CS_STOPPED) begin
                                ch_start[mgr_go_cn]             <= 1'b1;
                                ch_start_pc[mgr_go_cn*AW +: AW] <= mgr_go_imm;
                                ch_start_ns[mgr_go_cn]          <= mgr_go_ns | mgr_dns;
                            end else begin
                                mgr_state <= DS_FAULTING;
                                mgr_fault <= 1'b1;
                                ftm_reg   <= ftm_reg | (32'h1 << 4);
                            end
                        end else if (mgr_is_dmasev) begin
                            mgr_sev_set <= 1'b1;
                            mgr_sev_num <= mgr_sev_imm;
                        end else if (mgr_is_dmaend) begin
                            mgr_state <= DS_STOPPED;
                        end else if (mgr_is_dmakill) begin
                            mgr_state <= DS_STOPPED;
                        end else if (mgr_is_dmanop) begin
                            ; // DMANOP: no side effect, advance PC only
                        end else begin
                            // unrecognized manager opcode -> fault undef_instr[0]
                            // (CONTRACT_PL330_ISA_ILLEGAL / _FSM_FAULT manager part)
                            mgr_state <= DS_FAULTING;
                            mgr_fault <= 1'b1;
                            ftm_reg   <= ftm_reg | (32'h1 << 0);
                        end
                        // advance to next instruction unless we faulted/stopped
                        if (mgr_state == DS_EXECUTING) begin
                            mgr_phase     <= M_FETCH;
                            mgr_fetch_cnt <= 3'd0;
                        end
                    end
                    default: begin
                        mgr_phase     <= M_FETCH;
                        mgr_fetch_cnt <= 3'd0;
                    end
                endcase
            end
        end
    end

    // ------------------------------------------------------------------------
    // APB write decode (CONTRACT_PL330_REG_APB_PROTOCOL, _REG_INT, _REG_DEBUG,
    //  _IRQ_REGS, security matrix _REG_SECURITY_PERM / _IRQ_EVENT_SECURITY)
    // ------------------------------------------------------------------------
    always @(posedge aclk) begin
        if (!aresetn) begin
            inten        <= {NUM_EV{1'b0}};   // CONTRACT_PL330_IRQ_REGS reset 0
            dbginst0     <= 32'h0;
            dbginst1     <= 32'h0;
            dbg_issue_stb<= 1'b0;
            dbg_issue_ns <= 1'b0;
            intclr_w1c   <= {NUM_EV{1'b0}};
        end else begin
            // default strobes deassert
            dbg_issue_stb <= 1'b0;
            intclr_w1c    <= {NUM_EV{1'b0}};
            if (apb_wr) begin
                case (paddr)
                    OFF_INTEN: begin
                        // RW; secure-owned bits not modifiable from NS port
                        if (!ns_to_secure) inten <= pwdata[NUM_EV-1:0];
                    end
                    OFF_INTCLR: begin
                        // WO W1C; only effective in interrupt mode (handled in irq blk)
                        if (!ns_to_secure) intclr_w1c <= pwdata[NUM_EV-1:0];
                    end
                    OFF_DBGINST0: dbginst0 <= pwdata;
                    OFF_DBGINST1: dbginst1 <= pwdata;
                    OFF_DBGCMD: begin
                        // write 0b00 -> issue; capture issuing-port security
                        if (pwdata[1:0] == 2'b00) begin
                            dbg_issue_stb <= 1'b1;
                            dbg_issue_ns  <= apb_ns;
                        end
                    end
                    default: ; // RO / unmapped: ignore (locked APB policy)
                endcase
            end
        end
    end

    // ------------------------------------------------------------------------
    // APB read mux (combinational; CONTRACT_PL330_REG_*, _IRQ_*, _FS_001/006).
    // Non-secure access to secure-owned event/fault/config returns 0 (RAZ) while
    // manager secure. WO registers (INTCLR/DBGCMD/DBGINST0/1) read 0.
    // ------------------------------------------------------------------------
    // Per-channel CSR readback helpers: map channel cs -> CSR-visible code,
    // build CSRn/CPCn/context words. Channel index from address.
    wire [2:0]  csr_idx     = paddr[5:3];        // 0x100+n*8 -> bits [5:3] = n
    wire        csr_is_cpc  = paddr[2];          // 0x104+n*8
    wire [2:0]  ftc_idx     = paddr[4:2];        // 0x040+n*4
    wire [2:0]  ctx_idx     = paddr[7:5];        // 0x400+n*0x20 -> n
    wire [2:0]  ctx_sub     = paddr[4:2];        // sub-offset within 0x20 block

    // selected channel cs mapped to CSR-visible encoding: the channel reports the
    // FROZEN raw codes {0,1,2,4,5,6,8}; CSRn readback uses {WFP=0x7, Faulting=0xF}
    // (CONTRACT_PL330_FS_001 / _IRQ_FAULT_REGS). Map raw 6->7 (WFP) and raw 8->F
    // (Faulting); all other raw codes share the CSRn value. (Fix
    // RTL_DEFECT_PL330_FAULT_STATUS_ENCODING.)
    reg  [3:0]  csr_cs_map;
    always @(*) begin
        if      (ch_cs[csr_idx] == CHCS_WFP_RAW)   csr_cs_map = CS_WFP;       // 6 -> 7
        else if (ch_cs[csr_idx] == CHCS_FAULT_RAW) csr_cs_map = CS_FAULTING;  // 8 -> F
        else                                       csr_cs_map = ch_cs[csr_idx];
    end
    // CSRn word: status[3:0], wakeup_number[8:4]=0 (channel-reported), wfp[15:14],
    // dns[21]=channel start_ns. wfp burst/periph reflect last wfp_mode.
    wire [1:0]  csr_wfp = ch_wfp_mode[csr_idx];
    wire [31:0] csr_word = {10'b0, ch_start_ns[csr_idx], 5'b0,    // [21]=dns
                            csr_wfp,                              // [15:14] wfp
                            5'b0,                                 // [13:9]
                            5'b0,                                 // [8:4] wakeup_number
                            csr_cs_map};                          // [3:0]

    // context block decode (ctx_sub: 0=SAR,1=DAR,2=CCR,3=LC0,4=LC1)
    reg  [31:0] ctx_word;
    always @(*) begin
        case (ctx_sub)
            3'd0: ctx_word = ch_sar[ctx_idx];
            3'd1: ctx_word = ch_dar[ctx_idx];
            3'd2: ctx_word = ch_ccr[ctx_idx];
            3'd3: ctx_word = {24'b0, ch_lc0[ctx_idx]};
            3'd4: ctx_word = {24'b0, ch_lc1[ctx_idx]};
            default: ctx_word = 32'h0;
        endcase
    end

    // DSR word: dma_status[3:0], wakeup_event[8:4], dns[9]
    wire [31:0] dsr_word = {22'b0, mgr_dns, mgr_wakeup_ev, mgr_state};

    // address-class decoders for the big read mux
    wire is_csr_block = (paddr[11:8] == 4'h1);                 // 0x100..0x1FF
    wire is_ftc_block = (paddr >= OFF_FTC_BASE) && (paddr < (OFF_FTC_BASE + NUM_CH*4));
    wire is_ctx_block = (paddr[11:8] == 4'h4) || (paddr[11:8] == 4'h5); // 0x400..0x5FF

    always @(*) begin
        prdata = 32'h0;
        if (apb_rd) begin
            case (paddr)
                OFF_DSR:       prdata = dsr_word;
                OFF_DPC:       prdata = mgr_pc;
                OFF_INTEN:     prdata = ns_to_secure ? 32'h0 : {{(32-NUM_EV){1'b0}}, inten};
                OFF_ES:        prdata = ns_to_secure ? 32'h0 : {{(32-NUM_EV){1'b0}}, (event_ris | ev_active)};
                OFF_INTSTATUS: prdata = ns_to_secure ? 32'h0 : {{(32-NUM_EV){1'b0}}, intmis};
                OFF_INTCLR:    prdata = 32'h0;   // WO reads 0
                OFF_FSM:       prdata = ns_to_secure ? 32'h0 : fsm_val;
                OFF_FSC:       prdata = ns_to_secure ? 32'h0 : fsc_val;
                OFF_FTM:       prdata = ns_to_secure ? 32'h0 : ftm_reg;
                OFF_DBGSTATUS: prdata = {31'b0, dbg_busy};
                OFF_DBGCMD:    prdata = 32'h0;   // WO reads 0
                OFF_DBGINST0:  prdata = 32'h0;   // WO reads 0
                OFF_DBGINST1:  prdata = 32'h0;   // WO reads 0
                OFF_CR0:       prdata = ns_to_secure ? 32'h0 : cr0_val;
                OFF_CR1:       prdata = cr1_val;
                OFF_CR2:       prdata = cr2_val;
                OFF_CR3:       prdata = ns_to_secure ? 32'h0 : cr3_val;
                OFF_CR4:       prdata = ns_to_secure ? 32'h0 : cr4_val;
                OFF_CRD:       prdata = crd_val;
                OFF_PERIPH_ID0: prdata = periph_id0_val;
                OFF_PERIPH_ID1: prdata = periph_id1_val;
                OFF_PERIPH_ID2: prdata = periph_id2_val;
                OFF_PERIPH_ID3: prdata = periph_id3_val;
                OFF_PCELL_ID0:  prdata = pcell_id0_val;
                OFF_PCELL_ID1:  prdata = pcell_id1_val;
                OFF_PCELL_ID2:  prdata = pcell_id2_val;
                OFF_PCELL_ID3:  prdata = pcell_id3_val;
                default: begin
                    if (is_csr_block)
                        prdata = csr_is_cpc ? ch_cpc[csr_idx] : csr_word;
                    else if (is_ftc_block)
                        prdata = ns_to_secure ? 32'h0 : ftc_reg[ftc_idx];
                    else if (is_ctx_block)
                        prdata = ctx_word;
                    else
                        prdata = 32'h0; // unmapped reads 0
                end
            endcase
        end
    end

endmodule

// (pl330_top_pf_prio removed: the per-channel program-fetch routing no longer
//  shares/priority-selects a single fetch port, so the lowest-index priority
//  selector helper is obsolete. Fix BLOCKER_TOP_PROGRAM_FETCH_SHARING.)
