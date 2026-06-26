# Full PL330 — Frozen Microarchitecture & Module Interfaces (locked design truth)

3 RTL modules. These inter-module interfaces are FROZEN so the modules integrate. OAG SV-lite
(Verilog-2001 + `logic` + static `generate`; NO function/task, NO always_ff/always_comb, NO
procedural loops outside generate). Single clock `aclk`, sync active-low `aresetn`. Authority: PL330 TRM DDI0424A.

Config params (DEC_PL330_FULL_CONFIG): `NUM_CH=8`, `NUM_EV=32`, `NUM_PERIPH=32`, AXI `DW=64`, `AW=32`, `AXI_OUTSTANDING=2`. Channels are replicated via `generate` (genvar) in `pl330_top`.

## Key idea — channel↔axi_master is TRANSACTION-LEVEL
Data lives in the axi_master's per-channel MFIFO. A channel issues a **load-burst** or **store-burst**
request (addr/size/len); axi_master runs the AXI bursts and buffers data in `mfifo[ch]`. No bulk data
crosses to the channel. DMALD fills `mfifo[ch]`; DMAST drains it. This makes integration tractable.

## Module 1: `pl330_channel` (one DMA channel thread; instantiated ×NUM_CH via generate)

```
module pl330_channel #(parameter AW=32) (
  input              aclk, aresetn,
  // launch (from manager, per channel)
  input              start,            // 1-cycle: begin executing at start_pc
  input  [AW-1:0]    start_pc,
  input              start_ns,         // channel security (0=secure)
  input              kill,             // DMAKILL: abort thread -> Stopped
  // program fetch (combinational byte read; routed by top to the program memory port)
  output [AW-1:0]    pf_addr,
  input  [7:0]       pf_data,
  // context readback (to CSR)
  output [3:0]       cs,               // channel status: 0 Stopped,1 Executing,2 Completing,4 WFE,5 AtBarrier,6 WFP,8 Faulting
  output [AW-1:0]    cpc, sar, dar,
  output [31:0]      ccr,
  output [7:0]       lc0, lc1,
  // AXI transaction request to shared axi_master (this channel's slot)
  output             ld_req,           // assert to request a load burst; hold until ld_gnt
  output             st_req,           // request a store burst (or zero-store)
  output             st_zero,          // DMASTZ: store zeros instead of mfifo data
  output [AW-1:0]    xfer_addr,        // SAR for ld, DAR for st
  output [2:0]       xfer_size,        // AxSIZE (bytes/beat = 1<<size), from CCR
  output [3:0]       xfer_len,         // AxLEN (beats-1), from CCR
  output             xfer_fixed,       // 1=FIXED (inc=0), 0=INCR
  input              ld_gnt, st_gnt,   // axi_master accepted the request (1-cycle)
  input              ld_done, st_done, // burst complete (data in/out of mfifo[ch])
  input              mfifo_has_data,   // mfifo[ch] non-empty (store may proceed)
  input              wr_outstanding,   // this channel has outstanding writes (for DMAWMB)
  input              rd_outstanding,   // outstanding reads (for DMARMB)
  // events (to/from event_irq)
  output             sev_set,          // DMASEV pulse
  output [4:0]       sev_num,
  input  [NUM_EV-1:0] ev_active,       // event signaled vector (for DMAWFE)
  output             wfe_clear,        // clear event on wake (DMAWFE invalidate)
  output [4:0]       wfe_num,
  // peripheral flow-control (to/from flowctl)
  output             wfp_wait,         // DMAWFP active
  output [4:0]       wfp_num,
  output [1:0]       wfp_mode,         // 0 single,1 burst,2 periph
  input  [NUM_PERIPH-1:0] periph_req,  // peripheral request asserted
  output             flushp,           // DMAFLUSHP pulse
  // fault
  output             fault,            // channel Faulting
  output [4:0]       ftc,              // fault type code (undef/operand/axi-err/security/...)
  output             done              // EOM/Stopped reached
);
```
Channel responsibilities: fetch bytes via pf_addr/pf_data; decode the FULL ISA (DDI0424A encodings — see ontology/contracts.yaml CONTRACT_PL330_ISA_*); maintain SAR/DAR/CCR/LC0/LC1/PC and the FSM; DMALD->ld_req, DMAST->st_req, DMASTZ->st_req+st_zero; loops via LC0/LC1; DMAGO is the launch (start); DMAEND->Completing->Stopped; barriers stall on wr_outstanding/rd_outstanding; DMASEV/DMAWFE via event ports; DMAWFP/DMALDP/DMASTP/DMAFLUSHP via periph ports (S/B/P conditional forms gate on the recorded request type); undefined opcode -> fault+ftc.

## Module 2: `pl330_axi_master` (multi-outstanding AXI + per-channel MFIFO)

```
module pl330_axi_master #(parameter AW=32, DW=64, NUM_CH=8, OUTSTANDING=2) (
  input              aclk, aresetn,
  // per-channel request ports (arbitrated round-robin)
  input  [NUM_CH-1:0] ld_req, st_req, st_zero, xfer_fixed,
  input  [NUM_CH*AW-1:0] xfer_addr,    // packed per channel
  input  [NUM_CH*3-1:0]  xfer_size,
  input  [NUM_CH*4-1:0]  xfer_len,
  output [NUM_CH-1:0] ld_gnt, st_gnt, ld_done, st_done, mfifo_has_data, wr_outstanding, rd_outstanding,
  // AXI master (AXI3/4, single port shared)
  output             arvalid, input arready, output [AW-1:0] araddr, output [3:0] arlen, output [2:0] arsize, output [1:0] arburst, output [3:0] arid,
  input              rvalid, output rready, input [DW-1:0] rdata, input [1:0] rresp, input rlast, input [3:0] rid,
  output             awvalid, input awready, output [AW-1:0] awaddr, output [3:0] awlen, output [2:0] awsize, output [1:0] awburst, output [3:0] awid,
  output             wvalid, input wready, output [DW-1:0] wdata, output [DW/8-1:0] wstrb, output wlast,
  input              bvalid, output bready, input [1:0] bresp, input [3:0] bid,
  // fault reporting (AXI error)
  output [NUM_CH-1:0] axi_err
);
```
Responsibilities: round-robin arbitrate channel ld/st requests; issue AXI3/4-legal bursts (INCR/FIXED, AxLEN=len, AxSIZE=size, 4KB-boundary split into multiple bursts when needed, no WRAP/lock); up to OUTSTANDING reads and writes in flight (use ARID/AWID per channel); buffer read data into `mfifo[ch]`, drain `mfifo[ch]` for writes; st_zero writes zeros; RRESP/BRESP error -> axi_err[ch]; expose mfifo_has_data and rd/wr_outstanding per channel for the channel barriers.

## Module 3: `pl330_top` (manager + csr + event_irq + flowctl + fault_sec + instantiation)

```
module pl330_top #(parameter NUM_CH=8, NUM_EV=32, NUM_PERIPH=32, AW=32, DW=64) (
  input  aclk, aresetn,
  // APB slave (single port; ns qualifies security). Secure+non-secure access matrix per DDI0424A.
  input  psel, penable, pwrite, input paddr_ns, input [11:0] paddr, input [31:0] pwdata, output reg [31:0] prdata, output pready,
  // AXI master (wired straight to pl330_axi_master)
  output arvalid, input arready, output [AW-1:0] araddr, output [3:0] arlen, output [2:0] arsize, output [1:0] arburst, output [3:0] arid,
  input  rvalid, output rready, input [DW-1:0] rdata, input [1:0] rresp, input rlast, input [3:0] rid,
  output awvalid, input awready, output [AW-1:0] awaddr, output [3:0] awlen, output [2:0] awsize, output [1:0] awburst, output [3:0] awid,
  output wvalid, input wready, output [DW-1:0] wdata, output [DW/8-1:0] wstrb, output wlast,
  input  bvalid, output bready, input [1:0] bresp, input [3:0] bid,
  // peripheral request inputs (from peripherals) + ack
  input  [NUM_PERIPH-1:0] drvalid, output [NUM_PERIPH-1:0] drready, input [NUM_PERIPH-1:0] drtype, input [NUM_PERIPH-1:0] drlast,
  // interrupt outputs
  output [NUM_EV-1:0] irq, output irq_abort,
  // boot config (tie-offs): manager secure, boot-from-pc, etc.
  input  boot_manager_ns, input boot_from_pc, input [AW-1:0] boot_pc
);
```
Top responsibilities: APB register file (DSR/DPC/INTEN/INT_EVENT_RIS/INTMIS/INTCLR/FSRD/FSRC/FTRD/FTRn/CSRn/CPCn/SARn/DARn/CCRn/LC0n/LC1n/DBGSTATUS/DBGCMD/DBGINST0/1/CR0-4/CRD/ID) with secure/non-secure access matrix and RO/RW/W1C semantics; DMA manager thread (boot, manager-program fetch, DMAGO -> assert channel[cn].start with start_pc/ns, DMASEV, DMAKILL, DMAEND); DBG instruction-issue (DBGINST0/1+DBGCMD inject DMAGO/DMASEV/DMAKILL into manager or a channel, gated by DBGSTATUS.busy and security); event/irq block (DMASEV sets INT_EVENT_RIS bit; if INTEN[n]=1 -> irq[n]; INTCLR W1C; irq_abort on any fault); peripheral flow-control (drvalid/drready/drtype/drlast <-> channel wfp/flushp + periph_req); fault/security (collect channel/axi/manager faults into FSRC/FSRD/FTRn, irq_abort; enforce CNS/DNS + AxPROT[1] + DMAGO ns + APB ns access matrix); program fetch routing (route each channel's pf_addr to AXI-or-internal program read — for v-full, route pf_addr to a dedicated AXI read or a top-level program-fetch that reads the same memory; SIMPLEST: a combinational program-fetch port exposed at top is acceptable, OR fetch via the AXI master). Instantiate `pl330_axi_master` and `genvar`-replicate `pl330_channel` ×NUM_CH, wiring the packed request buses and per-channel context into the CSR readback.

## Program fetch (v-full) — PER-CHANNEL (REVISED, frozen)
Each channel fetches instruction bytes via its own `pf_addr`/`pf_data`. A SINGLE shared top program-fetch
port cannot serve concurrent channels (each at a different PC), causing concurrent channels to decode the
wrong bytes. Therefore `pl330_top` exposes **per-channel** program-fetch ports (combinational):
```
output [NUM_CH*AW-1:0] pf_top_addr,   // packed: pf_top_addr[ch*AW +: AW] = channel ch's pf_addr
input  [NUM_CH*8-1:0]  pf_top_data,   // packed: pf_top_data[ch*8 +: 8] = byte at channel ch's pf_addr
output [AW-1:0]        pf_mgr_addr,    // manager program-fetch address
input  [7:0]           pf_mgr_data
```
`pl330_top` routes each channel `i`'s `pf_addr` to `pf_top_addr[i]` and feeds `pf_top_data[i]` back to
channel `i`'s `pf_data` (no muxing/sharing). The TB serves every channel's `pf_top_data[i]` from the
program image at `pf_top_addr[i]` independently, and `pf_mgr_data` from the manager program image.

## RTL dialect
OAG SV-lite: `reg`/`wire`, `always @(posedge aclk)` sequential (sync active-low reset), `always @(*)` comb, `generate`/`genvar` for channel replication and packed-bus slicing. NO function/task/always_ff/always_comb/typedef/enum/struct. Must compile `iverilog -g2012` and pass `verilator --lint-only`.
