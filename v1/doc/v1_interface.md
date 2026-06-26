# pl330_mem2mem_channel v1 — Frozen Interface (locked design truth)

Derived from `ontology/contracts.yaml` + `ontology/decision_matrix.yaml` + `req/locked_truth.md`.
RTL and TB MUST implement THESE EXACT encodings/ports/semantics so the DUT and the independent
ISS-lite oracle agree. Internal structure is free; the pinned encodings, ports, timing, reset,
and AXI legality are locked truth. Authority: ARM PL330 TRM **DDI0424A** + AMBA AXI3 (IHI0022).

This is a CLEAN-ROOM bounded subset: the encodings below are **pinned design truth for v1** (per
DEC_MICROCODE_SUBSET + DEC_TRM_REVISION). Both RTL and TB use exactly these; do not re-derive a
divergent encoding from the web.

## Clock / reset (DEC_CLOCK_SCOPE / DEC_RESET_STRATEGY)

| Port | Dir | W | Meaning |
|------|-----|---|---------|
| `aclk` | in | 1 | Single synchronous clock (channel + APB + AXI). |
| `aresetn` | in | 1 | Active-low **synchronous** reset. Reset → channel Stopped, CCR=LC0=LC1=0, no fault. |

## Launch boundary (DEC_LAUNCH_BOUNDARY — DMAGO abstracted)

| Port | Dir | W | Meaning |
|------|-----|---|---------|
| `go` | in | 1 | 1-cycle pulse: launch channel 0 (secure) at `go_pc`. Honored only when channel is Stopped. |
| `go_pc` | in | 16 | Program byte offset where channel microcode starts. |

A `go` while the channel is **not** Stopped is an illegal start: ignored, channel state unchanged, `illegal_start` sticky status set (no corruption). (REQ_PL330_011)

## Program fetch port (instruction memory, combinational read)

| Port | Dir | W | Meaning |
|------|-----|---|---------|
| `pf_addr` | out | 16 | Byte address of the instruction byte being fetched (= channel PC). |
| `pf_data` | in | 8 | Instruction byte at `pf_addr` (combinational; TB provides the program image). |

The channel fetches microcode bytes one byte at a time from this port (PC starts at `go_pc`).

## AXI3 data master (DEC_MEMORY_MODEL — real AXI3, single-outstanding, 32-bit)

Read channel: `arvalid/arready`, `araddr[31:0]`, `arlen[3:0]`, `arsize[2:0]`, `arburst[1:0]`, `rvalid/rready`, `rdata[31:0]`, `rresp[1:0]`, `rlast`.
Write channel: `awvalid/awready`, `awaddr[31:0]`, `awlen[3:0]`, `awsize[2:0]`, `awburst[1:0]`, `wvalid/wready`, `wdata[31:0]`, `wstrb[3:0]`, `wlast`, `bvalid/bready`, `bresp[1:0]`.

**AXI legality (REQ_PL330_015, locked)**: `awburst`/`arburst` ∈ {2'b01 INCR, 2'b00 FIXED} only (no WRAP, no locked/exclusive); **single-outstanding** (≤1 read AND ≤1 write in flight); `arlen`/`awlen` = burst_len (0..15 → 1..16 beats); `arsize`/`awsize` = CCR burst_size (0..2 → 1/2/4 bytes); `wstrb` valid for the size.

## APB3 slave — RO readback (DEC_REGISTER_BUS_PROFILE)

`psel/penable/pwrite/paddr[7:0]/pwdata[31:0]/prdata[31:0]/pready(=1)`. Word reads, combinational `prdata`. Writes to context registers are ignored (RO).

| Offset | Reg | Returns |
|--------|-----|---------|
| 0x00 | CS (channel status) | channel state code: 0=Stopped, 1=Executing, 2=Completing, 0xF=Faulting |
| 0x04 | SAR | current source address |
| 0x08 | DAR | current destination address |
| 0x0C | CCR | current channel control |
| 0x10 | LC0 | current loop counter 0 |
| 0x14 | LC1 | current loop counter 1 |
| 0x18 | FTR | fault/status: bit0 undef_instr, bit1 operand_invalid, bit2 illegal_start |

## Fault output

| Port | Dir | W | Meaning |
|------|-----|---|---------|
| `irq_abort` | out | 1 | Level high while the channel is Faulting (REQ_PL330_017). |

## CCR layout (DEC_CCR_SUBSET) — 32-bit, DMAMOV rd=1

| Field | Bits | Meaning |
|-------|------|---------|
| src_inc | [0] | 1 = SAR post-increments; 0 = FIXED |
| src_burst_size | [3:1] | 1<<size bytes/beat (v1: 0..2 = 1/2/4) |
| src_burst_len | [7:4] | beats-1 (AxLEN) |
| dst_inc | [14] | 1 = DAR post-increments; 0 = FIXED |
| dst_burst_size | [17:15] | 1<<size bytes/beat |
| dst_burst_len | [21:18] | beats-1 |
| (held 0) | prot[24:22], cache, endian_swap[27:25] | not exercised in v1 (=0) |

## Microcode subset — PINNED v1 encodings (channel thread)

| Instr | Opcode byte(s) | Total bytes | Semantics |
|-------|----------------|-------------|-----------|
| `DMAEND` | `0x00` | 1 | flush MFIFO, drain outstanding writes, channel → Stopped (REQ_PL330_012) |
| `DMAWMB` | `0x13` | 1 | stall until all prior writes have B-responses (REQ_PL330_013) |
| `DMANOP` | `0x18` | 1 | no operation |
| `DMALD` | `0x04` | 1 | read 1 burst (src_burst_len+1 beats × src_burst_size bytes) from SAR → MFIFO; SAR += bytes if src_inc (REQ_PL330_004/008) |
| `DMAST` | `0x08` | 1 | write 1 burst (dst_burst_len+1 beats × dst_burst_size bytes) MFIFO → DAR; DAR += bytes if dst_inc (REQ_PL330_005/008) |
| `DMAMOV` | `0xBC, rd, i0,i1,i2,i3` | 6 | rd: 0=SAR,1=CCR,2=DAR; target := {i3,i2,i1,i0} (32-bit little-endian) (REQ_PL330_002/003) |
| `DMALP` | `0x20`(LC0)/`0x22`(LC1), `iter8` | 2 | load selected loop counter = iter8 (loop body runs iter8+1 times) (REQ_PL330_006) |
| `DMALPEND` | `0x28`(LC0)/`0x2C`(LC1), `jump8` | 2 | if selected LC≠0: LC−−, PC −= jump8 (branch back to loop start); else fall through (REQ_PL330_007) |

Any other/undefined opcode in the channel stream → channel **Faulting**, FTR.undef_instr=1, stop issuing (REQ_PL330_017).

## Channel FSM (CS readback)

`Stopped → (go, fetch from go_pc) → Executing → (DMAEND: flush+drain) → Completing → Stopped`.
Undefined instr or illegal start → `Faulting` (irq_abort high until reset).

## MFIFO

One max-burst deep (sized to the largest src/dst burst in bytes). DMALD fills it; DMAST drains it. A byte-exact m2m program (matched LD/ST burst byte counts) yields **destination image == source image** (REQ_PL330_009), the load-bearing correctness proven by the ISS-lite oracle.

## Independent oracle (REQ_PL330_018 / DEC_VERIFICATION_SCOPE)

The TB predictor is a reference microcode interpreter (ISS-lite) executing the SAME program byte stream over a model memory, producing the expected destination image + SAR/DAR/LC0/LC1/CS trajectory. `expected_source` = behavior_model.pl330.* / cycle_rules.pl330.* (never the DUT).

## RTL dialect

OAG SV-lite: Verilog-2001 + `logic` + static `generate`. No `always_ff`/`always_comb`, no procedural loops outside generate. Single clock `aclk`; `aresetn` synchronous active-low. Indexed memory/MFIFO access via pointer registers (no procedural loops).
