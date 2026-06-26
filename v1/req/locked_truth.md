# pl330_mem2mem_channel — Proposed Lock Scope (DRAFT, awaiting human lock)

**IP**: ARM **PL330** single DMA channel — bounded **memory-to-memory microcode** subset.
**Source authority**: PrimeCell DMA Controller (PL330) TRM (ARM DDI0424A, r0p0) + AMBA AXI3 (IHI0022) / APB (IHI0024). All PL330 config (CR0–CR4) and impl-defined values are carried as ambiguities/decisions, never invented as truth.

## Why this slice (OAG closability)

The APB programmer-model register block was rejected as the first IP: its load-bearing registers (DSR/CSRn live thread state, FSRD/FSRC/FTRn engine faults, CPCn/DPC program counters, DBG instruction-issue) report **live DMAC microarchitecture state** that cannot get a DUT-independent oracle (OAG invariant 9) without re-importing the whole controller. A **single mem-to-mem DMA channel** *does* admit a clean independent oracle: a reference microcode interpreter (ISS-lite) predicting the final destination memory image + SAR/DAR/LC0/LC1/channel-state trajectory.

## v1 Scope (recommended)

A single PL330 channel (channel 0) that fetches and executes a bounded microcode subset to perform memory-to-memory DMA over a real AXI3 master:

- **Microcode subset**: `DMAMOV`(SAR/CCR/DAR), `DMALD`, `DMAST`, `DMALP`(LC0/LC1), `DMALPEND`, `DMAGO`(launch boundary), `DMAEND`, `DMAWMB`, `DMANOP`.
- **CCR exercised**: src_inc, src/dst burst_size, src/dst burst_len; held fixed: prot=0, cache=0, endian_swap=0.
- **Datapath**: SAR/DAR counters, MFIFO (one max-burst deep), AXI3 INCR/FIXED single-outstanding bursts (no WRAP/lock), 32-bit data.
- **Channel FSM**: Stopped → Executing → (loops) → Completing → Stopped; undefined/illegal instruction → Faulting.
- **Observability**: RO channel-context readback (SAR/DAR/CCR/LC0/LC1) + channel-status (CSn) over an APB3 slave; completion by polling status (Stopped).

**19 requirements** (`REQ_PL330_001..018` + `REQ_PL330_RESET`), 18 source claims, 14 ambiguities, 13 decisions.

## Lock-required decisions (recommended defaults, awaiting human decision)

| ID | Decision | Recommended default |
|----|----------|---------------------|
| DEC_REGISTER_BUS_PROFILE | Reg bus | Single APB3 slave, RO context readback + minimal launch surface |
| DEC_CONFIG_SNAPSHOT | Config (CR0–4) | channels=1, AXI 32-bit, single-outstanding, 1 max-burst MFIFO |
| DEC_MICROCODE_SUBSET | Instruction set | The 9-instruction mem2mem subset above |
| DEC_CCR_SUBSET | CCR fields | Exercise inc/burst_size/burst_len; hold prot/cache/swap=0 |
| DEC_MEMORY_MODEL | Memory IF | **Real AXI3 master** vs an AXI-slave SRAM model (keeps AMBA legality real) |
| DEC_SECURITY_SCOPE | Security | Secure-only single domain (CNS=DNS=0); full TrustZone deferred |
| DEC_LAUNCH_BOUNDARY | Launch | Boundary-abstracted DMAGO {ch=0, ns=0, start PC}; DBG* stubbed |
| DEC_INTERRUPT_EVENT_SCOPE | IRQ/events | Out of scope (no DMASEV/DMAWFE/irq[]); completion by status poll |
| DEC_FAULT_SCOPE | Faults | undef-instr/operand-invalid channel fault (negative scenario); AXI-error deferred |
| DEC_RESET_STRATEGY | Reset | Sync active-low; reset→Stopped, CCR/LC0/LC1=0; SAR/DAR undefined until programmed |
| DEC_CLOCK_SCOPE | Clock | Single synchronous clock (one aclk), single reset; no CDC in v1 |
| DEC_VERIFICATION_SCOPE | Proof/oracle | Independent reference microcode interpreter (ISS-lite) as the oracle |
| DEC_TRM_REVISION | TRM authority | DDI0424A (PL330 r0p0) |

## Lock status

`ontology/scope_lock.json` = **draft**. No RTL, no TB, no closure until a human locks.
