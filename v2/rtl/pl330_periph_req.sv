module pl330_periph_req (
  input  logic        aclk,
  input  logic        aresetn,
  // External peripheral request interface (Group A.4, TRM Table A-7). Per
  // interface x the 2-bit field drtype[2x +: 2] carries the two state bits the
  // TRM request FIFO stores per entry (TRM 2.6.3):
  //   drtype[2x]   = request type, 0=Single / 1=Burst (drtype_<x>[0]).
  //   drtype[2x+1] = request_last  (drlast_<x>): final request of the cycle.
  input  logic [31:0] drvalid,
  input  logic [63:0] drtype,
  input  logic [31:0] daready,
  output logic [31:0] drready,
  output logic [31:0] davalid,
  output logic [63:0] datype,
  output logic [31:0] drlast,
  output logic [31:0] request_seen_o,
  // Wave E2: channel_thread <-> periph_req control/flag interface.
  // Pop strobe from the executing channel's DMAWFP (TRM 2.6.4/2.6.5).
  input  logic        wfp_pop_valid_i,
  input  logic [4:0]  wfp_peripheral_i,
  input  logic [1:0]  wfp_mode_i,     // 0=single, 1=burst, 2=periph
  // Acknowledge strobes from DMALDP (read completion) / DMASTP (write
  // completion) and DMAFLUSHP flush (TRM 2.6.5 L1226-L1238).
  input  logic        dmaldp_ack_i,
  input  logic        dmastp_ack_i,
  input  logic        dmaflushp_i,
  input  logic [4:0]  ack_peripheral_i,
  input  logic [1:0]  ack_type_i,     // datype value to present (Ack/Flush)
  // Exported request flags for the head entry of each interface FIFO.
  output logic [31:0] request_type_flat_o,    // 0=Single, 1=Burst
  output logic [31:0] request_last_flat_o,    // request_last of head entry
  output logic [31:0] request_present_flat_o  // head entry valid (FIFO non-empty)
);

  // Request acceptance capability per peripheral request interface
  // (TRM 2.6.3 L1090-L1102). A fixed depth-2 request FIFO supports at least
  // one simultaneous active request plus one staged request; drready_<x> goes
  // LOW when the FIFO is full. Implemented with explicit registers (no
  // procedural loops) to stay strictly within OAG SV-lite.
  localparam [1:0] WFP_MODE_SINGLE = 2'b00;
  localparam [1:0] WFP_MODE_BURST  = 2'b01;
  localparam [1:0] WFP_MODE_PERIPH = 2'b10;

  genvar req_i;

  // request_seen_o: sticky observation of any request asserted on each
  // interface (preserved from the prior structural shell for CSR/debug
  // visibility); it does not gate handshake behaviour.
  // OAG_CONTRACT: CONTRACT_PL330_PERIPHERAL_REQUEST_INTERFACES_26C4AC
  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      request_seen_o <= 32'h00000000;
    end else begin
      request_seen_o <= request_seen_o | drvalid;
    end
  end

  generate
    for (req_i = 0; req_i < 32; req_i = req_i + 1) begin : gen_req_lane
      localparam DR_LSB = req_i * 2;

      // Depth-2 request FIFO: entry 0 is the head (oldest), entry 1 the tail.
      // Each entry holds {request_last, request_type}.
      logic [1:0] ent0_q;      // head  {last, type}
      logic [1:0] ent1_q;      // tail  {last, type}
      logic [1:0] count_q;     // 0, 1, or 2
      logic       flush_active_q;

      wire fifo_full_w  = (count_q == 2'd2);
      wire fifo_empty_w = (count_q == 2'd0);

      wire head_type_w = ent0_q[0]; // 0=Single, 1=Burst
      wire head_last_w = ent0_q[1]; // request_last

      wire new_type_w = drtype[DR_LSB];     // drtype_<x>[0]
      wire new_last_w = drtype[DR_LSB + 1]; // drlast_<x>

      // Request acceptance (TRM 2.6.3): capture when drvalid & drready. drready
      // LOW when full or mid-flush (TRM L1101-L1102, 2.6.5 L1236-L1238).
      wire push_w = drvalid[req_i] & drready[req_i];

      // Pop decision when the executing DMAWFP targets this interface.
      wire lane_wfp_w = wfp_pop_valid_i & (wfp_peripheral_i == req_i[4:0]) & !fifo_empty_w;
      // DMAWFP single: pop Single head; Burst head stays (TRM L1214-1219).
      // DMAWFP burst : pop Burst head; Single head removed, stays halted (L1220-1225).
      // DMAWFP periph: pop either head type (TRM L4374-4378).
      wire pop_single_w = lane_wfp_w & (wfp_mode_i == WFP_MODE_SINGLE) & (head_type_w == 1'b0);
      wire pop_burst_w  = lane_wfp_w & (wfp_mode_i == WFP_MODE_BURST)  & (head_type_w == 1'b1);
      wire pop_periph_w = lane_wfp_w & (wfp_mode_i == WFP_MODE_PERIPH);
      wire pop_bdrop_w  = lane_wfp_w & (wfp_mode_i == WFP_MODE_BURST)  & (head_type_w == 1'b0);
      wire pop_w = pop_single_w | pop_burst_w | pop_periph_w | pop_bdrop_w;

      // Acknowledge / flush handshake targeting this interface.
      wire lane_ack_w   = (dmaldp_ack_i | dmastp_ack_i) & (ack_peripheral_i == req_i[4:0]);
      wire lane_flush_w = dmaflushp_i & (ack_peripheral_i == req_i[4:0]);

      // OAG_CONTRACT: CONTRACT_PL330_PERIPHERAL_HANDSHAKE_RULES_F8F5D6
      // OAG_CONTRACT: CONTRACT_PL330_REQUEST_ACCEPTANCE_CAPABILITY_3265E3
      // OAG_CONTRACT: CONTRACT_PL330_PERIPHERAL_CHANNEL_MAPPING_C9476F
      // OAG_CONTRACT: CONTRACT_PL330_PERIPHERAL_LENGTH_MANAGEMENT_47AA47
      // OAG_CONTRACT: CONTRACT_PL330_DMAC_LENGTH_MANAGEMENT_E6D879
      // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAWFP_9D50C8
      // OAG_CONTRACT: CONTRACT_PL330_INSTRUCTION_DMAFLUSHP_CC569F
      // OAG_CYCLE_REF: cycle_rules.pl330_periph_req.peripheral_handshake_rules_f8f5d6
      // Single aclk domain: dr*/da* level-sampled per Table 2-2 (rules 2/3/5);
      // no synchronizer required.
      assign drready[req_i] = aresetn & !fifo_full_w & !flush_active_q;

      assign request_type_flat_o[req_i]    = head_type_w & !fifo_empty_w;
      assign request_last_flat_o[req_i]    = head_last_w & !fifo_empty_w;
      assign request_present_flat_o[req_i] = !fifo_empty_w;
      // External drlast mirrors the head entry's request_last for visibility.
      assign drlast[req_i] = head_last_w & !fifo_empty_w;

      always @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
          ent0_q         <= 2'b00;
          ent1_q         <= 2'b00;
          count_q        <= 2'd0;
          flush_active_q <= 1'b0;
          davalid[req_i] <= 1'b0;
          datype[DR_LSB +: 2] <= 2'b00;
        end else begin
          // --- FIFO update (flush dominates; then pop/push) ---
          if (lane_flush_w) begin
            ent0_q  <= 2'b00;
            ent1_q  <= 2'b00;
            count_q <= 2'd0;
          end else if (pop_w & push_w) begin
            // Pop head and push new entry; net count unchanged.
            // After popping, ent1 (if any) becomes the head; the new entry
            // lands at the tail. count_q==1 -> head replaced by new entry.
            if (count_q == 2'd2) begin
              ent0_q <= ent1_q;
              ent1_q <= {new_last_w, new_type_w};
            end else begin
              ent0_q <= {new_last_w, new_type_w};
              ent1_q <= 2'b00;
            end
          end else if (pop_w) begin
            // Pop head: shift tail down, clear tail.
            ent0_q  <= ent1_q;
            ent1_q  <= 2'b00;
            count_q <= count_q - 2'd1;
          end else if (push_w) begin
            // Push new entry at the next free slot.
            if (count_q == 2'd0) begin
              ent0_q <= {new_last_w, new_type_w};
            end else begin
              ent1_q <= {new_last_w, new_type_w};
            end
            count_q <= count_q + 2'd1;
          end

          // --- Acknowledge / flush datype handshake (Table 2-2 rules 4/5). ---
          if (lane_flush_w) begin
            flush_active_q <= 1'b1;
            davalid[req_i] <= 1'b1;
            datype[DR_LSB +: 2] <= ack_type_i;
          end else if (lane_ack_w) begin
            davalid[req_i] <= 1'b1;
            datype[DR_LSB +: 2] <= ack_type_i;
          end else if (davalid[req_i] & daready[req_i]) begin
            // davalid may only fall when daready is HIGH (rule 4).
            davalid[req_i] <= 1'b0;
            if (flush_active_q) flush_active_q <= 1'b0;
          end
        end
      end
    end
  endgenerate

endmodule
