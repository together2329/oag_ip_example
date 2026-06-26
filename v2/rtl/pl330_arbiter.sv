module pl330_arbiter (
  input  logic        aclk,
  input  logic        aresetn,
  input  logic        manager_req_i,
  input  logic [7:0]  channel_req_i,
  output logic        manager_grant_o,
  output logic [7:0]  channel_grant_o,
  output logic [2:0]  channel_grant_index_o
);

  // OAG_CONTRACT: CONTRACT_PL330_CHANNEL_ARBITRATION_PRIORITY_DD82B2
  // OAG_OBLIGATION: OBL_PL330_CHANNEL_ARBITRATION_PRIORITY_DD82B2
  // OAG_BEHAVIOR_REF: behavior_model.requirements.channel_arbitration_priority_dd82b2
  // OAG_CYCLE_REF: cycle_rules.pl330_arbiter.channel_arbitration_priority_dd82b2
  //
  // TRM 2.10.1 (DDI0424D L1784-1791) round-robin arbitration: "it always
  // services the DMA manager prior to servicing the next DMA channel" and
  // round-robin selection among equal-priority channels (2.10.2, equal priority
  // is not alterable). A registered rotating pointer last_grant_ptr_q records
  // the channel after the most-recently-granted channel so no equal-priority
  // channel is permanently starved (L555-559).
  //
  // OAG SV-lite: the modulo-8 rotation is unrolled with a static generate loop;
  // no procedural loops outside generate.

  logic [2:0] last_grant_ptr_q;

  // Rotated request vector: rot_req_w[i] is the request from channel
  // ((last_grant_ptr_q + i) mod 8). The first asserted bit in this rotated
  // order is the round-robin winner, which maps back to a real channel index.
  wire [7:0] rot_req_w;
  wire [7:0] rot_grant_w;   // one-hot grant in rotated space
  wire [7:0] channel_grant_w;
  wire [2:0] grant_index_w;
  wire       any_channel_grant_w;

  genvar gi;
  generate
    for (gi = 0; gi < 8; gi = gi + 1) begin : g_rotate
      // rotated position gi corresponds to real channel (ptr + gi) mod 8
      assign rot_req_w[gi] = channel_req_i[(gi + last_grant_ptr_q) & 3'h7];
    end
  endgenerate

  // First-asserted (lowest rotated index) selection in rotated space.
  assign rot_grant_w[0] = rot_req_w[0];
  assign rot_grant_w[1] = rot_req_w[1] & ~rot_req_w[0];
  assign rot_grant_w[2] = rot_req_w[2] & ~|rot_req_w[1:0];
  assign rot_grant_w[3] = rot_req_w[3] & ~|rot_req_w[2:0];
  assign rot_grant_w[4] = rot_req_w[4] & ~|rot_req_w[3:0];
  assign rot_grant_w[5] = rot_req_w[5] & ~|rot_req_w[4:0];
  assign rot_grant_w[6] = rot_req_w[6] & ~|rot_req_w[5:0];
  assign rot_grant_w[7] = rot_req_w[7] & ~|rot_req_w[6:0];

  // Map the rotated one-hot grant back to a real channel one-hot.
  generate
    for (gi = 0; gi < 8; gi = gi + 1) begin : g_unrotate
      assign channel_grant_w[(gi + last_grant_ptr_q) & 3'h7] =
        rot_grant_w[gi] & ~manager_req_i;
    end
  endgenerate

  // Real channel index of the granted channel (encode the one-hot).
  assign grant_index_w = ({3{channel_grant_w[0]}} & 3'd0) |
                         ({3{channel_grant_w[1]}} & 3'd1) |
                         ({3{channel_grant_w[2]}} & 3'd2) |
                         ({3{channel_grant_w[3]}} & 3'd3) |
                         ({3{channel_grant_w[4]}} & 3'd4) |
                         ({3{channel_grant_w[5]}} & 3'd5) |
                         ({3{channel_grant_w[6]}} & 3'd6) |
                         ({3{channel_grant_w[7]}} & 3'd7);

  assign any_channel_grant_w = |channel_grant_w;

  // Manager is always serviced first (TRM 2.10.1). Channels are masked while the
  // manager requests so only one thread advances per AXI clock.
  assign manager_grant_o       = manager_req_i;
  assign channel_grant_o       = channel_grant_w;
  assign channel_grant_index_o = grant_index_w;

  always @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      last_grant_ptr_q <= 3'd0;
    end else begin
      // Advance the rotating pointer to just past the channel served this cycle
      // so the next round starts after it, giving equal-priority fairness.
      if (any_channel_grant_w) begin
        last_grant_ptr_q <= (grant_index_w + 3'd1) & 3'h7;
      end
    end
  end

endmodule
