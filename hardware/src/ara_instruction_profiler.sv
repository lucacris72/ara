// Per-instruction latency profiler for Ara's in-flight vector instruction IDs.
module ara_instruction_profiler import ara_pkg::*; #(
    parameter int unsigned NrLanes = 1,
    parameter int unsigned VLEN    = 0,
    localparam type vlen_t = logic[$clog2(VLEN+1)-1:0]
  ) (
    input  logic                    clk_i,
    input  logic                    rst_ni,
    input  logic [NrVInsn-1:0]      vinsn_running_i,
    input  logic                    pe_req_valid_i,
    input  vid_t                    pe_req_id_i,
    input  vfu_e                    pe_req_vfu_i,
    input  vlen_t                   pe_req_vl_i,
    input  vlen_t                   pe_req_vstart_i,
    output ara_instr_profile_t      profile_o
  );

  localparam int unsigned AgeWidth = 32;

  logic [NrVInsn-1:0] running_prev_d, running_prev_q;
  logic [NrVInsn-1:0] metadata_valid_d, metadata_valid_q;
  ara_profile_class_e [NrVInsn-1:0] class_d, class_q;
  logic [NrVInsn-1:0][15:0] active_vl_d, active_vl_q;
  logic [NrVInsn-1:0][AgeWidth-1:0] age_d, age_q;
  ara_instr_profile_t profile_d, profile_q;

  logic [NrVInsn-1:0] started, completed;
  logic [4:0] inflight_count;
  logic compute_busy, load_busy, store_busy;

  assign started   = vinsn_running_i & ~running_prev_q;
  assign completed = running_prev_q & ~vinsn_running_i;

  always_comb begin
    inflight_count = '0;
    compute_busy   = 1'b0;
    load_busy      = 1'b0;
    store_busy     = 1'b0;

    for (int unsigned id = 0; id < NrVInsn; id++) begin
      inflight_count += vinsn_running_i[id];
      if (metadata_valid_q[id] && vinsn_running_i[id]) begin
        unique case (class_q[id])
          AraProfileCompute: compute_busy = 1'b1;
          AraProfileLoad:    load_busy    = 1'b1;
          AraProfileStore:   store_busy   = 1'b1;
          default: ;
        endcase
      end
    end

    // Metadata is registered one cycle after a new running ID is observed.
    // Include that first service cycle in the union-of-busy-cycles counters.
    if ((|started) && pe_req_valid_i) begin
      unique case (pe_req_vfu_i)
        VFU_LoadUnit:  load_busy    = 1'b1;
        VFU_StoreUnit: store_busy   = 1'b1;
        VFU_None: ;
        default:       compute_busy = 1'b1;
      endcase
    end
  end

  always_comb begin
    running_prev_d   = vinsn_running_i;
    metadata_valid_d = metadata_valid_q;
    class_d          = class_q;
    active_vl_d      = active_vl_q;
    age_d            = age_q;
    profile_d        = profile_q;

    profile_d.cycle_count   = profile_q.cycle_count + 1'b1;
    profile_d.inflight      = inflight_count[3:0];
    profile_d.issue_events  = '0;
    profile_d.retire_events = '0;

    if (inflight_count[3:0] > profile_q.inflight_max)
      profile_d.inflight_max = inflight_count[3:0];
    if (compute_busy) profile_d.compute_busy_cycles = profile_q.compute_busy_cycles + 1'b1;
    if (load_busy)    profile_d.load_busy_cycles    = profile_q.load_busy_cycles + 1'b1;
    if (store_busy)   profile_d.store_busy_cycles   = profile_q.store_busy_cycles + 1'b1;

    for (int unsigned id = 0; id < NrVInsn; id++) begin
      if (metadata_valid_q[id] && vinsn_running_i[id] && age_q[id] != '1)
        age_d[id] = age_q[id] + 1'b1;

      if (completed[id]) begin
        logic [AgeWidth-1:0] latency;
        latency = age_q[id] + 1'b1;

        if (!metadata_valid_q[id]) begin
          profile_d.error_flags[1] = 1'b1;
        end else begin
          profile_d.last_class   = class_q[id];
          profile_d.last_latency = latency;
          profile_d.last_vl      = active_vl_q[id];

          unique case (class_q[id])
            AraProfileCompute: begin
              profile_d.compute_count = profile_d.compute_count + 1'b1;
              profile_d.compute_latency_sum =
                  profile_d.compute_latency_sum + latency;
              profile_d.compute_vl_sum =
                  profile_d.compute_vl_sum + active_vl_q[id];
              profile_d.compute_lane_work_sum =
                  profile_d.compute_lane_work_sum +
                  ((active_vl_q[id] + NrLanes - 1) / NrLanes);
              if (latency > profile_d.compute_latency_max)
                profile_d.compute_latency_max = latency;
              profile_d.retire_events[AraProfileCompute] =
                  profile_d.retire_events[AraProfileCompute] + 1'b1;
            end
            AraProfileLoad: begin
              profile_d.load_count = profile_d.load_count + 1'b1;
              profile_d.load_latency_sum =
                  profile_d.load_latency_sum + latency;
              profile_d.load_vl_sum =
                  profile_d.load_vl_sum + active_vl_q[id];
              profile_d.load_lane_work_sum =
                  profile_d.load_lane_work_sum +
                  ((active_vl_q[id] + NrLanes - 1) / NrLanes);
              if (latency > profile_d.load_latency_max)
                profile_d.load_latency_max = latency;
              profile_d.retire_events[AraProfileLoad] =
                  profile_d.retire_events[AraProfileLoad] + 1'b1;
            end
            AraProfileStore: begin
              profile_d.store_count = profile_d.store_count + 1'b1;
              profile_d.store_latency_sum =
                  profile_d.store_latency_sum + latency;
              profile_d.store_vl_sum =
                  profile_d.store_vl_sum + active_vl_q[id];
              profile_d.store_lane_work_sum =
                  profile_d.store_lane_work_sum +
                  ((active_vl_q[id] + NrLanes - 1) / NrLanes);
              if (latency > profile_d.store_latency_max)
                profile_d.store_latency_max = latency;
              profile_d.retire_events[AraProfileStore] =
                  profile_d.retire_events[AraProfileStore] + 1'b1;
            end
            default: begin
              profile_d.other_count = profile_d.other_count + 1'b1;
              profile_d.retire_events[AraProfileOther] =
                  profile_d.retire_events[AraProfileOther] + 1'b1;
            end
          endcase
        end

        metadata_valid_d[id] = 1'b0;
        age_d[id]            = '0;
      end

      if (started[id]) begin
        if (!pe_req_valid_i || pe_req_id_i != vid_t'(id)) begin
          profile_d.error_flags[0] = 1'b1;
        end else begin
          metadata_valid_d[id] = 1'b1;
          age_d[id]            = '0;
          active_vl_d[id]      = (pe_req_vl_i > pe_req_vstart_i)
                               ? 16'(pe_req_vl_i - pe_req_vstart_i) : '0;

          unique case (pe_req_vfu_i)
            VFU_LoadUnit:  class_d[id] = AraProfileLoad;
            VFU_StoreUnit: class_d[id] = AraProfileStore;
            VFU_None:      class_d[id] = AraProfileOther;
            default:       class_d[id] = AraProfileCompute;
          endcase
          profile_d.issue_events[class_d[id]] =
              profile_d.issue_events[class_d[id]] + 1'b1;
        end
      end
    end

    if (!$onehot0(started))
      profile_d.error_flags[2] = 1'b1;
    if ((started & metadata_valid_q) != '0)
      profile_d.error_flags[3] = 1'b1;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      running_prev_q   <= '0;
      metadata_valid_q <= '0;
      class_q          <= '{default: AraProfileOther};
      active_vl_q      <= '0;
      age_q            <= '0;
      profile_q        <= '0;
    end else begin
      running_prev_q   <= running_prev_d;
      metadata_valid_q <= metadata_valid_d;
      class_q          <= class_d;
      active_vl_q      <= active_vl_d;
      age_q            <= age_d;
      profile_q        <= profile_d;
    end
  end

  assign profile_o = profile_q;

endmodule : ara_instruction_profiler
