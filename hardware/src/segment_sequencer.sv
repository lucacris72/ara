// Copyright 2024 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Author: Matteo Perotti <mperotti@iis.ee.ethz.ch>
// Description: break down segment memory operations into scalar
// memory operations. This is extremely bad in terms of IPC, but
// it has low-impact on the physical implementation.

module segment_sequencer import ara_pkg::*; import rvv_pkg::*; #(
    parameter bit  SegSupport = 1'b0,
    parameter type ara_req_t  = logic,
    parameter type ara_resp_t = logic
  ) (
    // Clock and reset
    input  logic      clk_i,
    input  logic      rst_ni,
    input  logic      ara_idle_i,
    // Enable the segment sequencer?
    input  logic      is_segment_mem_op_i,
    input  logic      illegal_insn_i,
    input  logic      is_vload_i,
    output logic      seg_mem_op_end_o,
    input  logic      load_complete_i,
    output logic      load_complete_o,
    input  logic      store_complete_i,
    output logic      store_complete_o,
    // Ara frontend - backend info and handshakes
    input  ara_req_t  ara_req_i,
    output ara_req_t  ara_req_o,
    input  logic      ara_req_valid_i,
    output logic      ara_req_valid_o,
    input  logic      ara_req_ready_i,
    input  ara_resp_t ara_resp_i,
    output ara_resp_t ara_resp_o,
    input  logic      ara_resp_valid_i,
    output logic      ara_resp_valid_o
  );

  import cf_math_pkg::idx_width;

  if (SegSupport == SegSupportEnable) begin : gen_segment_support

    logic ara_resp_valid_d, ara_resp_valid_q;
    ara_resp_t ara_resp_d, ara_resp_q;
    ara_req_t ara_req_segment_d, ara_req_segment_q;
    logic is_vload_d, is_vload_q;
    logic [2:0] nf_d, nf_q;
    logic micro_token_d, micro_token_q;
    logic last_token_d, last_token_q;

    typedef enum logic [1:0] {
      IDLE,
      SEGMENT_MICRO_OPS,
      SEGMENT_MICRO_OPS_WAIT_COMPLETE,
      SEGMENT_MICRO_OPS_END
    } state_e;
    state_e state_d, state_q;

    // Track the field currently emitted as a strided micro-op
    logic segment_cnt_en, segment_cnt_clear;
    logic [$bits(ara_req_i.nf)-1:0] segment_cnt_q;

    counter #(
      .WIDTH($bits(ara_req_i.nf)),
      .STICKY_OVERFLOW(1'b0)
    ) i_segment_cnt (
      .clk_i,
      .rst_ni,
      .clear_i(segment_cnt_clear),
      .en_i(segment_cnt_en),
      .load_i(1'b0),
      .down_i(1'b0),
      .d_i('0),
      .q_o(segment_cnt_q),
      .overflow_o( /* Unused */ )
    );
    assign segment_cnt_clear = (state_q == SEGMENT_MICRO_OPS_END)
                             | ((state_q != IDLE) & segment_cnt_en & (segment_cnt_q == nf_q));

    function automatic ara_req_t segment_micro_req(
      input ara_req_t base_req,
      input logic is_vload,
      input logic [$bits(ara_req_i.nf)-1:0] field_idx
    );
      ara_req_t req;
      logic [4:0] vreg_offset;
      elen_t field_byte_offset;
      elen_t segment_stride;

      req = base_req;

      vreg_offset = {2'b00, field_idx};
      if (!base_req.emul[2]) begin
        vreg_offset = {2'b00, field_idx} << base_req.emul[1:0];
      end

      field_byte_offset = is_vload
                        ? elen_t'(field_idx) << base_req.vtype.vsew
                        : elen_t'(field_idx) << base_req.eew_vs1;
      segment_stride = is_vload
                     ? (elen_t'(base_req.nf) + 1) << base_req.vtype.vsew
                     : (elen_t'(base_req.nf) + 1) << base_req.eew_vs1;

      req.vs1       = base_req.vs1 + vreg_offset;
      req.vd        = base_req.vd  + vreg_offset;
      req.scalar_op = base_req.scalar_op + field_byte_offset;

      // A unit-stride segment operation is equivalent to one strided
      // load/store per field. This avoids per-element vstart sequencing.
      if (base_req.op == VLE || base_req.op == VSE) begin
        req.op     = is_vload ? VLSE : VSSE;
        req.stride = segment_stride;
      end
      req.nf = '0;

      return req;
    endfunction

    always_comb begin
      state_d = state_q;

      // Pass through
      ara_req_o        = ara_req_i;
      ara_req_valid_o  = ara_req_valid_i;
      ara_resp_o       = ara_resp_i;
      ara_resp_valid_o = ara_resp_valid_i;
      // Block load/store_complete
      load_complete_o  = 1'b0;
      store_complete_o = 1'b0;

      ara_resp_d       = ara_resp_q;
      ara_resp_valid_d = ara_resp_valid_q;
      ara_req_segment_d = ara_req_segment_q;
      is_vload_d       = is_vload_q;
      nf_d             = nf_q;
      micro_token_d    = micro_token_q;
      last_token_d     = last_token_q;

      seg_mem_op_end_o = 1'b0;

      // Don't count up by default
      segment_cnt_en = 1'b0;

      // Low-perf Moore's FSM
      unique case (state_q)
        IDLE: begin
          // Pass-through
          load_complete_o  = load_complete_i;
          store_complete_o = store_complete_i;
          // Be ready to sample the next nf
          nf_d = ara_req_i.nf;
          is_vload_d = is_vload_i;
          // Send a first micro operation upon valid segment mem op
          if (is_segment_mem_op_i && !illegal_insn_i) begin
            if (ara_req_valid_i) begin
              ara_req_o = segment_micro_req(ara_req_i, is_vload_i, '0);
              ara_req_o.token = ~last_token_q;
            end

            if (ara_req_valid_i && ara_req_ready_i) begin
              // If we are here, the backend can accept the first field request.
              // Set-up sequencing
              ara_req_segment_d = ara_req_i;
              micro_token_d = ~last_token_q;
              // Start sequencing
              state_d = SEGMENT_MICRO_OPS;
            end
          end
        end
        SEGMENT_MICRO_OPS: begin
          // Manipulate the memory micro request in advance
          ara_req_o = segment_micro_req(ara_req_segment_q, is_vload_q, segment_cnt_q);
          ara_req_o.token = micro_token_q;

          // Don't answer CVA6 yet
          ara_resp_valid_o = 1'b0;

          // Keep exactly one decomposed field request visible to Ara until
          // its backend response arrives. The token must remain stable while
          // waiting, otherwise Ara can count the same micro-op more than once.
          ara_req_valid_o = 1'b1;

          // Wait for an answer from Ara's backend
          if (ara_resp_valid_i) begin
            ara_resp_d     = ara_resp_i;
            ara_req_valid_o = 1'b0;

            // If exception, stop the execution. Otherwise, advance to the
            // completion wait. The sequencer exposes only one completion to
            // the core after all decomposed memory operations are done.
            if (ara_resp_i.exception.valid) begin
              is_vload_d = is_vload_q;
              state_d = SEGMENT_MICRO_OPS_END;
            end else if ((!is_vload_q) || load_complete_i) begin
              if (segment_cnt_q == nf_q) begin
                state_d = SEGMENT_MICRO_OPS_END;
              end else begin
                segment_cnt_en = 1'b1;
                micro_token_d = ~micro_token_q;
                state_d = SEGMENT_MICRO_OPS;
              end
            end else begin
              state_d = SEGMENT_MICRO_OPS_WAIT_COMPLETE;
            end
          end
        end
        SEGMENT_MICRO_OPS_WAIT_COMPLETE: begin
          // Don't answer CVA6 yet
          ara_resp_valid_o = 1'b0;
          // Stop injecting micro instructions
          ara_req_valid_o  = 1'b0;
          if ((is_vload_q && load_complete_i) || (!is_vload_q && store_complete_i)) begin
            if (segment_cnt_q == nf_q) begin
              state_d = SEGMENT_MICRO_OPS_END;
            end else begin
              segment_cnt_en = 1'b1;
              micro_token_d = ~micro_token_q;
              state_d = SEGMENT_MICRO_OPS;
            end
          end
        end
        SEGMENT_MICRO_OPS_END: begin
          ara_resp_o       = ara_resp_q;
          seg_mem_op_end_o = 1'b1;
          ara_resp_valid_o = 1'b1;
          ara_req_valid_o  = 1'b0;
          load_complete_o  = is_vload_q;
          store_complete_o = ~is_vload_q;
          state_d = IDLE;
        end
        default:;
      endcase

      if (ara_req_valid_o && ara_req_ready_i) begin
        last_token_d = ara_req_o.token;
      end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni) begin
        state_q          <= IDLE;
        nf_q             <= '0;
        is_vload_q       <= 1'b0;
        ara_resp_q       <= '0;
        ara_resp_valid_q <= '0;
        ara_req_segment_q <= '0;
        micro_token_q    <= 1'b0;
        last_token_q     <= 1'b1;
      end else begin
        state_q          <= state_d;
        nf_q             <= nf_d;
        is_vload_q       <= is_vload_d;
        ara_resp_q       <= ara_resp_d;
        ara_resp_valid_q <= ara_resp_valid_d;
        ara_req_segment_q <= ara_req_segment_d;
        micro_token_q    <= micro_token_d;
        last_token_q     <= last_token_d;
      end
    end
  end else begin : gen_no_segment_support
    // No segment micro-ops here
    assign seg_mem_op_end_o = 1'b0;
    // Pass through if segment support is disabled
    assign load_complete_o  = load_complete_i;
    assign store_complete_o = store_complete_i;
    assign ara_req_o        = ara_req_i;
    assign ara_req_valid_o  = ara_req_valid_i;
    assign ara_resp_o       = ara_resp_i;
    assign ara_resp_valid_o = ara_resp_valid_i;
  end

endmodule
