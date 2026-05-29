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

    ara_resp_t ara_resp_d, ara_resp_q;
    ara_req_t segment_req_d, segment_req_q;
    logic is_vload_d, is_vload_q;
    logic [2:0] field_cnt_d, field_cnt_q;
    logic [2:0] nf_d, nf_q;

    typedef enum logic [2:0] {
      IDLE,
      SEGMENT_MICRO_OPS,
      SEGMENT_MICRO_OPS_WAIT_RESP,
      SEGMENT_MICRO_OPS_WAIT_END,
      SEGMENT_MICRO_OPS_END
    } state_e;
    state_e state_d, state_q;

    function automatic logic [4:0] field_vreg_offset(logic [2:0] field, vlmul_e emul);
      logic [4:0] lmul_stride;
      begin
        unique case (emul)
          LMUL_2:  lmul_stride = 5'd2;
          LMUL_4:  lmul_stride = 5'd4;
          LMUL_8:  lmul_stride = 5'd8;
          default: lmul_stride = 5'd1;
        endcase
        field_vreg_offset = field * lmul_stride;
      end
    endfunction

    function automatic elen_t field_byte_offset(logic [2:0] field, vew_e eew);
      field_byte_offset = elen_t'(field) << eew;
    endfunction

    function automatic elen_t segment_stride(logic [2:0] nf, vew_e eew);
      segment_stride = (elen_t'(nf) + elen_t'(1)) << eew;
    endfunction

    function automatic ara_req_t segment_micro_req(
      ara_req_t req,
      logic [2:0] field,
      logic is_vload
    );
      ara_req_t micro_req;
      logic [4:0] vreg_offset;
      vew_e eew;
      begin
        micro_req = req;
        vreg_offset = field_vreg_offset(field, req.emul);
        eew = is_vload ? req.vtype.vsew : req.eew_vs1;

        micro_req.nf        = '0;
        micro_req.token     = req.token ^ field[0];
        micro_req.vs1       = req.vs1 + vreg_offset;
        micro_req.vd        = req.vd  + vreg_offset;
        micro_req.scalar_op = req.scalar_op + field_byte_offset(field, eew);

        if (req.op == VLE || req.op == VSE) begin
          micro_req.op     = is_vload ? VLSE : VSSE;
          micro_req.stride = segment_stride(req.nf, eew);
        end

        return micro_req;
      end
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
      segment_req_d    = segment_req_q;
      is_vload_d       = is_vload_q;
      field_cnt_d      = field_cnt_q;
      nf_d             = nf_q;

      seg_mem_op_end_o = 1'b0;

      // Field-wise segment sequencer. Unit-stride segment memory ops are
      // decomposed into one strided vector memory operation per field.
      unique case (state_q)
        IDLE: begin
          // Pass-through
          load_complete_o  = load_complete_i;
          store_complete_o = store_complete_i;
          // Send a first micro operation upon valid segment mem op
          if (is_segment_mem_op_i && !illegal_insn_i) begin
            ara_req_o = segment_micro_req(ara_req_i, 3'd0, is_vload_i);

            // Don't answer CVA6 yet
            ara_resp_valid_o = 1'b0;

            if (ara_req_valid_i && ara_req_ready_i) begin
              segment_req_d = ara_req_i;
              is_vload_d    = is_vload_i;
              field_cnt_d   = 3'd0;
              nf_d          = ara_req_i.nf;
              state_d       = SEGMENT_MICRO_OPS_WAIT_RESP;
            end
          end
        end
        SEGMENT_MICRO_OPS: begin
          ara_req_o       = segment_micro_req(segment_req_q, field_cnt_q, is_vload_q);
          ara_req_valid_o = 1'b1;

          // Don't answer CVA6 yet
          ara_resp_valid_o = 1'b0;

          if (ara_req_ready_i) begin
            state_d = SEGMENT_MICRO_OPS_WAIT_RESP;
          end
        end
        SEGMENT_MICRO_OPS_WAIT_RESP: begin
          // Stop injecting until the current field has been acknowledged.
          ara_req_valid_o  = 1'b0;
          ara_resp_valid_o = 1'b0;

          if (ara_resp_valid_i) begin            // If exception, stop the execution
            ara_resp_d = ara_resp_i;

            if (ara_resp_i.exception.valid) begin
              state_d = SEGMENT_MICRO_OPS_WAIT_END;
            // If no exception, continue with the micro ops
            end else begin
              if (field_cnt_q == nf_q) begin
                state_d = SEGMENT_MICRO_OPS_WAIT_END;
              end else begin
                field_cnt_d = field_cnt_q + 3'd1;
                state_d     = SEGMENT_MICRO_OPS;
              end
            end
          end
        end
        SEGMENT_MICRO_OPS_WAIT_END: begin
          // Don't answer CVA6 yet
          ara_resp_valid_o = 1'b0;
          // Stop injecting micro instructions
          ara_req_valid_o  = 1'b0;
          // Wait for idle to give the final load/store_complete
          if (ara_idle_i && ara_req_ready_i) begin
            state_d = SEGMENT_MICRO_OPS_END;
          end
        end
        SEGMENT_MICRO_OPS_END: begin
          ara_resp_o       = ara_resp_q;
          seg_mem_op_end_o = 1'b1;
          ara_resp_valid_o = 1'b1;
          load_complete_o  = is_vload_q;
          store_complete_o = ~is_vload_q;
          state_d = IDLE;
        end
        default:;
      endcase
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
      if (!rst_ni) begin
        state_q          <= IDLE;
        nf_q             <= '0;
        is_vload_q       <= 1'b0;
        field_cnt_q      <= '0;
        segment_req_q    <= '0;
        ara_resp_q       <= '0;
      end else begin
        state_q          <= state_d;
        nf_q             <= nf_d;
        is_vload_q       <= is_vload_d;
        field_cnt_q      <= field_cnt_d;
        segment_req_q    <= segment_req_d;
        ara_resp_q       <= ara_resp_d;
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
