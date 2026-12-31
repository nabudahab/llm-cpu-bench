`ifndef APEX_FETCH_QUEUE_SV
`define APEX_FETCH_QUEUE_SV

// Decoupled 16-bit parcel fetch queue for Prism-Apex.
// Uses power-of-two depth (default 8 entries = two 64-bit fetch beats) and a single
// fault_addr_r latch (fetch stops on the first faulting beat) to minimize LUT area.
module apex_fetch_queue #(
    parameter int Q_DEPTH  = 8,
    parameter int GHR_BITS = 11,
    parameter int RAS_W    = 3
) (
    input  logic                     clk,
    input  logic                     n_rst,
    input  logic                     flush,

    output logic [2:0]               free_slots,     // 0..4 (clamped to 4)
    input  logic                     push_en,        // caller guarantees free_slots == 4 when asserted
    input  logic [2:0]               push_count,     // 0..4 parcels to push
    input  logic [3:0][15:0]         push_parcel,
    input  logic [3:0][31:0]         push_pc,
    input  logic [3:0]               push_fault,
    input  logic [3:0][31:0]         push_fault_addr,
    input  logic [3:0]               push_pred_taken,
    input  logic [3:0][31:0]         push_pred_target,
    input  logic [3:0][GHR_BITS-1:0] push_pred_ghr,
    input  logic [3:0][RAS_W-1:0]    push_pred_ras_sp,

    output logic                     s0_valid,
    output logic [31:0]              s0_pc,
    output logic [31:0]              s0_inst_raw,
    output logic                     s0_is_comp,
    output logic                     s0_fault,
    output logic [31:0]              s0_fault_addr,
    output logic                     s0_pred_taken,
    output logic [31:0]              s0_pred_target,
    output logic [GHR_BITS-1:0]      s0_pred_ghr,
    output logic [RAS_W-1:0]         s0_pred_ras_sp,
    output logic [1:0]               s0_parcels,     // 1 or 2

    output logic                     s1_valid,
    output logic [31:0]              s1_pc,
    output logic [31:0]              s1_inst_raw,
    output logic                     s1_is_comp,
    output logic                     s1_fault,
    output logic [31:0]              s1_fault_addr,
    output logic                     s1_pred_taken,
    output logic [31:0]              s1_pred_target,
    output logic [GHR_BITS-1:0]      s1_pred_ghr,
    output logic [RAS_W-1:0]         s1_pred_ras_sp,
    output logic [1:0]               s1_parcels,     // 1 or 2

    input  logic [2:0]               pop_count
);
    localparam int PTR_W = $clog2(Q_DEPTH);
    localparam int CNT_W = $clog2(Q_DEPTH + 1);

    logic [15:0]         q_parcel     [0:Q_DEPTH-1];
    logic [31:1]         q_pc         [0:Q_DEPTH-1];
    logic                q_fault      [0:Q_DEPTH-1];
    logic                q_pred_taken [0:Q_DEPTH-1];
    logic [31:1]         q_pred_tgt   [0:Q_DEPTH-1];
    logic [GHR_BITS-1:0] q_pred_ghr   [0:Q_DEPTH-1];
    logic [RAS_W-1:0]    q_pred_ras   [0:Q_DEPTH-1];
    logic [31:0]         fault_addr_r;

    logic [PTR_W-1:0]    head;
    logic [PTR_W-1:0]    tail;
    logic [CNT_W-1:0]    count;

    assign free_slots = ((Q_DEPTH - int'(count)) >= 4) ? 3'd4 : 3'(Q_DEPTH - int'(count));

    // Power-of-two wraparound via natural truncation.
    logic [PTR_W-1:0] i0, i1, i2, i3;
    assign i0 = head;
    assign i1 = head + PTR_W'(1);
    assign i2 = head + PTR_W'(2);
    assign i3 = head + PTR_W'(3);

    always_comb begin
        logic p0_comp;
        p0_comp        = 1'b0;
        s0_valid       = 1'b0;
        s0_pc          = {q_pc[i0], 1'b0};
        s0_inst_raw    = {16'd0, q_parcel[i0]};
        s0_is_comp     = 1'b0;
        s0_fault       = 1'b0;
        s0_fault_addr  = fault_addr_r;
        s0_pred_taken  = q_pred_taken[i0];
        s0_pred_target = {q_pred_tgt[i0], 1'b0};
        s0_pred_ghr    = q_pred_ghr[i0];
        s0_pred_ras_sp = q_pred_ras[i0];
        s0_parcels     = 2'd0;

        if (count >= CNT_W'(1)) begin
            if (q_fault[i0]) begin
                s0_valid   = 1'b1;
                s0_fault   = 1'b1;
                s0_parcels = 2'd1;
            end
            else begin
                p0_comp = (q_parcel[i0][1:0] != 2'b11);
                if (p0_comp) begin
                    s0_valid   = 1'b1;
                    s0_is_comp = 1'b1;
                    s0_parcels = 2'd1;
                end
                else if (count >= CNT_W'(2)) begin
                    s0_valid    = 1'b1;
                    s0_is_comp  = 1'b0;
                    s0_inst_raw = {q_parcel[i1], q_parcel[i0]};
                    s0_parcels  = 2'd2;
                    if (q_fault[i1]) begin
                        s0_fault = 1'b1;
                    end
                end
            end
        end
    end

    always_comb begin
        logic [PTR_W-1:0] a0, a1;
        logic [CNT_W-1:0] avail;
        logic             a0_comp;
        s1_valid       = 1'b0;
        s1_pc          = 32'd0;
        s1_inst_raw    = 32'h00000013;
        s1_is_comp     = 1'b0;
        s1_fault       = 1'b0;
        s1_fault_addr  = fault_addr_r;
        s1_pred_taken  = 1'b0;
        s1_pred_target = 32'd0;
        s1_pred_ghr    = '0;
        s1_pred_ras_sp = '0;
        s1_parcels     = 2'd0;
        a0             = (s0_parcels == 2'd2) ? i2 : i1;
        a1             = (s0_parcels == 2'd2) ? i3 : i2;
        avail          = (int'(count) > int'(s0_parcels)) ? (count - CNT_W'(s0_parcels)) : '0;
        a0_comp        = 1'b0;

        if (s0_valid && !s0_fault && !s0_pred_taken && avail >= CNT_W'(1)) begin
            s1_pc          = {q_pc[a0], 1'b0};
            s1_pred_taken  = q_pred_taken[a0];
            s1_pred_target = {q_pred_tgt[a0], 1'b0};
            s1_pred_ghr    = q_pred_ghr[a0];
            s1_pred_ras_sp = q_pred_ras[a0];
            if (q_fault[a0]) begin
                s1_valid   = 1'b1;
                s1_fault   = 1'b1;
                s1_parcels = 2'd1;
            end
            else begin
                a0_comp = (q_parcel[a0][1:0] != 2'b11);
                if (a0_comp) begin
                    s1_valid    = 1'b1;
                    s1_is_comp  = 1'b1;
                    s1_inst_raw = {16'd0, q_parcel[a0]};
                    s1_parcels  = 2'd1;
                end
                else if (avail >= CNT_W'(2)) begin
                    s1_valid    = 1'b1;
                    s1_is_comp  = 1'b0;
                    s1_inst_raw = {q_parcel[a1], q_parcel[a0]};
                    s1_parcels  = 2'd2;
                    if (q_fault[a1]) begin
                        s1_fault = 1'b1;
                    end
                end
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            head         <= '0;
            tail         <= '0;
            count        <= '0;
            fault_addr_r <= 32'd0;
            for (int k = 0; k < Q_DEPTH; k++) begin
                q_parcel[k]     <= 16'd0;
                q_pc[k]         <= '0;
                q_fault[k]      <= 1'b0;
                q_pred_taken[k] <= 1'b0;
                q_pred_tgt[k]   <= '0;
                q_pred_ghr[k]   <= '0;
                q_pred_ras[k]   <= '0;
            end
        end
        else if (flush) begin
            head  <= '0;
            tail  <= '0;
            count <= '0;
        end
        else begin
            // Write all 4 guaranteed-free slots on push_en to keep push_count off q_* CE pins.
            if (push_en) begin
                for (int p = 0; p < 4; p++) begin
                    logic [PTR_W-1:0] dst;
                    dst = tail + PTR_W'(p);
                    q_parcel[dst]     <= push_parcel[p];
                    q_pc[dst]         <= push_pc[p][31:1];
                    q_fault[dst]      <= push_fault[p];
                    q_pred_taken[dst] <= push_pred_taken[p];
                    q_pred_tgt[dst]   <= push_pred_target[p][31:1];
                    q_pred_ghr[dst]   <= push_pred_ghr[p];
                    q_pred_ras[dst]   <= push_pred_ras_sp[p];
                    if ((p < int'(push_count)) && push_fault[p]) begin
                        fault_addr_r <= push_fault_addr[p];
                    end
                end
            end
            tail  <= tail + PTR_W'(push_count);
            head  <= head + PTR_W'(pop_count);
            count <= count + CNT_W'(push_count) - CNT_W'(pop_count);
        end
    end
endmodule
`endif
