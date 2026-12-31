`ifndef BRANCH_PRED
`define BRANCH_PRED
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"
`include "branch_pred_if.vh"

// Gshare BHT (LUTRAM-backed counters with FF valid bits) + PC-tagged BTB
// (compressed halfword indexing) for BTYPE and JAL. HART_ID != 0 shrinks
// tables to keep worker tiles compact. Updates use the fetch-time ghr snapshot
// carried in branch_feedback_t. Asynchronous active-low n_rst clears valid bits
// and global history.
module branch_pred #(
    parameter logic [31:0] HART_ID = 32'd0
) (
    input clk,
    input n_rst,
    branch_pred_if.bp bpif
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    localparam bit DYNAMIC = PREDICTOR == "bimodal";
    localparam bit USE_BTB = PREDICTOR != "none" && BTB != "off";
    localparam int EFF_BHT_W = (HART_ID == 32'd0 || BHT_INDEX_W < 5) ? BHT_INDEX_W : 5;
    localparam int EFF_BTB_W = (HART_ID == 32'd0 || BTB_INDEX_W < 4) ? BTB_INDEX_W : 4;
    localparam int GHR_W = EFF_BHT_W;

    datapath_packets_pkg::branch_feedback_t training;
    logic resolve_branch;
    logic resolve_cond;
    logic resolve_taken;
    logic predict_taken;
    logic target_hit;
    word_t saved_target;
    logic fetch_branch;
    logic fetch_jump;
    logic fetch_compressed;
    logic compressed_jump;
    logic compressed_branch;
    logic offset_negative;
    word_t fetch_target;
    logic [GHR_W-1:0] ghr;

    assign resolve_cond   = training.enable && (training.opcode == BTYPE);
    assign resolve_branch = training.enable && (training.opcode == JAL || training.opcode == BTYPE);
    assign resolve_taken  = training.action == BRANCH;

    // Quadrant 1 holds c.jal (001), c.j (101), c.beqz (110), c.bnez (111).
    assign fetch_compressed  = C_EXTENSION && bpif.fetch.instruction.raw[1:0] != 2'b11;
    assign compressed_jump   = fetch_compressed && bpif.fetch.instruction.raw[1:0] == 2'b01 &&
        bpif.fetch.instruction.raw[14:13] == 2'b01;
    assign compressed_branch = fetch_compressed && bpif.fetch.instruction.raw[1:0] == 2'b01 &&
        bpif.fetch.instruction.raw[15:14] == 2'b11;
    assign fetch_jump        = bpif.fetch.instruction.r.opcode == JAL || compressed_jump;
    assign fetch_branch      = fetch_jump || bpif.fetch.instruction.r.opcode == BTYPE || compressed_branch;
    assign offset_negative   = fetch_compressed ? bpif.fetch.instruction.raw[12] : bpif.fetch.instruction.raw[31];

    generate
        if (PREDICTOR == "none") begin : sequential
            assign fetch_target = '0;
        end
        else if (C_EXTENSION) begin : format_targets
            (* keep = "true" *) word_t jal_target;
            (* keep = "true" *) word_t branch_target;
            (* keep = "true" *) word_t compressed_jump_target;
            (* keep = "true" *) word_t compressed_branch_target;

            assign jal_target = bpif.fetch.pc + {{12{bpif.fetch.instruction.raw[31]}},
                bpif.fetch.instruction.raw[19:12], bpif.fetch.instruction.raw[20],
                bpif.fetch.instruction.raw[30:21], 1'b0};
            assign branch_target = bpif.fetch.pc + {{19{bpif.fetch.instruction.raw[31]}},
                bpif.fetch.instruction.raw[31], bpif.fetch.instruction.raw[7],
                bpif.fetch.instruction.raw[30:25], bpif.fetch.instruction.raw[11:8], 1'b0};
            assign compressed_jump_target = bpif.fetch.pc + {{21{bpif.fetch.instruction.raw[12]}},
                bpif.fetch.instruction.raw[8], bpif.fetch.instruction.raw[10:9],
                bpif.fetch.instruction.raw[6], bpif.fetch.instruction.raw[7],
                bpif.fetch.instruction.raw[2], bpif.fetch.instruction.raw[11],
                bpif.fetch.instruction.raw[5:3], 1'b0};
            assign compressed_branch_target = bpif.fetch.pc + {{24{bpif.fetch.instruction.raw[12]}},
                bpif.fetch.instruction.raw[6:5], bpif.fetch.instruction.raw[2],
                bpif.fetch.instruction.raw[11:10], bpif.fetch.instruction.raw[4:3], 1'b0};

            always_comb begin : select_target
                if (fetch_compressed && bpif.fetch.instruction.raw[14]) begin
                    fetch_target = compressed_branch_target;
                end
                else if (fetch_compressed) begin
                    fetch_target = compressed_jump_target;
                end
                else if (bpif.fetch.instruction.raw[3]) begin
                    fetch_target = jal_target;
                end
                else begin
                    fetch_target = branch_target;
                end
            end
        end
        else begin : opcode_target
            word_t fetch_offset;
            always_comb begin : fetch_immediate
                fetch_offset = '0;
                case (bpif.fetch.instruction.r.opcode)
                    BTYPE: begin
                        fetch_offset = {{19{bpif.fetch.instruction.raw[31]}},
                            bpif.fetch.instruction.raw[31], bpif.fetch.instruction.raw[7],
                            bpif.fetch.instruction.raw[30:25], bpif.fetch.instruction.raw[11:8], 1'b0};
                    end
                    JAL: begin
                        fetch_offset = {{12{bpif.fetch.instruction.raw[31]}},
                            bpif.fetch.instruction.raw[19:12], bpif.fetch.instruction.raw[20],
                            bpif.fetch.instruction.raw[30:21], 1'b0};
                    end
                    default: begin
                    end
                endcase
            end
            assign fetch_target = bpif.fetch.pc + fetch_offset;
        end
    endgenerate

    if (DYNAMIC || USE_BTB) begin : capture
        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                training <= '0;
            end
            else begin
                training <= bpif.feedback;
            end
        end
    end
    else begin : no_feedback
        assign training = '0;
    end

    // Gshare direction predictor: tracked bits in FFs (async reset), counters
    // in distributed LUTRAM (2 async read ports: lookup and training update).
    logic static_taken;
    assign static_taken = fetch_jump || offset_negative;
    if (DYNAMIC) begin : history
        localparam int BHT_ENTRIES = 1 << EFF_BHT_W;
        wire [EFF_BHT_W-1:0] lookup_idx = (C_EXTENSION ? bpif.fetch.pc[EFF_BHT_W:1] : bpif.fetch.pc[EFF_BHT_W+1:2]) ^
            (GSHARE ? ghr : '0);
        wire [EFF_BHT_W-1:0] update_idx = (C_EXTENSION ? training.pc[EFF_BHT_W:1] : training.pc[EFF_BHT_W+1:2]) ^
            (GSHARE ? training.ghr[GHR_W-1:0] : '0);
        logic [BHT_ENTRIES-1:0] bht_tracked;
        logic [1:0][BHT_COUNTER_BITS-1:0] path_rd;
        bht_path_t path_lookup;
        bht_path_t path_update;
        bht_path_t next_path;

        assign path_lookup = path_rd[0];
        assign path_update = path_rd[1];

        always_comb begin
            if (!bht_tracked[update_idx]) begin
                next_path = resolve_taken ? TAKE_W : STAY_W;
            end
            else if (resolve_taken && path_update != TAKE_S) begin
                next_path = path_update + 1'b1;
            end
            else if (!resolve_taken && path_update != STAY_S) begin
                next_path = path_update - 1'b1;
            end
            else begin
                next_path = path_update;
            end
        end

        lut_ram #(
            .WIDTH(BHT_COUNTER_BITS),
            .ADDRESS_WIDTH(EFF_BHT_W),
            .READ_PORTS(2)
        ) bht_counters (
            .clk(clk),
            .write_enable(resolve_cond),
            .write_address(update_idx),
            .write_data(next_path),
            .read_address({update_idx, lookup_idx}),
            .read_data(path_rd)
        );

        assign predict_taken = fetch_jump ||
            (bht_tracked[lookup_idx] ? path_lookup[BHT_COUNTER_BITS-1] : static_taken);

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                bht_tracked <= '0;
                ghr <= '0;
            end
            else if (resolve_cond) begin
                bht_tracked[update_idx] <= 1'b1;
                ghr <= {ghr[GHR_W-2:0], resolve_taken};
            end
        end
    end
    else begin : fixed_direction
        assign ghr = '0;
        assign predict_taken = PREDICTOR == "always_taken" || (PREDICTOR == "btfnt" && static_taken);
    end

    if (USE_BTB) begin : targets
        localparam int ENTRIES = 1 << EFF_BTB_W;
        wire [EFF_BTB_W-1:0] lookup = C_EXTENSION ? bpif.fetch.pc[EFF_BTB_W:1] : bpif.fetch.pc[EFF_BTB_W+1:2];
        wire [EFF_BTB_W-1:0] update = C_EXTENSION ? training.pc[EFF_BTB_W:1] : training.pc[EFF_BTB_W+1:2];
        logic [ENTRIES-1:0] valid;
        logic [31:PC_ZERO_BITS] stored_target;
        logic tag_match;

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                valid <= '0;
            end
            else if (resolve_branch) begin
                valid[update] <= 1'b1;
            end
        end

        lut_ram #(
            .WIDTH(32 - PC_ZERO_BITS),
            .ADDRESS_WIDTH(EFF_BTB_W)
        ) target (
            .clk(clk),
            .write_enable(resolve_branch),
            .write_address(update),
            .write_data(training.target[31:PC_ZERO_BITS]),
            .read_address(lookup),
            .read_data(stored_target)
        );

        if (BTB == "pc_tagged") begin : tags
            word_t stored_source;
            lut_ram #(
                .WIDTH(32),
                .ADDRESS_WIDTH(EFF_BTB_W)
            ) source (
                .clk(clk),
                .write_enable(resolve_branch),
                .write_address(update),
                .write_data(training.pc),
                .read_address(lookup),
                .read_data(stored_source)
            );
            assign tag_match = stored_source == bpif.fetch.pc;
        end
        else begin : untagged_targets
            assign tag_match = 1'b1;
        end
        assign target_hit = valid[lookup] && tag_match;
        assign saved_target = {stored_target, PC_ZERO_BITS'(0)};
    end
    else begin : decoded_targets
        assign target_hit = 1'b0;
        assign saved_target = '0;
    end

    assign bpif.prediction.action = fetch_branch && predict_taken ? BRANCH : CONTINUE;
    assign bpif.prediction.target = target_hit ? saved_target : fetch_target;
    assign bpif.prediction.ghr    = 10'(ghr);
endmodule
`endif // BRANCH_PRED
