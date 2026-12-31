`ifndef BRANCH_PRED
`define BRANCH_PRED
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"
`include "branch_pred_if.vh"

// Combinational control-flow prediction under branch_pred_if.vh. PREDICTOR
// chooses sequential fetch, always taken, backward taken or a bimodal BHT.
// BTB selects decoded targets, a table with decoded fallback, or learned targets.
// Each enabled table trains one rising edge after feedback capture.
// Asynchronous active-low n_rst clears pending training and valid bits.
module branch_pred (
    input clk,
    input n_rst,
    branch_pred_if.bp bpif
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    localparam bit DYNAMIC = PREDICTOR == "bimodal";
    localparam bit USE_BTB = PREDICTOR != "none" && BTB != "off";
    datapath_packets_pkg::branch_feedback_t training;
    logic resolve_branch;
    logic resolve_taken;
    logic predict_taken;
    logic target_hit;
    word_t saved_target;
    logic fetch_branch; // Direct branches and jumps, including compressed forms.
    logic fetch_jump;
    logic fetch_indirect;
    logic fetch_compressed; // With C, the instruction is a 16-bit parcel in bits [15:0]
    logic compressed_jump; // c.j or c.jal
    logic compressed_branch; // c.beqz or c.bnez
    logic offset_negative; // Sign of the BTYPE or c.beqz/c.bnez offset
    word_t fetch_target;
    // The learned predictor indexes individual parcels on cores with C.
    localparam int INDEX_LOW = LEARNED_TARGETS ? PC_ZERO_BITS : 2;
    bht_entry_t [(1 << BHT_INDEX_W)-1:0] bht;

    assign resolve_branch = training.enable &&
        (training.opcode == JAL || training.opcode == BTYPE);
    assign resolve_taken = training.action == BRANCH;
    // Quadrant 1 holds c.jal (funct3 001), c.j (101), c.beqz (110) and c.bnez (111).
    assign fetch_compressed = C_EXTENSION && bpif.fetch.instruction.raw[1:0] != 2'b11;
    assign compressed_jump = fetch_compressed && bpif.fetch.instruction.raw[1:0] == 2'b01 &&
        bpif.fetch.instruction.raw[14:13] == 2'b01;
    assign compressed_branch = fetch_compressed && bpif.fetch.instruction.raw[1:0] == 2'b01 &&
        bpif.fetch.instruction.raw[15:14] == 2'b11;
    assign fetch_jump = bpif.fetch.instruction.r.opcode == JAL || compressed_jump;
    assign fetch_branch = fetch_jump || bpif.fetch.instruction.r.opcode == BTYPE || compressed_branch;
    // Quadrant 2 with funct3 100, nonzero rs1 and zero rs2 holds c.jr/c.jalr.
    assign fetch_indirect = bpif.fetch.instruction.r.opcode == JALR ||
        (fetch_compressed && bpif.fetch.instruction.raw[1:0] == 2'b10 &&
        bpif.fetch.instruction.raw[15:13] == 3'b100 &&
        bpif.fetch.instruction.raw[11:7] != 5'b0 &&
        bpif.fetch.instruction.raw[6:2] == 5'b0);
    assign offset_negative = fetch_compressed ? bpif.fetch.instruction.raw[12] : bpif.fetch.instruction.raw[31];

    // fetch_target is the fetch PC plus the instruction's PC-relative offset,
    // meaningful with fetch_branch. Bit 31, or bit 12 of a parcel, supplies
    // the offset's sign.
    generate
        if (PREDICTOR == "none" || LEARNED_TARGETS) begin : no_decoded_target
            assign fetch_target = '0;
        end
        else if (C_EXTENSION) begin : format_targets
            // One adder per offset format: the instruction bits that choose
            // the format then select among finished sums instead of gating
            // the adder's operand. keep stops synthesis from sharing the
            // four adders behind an operand multiplexer.
            (* keep = "true" *) word_t jal_target;
            (* keep = "true" *) word_t branch_target;
            (* keep = "true" *) word_t compressed_jump_target; // c.j, c.jal
            (* keep = "true" *) word_t compressed_branch_target; // c.beqz, c.bnez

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

            // Only a fetch_branch instruction consumes the target, so the
            // format comes from the bits that separate those encodings:
            // bit 14 sets c.beqz/c.bnez apart from c.j/c.jal, and bit 3 JAL
            // from BTYPE.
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

    logic static_taken;
    assign static_taken = fetch_jump || offset_negative;
    if (DYNAMIC) begin : history
        wire [BHT_INDEX_W-1:0] lookup = bpif.fetch.pc[INDEX_LOW +: BHT_INDEX_W];
        wire [BHT_INDEX_W-1:0] update = training.pc[INDEX_LOW +: BHT_INDEX_W];
        bht_path_t path;
        assign path = bht[update].path;
        assign predict_taken = bht[lookup].tracked ? bht[lookup].path[BHT_COUNTER_BITS-1] : static_taken;
        wire train_direction = resolve_branch && (!LEARNED_TARGETS || training.opcode == BTYPE);

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                bht <= '0;
            end
            else if (train_direction) begin
                bht[update].tracked <= 1'b1;
                if (!bht[update].tracked) begin
                    bht[update].path <= resolve_taken ? TAKE_W : STAY_W;
                end
                else if (resolve_taken && path != TAKE_S) begin
                    bht[update].path <= path + 1'b1;
                end
                else if (!resolve_taken && path != STAY_S) begin
                    bht[update].path <= path - 1'b1;
                end
            end
        end
    end
    else begin : fixed_direction
        assign bht = '0;
        assign predict_taken = PREDICTOR == "always_taken" || (PREDICTOR == "btfnt" && static_taken);
    end

    if (USE_BTB) begin : targets
        localparam int ENTRIES = 1 << BTB_INDEX_W;
        wire [BTB_INDEX_W-1:0] lookup = bpif.fetch.pc[INDEX_LOW +: BTB_INDEX_W];
        wire [BTB_INDEX_W-1:0] update = training.pc[INDEX_LOW +: BTB_INDEX_W];
        wire train_target = resolve_branch ||
            (LEARNED_TARGETS && training.enable && training.opcode == JALR);
        logic [ENTRIES-1:0] valid;
        logic [31:PC_ZERO_BITS] stored_target;
        logic tag_match;

        // A conditional branch supplies its PC-relative target on either
        // outcome. The valid bits mask unwritten target and tag payloads.
        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                valid <= '0;
            end
            else if (train_target) begin
                valid[update] <= 1'b1;
            end
        end

        lut_ram #(
            .WIDTH(32 - PC_ZERO_BITS),
            .ADDRESS_WIDTH(BTB_INDEX_W)
        ) target (
            .clk(clk),
            .write_enable(train_target),
            .write_address(update),
            .write_data(training.target[31:PC_ZERO_BITS]),
            .read_address(lookup),
            .read_data(stored_target)
        );

        if (BTB == "pc_tagged" || LEARNED_TARGETS) begin : tags
            localparam int TAG_LOW = LEARNED_TARGETS ? INDEX_LOW + BTB_INDEX_W : 0;
            logic [31:TAG_LOW] stored_source; // Source PC bits outside the lookup index.

            lut_ram #(
                .WIDTH(32 - TAG_LOW),
                .ADDRESS_WIDTH(BTB_INDEX_W)
            ) source (
                .clk(clk),
                .write_enable(train_target),
                .write_address(update),
                .write_data(training.pc[31:TAG_LOW]),
                .read_address(lookup),
                .read_data(stored_source)
            );

            assign tag_match = stored_source == bpif.fetch.pc[31:TAG_LOW];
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

    if (LEARNED_TARGETS) begin : learned_prediction
        // Decode qualifies the lookup since a PC can hold rewritten code.
        assign bpif.prediction.action = target_hit &&
            (fetch_jump || fetch_indirect || (fetch_branch && predict_taken)) ? BRANCH : CONTINUE;
    end
    else begin : decoded_prediction
        assign bpif.prediction.action = fetch_branch && predict_taken ? BRANCH : CONTINUE;
    end
    assign bpif.prediction.target = target_hit ? saved_target : fetch_target;
endmodule
`endif // BRANCH_PRED
