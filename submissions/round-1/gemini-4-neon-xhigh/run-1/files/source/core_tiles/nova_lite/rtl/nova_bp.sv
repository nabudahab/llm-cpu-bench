// Synchronous BRAM-backed branch predictor for 16-byte fetch blocks:
//   - 256-entry direct-mapped BTB in 1 RAMB18E1 (plain packed bit vector so Vivado
//     infers RAMB18E1 cleanly with zero LUTs/FFs)
//   - 1024-entry Gshare 2-bit PHT in distributed LUTRAM (indexed by pc[13:4] ^ ghr)
//   - 8-entry Return Address Stack (RAS) in flip-flops
module nova_bp #(
    parameter int BTB_W     = 8,  // 256 BTB entries (1 RAMB18E1)
    parameter int PHT_W     = 10, // 1024 Gshare PHT entries (32 LUT6s)
    parameter bit PIPE_RESP = 1'b0
) (
    input  logic        clk,
    input  logic        n_rst,

    // F1 -> F2 synchronous lookup (runs in parallel with I-cache read)
    input  logic        req_en,
    input  logic [31:0] req_pc,
    output logic        resp_btb_hit,
    output logic [2:0]  resp_btb_off,     // Halfword index [3:1] of branch start in 16B block
    output logic        resp_btb_is_rvc,  // 1 = 16-bit compressed branch/jump
    output logic [1:0]  resp_btb_type,    // 00=cond, 01=uncond, 10=call, 11=ret
    output logic [31:0] resp_btb_target,  // Predicted target (or RAS top for ret)
    output logic        resp_dir_taken,   // Gshare direction prediction
    output logic [PHT_W-1:0] resp_ghr,    // Snapshot GHR used for this block

    // Speculative RAS push/pop & GHR update when F1 consumes a block prediction
    input  logic        f2_pred_fire,
    input  logic        f2_pred_is_cond,
    input  logic        f2_pred_taken,
    input  logic [1:0]  f2_pred_type,
    input  logic [31:0] f2_pred_link_pc,

    // Resolution & training from E1 (committed / resolved branch or jump)
    input  logic        upd_valid,
    input  logic [31:0] upd_pc,
    input  logic        upd_is_rvc,
    input  logic        upd_is_cond,
    input  logic [1:0]  upd_type,         // 00=cond, 01=uncond, 10=call, 11=ret
    input  logic        upd_taken,
    input  logic [31:0] upd_target,
    input  logic        upd_mispredict,
    input  logic [PHT_W-1:0] upd_ghr,
    input  logic        flush_all
);
    localparam int BTB_ENTRIES = 1 << BTB_W;
    localparam int PHT_ENTRIES = 1 << PHT_W;
    localparam int BTB_TAG_W   = 32 - 4 - BTB_W; // 20 bits for BTB_W=8
    // Plain packed vector width: {valid, tag[19:0], off[2:0], is_rvc, br_type[1:0], target_hi[30:0]} = 58 bits
    localparam int BTB_BITS    = 1 + BTB_TAG_W + 3 + 1 + 2 + 31;

    (* ram_style = "block" *) logic [BTB_BITS-1:0] btb_mem [0:BTB_ENTRIES-1];
    logic             init_done;
    logic [BTB_W-1:0] init_ptr;

    (* ram_style = "distributed" *) logic [1:0] pht_mem [0:PHT_ENTRIES-1];

    logic [PHT_W-1:0] spec_ghr;
    logic [PHT_W-1:0] arch_ghr;

    logic [31:0] ras [0:7];
    logic [2:0]  ras_sp;
    logic [2:0]  arch_ras_sp;

    // Same-cycle speculative GHR & RAS bypass so F1 lookups see immediate mispredict/prediction updates
    logic [PHT_W-1:0] eff_ghr;
    logic [2:0]       eff_ras_sp;

    always_comb begin
        if (flush_all) begin
            eff_ghr    = arch_ghr;
            eff_ras_sp = arch_ras_sp;
        end
        else if (upd_valid && upd_mispredict) begin
            eff_ghr = upd_is_cond ? {upd_ghr[PHT_W-2:0], upd_taken} : upd_ghr;
            eff_ras_sp = ras_sp;
        end
        else if (f2_pred_fire) begin
            eff_ghr = f2_pred_is_cond ? {spec_ghr[PHT_W-2:0], f2_pred_taken} : spec_ghr;
            if (f2_pred_taken && (f2_pred_type == 2'b10)) begin
                eff_ras_sp = ras_sp + 3'd1;
            end
            else if (f2_pred_taken && (f2_pred_type == 2'b11)) begin
                eff_ras_sp = ras_sp - 3'd1;
            end
            else begin
                eff_ras_sp = ras_sp;
            end
        end
        else begin
            eff_ghr    = spec_ghr;
            eff_ras_sp = ras_sp;
        end
    end

    logic [BTB_BITS-1:0]  rd_btb_bits;
    logic                 rd_btb_v;
    logic [BTB_TAG_W-1:0] rd_req_tag;
    logic [2:0]           rd_req_off;
    logic [PHT_W-1:0]     rd_ghr_r;
    logic [2:0]           rd_ras_sp_r;
    logic [31:0]          rd_ras_top_r;
    logic [1:0]           rd_pht_cnt;

    logic [BTB_W-1:0]     req_btb_idx;
    logic [BTB_TAG_W-1:0] req_btb_tag;
    logic [PHT_W-1:0]     req_pht_idx;

    assign req_btb_idx = req_pc[4 +: BTB_W];
    assign req_btb_tag = req_pc[31 -: BTB_TAG_W];
    assign req_pht_idx = req_pc[4 +: PHT_W] ^ eff_ghr;

    logic [BTB_W-1:0]     upd_btb_idx;
    logic [BTB_TAG_W-1:0] upd_btb_tag;
    logic [PHT_W-1:0]     upd_pht_idx;
    logic                 upd_btb_we;
    logic [BTB_BITS-1:0]  upd_btb_bits;

    assign upd_btb_idx  = upd_pc[4 +: BTB_W];
    assign upd_btb_tag  = upd_pc[31 -: BTB_TAG_W];
    assign upd_pht_idx  = upd_pc[4 +: PHT_W] ^ upd_ghr;
    assign upd_btb_we   = init_done && upd_valid && upd_taken;
    assign upd_btb_bits = {1'b1, upd_btb_tag, upd_pc[3:1], upd_is_rvc, upd_type, upd_target[31:1]};

    logic [1:0] upd_old_cnt;
    logic [1:0] req_pht_raw;
    logic [1:0] upd_new_cnt;
    assign upd_old_cnt = pht_mem[upd_pht_idx];
    assign req_pht_raw = pht_mem[req_pht_idx];
    always_comb begin
        if (upd_taken) begin
            upd_new_cnt = (upd_old_cnt == 2'b11) ? 2'b11 : (upd_old_cnt + 2'b01);
        end
        else begin
            upd_new_cnt = (upd_old_cnt == 2'b00) ? 2'b00 : (upd_old_cnt - 2'b01);
        end
    end

    // Dedicated single-write-port SDP BRAM process for BTB (exact Xilinx UG901 RAMB18E1!)
    logic                btb_wr_en;
    logic [BTB_W-1:0]    btb_wr_addr;
    logic [BTB_BITS-1:0] btb_wr_data;

    assign btb_wr_en   = !init_done || upd_btb_we;
    assign btb_wr_addr = !init_done ? init_ptr : upd_btb_idx;
    assign btb_wr_data = !init_done ? '0 : upd_btb_bits;

    always_ff @(posedge clk) begin
        if (btb_wr_en) begin
            btb_mem[btb_wr_addr] <= btb_wr_data;
        end
    end
    always_ff @(posedge clk) begin
        if (req_en) begin
            rd_btb_bits <= btb_mem[req_btb_idx];
        end
    end

    // Dedicated LUTRAM process for Gshare PHT
    always_ff @(posedge clk) begin
        if (upd_valid && upd_is_cond) begin
            pht_mem[upd_pht_idx] <= upd_new_cnt;
        end
    end
    always_ff @(posedge clk) begin
        if (req_en) begin
            rd_pht_cnt <= req_pht_raw;
        end
    end

    // Reset init counter, GHR, RAS, and lookup metadata
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            init_done  <= 1'b0;
            init_ptr   <= '0;
            spec_ghr    <= '0;
            arch_ghr    <= '0;
            ras_sp      <= 3'd0;
            arch_ras_sp <= 3'd0;
            for (int i = 0; i < 8; i++) begin
                ras[i] <= 32'd0;
            end
            rd_btb_v    <= 1'b0;
            rd_req_tag  <= '0;
            rd_req_off  <= 3'd0;
            rd_ghr_r     <= '0;
            rd_ras_sp_r  <= 3'd0;
            rd_ras_top_r <= 32'd0;
        end
        else begin
            if (!init_done) begin
                if (init_ptr == BTB_W'(BTB_ENTRIES - 1)) begin
                    init_done <= 1'b1;
                end
                else begin
                    init_ptr <= init_ptr + 1'b1;
                end
            end

            if (req_en) begin
                rd_btb_v    <= init_done && !(upd_btb_we && (upd_btb_idx == req_btb_idx));
                rd_req_tag  <= req_btb_tag;
                rd_req_off  <= req_pc[3:1];
                rd_ghr_r    <= eff_ghr;
                rd_ras_sp_r <= eff_ras_sp;
                if (!flush_all && !(upd_valid && upd_mispredict) && f2_pred_fire && f2_pred_taken && (f2_pred_type == 2'b10)) begin
                    rd_ras_top_r <= f2_pred_link_pc;
                end
                else begin
                    rd_ras_top_r <= ras[eff_ras_sp - 3'd1];
                end
            end

            if (upd_valid && upd_is_cond) begin
                arch_ghr <= {arch_ghr[PHT_W-2:0], upd_taken};
            end
            if (upd_valid && upd_taken) begin
                if (upd_type == 2'b10) begin
                    arch_ras_sp <= arch_ras_sp + 3'd1;
                end
                else if (upd_type == 2'b11) begin
                    arch_ras_sp <= arch_ras_sp - 3'd1;
                end
            end

            spec_ghr <= eff_ghr;
            ras_sp   <= eff_ras_sp;
            if (!flush_all && !(upd_valid && upd_mispredict) && f2_pred_fire && f2_pred_taken && (f2_pred_type == 2'b10)) begin
                ras[ras_sp] <= f2_pred_link_pc;
            end
        end
    end

    // Unpack BTB entry
    logic                 rd_btb_valid_bit;
    logic [BTB_TAG_W-1:0] rd_btb_tag;
    logic [2:0]           rd_btb_off;
    logic                 rd_btb_is_rvc;
    logic [1:0]           rd_btb_type;
    logic [30:0]          rd_btb_target_hi;

    assign {rd_btb_valid_bit, rd_btb_tag, rd_btb_off, rd_btb_is_rvc, rd_btb_type, rd_btb_target_hi} = rd_btb_bits;

    logic             resp_btb_hit_c;
    logic [2:0]       resp_btb_off_c;
    logic             resp_btb_is_rvc_c;
    logic [1:0]       resp_btb_type_c;
    logic [31:0]      resp_btb_target_c;
    logic             resp_dir_taken_c;
    logic [PHT_W-1:0] resp_ghr_c;

    assign resp_btb_hit_c    = rd_btb_v && rd_btb_valid_bit && (rd_btb_tag == rd_req_tag) && (rd_btb_off >= rd_req_off);
    assign resp_btb_off_c    = rd_btb_off;
    assign resp_btb_is_rvc_c = rd_btb_is_rvc;
    assign resp_btb_type_c   = rd_btb_type;
    assign resp_btb_target_c = (rd_btb_type == 2'b11) ? rd_ras_top_r : {rd_btb_target_hi, 1'b0};
    assign resp_dir_taken_c  = rd_pht_cnt[1];
    assign resp_ghr_c        = rd_ghr_r;

    // Optional 1-cycle registered response aligned with pipelined I-cache hit (PIPE_RESP=1)
    logic             req_en_d1;
    logic             resp_btb_hit_r;
    logic [2:0]       resp_btb_off_r;
    logic             resp_btb_is_rvc_r;
    logic [1:0]       resp_btb_type_r;
    logic [31:0]      resp_btb_target_r;
    logic             resp_dir_taken_r;
    logic [PHT_W-1:0] resp_ghr_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            req_en_d1      <= 1'b0;
            resp_btb_hit_r <= 1'b0;
        end
        else begin
            req_en_d1 <= req_en;
            if (req_en_d1) begin
                resp_btb_hit_r <= resp_btb_hit_c;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (req_en_d1) begin
            resp_btb_off_r    <= resp_btb_off_c;
            resp_btb_is_rvc_r <= resp_btb_is_rvc_c;
            resp_btb_type_r   <= resp_btb_type_c;
            resp_btb_target_r <= resp_btb_target_c;
            resp_dir_taken_r  <= resp_dir_taken_c;
            resp_ghr_r        <= resp_ghr_c;
        end
    end

    assign resp_btb_hit    = PIPE_RESP ? resp_btb_hit_r    : resp_btb_hit_c;
    assign resp_btb_off    = PIPE_RESP ? resp_btb_off_r    : resp_btb_off_c;
    assign resp_btb_is_rvc = PIPE_RESP ? resp_btb_is_rvc_r : resp_btb_is_rvc_c;
    assign resp_btb_type   = PIPE_RESP ? resp_btb_type_r   : resp_btb_type_c;
    assign resp_btb_target = PIPE_RESP ? resp_btb_target_r : resp_btb_target_c;
    assign resp_dir_taken  = PIPE_RESP ? resp_dir_taken_r  : resp_dir_taken_c;
    assign resp_ghr        = PIPE_RESP ? resp_ghr_r        : resp_ghr_c;
endmodule
