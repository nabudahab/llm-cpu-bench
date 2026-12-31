// Synchronous BRAM/LUTRAM branch predictor for 16-byte fetch blocks:
//   - 2-way 256-set (512-entry) BTB in 2 RAMB18E1 (in-BRAM valid bit, sub-block offset select)
//   - 4-table TAGE direction predictor in SDP LUTRAM with 1-bit usefulness protection:
//       T0: 1024-entry 2-bit bimodal base (no GHR aliasing)
//       T1: 256-entry 8-bit-GHR tagged table (8-bit tag + 3-bit signed counter + u)
//       T2: 256-entry 16-bit folded-GHR tagged table (8-bit tag + 3-bit counter + u)
//       T3: 256-entry 32-bit folded-GHR tagged table (8-bit tag + 3-bit counter + u)
//   - 16-entry Return Address Stack (RAS) with same-cycle mispredict/speculative bypass
module nova_big_bp #(
    parameter int BTB_W     = 8,
    parameter int GHR_W     = 32,
    parameter bit PIPE_RESP = 1'b0
) (
    input  logic             clk,
    input  logic             n_rst,

    // F0 -> F1 synchronous lookup (runs in parallel with L1I BRAM read)
    input  logic             req_en,
    input  logic [31:0]      req_pc,
    output logic             resp_btb_hit,
    output logic             resp_btb_way,
    output logic [2:0]       resp_btb_off,
    output logic             resp_btb_is_rvc,
    output logic [1:0]       resp_btb_type,    // 00=cond, 01=uncond, 10=call, 11=ret
    output logic [31:0]      resp_btb_target,
    output logic             resp_dir_taken,
    output logic [1:0]       resp_prov,        // 00=T0, 01=T1, 10=T2, 11=T3
    output logic [1:0]       resp_t0_cnt,
    output logic [2:0]       resp_t1_cnt,
    output logic [2:0]       resp_t2_cnt,
    output logic [2:0]       resp_t3_cnt,
    output logic [GHR_W-1:0] resp_ghr,
    output logic [3:0]       resp_ras_sp,

    // Speculative RAS push/pop & GHR update when F1 consumes a block prediction
    input  logic             f1_pred_fire,
    input  logic             f1_pred_is_cond,
    input  logic             f1_pred_taken,
    input  logic [1:0]       f1_pred_type,
    input  logic [31:0]      f1_pred_link_pc,

    // Resolution & training from Branch EX / ROB Commit
    input  logic             upd_valid,
    input  logic [31:0]      upd_pc,
    input  logic             upd_is_rvc,
    input  logic             upd_is_cond,
    input  logic [1:0]       upd_type,         // 00=cond, 01=uncond, 10=call, 11=ret
    input  logic             upd_taken,
    input  logic [31:0]      upd_target,
    input  logic             upd_mispredict,
    input  logic             upd_btb_hit,
    input  logic             upd_btb_way,
    input  logic [1:0]       upd_prov,
    input  logic [1:0]       upd_t0_cnt,
    input  logic [2:0]       upd_t1_cnt,
    input  logic [2:0]       upd_t2_cnt,
    input  logic [2:0]       upd_t3_cnt,
    input  logic [GHR_W-1:0] upd_ghr,
    input  logic [3:0]       upd_ras_sp,

    // Architectural GHR/RAS tracking on branch commit & full flush recovery
    input  logic             commit_br_valid,
    input  logic             commit_br_is_cond,
    input  logic             commit_br_taken,
    input  logic [1:0]       commit_br_type,
    input  logic             flush_all
);
    localparam int BTB_SETS   = 1 << BTB_W;
    localparam int BTB_TAG_W  = 32 - 4 - BTB_W; // 20 bits
    // {valid, tag[19:0], off[2:0], is_rvc, br_type[1:0], target_hi[30:0]} = 58 bits
    localparam int BTB_BITS   = 1 + BTB_TAG_W + 3 + 1 + 2 + 31;

    // 2-way BTB in 2 SDP RAMB18E1 (valid bit packed inside BRAM -> zero 256-to-1 FF muxes!)
    (* ram_style = "block" *) logic [BTB_BITS-1:0] btb_w0 [0:BTB_SETS-1];
    (* ram_style = "block" *) logic [BTB_BITS-1:0] btb_w1 [0:BTB_SETS-1];
    (* ram_style = "distributed" *) logic btb_plru [0:BTB_SETS-1];

    // 4-table TAGE direction tables in SDP LUTRAM ({valid, tag[7:0], ctr[2:0]}) + 1-bit usefulness
    // (256-deep SDP fits in a single Artix-7 SLICEM with dedicated F7/F8 muxes!)
    (* ram_style = "distributed" *) logic [1:0]  t0_mem [0:1023];
    (* ram_style = "distributed" *) logic [11:0] t1_mem [0:255];
    (* ram_style = "distributed" *) logic [11:0] t2_mem [0:255];
    (* ram_style = "distributed" *) logic [11:0] t3_mem [0:255];
    (* ram_style = "distributed" *) logic        t1_u   [0:255];
    (* ram_style = "distributed" *) logic        t2_u   [0:255];
    (* ram_style = "distributed" *) logic        t3_u   [0:255];

    // 256-cycle sequential clear on reset (finishes in parallel with icache init!)
    logic       btb_init_done;
    logic       tage_init_done;
    logic [7:0] init_ptr;

    logic [GHR_W-1:0] spec_ghr;
    logic [GHR_W-1:0] arch_ghr;
    // Registered 8-bit folded GHRs (unshifted and pre-shifted) eliminate 4-way XOR before LUTRAM!
    logic [7:0]       spec_f16_r, spec_f16_sh_r, arch_f16_r;
    logic [7:0]       spec_f32_r, spec_f32_sh_r, arch_f32_r;

    logic [31:0] ras [0:15];
    logic [3:0]  ras_sp;
    logic [3:0]  arch_ras_sp;

    function automatic logic [7:0] fold16(input logic [GHR_W-1:0] g);
        logic [31:0] g32;
        g32 = 32'(g);
        return g32[7:0] ^ g32[15:8];
    endfunction

    function automatic logic [7:0] fold32(input logic [GHR_W-1:0] g);
        logic [31:0] g32;
        g32 = 32'(g);
        return g32[7:0] ^ g32[15:8] ^ g32[23:16] ^ g32[31:24];
    endfunction

    // Same-cycle speculative GHR, folded GHR & RAS bypass: ensures the very first fetch after
    // a mispredict or predicted branch sees the exact recovered/updated GHR and RAS pointer!
    logic [GHR_W-1:0] eff_ghr;
    logic [7:0]       eff_f16;
    logic [7:0]       eff_f32;
    logic [3:0]       eff_ras_sp;

    always_comb begin
        logic [GHR_W-1:0] upd_eff_ghr;

        upd_eff_ghr = upd_is_cond ? {upd_ghr[GHR_W-2:0], upd_taken} : upd_ghr;
        if (flush_all) begin
            eff_ghr    = arch_ghr;
            eff_f16    = arch_f16_r;
            eff_f32    = arch_f32_r;
            eff_ras_sp = arch_ras_sp;
        end
        else if (upd_valid && upd_mispredict) begin
            eff_ghr = upd_eff_ghr;
            eff_f16 = fold16(upd_eff_ghr);
            eff_f32 = fold32(upd_eff_ghr);
            if (upd_taken && (upd_type == 2'b10)) begin
                eff_ras_sp = upd_ras_sp + 4'd1;
            end
            else if (upd_taken && (upd_type == 2'b11)) begin
                eff_ras_sp = upd_ras_sp - 4'd1;
            end
            else begin
                eff_ras_sp = upd_ras_sp;
            end
        end
        else if (f1_pred_fire) begin
            eff_ghr = f1_pred_is_cond ? {spec_ghr[GHR_W-2:0], f1_pred_taken} : spec_ghr;
            eff_f16 = f1_pred_is_cond ? {spec_f16_sh_r[7:1], spec_f16_sh_r[0] ^ f1_pred_taken} : spec_f16_r;
            eff_f32 = f1_pred_is_cond ? {spec_f32_sh_r[7:1], spec_f32_sh_r[0] ^ f1_pred_taken} : spec_f32_r;
            if (f1_pred_taken && (f1_pred_type == 2'b10)) begin
                eff_ras_sp = ras_sp + 4'd1;
            end
            else if (f1_pred_taken && (f1_pred_type == 2'b11)) begin
                eff_ras_sp = ras_sp - 4'd1;
            end
            else begin
                eff_ras_sp = ras_sp;
            end
        end
        else begin
            eff_ghr    = spec_ghr;
            eff_f16    = spec_f16_r;
            eff_f32    = spec_f32_r;
            eff_ras_sp = ras_sp;
        end
    end

    // Hash functions for T1 (8-bit GHR), T2 (16-bit folded GHR), T3 (32-bit folded GHR)
    function automatic logic [7:0] calc_t1_idx(input logic [31:0] pc, input logic [GHR_W-1:0] g);
        return pc[11:4] ^ g[7:0];
    endfunction

    function automatic logic [7:0] calc_t1_tag(input logic [31:0] pc, input logic [GHR_W-1:0] g);
        return pc[19:12] ^ g[7:0] ^ {g[6:0], g[7]};
    endfunction

    function automatic logic [7:0] calc_t2_idx(input logic [31:0] pc, input logic [GHR_W-1:0] g);
        return pc[11:4] ^ fold16(g);
    endfunction

    function automatic logic [7:0] calc_t2_tag(input logic [31:0] pc, input logic [GHR_W-1:0] g);
        return pc[19:12] ^ g[15:8] ^ {g[17:12], g[1:0]};
    endfunction

    function automatic logic [7:0] calc_t3_idx(input logic [31:0] pc, input logic [GHR_W-1:0] g);
        return pc[11:4] ^ fold32(g);
    endfunction

    function automatic logic [7:0] calc_t3_tag(input logic [31:0] pc, input logic [GHR_W-1:0] g);
        logic [31:0] g32;
        g32 = 32'(g);
        return pc[19:12] ^ g32[23:16] ^ g32[31:24] ^ {g32[11:8], g32[7:4]};
    endfunction

    // Lookup indices & tags (using 0-level folded eff_f16/eff_f32!)
    logic [BTB_W-1:0]     req_btb_idx;
    logic [BTB_TAG_W-1:0] req_btb_tag;
    logic [9:0]           req_t0_idx;
    logic [7:0]           req_t1_idx, req_t2_idx, req_t3_idx;
    logic [7:0]           req_t1_tag, req_t2_tag, req_t3_tag;

    assign req_btb_idx = req_pc[4 +: BTB_W];
    assign req_btb_tag = req_pc[31 -: BTB_TAG_W];
    assign req_t0_idx  = req_pc[13:4];
    assign req_t1_idx  = req_pc[11:4] ^ eff_ghr[7:0];
    assign req_t1_tag  = calc_t1_tag(req_pc, eff_ghr);
    assign req_t2_idx  = req_pc[11:4] ^ eff_f16;
    assign req_t2_tag  = calc_t2_tag(req_pc, eff_ghr);
    assign req_t3_idx  = req_pc[11:4] ^ eff_f32;
    assign req_t3_tag  = calc_t3_tag(req_pc, eff_ghr);

    // Registered lookup outputs
    logic [BTB_BITS-1:0]  rd_btb0, rd_btb1;
    logic                 rd_v0_ok, rd_v1_ok;
    logic [BTB_TAG_W-1:0] rd_req_tag;
    logic [2:0]           rd_req_off;
    logic [1:0]           rd_t0_cnt;
    logic [11:0]          rd_t1_entry, rd_t2_entry, rd_t3_entry;
    logic                 rd_t1_ok, rd_t2_ok, rd_t3_ok;
    logic [7:0]           rd_t1_tag, rd_t2_tag, rd_t3_tag;
    logic [GHR_W-1:0]     rd_ghr_r;
    logic [3:0]           rd_ras_sp_r;
    logic [31:0]          rd_ras_top_r;

    // Update controls
    logic [BTB_W-1:0]     upd_btb_idx;
    logic [BTB_TAG_W-1:0] upd_btb_tag;
    logic                 upd_btb_we;
    logic                 upd_alloc_way;
    logic                 upd_btb_we0, upd_btb_we1;
    logic [BTB_BITS-1:0]  upd_btb_bits;

    assign upd_btb_idx   = upd_pc[4 +: BTB_W];
    assign upd_btb_tag   = upd_pc[31 -: BTB_TAG_W];
    assign upd_btb_we    = btb_init_done && upd_valid && upd_taken;
    assign upd_alloc_way = upd_btb_hit ? upd_btb_way : btb_plru[upd_btb_idx];
    assign upd_btb_we0   = upd_btb_we && !upd_alloc_way;
    assign upd_btb_we1   = upd_btb_we &&  upd_alloc_way;
    assign upd_btb_bits  = {1'b1, upd_btb_tag, upd_pc[3:1], upd_is_rvc, upd_type, upd_target[31:1]};

    // TAGE update decode with 1-bit usefulness protection
    logic [9:0]  upd_t0_idx;
    logic [7:0]  upd_t1_idx, upd_t2_idx, upd_t3_idx;
    logic [7:0]  upd_t1_tag, upd_t2_tag, upd_t3_tag;
    logic        upd_t1_u_old, upd_t2_u_old, upd_t3_u_old;
    logic        upd_t0_we, upd_t1_we, upd_t2_we, upd_t3_we;
    logic        upd_t1_u_we, upd_t2_u_we, upd_t3_u_we;
    logic        upd_t1_u_new, upd_t2_u_new, upd_t3_u_new;
    logic [1:0]  upd_t0_new;
    logic [11:0] upd_t1_new, upd_t2_new, upd_t3_new;

    assign upd_t0_idx   = upd_pc[13:4];
    assign upd_t1_idx   = calc_t1_idx(upd_pc, upd_ghr);
    assign upd_t1_tag   = calc_t1_tag(upd_pc, upd_ghr);
    assign upd_t2_idx   = calc_t2_idx(upd_pc, upd_ghr);
    assign upd_t2_tag   = calc_t2_tag(upd_pc, upd_ghr);
    assign upd_t3_idx   = calc_t3_idx(upd_pc, upd_ghr);
    assign upd_t3_tag   = calc_t3_tag(upd_pc, upd_ghr);
    assign upd_t1_u_old = t1_u[upd_t1_idx];
    assign upd_t2_u_old = t2_u[upd_t2_idx];
    assign upd_t3_u_old = t3_u[upd_t3_idx];

    function automatic logic [1:0] sat2(input logic [1:0] c, input logic up);
        if (up) return (c == 2'b11) ? 2'b11 : (c + 2'b01);
        else    return (c == 2'b00) ? 2'b00 : (c - 2'b01);
    endfunction

    function automatic logic [2:0] sat3(input logic [2:0] c, input logic up);
        if (up) return (c == 3'b111) ? 3'b111 : (c + 3'b001);
        else    return (c == 3'b000) ? 3'b000 : (c - 3'b001);
    endfunction

    always_comb begin
        upd_t0_we    = 1'b0;
        upd_t1_we    = 1'b0;
        upd_t2_we    = 1'b0;
        upd_t3_we    = 1'b0;
        upd_t1_u_we  = 1'b0;
        upd_t2_u_we  = 1'b0;
        upd_t3_u_we  = 1'b0;
        upd_t1_u_new = 1'b0;
        upd_t2_u_new = 1'b0;
        upd_t3_u_new = 1'b0;
        upd_t0_new   = sat2(upd_t0_cnt, upd_taken);
        upd_t1_new   = {1'b1, upd_t1_tag, sat3(upd_t1_cnt, upd_taken)};
        upd_t2_new   = {1'b1, upd_t2_tag, sat3(upd_t2_cnt, upd_taken)};
        upd_t3_new   = {1'b1, upd_t3_tag, sat3(upd_t3_cnt, upd_taken)};

        if (tage_init_done && upd_valid && upd_is_cond) begin
            case (upd_prov)
                2'b11: begin
                    upd_t3_we    = 1'b1;
                    upd_t3_u_we  = 1'b1;
                    upd_t3_u_new = !upd_mispredict;
                end

                2'b10: begin
                    upd_t2_we    = 1'b1;
                    upd_t2_u_we  = 1'b1;
                    upd_t2_u_new = !upd_mispredict;
                    if (upd_mispredict) begin
                        if (!upd_t3_u_old) begin
                            upd_t3_we    = 1'b1;
                            upd_t3_new   = {1'b1, upd_t3_tag, upd_taken ? 3'd4 : 3'd3};
                            upd_t3_u_we  = 1'b1;
                            upd_t3_u_new = 1'b0;
                        end
                        else begin
                            upd_t3_u_we  = 1'b1;
                            upd_t3_u_new = 1'b0;
                        end
                    end
                end

                2'b01: begin
                    upd_t1_we    = 1'b1;
                    upd_t1_u_we  = 1'b1;
                    upd_t1_u_new = !upd_mispredict;
                    if (upd_mispredict) begin
                        if (!upd_t2_u_old) begin
                            upd_t2_we    = 1'b1;
                            upd_t2_new   = {1'b1, upd_t2_tag, upd_taken ? 3'd4 : 3'd3};
                            upd_t2_u_we  = 1'b1;
                            upd_t2_u_new = 1'b0;
                        end
                        else if (!upd_t3_u_old) begin
                            upd_t3_we    = 1'b1;
                            upd_t3_new   = {1'b1, upd_t3_tag, upd_taken ? 3'd4 : 3'd3};
                            upd_t3_u_we  = 1'b1;
                            upd_t3_u_new = 1'b0;
                        end
                        else begin
                            upd_t2_u_we  = 1'b1;
                            upd_t2_u_new = 1'b0;
                            upd_t3_u_we  = 1'b1;
                            upd_t3_u_new = 1'b0;
                        end
                    end
                end

                default: begin
                    upd_t0_we = 1'b1;
                    if (upd_mispredict) begin
                        if (!upd_t1_u_old) begin
                            upd_t1_we    = 1'b1;
                            upd_t1_new   = {1'b1, upd_t1_tag, upd_taken ? 3'd4 : 3'd3};
                            upd_t1_u_we  = 1'b1;
                            upd_t1_u_new = 1'b0;
                        end
                        else if (!upd_t2_u_old) begin
                            upd_t2_we    = 1'b1;
                            upd_t2_new   = {1'b1, upd_t2_tag, upd_taken ? 3'd4 : 3'd3};
                            upd_t2_u_we  = 1'b1;
                            upd_t2_u_new = 1'b0;
                        end
                        else if (!upd_t3_u_old) begin
                            upd_t3_we    = 1'b1;
                            upd_t3_new   = {1'b1, upd_t3_tag, upd_taken ? 3'd4 : 3'd3};
                            upd_t3_u_we  = 1'b1;
                            upd_t3_u_new = 1'b0;
                        end
                        else begin
                            upd_t1_u_we  = 1'b1;
                            upd_t1_u_new = 1'b0;
                            upd_t2_u_we  = 1'b1;
                            upd_t2_u_new = 1'b0;
                        end
                    end
                end
            endcase
        end
    end

    // Dedicated single-write-port SDP BRAM processes for 2-way BTB (exact Xilinx UG901 RAMB18E1!)
    logic                btb_w0_we,   btb_w1_we,   btb_plru_we;
    logic [BTB_W-1:0]    btb_w0_addr, btb_w1_addr, btb_plru_addr;
    logic [BTB_BITS-1:0] btb_w0_data, btb_w1_data;
    logic                btb_plru_data;

    assign btb_w0_we     = !btb_init_done || upd_btb_we0;
    assign btb_w1_we     = !btb_init_done || upd_btb_we1;
    assign btb_w0_addr   = !btb_init_done ? init_ptr[BTB_W-1:0] : upd_btb_idx;
    assign btb_w1_addr   = !btb_init_done ? init_ptr[BTB_W-1:0] : upd_btb_idx;
    assign btb_w0_data   = !btb_init_done ? '0 : upd_btb_bits;
    assign btb_w1_data   = !btb_init_done ? '0 : upd_btb_bits;
    assign btb_plru_we   = !btb_init_done || upd_btb_we;
    assign btb_plru_addr = !btb_init_done ? init_ptr[BTB_W-1:0] : upd_btb_idx;
    assign btb_plru_data = !btb_init_done ? 1'b0 : !upd_alloc_way;

    always_ff @(posedge clk) begin
        if (btb_w0_we) begin
            btb_w0[btb_w0_addr] <= btb_w0_data;
        end
    end
    always_ff @(posedge clk) begin
        if (req_en) begin
            rd_btb0 <= btb_w0[req_btb_idx];
        end
    end

    always_ff @(posedge clk) begin
        if (btb_w1_we) begin
            btb_w1[btb_w1_addr] <= btb_w1_data;
        end
    end
    always_ff @(posedge clk) begin
        if (req_en) begin
            rd_btb1 <= btb_w1[req_btb_idx];
        end
    end

    always_ff @(posedge clk) begin
        if (btb_plru_we) begin
            btb_plru[btb_plru_addr] <= btb_plru_data;
        end
    end

    // Dedicated single-write-port SDP LUTRAM processes for T0, T1, T2, T3 and usefulness bits
    logic        t1_w_we,   t2_w_we,   t3_w_we;
    logic [7:0]  t1_w_addr, t2_w_addr, t3_w_addr;
    logic [11:0] t1_w_data, t2_w_data, t3_w_data;
    logic        t1_uw_we,  t2_uw_we,  t3_uw_we;
    logic [7:0]  t1_uw_addr, t2_uw_addr, t3_uw_addr;
    logic        t1_uw_data, t2_uw_data, t3_uw_data;

    assign t1_w_we    = !tage_init_done || upd_t1_we;
    assign t2_w_we    = !tage_init_done || upd_t2_we;
    assign t3_w_we    = !tage_init_done || upd_t3_we;
    assign t1_w_addr  = !tage_init_done ? init_ptr : upd_t1_idx;
    assign t2_w_addr  = !tage_init_done ? init_ptr : upd_t2_idx;
    assign t3_w_addr  = !tage_init_done ? init_ptr : upd_t3_idx;
    assign t1_w_data  = !tage_init_done ? 12'd0 : upd_t1_new;
    assign t2_w_data  = !tage_init_done ? 12'd0 : upd_t2_new;
    assign t3_w_data  = !tage_init_done ? 12'd0 : upd_t3_new;
    assign t1_uw_we   = !tage_init_done || upd_t1_u_we;
    assign t2_uw_we   = !tage_init_done || upd_t2_u_we;
    assign t3_uw_we   = !tage_init_done || upd_t3_u_we;
    assign t1_uw_addr = !tage_init_done ? init_ptr : upd_t1_idx;
    assign t2_uw_addr = !tage_init_done ? init_ptr : upd_t2_idx;
    assign t3_uw_addr = !tage_init_done ? init_ptr : upd_t3_idx;
    assign t1_uw_data = !tage_init_done ? 1'b0 : upd_t1_u_new;
    assign t2_uw_data = !tage_init_done ? 1'b0 : upd_t2_u_new;
    assign t3_uw_data = !tage_init_done ? 1'b0 : upd_t3_u_new;

    always_ff @(posedge clk) begin
        if (upd_t0_we) begin
            t0_mem[upd_t0_idx] <= upd_t0_new;
        end
    end
    always_ff @(posedge clk) begin
        if (req_en) begin
            rd_t0_cnt <= t0_mem[req_t0_idx];
        end
    end

    always_ff @(posedge clk) begin
        if (t1_w_we) begin
            t1_mem[t1_w_addr] <= t1_w_data;
        end
    end
    always_ff @(posedge clk) begin
        if (req_en) begin
            rd_t1_entry <= t1_mem[req_t1_idx];
        end
    end

    always_ff @(posedge clk) begin
        if (t2_w_we) begin
            t2_mem[t2_w_addr] <= t2_w_data;
        end
    end
    always_ff @(posedge clk) begin
        if (req_en) begin
            rd_t2_entry <= t2_mem[req_t2_idx];
        end
    end

    always_ff @(posedge clk) begin
        if (t3_w_we) begin
            t3_mem[t3_w_addr] <= t3_w_data;
        end
    end
    always_ff @(posedge clk) begin
        if (req_en) begin
            rd_t3_entry <= t3_mem[req_t3_idx];
        end
    end

    always_ff @(posedge clk) begin
        if (t1_uw_we) begin
            t1_u[t1_uw_addr] <= t1_uw_data;
        end
        if (t2_uw_we) begin
            t2_u[t2_uw_addr] <= t2_uw_data;
        end
        if (t3_uw_we) begin
            t3_u[t3_uw_addr] <= t3_uw_data;
        end
    end

    // Reset clear counter, GHR, RAS, and lookup metadata
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            btb_init_done  <= 1'b0;
            tage_init_done <= 1'b0;
            init_ptr       <= 8'd0;
            spec_ghr       <= '0;
            arch_ghr       <= '0;
            spec_f16_r     <= 8'd0;
            spec_f16_sh_r  <= 8'd0;
            arch_f16_r     <= 8'd0;
            spec_f32_r     <= 8'd0;
            spec_f32_sh_r  <= 8'd0;
            arch_f32_r     <= 8'd0;
            ras_sp         <= 4'd0;
            arch_ras_sp    <= 4'd0;
            for (int i = 0; i < 16; i++) begin
                ras[i] <= 32'd0;
            end
            rd_v0_ok    <= 1'b0;
            rd_v1_ok    <= 1'b0;
            rd_req_tag  <= '0;
            rd_req_off  <= 3'd0;
            rd_t1_ok    <= 1'b0;
            rd_t2_ok    <= 1'b0;
            rd_t3_ok    <= 1'b0;
            rd_t1_tag   <= 8'd0;
            rd_t2_tag   <= 8'd0;
            rd_t3_tag   <= 8'd0;
            rd_ghr_r     <= '0;
            rd_ras_sp_r  <= 4'd0;
            rd_ras_top_r <= 32'd0;
        end
        else begin
            logic [31:0] eff_g32;

            if (!tage_init_done) begin
                if (init_ptr[BTB_W-1:0] == BTB_W'(BTB_SETS - 1)) begin
                    btb_init_done <= 1'b1;
                end
                if (init_ptr == 8'd255) begin
                    tage_init_done <= 1'b1;
                end
                else begin
                    init_ptr <= init_ptr + 8'd1;
                end
            end

            if (req_en) begin
                rd_v0_ok    <= btb_init_done && !(upd_btb_we0 && (upd_btb_idx == req_btb_idx));
                rd_v1_ok    <= btb_init_done && !(upd_btb_we1 && (upd_btb_idx == req_btb_idx));
                rd_req_tag  <= req_btb_tag;
                rd_req_off  <= req_pc[3:1];
                rd_t1_ok    <= tage_init_done && !(upd_t1_we && (upd_t1_idx == req_t1_idx));
                rd_t2_ok    <= tage_init_done && !(upd_t2_we && (upd_t2_idx == req_t2_idx));
                rd_t3_ok    <= tage_init_done && !(upd_t3_we && (upd_t3_idx == req_t3_idx));
                rd_t1_tag   <= req_t1_tag;
                rd_t2_tag   <= req_t2_tag;
                rd_t3_tag   <= req_t3_tag;
                rd_ghr_r    <= eff_ghr;
                rd_ras_sp_r <= eff_ras_sp;
                // Pre-read RAS top in parallel with BTB BRAM (severs 16:1 RAS mux from BTB way select!)
                if (!flush_all && upd_valid && upd_mispredict && upd_taken && (upd_type == 2'b10)) begin
                    rd_ras_top_r <= upd_pc + (upd_is_rvc ? 32'd2 : 32'd4);
                end
                else if (!flush_all && !(upd_valid && upd_mispredict) && f1_pred_fire && f1_pred_taken && (f1_pred_type == 2'b10)) begin
                    rd_ras_top_r <= f1_pred_link_pc;
                end
                else begin
                    rd_ras_top_r <= ras[eff_ras_sp - 4'd1];
                end
            end

            // Architectural GHR, folded GHR & RAS pointer updated on commit
            if (commit_br_valid && commit_br_is_cond) begin
                logic [GHR_W-1:0] arch_next;
                arch_next  = {arch_ghr[GHR_W-2:0], commit_br_taken};
                arch_ghr   <= arch_next;
                arch_f16_r <= fold16(arch_next);
                arch_f32_r <= fold32(arch_next);
            end
            if (commit_br_valid && commit_br_taken) begin
                if (commit_br_type == 2'b10) begin
                    arch_ras_sp <= arch_ras_sp + 4'd1;
                end
                else if (commit_br_type == 2'b11) begin
                    arch_ras_sp <= arch_ras_sp - 4'd1;
                end
            end

            // Speculative GHR, pre-folded GHR & RAS pointer
            eff_g32       = 32'(eff_ghr);
            spec_ghr      <= eff_ghr;
            spec_f16_r    <= eff_f16;
            spec_f16_sh_r <= {eff_g32[6:0] ^ eff_g32[14:8], eff_g32[7]};
            spec_f32_r    <= eff_f32;
            spec_f32_sh_r <= {eff_g32[6:0] ^ eff_g32[14:8] ^ eff_g32[22:16] ^ eff_g32[30:24],
                              eff_g32[7] ^ eff_g32[15] ^ eff_g32[23]};
            ras_sp        <= eff_ras_sp;
            if (!flush_all && upd_valid && upd_mispredict && upd_taken && (upd_type == 2'b10)) begin
                ras[upd_ras_sp] <= upd_pc + (upd_is_rvc ? 32'd2 : 32'd4);
            end
            else if (!flush_all && !(upd_valid && upd_mispredict) && f1_pred_fire && f1_pred_taken && (f1_pred_type == 2'b10)) begin
                ras[ras_sp] <= f1_pred_link_pc;
            end
        end
    end

    // Unpack BTB ways
    logic                 w0_v,   w1_v;
    logic [BTB_TAG_W-1:0] w0_tag, w1_tag;
    logic [2:0]           w0_off, w1_off;
    logic                 w0_rvc, w1_rvc;
    logic [1:0]           w0_typ, w1_typ;
    logic [30:0]          w0_tgt, w1_tgt;

    assign {w0_v, w0_tag, w0_off, w0_rvc, w0_typ, w0_tgt} = rd_btb0;
    assign {w1_v, w1_tag, w1_off, w1_rvc, w1_typ, w1_tgt} = rd_btb1;

    logic hit0, hit1, pick1;
    assign hit0  = rd_v0_ok && w0_v && (w0_tag == rd_req_tag) && (w0_off >= rd_req_off);
    assign hit1  = rd_v1_ok && w1_v && (w1_tag == rd_req_tag) && (w1_off >= rd_req_off);
    assign pick1 = hit1 && (!hit0 || (w1_off < w0_off));

    logic             resp_btb_hit_c;
    logic             resp_btb_way_c;
    logic [2:0]       resp_btb_off_c;
    logic             resp_btb_is_rvc_c;
    logic [1:0]       resp_btb_type_c;
    logic [31:0]      resp_btb_target_c;
    logic             resp_dir_taken_c;
    logic [1:0]       resp_prov_c;
    logic [1:0]       resp_t0_cnt_c;
    logic [2:0]       resp_t1_cnt_c;
    logic [2:0]       resp_t2_cnt_c;
    logic [2:0]       resp_t3_cnt_c;
    logic [GHR_W-1:0] resp_ghr_c;
    logic [3:0]       resp_ras_sp_c;

    assign resp_btb_hit_c    = hit0 || hit1;
    assign resp_btb_way_c    = pick1;
    assign resp_btb_off_c    = pick1 ? w1_off : w0_off;
    assign resp_btb_is_rvc_c = pick1 ? w1_rvc : w0_rvc;
    assign resp_btb_type_c   = pick1 ? w1_typ : w0_typ;
    assign resp_btb_target_c = (resp_btb_type_c == 2'b11) ? rd_ras_top_r :
                               {(pick1 ? w1_tgt : w0_tgt), 1'b0};

    // 4-table TAGE selection: T3 > T2 > T1 > T0
    logic t1_hit, t2_hit, t3_hit;
    assign t1_hit = rd_t1_ok && rd_t1_entry[11] && (rd_t1_entry[10:3] == rd_t1_tag);
    assign t2_hit = rd_t2_ok && rd_t2_entry[11] && (rd_t2_entry[10:3] == rd_t2_tag);
    assign t3_hit = rd_t3_ok && rd_t3_entry[11] && (rd_t3_entry[10:3] == rd_t3_tag);

    assign resp_prov_c      = t3_hit ? 2'b11 : (t2_hit ? 2'b10 : (t1_hit ? 2'b01 : 2'b00));
    assign resp_dir_taken_c = t3_hit ? rd_t3_entry[2] : (t2_hit ? rd_t2_entry[2] : (t1_hit ? rd_t1_entry[2] : rd_t0_cnt[1]));
    assign resp_t0_cnt_c    = rd_t0_cnt;
    assign resp_t1_cnt_c    = t1_hit ? rd_t1_entry[2:0] : 3'd3;
    assign resp_t2_cnt_c    = t2_hit ? rd_t2_entry[2:0] : 3'd3;
    assign resp_t3_cnt_c    = t3_hit ? rd_t3_entry[2:0] : 3'd3;
    assign resp_ghr_c       = rd_ghr_r;
    assign resp_ras_sp_c    = rd_ras_sp_r;

    // Optional 1-cycle registered response aligned with pipelined I-cache hit (PIPE_RESP=1)
    logic             req_en_d1;
    logic             resp_btb_hit_r;
    logic             resp_btb_way_r;
    logic [2:0]       resp_btb_off_r;
    logic             resp_btb_is_rvc_r;
    logic [1:0]       resp_btb_type_r;
    logic [31:0]      resp_btb_target_r;
    logic             resp_dir_taken_r;
    logic [1:0]       resp_prov_r;
    logic [1:0]       resp_t0_cnt_r;
    logic [2:0]       resp_t1_cnt_r;
    logic [2:0]       resp_t2_cnt_r;
    logic [2:0]       resp_t3_cnt_r;
    logic [GHR_W-1:0] resp_ghr_r;
    logic [3:0]       resp_ras_sp_r;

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
            resp_btb_way_r    <= resp_btb_way_c;
            resp_btb_off_r    <= resp_btb_off_c;
            resp_btb_is_rvc_r <= resp_btb_is_rvc_c;
            resp_btb_type_r   <= resp_btb_type_c;
            resp_btb_target_r <= resp_btb_target_c;
            resp_dir_taken_r  <= resp_dir_taken_c;
            resp_prov_r       <= resp_prov_c;
            resp_t0_cnt_r     <= resp_t0_cnt_c;
            resp_t1_cnt_r     <= resp_t1_cnt_c;
            resp_t2_cnt_r     <= resp_t2_cnt_c;
            resp_t3_cnt_r     <= resp_t3_cnt_c;
            resp_ghr_r        <= resp_ghr_c;
            resp_ras_sp_r     <= resp_ras_sp_c;
        end
    end

    assign resp_btb_hit    = PIPE_RESP ? resp_btb_hit_r    : resp_btb_hit_c;
    assign resp_btb_way    = PIPE_RESP ? resp_btb_way_r    : resp_btb_way_c;
    assign resp_btb_off    = PIPE_RESP ? resp_btb_off_r    : resp_btb_off_c;
    assign resp_btb_is_rvc = PIPE_RESP ? resp_btb_is_rvc_r : resp_btb_is_rvc_c;
    assign resp_btb_type   = PIPE_RESP ? resp_btb_type_r   : resp_btb_type_c;
    assign resp_btb_target = PIPE_RESP ? resp_btb_target_r : resp_btb_target_c;
    assign resp_dir_taken  = PIPE_RESP ? resp_dir_taken_r  : resp_dir_taken_c;
    assign resp_prov       = PIPE_RESP ? resp_prov_r       : resp_prov_c;
    assign resp_t0_cnt     = PIPE_RESP ? resp_t0_cnt_r     : resp_t0_cnt_c;
    assign resp_t1_cnt     = PIPE_RESP ? resp_t1_cnt_r     : resp_t1_cnt_c;
    assign resp_t2_cnt     = PIPE_RESP ? resp_t2_cnt_r     : resp_t2_cnt_c;
    assign resp_t3_cnt     = PIPE_RESP ? resp_t3_cnt_r     : resp_t3_cnt_c;
    assign resp_ghr        = PIPE_RESP ? resp_ghr_r        : resp_ghr_c;
    assign resp_ras_sp     = PIPE_RESP ? resp_ras_sp_r     : resp_ras_sp_c;
endmodule
