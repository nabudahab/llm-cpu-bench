`ifndef NOVA_BPU_F0_SV
`define NOVA_BPU_F0_SV
`include "riscv_pkg.vh"

// F0 fetch-packet branch predictor combining a PC-tagged BTB, a Tournament
// direction predictor (1024-entry Bimodal + 2048-entry GShare + 1024-entry
// Choice selector), and a checkpointable RAS. All tables use plain bit-vector
// arrays in pure synchronous write blocks so Vivado infers distributed LUTRAM.
module nova_bpu_f0 #(
    parameter int BTB_INDEX_W = 8,  // 256-entry BTB
    parameter int PHT_INDEX_W = 10, // 1024-entry bimodal & choice tables
    parameter int RAS_DEPTH   = 8
) (
    input  logic        clk,
    input  logic        n_rst,
    input  logic        btb_invalidate,

    // F0 lookup (combinational for next-cycle f0_pc redirect)
    input  logic        lookup_valid,
    input  logic [31:0] lookup_pc,       // Halfword-aligned fetch start PC
    output logic        pred_taken,
    output logic [31:0] pred_target,
    output logic [1:0]  pred_br_off,     // Halfword index (0..3) of predicted branch
    output logic        pred_straddle,   // 1 if 32-bit branch starts at halfword 3
    output logic [11:0] pred_ghr,        // GHR used for this prediction (for update/restore)
    output logic [2:0]  pred_ras_tos,    // Speculative RAS TOS after this prediction

    // Speculative state advance when F0 fetch packet is accepted by I-cache
    input  logic        spec_advance,

    // Restore speculative GHR & RAS on backend mispredict or trap/flush
    input  logic        restore_valid,
    input  logic [11:0] restore_ghr,
    input  logic [2:0]  restore_ras_tos,
    input  logic        restore_is_call,
    input  logic        restore_is_ret,
    input  logic [30:0] restore_call_ret_pc,

    // Branch resolution update (from EX/ROB)
    input  logic        upd_valid,
    input  logic [31:0] upd_pc,          // Exact PC of the branch instruction
    input  logic [31:0] upd_target,      // Actual branch target
    input  logic        upd_taken,
    input  logic        upd_is_cond,
    input  logic        upd_is_call,
    input  logic        upd_is_ret,
    input  logic        upd_is_comp,     // 1 for 16-bit RVC branch, 0 for 32-bit
    input  logic [11:0] upd_ghr
);
    localparam int BTB_ENTRIES    = 1 << BTB_INDEX_W;
    localparam int BTB_TAG_W      = 32 - 3 - BTB_INDEX_W;
    // Plain bit-vector layout: {tag, target[31:1], br_off[1:0], is_cond, is_call, is_ret, is_comp, is_straddle}
    localparam int BTB_ENTRY_W    = BTB_TAG_W + 31 + 2 + 5;
    localparam int BIM_ENTRIES    = 1 << PHT_INDEX_W;
    localparam int GSHARE_INDEX_W = PHT_INDEX_W + 1; // 2048-entry GShare
    localparam int GSHARE_ENTRIES = 1 << GSHARE_INDEX_W;
    localparam int RAS_PTR_W      = 3;

    logic [BTB_ENTRIES-1:0] btb_valid;
    (* ram_style = "distributed" *) logic [BTB_ENTRY_W-1:0] btb_mem [0:BTB_ENTRIES-1];
    (* ram_style = "distributed" *) logic [1:0]             bim_mem [0:BIM_ENTRIES-1];
    (* ram_style = "distributed" *) logic [1:0]             gsh_mem [0:GSHARE_ENTRIES-1];
    (* ram_style = "distributed" *) logic [1:0]             cho_mem [0:BIM_ENTRIES-1];

    logic [11:0]          ghr_spec;
    logic [30:0]          ras_mem [0:RAS_DEPTH-1];
    logic [RAS_PTR_W-1:0] ras_tos;

    initial begin
        for (int i = 0; i < BTB_ENTRIES; i++) begin
            btb_mem[i] = '0;
        end
        for (int i = 0; i < BIM_ENTRIES; i++) begin
            bim_mem[i] = 2'b01;
            cho_mem[i] = 2'b10;
        end
        for (int i = 0; i < GSHARE_ENTRIES; i++) begin
            gsh_mem[i] = 2'b01;
        end
    end

    function automatic logic [1:0] sat2(input logic [1:0] c, input logic inc);
        if (inc) begin
            return (c == 2'b11) ? 2'b11 : (c + 2'b01);
        end
        return (c == 2'b00) ? 2'b00 : (c - 2'b01);
    endfunction

    // F0 lookup indexed by 8-byte block address lookup_pc[31:3].
    logic [BTB_INDEX_W-1:0]    f0_btb_idx;
    logic [BTB_TAG_W-1:0]      f0_btb_tag;
    logic [BTB_ENTRY_W-1:0]    f0_btb_raw;
    logic [BTB_TAG_W-1:0]      f0_e_tag;
    logic [30:0]               f0_e_target;
    logic [1:0]                f0_e_br_off;
    logic                      f0_e_is_cond;
    logic                      f0_e_is_call;
    logic                      f0_e_is_ret;
    logic                      f0_e_is_comp;
    logic                      f0_e_is_straddle;
    logic                      f0_btb_hit;
    logic [31:0]               f0_br_pc;
    logic [PHT_INDEX_W-1:0]    f0_bim_idx;
    logic [GSHARE_INDEX_W-1:0] f0_gsh_idx;
    logic [1:0]                f0_bim_cnt;
    logic [1:0]                f0_gsh_cnt;
    logic [1:0]                f0_cho_cnt;
    logic                      f0_dir_taken;

    assign f0_btb_idx   = lookup_pc[3 +: BTB_INDEX_W];
    assign f0_btb_tag   = lookup_pc[31 -: BTB_TAG_W];
    assign f0_btb_raw   = btb_mem[f0_btb_idx];
    assign {f0_e_tag, f0_e_target, f0_e_br_off, f0_e_is_cond, f0_e_is_call,
            f0_e_is_ret, f0_e_is_comp, f0_e_is_straddle} = f0_btb_raw;

    assign f0_btb_hit   = lookup_valid && btb_valid[f0_btb_idx] &&
                          (f0_e_tag == f0_btb_tag) &&
                          (f0_e_br_off >= lookup_pc[2:1]);

    // Index direction tables directly from 8-byte block address so BTB, bimodal,
    // gshare, and choice LUTRAMs read in parallel instead of serially after BTB.
    // Keep f0_br_pc exact (including f0_e_br_off) for RAS call return addresses.
    assign f0_br_pc     = {lookup_pc[31:3], f0_e_br_off, 1'b0};
    assign f0_bim_idx   = lookup_pc[3 +: PHT_INDEX_W];
    assign f0_gsh_idx   = lookup_pc[3 +: GSHARE_INDEX_W] ^ ghr_spec[GSHARE_INDEX_W-1:0];
    assign f0_bim_cnt   = bim_mem[f0_bim_idx];
    assign f0_gsh_cnt   = gsh_mem[f0_gsh_idx];
    assign f0_cho_cnt   = cho_mem[f0_bim_idx];
    assign f0_dir_taken = f0_cho_cnt[1] ? f0_gsh_cnt[1] : f0_bim_cnt[1];

    logic [RAS_PTR_W-1:0] next_ras_tos_spec;
    always_comb begin
        pred_taken        = 1'b0;
        pred_target       = {lookup_pc[31:3] + 29'd1, 3'b000};
        pred_br_off       = f0_e_br_off;
        pred_straddle     = f0_e_is_straddle;
        pred_ghr          = ghr_spec;
        next_ras_tos_spec = ras_tos;

        if (f0_btb_hit) begin
            if (!f0_e_is_cond || f0_dir_taken) begin
                pred_taken  = 1'b1;
                pred_target = f0_e_is_ret ? {ras_mem[ras_tos], 1'b0} : {f0_e_target, 1'b0};
            end
            if (f0_e_is_call) begin
                next_ras_tos_spec = ras_tos + RAS_PTR_W'(1);
            end
            else if (f0_e_is_ret) begin
                next_ras_tos_spec = ras_tos - RAS_PTR_W'(1);
            end
        end
        pred_ras_tos = next_ras_tos_spec;
    end

    // Resolution indices and Tournament updates
    logic [BTB_INDEX_W-1:0]    upd_btb_idx;
    logic [BTB_TAG_W-1:0]      upd_btb_tag;
    logic [BTB_ENTRY_W-1:0]    upd_btb_word;
    logic [PHT_INDEX_W-1:0]    upd_bim_idx;
    logic [GSHARE_INDEX_W-1:0] upd_gsh_idx;
    logic [1:0]                upd_bim_old;
    logic [1:0]                upd_gsh_old;
    logic [1:0]                upd_cho_old;
    logic                      upd_bim_ok;
    logic                      upd_gsh_ok;

    assign upd_btb_idx  = upd_pc[3 +: BTB_INDEX_W];
    assign upd_btb_tag  = upd_pc[31 -: BTB_TAG_W];
    assign upd_btb_word = {upd_btb_tag, upd_target[31:1], upd_pc[2:1], upd_is_cond,
                           upd_is_call, upd_is_ret, upd_is_comp, (!upd_is_comp) && (upd_pc[2:1] == 2'd3)};
    assign upd_bim_idx  = upd_pc[3 +: PHT_INDEX_W];
    assign upd_gsh_idx  = upd_pc[3 +: GSHARE_INDEX_W] ^ upd_ghr[GSHARE_INDEX_W-1:0];
    assign upd_bim_old  = bim_mem[upd_bim_idx];
    assign upd_gsh_old  = gsh_mem[upd_gsh_idx];
    assign upd_cho_old  = cho_mem[upd_bim_idx];
    assign upd_bim_ok   = (upd_bim_old[1] == upd_taken);
    assign upd_gsh_ok   = (upd_gsh_old[1] == upd_taken);

    // Pure synchronous table writes (no async reset, plain vectors) so Vivado infers LUTRAM.
    always_ff @(posedge clk) begin
        if (upd_valid && !btb_invalidate) begin
            if (upd_is_cond) begin
                bim_mem[upd_bim_idx] <= sat2(upd_bim_old, upd_taken);
                gsh_mem[upd_gsh_idx] <= sat2(upd_gsh_old, upd_taken);
                if (upd_gsh_ok != upd_bim_ok) begin
                    cho_mem[upd_bim_idx] <= sat2(upd_cho_old, upd_gsh_ok);
                end
            end
            if (upd_taken) begin
                btb_mem[upd_btb_idx] <= upd_btb_word;
            end
        end
    end

    // Async-reset control state: BTB valid bits, speculative GHR, and RAS.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            btb_valid <= '0;
            ghr_spec  <= 12'd0;
            ras_tos   <= '0;
            for (int i = 0; i < RAS_DEPTH; i++) begin
                ras_mem[i] <= 31'd0;
            end
        end
        else begin
            if (btb_invalidate) begin
                btb_valid <= '0;
            end
            else if (upd_valid && upd_taken) begin
                btb_valid[upd_btb_idx] <= 1'b1;
            end

            // Update speculative GHR & RAS (restore overrides speculative advance).
            if (restore_valid) begin
                ghr_spec <= restore_ghr;
                if (restore_is_call) begin
                    logic [RAS_PTR_W-1:0] ntos;
                    ntos          = restore_ras_tos + RAS_PTR_W'(1);
                    ras_tos       <= ntos;
                    ras_mem[ntos] <= restore_call_ret_pc;
                end
                else if (restore_is_ret) begin
                    ras_tos <= restore_ras_tos - RAS_PTR_W'(1);
                end
                else begin
                    ras_tos <= restore_ras_tos;
                end
            end
            else if (spec_advance && f0_btb_hit) begin
                if (f0_e_is_cond) begin
                    ghr_spec <= {ghr_spec[10:0], pred_taken};
                end
                if (f0_e_is_call) begin
                    logic [RAS_PTR_W-1:0] ntos;
                    logic [31:0] ret_addr;
                    ntos          = ras_tos + RAS_PTR_W'(1);
                    ret_addr      = f0_br_pc + (f0_e_is_comp ? 32'd2 : 32'd4);
                    ras_tos       <= ntos;
                    ras_mem[ntos] <= ret_addr[31:1];
                end
                else if (f0_e_is_ret) begin
                    ras_tos <= ras_tos - RAS_PTR_W'(1);
                end
            end
        end
    end
endmodule
`endif
