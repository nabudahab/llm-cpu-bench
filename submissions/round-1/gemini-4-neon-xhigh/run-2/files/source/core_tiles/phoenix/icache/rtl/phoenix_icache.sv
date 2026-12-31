`ifndef PHOENIX_ICACHE_SV
`define PHOENIX_ICACHE_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"

// 2-way set-associative BRAM Instruction Cache with 64-bit fetch reads,
// 32-byte lines, 64-bit single-bank BRAM per way (4 RAMB36 for 32 KiB,
// 2 RAMB36 for 16 KiB), 4-beat 64-bit refills, and 1-cycle generation-tagged
// reset and FENCE.I invalidation.
module phoenix_icache #(
    parameter int IDX_W      = 9,  // 512 sets -> 32 KiB (8 -> 16 KiB, 10 -> 64 KiB)
    parameter int WAYS       = 2,
    parameter int LINE_BYTES = 32
) (
    input  logic        clk,
    input  logic        n_rst,
    // Core fetch interface (1-cycle synchronous read)
    input  logic        req_valid,
    input  logic [31:0] req_pc,     // 64-bit aligned fetch address (bits [2:0] ignored)
    input  logic        kill_req,   // squashes s2_req_valid without gating BRAM ENBWREN
    input  logic        invalidate, // 1-cycle flash-invalidate for FENCE.I
    output logic        busy,       // high while refilling or scrubbing
    output logic        resp_valid,
    output logic        resp_hit,
    output logic [63:0] resp_data,
    output logic        resp_error,
    // Fabric instruction channel
    cache_fabric_if.icache fabric,
    // Legacy unused wide sideband ports kept for tile interface compatibility
    input  logic        wide_inst_valid,
    input  memory_bus_pkg::beat_t [3:0] wide_inst_line
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;

    localparam int NUM_SETS  = 1 << IDX_W;
    localparam int DATA_AW   = IDX_W + 2;
    localparam int NUM_BEATS = 1 << DATA_AW;
    localparam int OFF_W     = $clog2(LINE_BYTES); // 5
    localparam int TAG_W     = 32 - IDX_W - OFF_W; // 18 for 32 KiB, 19 for 16 KiB
    localparam int GEN_W     = 8;
    localparam int META_W    = GEN_W + TAG_W;      // 26..27 bits -> 1 RAMB18 per way

    (* ram_style = "block" *)       logic [META_W-1:0] meta_w0 [0:NUM_SETS-1];
    (* ram_style = "block" *)       logic [META_W-1:0] meta_w1 [0:NUM_SETS-1];
    (* ram_style = "distributed" *) logic              lru_ram [0:NUM_SETS-1];

    // Single 64-bit BRAM bank per way addressed by {set_idx, beat[1:0]}.
    (* ram_style = "block" *) logic [63:0] data_w0 [0:NUM_BEATS-1];
    (* ram_style = "block" *) logic [63:0] data_w1 [0:NUM_BEATS-1];

`ifndef SYNTHESIS
    initial begin
        for (int i = 0; i < NUM_SETS; i++) begin
            meta_w0[i] = '0;
            meta_w1[i] = '0;
            lru_ram[i] = 1'b0;
        end
    end
`endif

    // Generation counter persists across resets (bumped on reset or FENCE.I; scrubs on 255 wrap).
    logic [GEN_W-1:0] ic_gen        = '0;
    logic             ic_gen_bumped = 1'b0;
    logic             scrub_active  = 1'b0;
    logic [IDX_W-1:0] scrub_idx     = '0;
    logic             rst_seen;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            rst_seen <= 1'b1;
        end
        else begin
            rst_seen <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (rst_seen) begin
            if (!ic_gen_bumped) begin
                ic_gen_bumped <= 1'b1;
                if (ic_gen == {GEN_W{1'b1}}) begin
                    ic_gen       <= GEN_W'(1);
                    scrub_active <= 1'b1;
                    scrub_idx    <= '0;
                end
                else begin
                    ic_gen <= ic_gen + GEN_W'(1);
                end
            end
        end
        else begin
            ic_gen_bumped <= 1'b0;
            if (scrub_active) begin
                if (scrub_idx == IDX_W'(NUM_SETS - 1)) begin
                    scrub_active <= 1'b0;
                end
                else begin
                    scrub_idx <= scrub_idx + IDX_W'(1);
                end
            end
            else if (invalidate) begin
                if (ic_gen == {GEN_W{1'b1}}) begin
                    ic_gen       <= GEN_W'(1);
                    scrub_active <= 1'b1;
                    scrub_idx    <= '0;
                end
                else begin
                    ic_gen <= ic_gen + GEN_W'(1);
                end
            end
        end
    end

    typedef enum logic [1:0] {
        IC_IDLE   = 2'd0,
        IC_REFILL = 2'd1,
        IC_FINISH = 2'd2
    } ic_state_t;

    ic_state_t         state;
    logic [31:0]       s2_pc;
    logic              s2_req_valid;
    logic [META_W-1:0] s2_meta0;
    logic [META_W-1:0] s2_meta1;
    logic              s2_lru;
    logic [63:0]       s2_d0;
    logic [63:0]       s2_d1;

    logic [31:0]       miss_addr;
    logic              miss_way;
    logic [1:0]        refill_beat;
    logic [63:0]       refill_target_beat;
    logic              refill_err;
    logic              invalidate_seen;

    logic [IDX_W-1:0]  req_idx;
    logic [1:0]        req_beat;
    assign req_idx  = req_pc[OFF_W+IDX_W-1 : OFF_W];
    assign req_beat = req_pc[4:3];

    function automatic logic is_cacheable(input logic [31:0] addr);
        logic in_ram;
        logic in_rom;
        in_ram = (addr - memory_map_pkg::RAM_BASE) < soc_config_pkg::RAM_BYTES;
        in_rom = (addr - memory_map_pkg::BOOT_ROM_BASE) < 32'(soc_config_pkg::BOOT_ROM_BYTES);
        return in_ram || in_rom;
    endfunction

    logic [TAG_W-1:0] s2_tag;
    logic [IDX_W-1:0] s2_idx;
    logic             s2_v0;
    logic             s2_v1;
    logic             hit0;
    logic             hit1;
    logic             s2_hit;
    logic             s2_miss;

    assign s2_tag  = s2_pc[31 : OFF_W+IDX_W];
    assign s2_idx  = s2_pc[OFF_W+IDX_W-1 : OFF_W];
    assign s2_v0   = !rst_seen && !scrub_active && (s2_meta0[META_W-1:TAG_W] == ic_gen);
    assign s2_v1   = !rst_seen && !scrub_active && (s2_meta1[META_W-1:TAG_W] == ic_gen);
    assign hit0    = s2_v0 && (s2_meta0[TAG_W-1:0] == s2_tag);
    assign hit1    = s2_v1 && (s2_meta1[TAG_W-1:0] == s2_tag);
    assign s2_hit  = s2_req_valid && (state == IC_IDLE) && !scrub_active && (hit0 || hit1);
    assign s2_miss = s2_req_valid && (state == IC_IDLE) && !scrub_active && !(hit0 || hit1);

    logic [IDX_W-1:0]  miss_idx;
    logic [TAG_W-1:0]  miss_tag;
    logic              refill_beat_we;
    logic              install_meta_we;

    assign miss_idx        = miss_addr[OFF_W+IDX_W-1 : OFF_W];
    assign miss_tag        = miss_addr[31 : OFF_W+IDX_W];
    assign refill_beat_we  = (state == IC_REFILL) && !fabric.instruction_wait && !fabric.instruction_error &&
                             !invalidate && !invalidate_seen && !scrub_active && is_cacheable(miss_addr);
    assign install_meta_we = refill_beat_we && (refill_beat == 2'd3);

    wire logic br_rd_en = req_valid && (state == IC_IDLE) && !rst_seen && !scrub_active;
    wire logic do_read  = br_rd_en && !s2_miss;

    logic              meta_we0;
    logic              meta_we1;
    logic [IDX_W-1:0]  meta_waddr;
    logic [META_W-1:0] meta_wdata;

    assign meta_we0   = scrub_active || (install_meta_we && !miss_way);
    assign meta_we1   = scrub_active || (install_meta_we && miss_way);
    assign meta_waddr = scrub_active ? scrub_idx : miss_idx;
    assign meta_wdata = scrub_active ? '0 : {ic_gen, miss_tag};

    always_ff @(posedge clk) begin
        if (br_rd_en) begin
            s2_meta0 <= meta_w0[req_idx];
            s2_meta1 <= meta_w1[req_idx];
            s2_lru   <= lru_ram[req_idx];
            s2_d0    <= data_w0[{req_idx, req_beat}];
            s2_d1    <= data_w1[{req_idx, req_beat}];
        end

        if (meta_we0) begin
            meta_w0[meta_waddr] <= meta_wdata;
        end
        if (meta_we1) begin
            meta_w1[meta_waddr] <= meta_wdata;
        end

        if (refill_beat_we) begin
            if (!miss_way) begin
                data_w0[{miss_idx, refill_beat}] <= fabric.instruction_data;
            end
            else begin
                data_w1[{miss_idx, refill_beat}] <= fabric.instruction_data;
            end
        end

        if (install_meta_we) begin
            lru_ram[miss_idx] <= ~miss_way;
        end
        else if (!scrub_active && s2_hit) begin
            lru_ram[s2_idx] <= hit0 ? 1'b1 : 1'b0;
        end
    end

    assign busy = (state != IC_IDLE) || rst_seen || scrub_active;

    always_comb begin
        resp_valid = s2_hit || (state == IC_FINISH);
        resp_hit   = resp_valid;
        resp_data  = (state == IC_FINISH) ? refill_target_beat : (hit0 ? s2_d0 : s2_d1);
        resp_error = (state == IC_FINISH) ? refill_err : 1'b0;
    end

    assign fabric.instruction_read    = (state == IC_REFILL);
    assign fabric.instruction_address = is_cacheable(miss_addr)
                                      ? {miss_addr[31:5], refill_beat, 3'b000}
                                      : {miss_addr[31:3], 3'b000};

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state              <= IC_IDLE;
            s2_pc              <= '0;
            s2_req_valid       <= 1'b0;
            miss_addr          <= '0;
            miss_way           <= 1'b0;
            refill_beat        <= 2'd0;
            refill_target_beat <= 64'd0;
            refill_err         <= 1'b0;
            invalidate_seen    <= 1'b0;
        end
        else begin
            if (invalidate && state == IC_REFILL) begin
                invalidate_seen <= 1'b1;
            end

            case (state)
                IC_IDLE: begin
                    if (s2_miss) begin
                        state           <= IC_REFILL;
                        miss_addr       <= {s2_pc[31:3], 3'b000};
                        miss_way        <= !s2_v0 ? 1'b0 : (!s2_v1 ? 1'b1 : s2_lru);
                        refill_beat     <= 2'd0;
                        refill_err      <= 1'b0;
                        invalidate_seen <= invalidate;
                        s2_req_valid    <= 1'b0;
                    end
                    else begin
                        s2_req_valid <= do_read && !kill_req;
                        s2_pc        <= {req_pc[31:3], 3'b000};
                    end
                end

                IC_REFILL: begin
                    if (!fabric.instruction_wait) begin
                        if (fabric.instruction_error) begin
                            refill_err <= 1'b1;
                            state      <= IC_FINISH;
                        end
                        else if (!is_cacheable(miss_addr)) begin
                            refill_target_beat <= fabric.instruction_data;
                            refill_err         <= 1'b0;
                            state              <= IC_FINISH;
                        end
                        else begin
                            if (refill_beat == miss_addr[4:3]) begin
                                refill_target_beat <= fabric.instruction_data;
                            end
                            if (refill_beat == 2'd3) begin
                                refill_err <= 1'b0;
                                state      <= IC_FINISH;
                            end
                            else begin
                                refill_beat <= refill_beat + 2'd1;
                            end
                        end
                    end
                end

                IC_FINISH: begin
                    state        <= IC_IDLE;
                    s2_req_valid <= 1'b0;
                end

                default: begin
                    state <= IC_IDLE;
                end
            endcase
        end
    end
endmodule
`endif
