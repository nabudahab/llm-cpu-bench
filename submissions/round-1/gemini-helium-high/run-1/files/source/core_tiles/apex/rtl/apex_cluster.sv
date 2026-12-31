`ifndef APEX_CLUSTER_SV
`define APEX_CLUSTER_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_port_if.vh"
`include "core_uarch_pkg.vh"
`include "apex_ram_if.vh"
`include "apex_core.sv"
`include "apex_core_dual.sv"

// Multi-hart Prism-Apex cluster:
//  - Hart 0 is a dual-issue apex_core_dual with 32 KiB 2-way I$/D$, BTB=10/GHR=13 predictor,
//    SB_DEPTH=4, and a dedicated FPU.
//  - Worker harts 1..NUM_HARTS-1 are compact single-issue apex_core instances with 8 KiB
//    direct-mapped I$/D$, SB_DEPTH=2, and share one IEEE-754 FPU via a round-robin arbiter
//    so every hart implements the exact same RV32IMAFDC+B+Zicond ISA.
//  - Arbitrates rare uncached ROM/MMIO requests across all harts onto Prism's single ramif.
module apex_cluster #(
    parameter int          NUM_HARTS = 8,
    parameter logic [31:0] RESET_PC  = 32'h00000000
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic [NUM_HARTS-1:0] soft_irq,
    input  logic [NUM_HARTS-1:0] timer_irq,
    input  logic [NUM_HARTS-1:0] external_irq,
    apex_ram_if.cluster          apex_if,
    memory_port_if.requester     ramif,
    input  logic [31:0]          watch_fetch_address,
    output logic [NUM_HARTS-1:0] watch_fetched,
    output logic [NUM_HARTS-1:0] halted_out,
    output logic [NUM_HARTS-1:0] flushed_out,
    output logic                 halt
);
    import memory_bus_pkg::*;
    import core_uarch_pkg::*;

    localparam int HART_W = (NUM_HARTS > 1) ? $clog2(NUM_HARTS) : 1;

    // Per-hart uncached ROM/MMIO request/response signals
    logic [NUM_HARTS-1:0]        i_uc_valid, i_uc_ready, i_uc_error;
    logic [NUM_HARTS-1:0][31:0]  i_uc_addr;
    logic [NUM_HARTS-1:0][63:0]  i_uc_rdata;

    logic [NUM_HARTS-1:0]        d_uc_valid, d_uc_write, d_uc_ready, d_uc_error;
    logic [NUM_HARTS-1:0][31:0]  d_uc_addr;
    logic [NUM_HARTS-1:0][63:0]  d_uc_wdata, d_uc_rdata;
    logic [NUM_HARTS-1:0][7:0]   d_uc_mask;

    // Shared FPU interface for worker harts 1..NUM_HARTS-1
    logic [NUM_HARTS-1:0]        w_fpu_req_valid;
    apex_fpu_op_t                w_fpu_req_op    [0:NUM_HARTS-1];
    logic [NUM_HARTS-1:0]        w_fpu_req_dp;
    logic [2:0]                  w_fpu_req_rm    [0:NUM_HARTS-1];
    logic [63:0]                 w_fpu_req_rs1_f [0:NUM_HARTS-1];
    logic [63:0]                 w_fpu_req_rs2_f [0:NUM_HARTS-1];
    logic [63:0]                 w_fpu_req_rs3_f [0:NUM_HARTS-1];
    logic [31:0]                 w_fpu_req_rs1_i [0:NUM_HARTS-1];
    logic [NUM_HARTS-1:0]        w_fpu_resp_done;
    logic [63:0]                 sh_fpu_fres;
    logic [31:0]                 sh_fpu_ires;
    logic [4:0]                  sh_fpu_flags;

    logic [NUM_HARTS-1:0]        halted, flushed;

    for (genvar h = 0; h < NUM_HARTS; h++) begin : g_harts
        if (h == 0) begin : g_hart0
            apex_core_dual #(
                .RESET_PC    (RESET_PC),
                .HART_ID     (32'(h)),
                .ICACHE_KB   (32),
                .DCACHE_KB   (32),
                .IWAYS       (2),
                .DWAYS       (2),
                .SB_DEPTH    (4),
                .BTB_BITS    (10),
                .GHR_BITS    (13),
                .RAS_DEPTH   (8),
                .EXTERNAL_FPU(1'b0)
            ) u_core (
                .clk               (clk),
                .n_rst             (n_rst),
                .soft_irq          (soft_irq[h]),
                .timer_irq         (timer_irq[h]),
                .external_irq      (external_irq[h]),
                .ram_rd_valid      (apex_if.rd_valid[h]),
                .ram_rd_addr       (apex_if.rd_addr[h]),
                .ram_rd_ready      (apex_if.rd_ready[h]),
                .ram_rd_resp_valid (apex_if.rd_resp_valid[h]),
                .ram_rd_resp_data  (apex_if.rd_resp_data[h]),
                .ram_cm_cmd        (apex_if.cm_cmd[h]),
                .ram_cm_addr       (apex_if.cm_addr[h]),
                .ram_cm_wdata      (apex_if.cm_wdata[h]),
                .ram_cm_mask       (apex_if.cm_mask[h]),
                .ram_cm_amo_op     (apex_if.cm_amo_op[h]),
                .ram_cm_ack        (apex_if.cm_ack[h]),
                .ram_cm_rdata      (apex_if.cm_rdata[h]),
                .snoop_inv_valid   (apex_if.inv_valid),
                .snoop_inv_addr    (apex_if.inv_addr),
                .snoop_inv_src_hart(apex_if.inv_src_hart),
                .snoop_inv_from_ext(apex_if.inv_from_ext),
                .snoop_inv_wdata   (apex_if.inv_wdata),
                .snoop_inv_mask    (apex_if.inv_mask),
                .i_uc_valid        (i_uc_valid[h]),
                .i_uc_addr         (i_uc_addr[h]),
                .i_uc_ready        (i_uc_ready[h]),
                .i_uc_rdata        (i_uc_rdata[h]),
                .i_uc_error        (i_uc_error[h]),
                .d_uc_valid        (d_uc_valid[h]),
                .d_uc_write        (d_uc_write[h]),
                .d_uc_addr         (d_uc_addr[h]),
                .d_uc_wdata        (d_uc_wdata[h]),
                .d_uc_mask         (d_uc_mask[h]),
                .d_uc_ready        (d_uc_ready[h]),
                .d_uc_rdata        (d_uc_rdata[h]),
                .d_uc_error        (d_uc_error[h]),
                .fpu_req_valid     (w_fpu_req_valid[h]),
                .fpu_req_op        (w_fpu_req_op[h]),
                .fpu_req_is_dp     (w_fpu_req_dp[h]),
                .fpu_req_rm        (w_fpu_req_rm[h]),
                .fpu_req_rs1_f     (w_fpu_req_rs1_f[h]),
                .fpu_req_rs2_f     (w_fpu_req_rs2_f[h]),
                .fpu_req_rs3_f     (w_fpu_req_rs3_f[h]),
                .fpu_req_rs1_i     (w_fpu_req_rs1_i[h]),
                .fpu_resp_done     (w_fpu_resp_done[h]),
                .fpu_resp_f_result (sh_fpu_fres),
                .fpu_resp_i_result (sh_fpu_ires),
                .fpu_resp_fflags   (sh_fpu_flags),
                .halted            (halted[h]),
                .flushed           (flushed[h])
            );
        end
        else begin : g_worker
            apex_core #(
                .RESET_PC    (RESET_PC),
                .HART_ID     (32'(h)),
                .ICACHE_KB   (8),
                .DCACHE_KB   (8),
                .IWAYS       (1),
                .DWAYS       (1),
                .SB_DEPTH    (2),
                .BTB_BITS    (7),
                .GHR_BITS    (9),
                .RAS_DEPTH   (8),
                .EXTERNAL_FPU(1'b1)
            ) u_core (
                .clk               (clk),
                .n_rst             (n_rst),
                .soft_irq          (soft_irq[h]),
                .timer_irq         (timer_irq[h]),
                .external_irq      (external_irq[h]),
                .ram_rd_valid      (apex_if.rd_valid[h]),
                .ram_rd_addr       (apex_if.rd_addr[h]),
                .ram_rd_ready      (apex_if.rd_ready[h]),
                .ram_rd_resp_valid (apex_if.rd_resp_valid[h]),
                .ram_rd_resp_data  (apex_if.rd_resp_data[h]),
                .ram_cm_cmd        (apex_if.cm_cmd[h]),
                .ram_cm_addr       (apex_if.cm_addr[h]),
                .ram_cm_wdata      (apex_if.cm_wdata[h]),
                .ram_cm_mask       (apex_if.cm_mask[h]),
                .ram_cm_amo_op     (apex_if.cm_amo_op[h]),
                .ram_cm_ack        (apex_if.cm_ack[h]),
                .ram_cm_rdata      (apex_if.cm_rdata[h]),
                .snoop_inv_valid   (apex_if.inv_valid),
                .snoop_inv_addr    (apex_if.inv_addr),
                .snoop_inv_src_hart(apex_if.inv_src_hart),
                .snoop_inv_from_ext(apex_if.inv_from_ext),
                .snoop_inv_wdata   (apex_if.inv_wdata),
                .snoop_inv_mask    (apex_if.inv_mask),
                .i_uc_valid        (i_uc_valid[h]),
                .i_uc_addr         (i_uc_addr[h]),
                .i_uc_ready        (i_uc_ready[h]),
                .i_uc_rdata        (i_uc_rdata[h]),
                .i_uc_error        (i_uc_error[h]),
                .d_uc_valid        (d_uc_valid[h]),
                .d_uc_write        (d_uc_write[h]),
                .d_uc_addr         (d_uc_addr[h]),
                .d_uc_wdata        (d_uc_wdata[h]),
                .d_uc_mask         (d_uc_mask[h]),
                .d_uc_ready        (d_uc_ready[h]),
                .d_uc_rdata        (d_uc_rdata[h]),
                .d_uc_error        (d_uc_error[h]),
                .fpu_req_valid     (w_fpu_req_valid[h]),
                .fpu_req_op        (w_fpu_req_op[h]),
                .fpu_req_is_dp     (w_fpu_req_dp[h]),
                .fpu_req_rm        (w_fpu_req_rm[h]),
                .fpu_req_rs1_f     (w_fpu_req_rs1_f[h]),
                .fpu_req_rs2_f     (w_fpu_req_rs2_f[h]),
                .fpu_req_rs3_f     (w_fpu_req_rs3_f[h]),
                .fpu_req_rs1_i     (w_fpu_req_rs1_i[h]),
                .fpu_resp_done     (w_fpu_resp_done[h]),
                .fpu_resp_f_result (sh_fpu_fres),
                .fpu_resp_i_result (sh_fpu_ires),
                .fpu_resp_fflags   (sh_fpu_flags),
                .halted            (halted[h]),
                .flushed           (flushed[h])
            );
        end
    end

    // Shared worker FPU + round-robin arbiter (for harts 1..NUM_HARTS-1)
    if ((F_EXTENSION || D_EXTENSION) && (NUM_HARTS > 1)) begin : g_shared_fpu
        logic              fpu_arb_busy;
        logic [HART_W-1:0] fpu_arb_owner;
        logic [HART_W-1:0] fpu_arb_rr;
        logic              fpu_arb_start;
        logic [HART_W-1:0] fpu_arb_pick;
        logic              sh_fpu_busy;
        logic              sh_fpu_done;

        always_comb begin
            int h;
            h             = 0;
            fpu_arb_start = 1'b0;
            fpu_arb_pick  = '0;
            if (!fpu_arb_busy) begin
                for (int k = 0; k < NUM_HARTS; k++) begin
                    h = (int'(fpu_arb_rr) + k) % NUM_HARTS;
                    if (!fpu_arb_start && (h != 0) && w_fpu_req_valid[h]) begin
                        fpu_arb_start = 1'b1;
                        fpu_arb_pick  = HART_W'(h);
                    end
                end
            end
        end

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                fpu_arb_busy  <= 1'b0;
                fpu_arb_owner <= '0;
                fpu_arb_rr    <= HART_W'(1);
            end
            else if (fpu_arb_busy) begin
                if (sh_fpu_done) begin
                    fpu_arb_busy <= 1'b0;
                    fpu_arb_rr   <= HART_W'((int'(fpu_arb_owner) + 1) % NUM_HARTS);
                end
            end
            else if (fpu_arb_start) begin
                fpu_arb_busy  <= 1'b1;
                fpu_arb_owner <= fpu_arb_pick;
            end
        end

        apex_fpu #(.HAS_D(D_EXTENSION)) u_worker_fpu (
            .clk      (clk),
            .n_rst    (n_rst),
            .start    (fpu_arb_start),
            .op       (w_fpu_req_op[fpu_arb_pick]),
            .is_dp    (w_fpu_req_dp[fpu_arb_pick]),
            .rm       (w_fpu_req_rm[fpu_arb_pick]),
            .rs1_f    (w_fpu_req_rs1_f[fpu_arb_pick]),
            .rs2_f    (w_fpu_req_rs2_f[fpu_arb_pick]),
            .rs3_f    (w_fpu_req_rs3_f[fpu_arb_pick]),
            .rs1_i    (w_fpu_req_rs1_i[fpu_arb_pick]),
            .busy     (sh_fpu_busy),
            .done     (sh_fpu_done),
            .f_result (sh_fpu_fres),
            .i_result (sh_fpu_ires),
            .fflags   (sh_fpu_flags)
        );

        always_comb begin
            w_fpu_resp_done = '0;
            if (fpu_arb_busy && sh_fpu_done) begin
                w_fpu_resp_done[fpu_arb_owner] = 1'b1;
            end
        end
    end
    else begin : g_no_shared_fpu
        assign w_fpu_resp_done = '0;
        assign sh_fpu_fres     = 64'd0;
        assign sh_fpu_ires     = 32'd0;
        assign sh_fpu_flags    = 5'd0;
    end

    // Shared uncached ROM/MMIO arbiter onto Prism's single blocking memory_port_if (ramif)
    logic              uc_busy;
    logic [HART_W-1:0] uc_owner;
    logic              uc_is_data;
    logic              uc_write_r;
    logic [31:0]       uc_addr_r;
    logic [63:0]       uc_wdata_r;
    logic [7:0]        uc_mask_r;
    logic [HART_W-1:0] uc_rr;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            uc_busy    <= 1'b0;
            uc_owner   <= '0;
            uc_is_data <= 1'b0;
            uc_write_r <= 1'b0;
            uc_addr_r  <= 32'd0;
            uc_wdata_r <= 64'd0;
            uc_mask_r  <= 8'd0;
            uc_rr      <= '0;
        end
        else if (uc_busy) begin
            if (ramif.complete) begin
                uc_busy <= 1'b0;
                uc_rr   <= HART_W'((int'(uc_owner) + 1) % NUM_HARTS);
            end
        end
        else begin
            logic picked;
            picked = 1'b0;
            for (int k = 0; k < NUM_HARTS; k++) begin
                int h;
                h = (int'(uc_rr) + k) % NUM_HARTS;
                if (!picked && d_uc_valid[h]) begin
                    picked     = 1'b1;
                    uc_busy    <= 1'b1;
                    uc_owner   <= HART_W'(h);
                    uc_is_data <= 1'b1;
                    uc_write_r <= d_uc_write[h];
                    uc_addr_r  <= d_uc_addr[h];
                    uc_wdata_r <= d_uc_wdata[h];
                    uc_mask_r  <= d_uc_mask[h];
                end
                else if (!picked && i_uc_valid[h]) begin
                    picked     = 1'b1;
                    uc_busy    <= 1'b1;
                    uc_owner   <= HART_W'(h);
                    uc_is_data <= 1'b0;
                    uc_write_r <= 1'b0;
                    uc_addr_r  <= i_uc_addr[h];
                    uc_wdata_r <= 64'd0;
                    uc_mask_r  <= 8'hFF;
                end
            end
        end
    end

    assign ramif.valid       = uc_busy;
    assign ramif.operation   = uc_is_data ? (uc_write_r ? MEMORY_WRITE : MEMORY_READ) : MEMORY_FETCH;
    assign ramif.address     = uc_addr_r;
    assign ramif.write_data  = uc_wdata_r;
    assign ramif.byte_enable = uc_mask_r;

    always_comb begin
        i_uc_ready = '0;
        i_uc_error = '0;
        d_uc_ready = '0;
        d_uc_error = '0;
        for (int h = 0; h < NUM_HARTS; h++) begin
            i_uc_rdata[h] = ramif.read_data;
            d_uc_rdata[h] = ramif.read_data;
        end
        if (uc_busy && ramif.complete) begin
            if (uc_is_data) begin
                d_uc_ready[uc_owner] = 1'b1;
                d_uc_error[uc_owner] = ramif.error;
            end
            else begin
                i_uc_ready[uc_owner] = 1'b1;
                i_uc_error[uc_owner] = ramif.error;
            end
        end
    end

    always_comb begin
        watch_fetched = '0;
        if (uc_busy && !uc_is_data && ramif.complete &&
            uc_addr_r[31:3] == watch_fetch_address[31:3]) begin
            watch_fetched[uc_owner] = 1'b1;
        end
    end

    assign halted_out  = halted;
    assign flushed_out = flushed;
    assign halt = &(halted & flushed);
endmodule
`endif
