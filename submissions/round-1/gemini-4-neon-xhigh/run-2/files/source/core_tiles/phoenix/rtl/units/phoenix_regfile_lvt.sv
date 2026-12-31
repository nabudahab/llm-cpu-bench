`ifndef PHOENIX_REGFILE_LVT_SV
`define PHOENIX_REGFILE_LVT_SV

// Parameterized multi-read, multi-write register file built from distributed
// LUTRAM banks plus a tiny flip-flop Live Value Table (LVT).
// Each write bank shares one distributed-RAM array across up to 3 read ports
// so Vivado maps 3R1W cleanly into RAM32M / RAM64M primitives (and omits LVT
// completely when N_WRITE == 1). Reads are asynchronous with same-cycle bypass.
module phoenix_regfile_lvt #(
    parameter int N_REGS  = 32,
    parameter int DATA_W  = 32,
    parameter int N_READ  = 4,
    parameter int N_WRITE = 2,
    parameter bit X0_ZERO = 1'b1,
    localparam int ADDR_W = $clog2(N_REGS),
    localparam int BANK_W = (N_WRITE > 1) ? $clog2(N_WRITE) : 1
) (
    input  logic                              clk,
    input  logic                              n_rst,
    input  logic [N_READ-1:0][ADDR_W-1:0]     raddr,
    output logic [N_READ-1:0][DATA_W-1:0]     rdata,
    input  logic [N_WRITE-1:0]                wen,
    input  logic [N_WRITE-1:0][ADDR_W-1:0]    waddr,
    input  logic [N_WRITE-1:0][DATA_W-1:0]    wdata
);
    // Group read ports in chunks of 3 per RAM32M/RAM64M primitive copy.
    localparam int RGROUPS = (N_READ + 2) / 3;

    logic [DATA_W-1:0] bank_rdata [0:N_WRITE-1][0:N_READ-1];

    for (genvar w = 0; w < N_WRITE; w++) begin : gen_wbank
        for (genvar g = 0; g < RGROUPS; g++) begin : gen_rgrp
            (* ram_style = "distributed" *) logic [DATA_W-1:0] mem [0:N_REGS-1];

`ifndef SYNTHESIS
            initial begin
                for (int i = 0; i < N_REGS; i++) begin
                    mem[i] = '0;
                end
            end
`endif

            always_ff @(posedge clk) begin
                if (wen[w] && (!X0_ZERO || waddr[w] != '0)) begin
                    mem[waddr[w]] <= wdata[w];
                end
            end

            for (genvar k = 0; k < 3; k++) begin : gen_rp
                if ((3 * g + k) < N_READ) begin : gen_bind
                    assign bank_rdata[w][3 * g + k] = mem[raddr[3 * g + k]];
                end
            end
        end
    end

    if (N_WRITE > 1) begin : gen_lvt
        logic [BANK_W-1:0] lvt [0:N_REGS-1];

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                for (int r = 0; r < N_REGS; r++) begin
                    lvt[r] <= '0;
                end
            end
            else begin
                for (int w = 0; w < N_WRITE; w++) begin
                    if (wen[w] && (!X0_ZERO || waddr[w] != '0)) begin
                        lvt[waddr[w]] <= BANK_W'(w);
                    end
                end
            end
        end

        always_comb begin
            for (int p = 0; p < N_READ; p++) begin
                logic [DATA_W-1:0] val;
                if (X0_ZERO && raddr[p] == '0) begin
                    val = '0;
                end
                else begin
                    val = bank_rdata[lvt[raddr[p]]][p];
                    for (int w = 0; w < N_WRITE; w++) begin
                        if (wen[w] && waddr[w] == raddr[p]) begin
                            val = wdata[w];
                        end
                    end
                end
                rdata[p] = val;
            end
        end
    end
    else begin : gen_1w
        always_comb begin
            for (int p = 0; p < N_READ; p++) begin
                logic [DATA_W-1:0] val;
                if (X0_ZERO && raddr[p] == '0) begin
                    val = '0;
                end
                else begin
                    val = bank_rdata[0][p];
                    if (wen[0] && waddr[0] == raddr[p]) begin
                        val = wdata[0];
                    end
                end
                rdata[p] = val;
            end
        end
    end
endmodule
`endif
