`ifndef NOVA_PRF_LVT_SV
`define NOVA_PRF_LVT_SV

// Multi-write, multi-read Physical Register File built from distributed LUTRAM
// banks plus a Live Value Table (LVT). Each write port owns a dedicated bank so
// concurrent writes to distinct physical tags never conflict; each read port
// selects the bank recorded in lvt[raddr[r]]. When ZERO_REG0 is set, register 0
// always reads as zero.
module nova_prf_lvt #(
    parameter int DEPTH     = 64,
    parameter int WIDTH     = 32,
    parameter int WPORTS    = 3,
    parameter int RPORTS    = 4,
    parameter bit ZERO_REG0 = 1'b0,
    localparam int ADDR_W   = $clog2(DEPTH)
) (
    input  logic                              clk,
    input  logic                              n_rst,
    input  logic [WPORTS-1:0]                 wen,
    input  logic [WPORTS-1:0][ADDR_W-1:0]     waddr,
    input  logic [WPORTS-1:0][WIDTH-1:0]      wdata,
    input  logic [RPORTS-1:0][ADDR_W-1:0]     raddr,
    output logic [RPORTS-1:0][WIDTH-1:0]      rdata
);
    localparam int BANK_W = (WPORTS > 1) ? $clog2(WPORTS) : 1;

    // LVT records which write bank holds the newest value for each physical tag.
    logic [DEPTH-1:0][BANK_W-1:0] lvt;

    // One LUTRAM bank per write port; each bank provides all RPORTS read ports.
    logic [WPORTS-1:0][RPORTS-1:0][WIDTH-1:0] bank_rdata;

    for (genvar wp = 0; wp < WPORTS; wp++) begin : wr_bank
        (* ram_style = "distributed" *) logic [WIDTH-1:0] mem [0:DEPTH-1];

        initial begin
            for (int i = 0; i < DEPTH; i++) begin
                mem[i] = '0;
            end
        end

        always_ff @(posedge clk) begin
            if (wen[wp] && (!ZERO_REG0 || waddr[wp] != '0)) begin
                mem[waddr[wp]] <= wdata[wp];
            end
        end

        for (genvar rp = 0; rp < RPORTS; rp++) begin : rd_tap
            assign bank_rdata[wp][rp] = mem[raddr[rp]];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            lvt <= '0;
        end
        else begin
            for (int wp = 0; wp < WPORTS; wp++) begin
                if (wen[wp] && (!ZERO_REG0 || waddr[wp] != '0)) begin
                    lvt[waddr[wp]] <= BANK_W'(wp);
                end
            end
        end
    end

    for (genvar rp = 0; rp < RPORTS; rp++) begin : rd_mux
        always_comb begin
            if (ZERO_REG0 && raddr[rp] == '0) begin
                rdata[rp] = '0;
            end
            else begin
                rdata[rp] = bank_rdata[lvt[raddr[rp]]][rp];
            end
        end
    end
endmodule
`endif
