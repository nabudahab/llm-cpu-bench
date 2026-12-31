// Multi-port Physical Register File for nova_big (64x32b Integer 9R5W + 64x64b FP 6R4W)
// built from Xilinx 7-series Distributed RAM (RAM64M LUTRAM) + Live Value Tables (LVT).
// P0 in the integer PRF is hardwired to 0.
// Same-cycle write-to-read bypass handles all write ports cleanly (physical register tags
// written on the same cycle are guaranteed distinct by register renaming!).
module nova_big_prf (
    input  logic        clk,
    input  logic        n_rst,

    // Integer PRF: 10 Read Ports, 5 Write Ports (64 x 32b)
    input  logic [5:0]  int_raddr [0:9],
    output logic [31:0] int_rdata [0:9],

    input  logic [4:0]  int_we,
    input  logic [5:0]  int_waddr [0:4],
    input  logic [31:0] int_wdata [0:4],

    // FP PRF: 6 Read Ports, 4 Write Ports (64 x 64b)
    input  logic [5:0]  fp_raddr [0:5],
    output logic [63:0] fp_rdata [0:5],

    input  logic [3:0]  fp_we,
    input  logic [5:0]  fp_waddr [0:3],
    input  logic [63:0] fp_wdata [0:3]
);
    // =========================================================================
    // Integer PRF: 5 LUTRAM banks (64x32b each) + 64x3b LVT
    // =========================================================================
    (* ram_style = "distributed" *) logic [31:0] ib0 [0:63];
    (* ram_style = "distributed" *) logic [31:0] ib1 [0:63];
    (* ram_style = "distributed" *) logic [31:0] ib2 [0:63];
    (* ram_style = "distributed" *) logic [31:0] ib3 [0:63];
    (* ram_style = "distributed" *) logic [31:0] ib4 [0:63];
    logic [2:0] ilvt [0:63];

    always_ff @(posedge clk) begin
        if (int_we[0] && (int_waddr[0] != 6'd0)) ib0[int_waddr[0]] <= int_wdata[0];
    end
    always_ff @(posedge clk) begin
        if (int_we[1] && (int_waddr[1] != 6'd0)) ib1[int_waddr[1]] <= int_wdata[1];
    end
    always_ff @(posedge clk) begin
        if (int_we[2] && (int_waddr[2] != 6'd0)) ib2[int_waddr[2]] <= int_wdata[2];
    end
    always_ff @(posedge clk) begin
        if (int_we[3] && (int_waddr[3] != 6'd0)) ib3[int_waddr[3]] <= int_wdata[3];
    end
    always_ff @(posedge clk) begin
        if (int_we[4] && (int_waddr[4] != 6'd0)) ib4[int_waddr[4]] <= int_wdata[4];
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int i = 0; i < 64; i++) begin
                ilvt[i] <= 3'd0;
            end
        end
        else begin
            if (int_we[0] && (int_waddr[0] != 6'd0)) ilvt[int_waddr[0]] <= 3'd0;
            if (int_we[1] && (int_waddr[1] != 6'd0)) ilvt[int_waddr[1]] <= 3'd1;
            if (int_we[2] && (int_waddr[2] != 6'd0)) ilvt[int_waddr[2]] <= 3'd2;
            if (int_we[3] && (int_waddr[3] != 6'd0)) ilvt[int_waddr[3]] <= 3'd3;
            if (int_we[4] && (int_waddr[4] != 6'd0)) ilvt[int_waddr[4]] <= 3'd4;
        end
    end

    for (genvar r = 0; r < 10; r++) begin : gen_int_rd
        logic [5:0] ra;
        assign ra = int_raddr[r];
        always_comb begin
            if (ra == 6'd0) begin
                int_rdata[r] = 32'd0;
            end
            else if (int_we[0] && (int_waddr[0] == ra)) begin
                int_rdata[r] = int_wdata[0];
            end
            else if (int_we[1] && (int_waddr[1] == ra)) begin
                int_rdata[r] = int_wdata[1];
            end
            else if (int_we[2] && (int_waddr[2] == ra)) begin
                int_rdata[r] = int_wdata[2];
            end
            else if (int_we[3] && (int_waddr[3] == ra)) begin
                int_rdata[r] = int_wdata[3];
            end
            else if (int_we[4] && (int_waddr[4] == ra)) begin
                int_rdata[r] = int_wdata[4];
            end
            else begin
                case (ilvt[ra])
                    3'd1:    int_rdata[r] = ib1[ra];
                    3'd2:    int_rdata[r] = ib2[ra];
                    3'd3:    int_rdata[r] = ib3[ra];
                    3'd4:    int_rdata[r] = ib4[ra];
                    default: int_rdata[r] = ib0[ra];
                endcase
            end
        end
    end

    // =========================================================================
    // Floating-Point PRF: 4 LUTRAM banks (64x64b each) + 64x2b LVT
    // =========================================================================
    (* ram_style = "distributed" *) logic [63:0] fb0 [0:63];
    (* ram_style = "distributed" *) logic [63:0] fb1 [0:63];
    (* ram_style = "distributed" *) logic [63:0] fb2 [0:63];
    (* ram_style = "distributed" *) logic [63:0] fb3 [0:63];
    logic [1:0] flvt [0:63];

    always_ff @(posedge clk) begin
        if (fp_we[0]) fb0[fp_waddr[0]] <= fp_wdata[0];
    end
    always_ff @(posedge clk) begin
        if (fp_we[1]) fb1[fp_waddr[1]] <= fp_wdata[1];
    end
    always_ff @(posedge clk) begin
        if (fp_we[2]) fb2[fp_waddr[2]] <= fp_wdata[2];
    end
    always_ff @(posedge clk) begin
        if (fp_we[3]) fb3[fp_waddr[3]] <= fp_wdata[3];
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int i = 0; i < 64; i++) begin
                flvt[i] <= 2'd0;
            end
        end
        else begin
            if (fp_we[0]) flvt[fp_waddr[0]] <= 2'd0;
            if (fp_we[1]) flvt[fp_waddr[1]] <= 2'd1;
            if (fp_we[2]) flvt[fp_waddr[2]] <= 2'd2;
            if (fp_we[3]) flvt[fp_waddr[3]] <= 2'd3;
        end
    end

    for (genvar r = 0; r < 6; r++) begin : gen_fp_rd
        logic [5:0] ra;
        assign ra = fp_raddr[r];
        always_comb begin
            if (fp_we[0] && (fp_waddr[0] == ra)) begin
                fp_rdata[r] = fp_wdata[0];
            end
            else if (fp_we[1] && (fp_waddr[1] == ra)) begin
                fp_rdata[r] = fp_wdata[1];
            end
            else if (fp_we[2] && (fp_waddr[2] == ra)) begin
                fp_rdata[r] = fp_wdata[2];
            end
            else if (fp_we[3] && (fp_waddr[3] == ra)) begin
                fp_rdata[r] = fp_wdata[3];
            end
            else begin
                case (flvt[ra])
                    2'd1:    fp_rdata[r] = fb1[ra];
                    2'd2:    fp_rdata[r] = fb2[ra];
                    2'd3:    fp_rdata[r] = fb3[ra];
                    default: fp_rdata[r] = fb0[ra];
                endcase
            end
        end
    end
endmodule
