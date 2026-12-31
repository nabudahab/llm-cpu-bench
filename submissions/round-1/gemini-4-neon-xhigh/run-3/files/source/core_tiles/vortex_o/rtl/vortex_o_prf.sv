`include "vortex_o_pkg.vh"

// High-Fmax Multi-Port Physical Register Files for Vortex-O using Live-Value-Table
// (LVT) banking so Vivado infers ultra-fast Series-7 RAM64M distributed LUTRAMs!
//
// vortex_o_iprf: 64 x 32-bit, 3 Write Ports (Pipe 0, Pipe 1, Pipe 2/LSU+FPU_int+CSR),
//                8 Read Ports (Pipe 0 rs1/rs2, Pipe 1 rs1/rs2, LSU AGU, LSU Std, CSR/FPU rs1, FPU rs2).
//                Physical reg 0 is hardwired 0.
module vortex_o_iprf (
    input  logic        clk,

    // 3 Write Ports
    input  logic [2:0]  we,
    input  logic [5:0]  waddr [3],
    input  logic [31:0] wdata [3],

    // 8 Read Ports (combinational LUTRAM read)
    input  logic [5:0]  raddr [8],
    output logic [31:0] rdata [8]
);
    // 3 write-port banks (each bank has 1 write port, read by all 7 read ports -> RAM64M!)
    (* ram_style = "distributed" *)
    logic [31:0] bank0 [64];
    (* ram_style = "distributed" *)
    logic [31:0] bank1 [64];
    (* ram_style = "distributed" *)
    logic [31:0] bank2 [64];

    // Live Value Table: records which write port (0, 1, or 2) wrote each PRF last
    logic [1:0] lvt [64];

`ifndef SYNTHESIS
    initial begin
        for (int i = 0; i < 64; i++) begin
            bank0[i] = 32'd0;
            bank1[i] = 32'd0;
            bank2[i] = 32'd0;
            lvt[i]   = 2'd0;
        end
    end
`endif

    always_ff @(posedge clk) begin
        if (we[0] && (waddr[0] != 6'd0)) begin
            bank0[waddr[0]] <= wdata[0];
            lvt[waddr[0]]   <= 2'd0;
        end
        if (we[1] && (waddr[1] != 6'd0)) begin
            bank1[waddr[1]] <= wdata[1];
            lvt[waddr[1]]   <= 2'd1;
        end
        if (we[2] && (waddr[2] != 6'd0)) begin
            bank2[waddr[2]] <= wdata[2];
            lvt[waddr[2]]   <= 2'd2;
        end
    end

    always_comb begin
        for (int r = 0; r < 8; r++) begin
            logic [5:0]  a;
            logic [31:0] v;
            a = raddr[r];
            if (a == 6'd0) begin
                v = 32'd0;
            end
            else begin
                case (lvt[a])
                    2'd0:    begin v = bank0[a]; end
                    2'd1:    begin v = bank1[a]; end
                    default: begin v = bank2[a]; end
                endcase
            end
            rdata[r] = v;
        end
    end
endmodule

// vortex_o_fprf: 64 x 64-bit, 2 Write Ports (LSU FP Load, FPU),
//                4 Read Ports (FPU fs1/fs2/fs3, LSU store fs2).
module vortex_o_fprf (
    input  logic        clk,

    // 2 Write Ports
    input  logic [1:0]  we,
    input  logic [5:0]  waddr [2],
    input  logic [63:0] wdata [2],

    // 4 Read Ports (combinational LUTRAM read + write-port bypass)
    input  logic [5:0]  raddr [4],
    output logic [63:0] rdata [4]
);
    (* ram_style = "distributed" *)
    logic [63:0] bank0 [64];
    (* ram_style = "distributed" *)
    logic [63:0] bank1 [64];

    logic [63:0] lvt; // 1 bit per PRF: 0=bank0, 1=bank1

`ifndef SYNTHESIS
    initial begin
        for (int i = 0; i < 64; i++) begin
            bank0[i] = 64'd0;
            bank1[i] = 64'd0;
        end
        lvt = 64'd0;
    end
`endif

    always_ff @(posedge clk) begin
        if (we[0]) begin
            bank0[waddr[0]] <= wdata[0];
            lvt[waddr[0]]   <= 1'b0;
        end
        if (we[1]) begin
            bank1[waddr[1]] <= wdata[1];
            lvt[waddr[1]]   <= 1'b1;
        end
    end

    always_comb begin
        for (int r = 0; r < 4; r++) begin
            logic [5:0] a;
            a        = raddr[r];
            rdata[r] = lvt[a] ? bank1[a] : bank0[a];
        end
    end
endmodule
