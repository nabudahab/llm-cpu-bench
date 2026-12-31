// Byte-write-enabled 32-bit True Dual-Port Block RAM following Xilinx UG901
// inference rules for Series-7 RAMB18E1 / RAMB36E1 primitives.
// Both ports share clk, support 4 byte-write enables, and have 1-cycle array read
// latency (caller may add an output register stage to absorb into DOA_REG/DOB_REG).
module vortex_tdp_ram32 #(
    parameter int WORDS = 2048,
    localparam int ADDR_W = (WORDS > 1) ? $clog2(WORDS) : 1
) (
    input  logic              clk,

    input  logic              a_en,
    input  logic [3:0]        a_we,
    input  logic [ADDR_W-1:0] a_addr,
    input  logic [31:0]       a_wdata,
    output logic [31:0]       a_rdata,

    input  logic              b_en,
    input  logic [3:0]        b_we,
    input  logic [ADDR_W-1:0] b_addr,
    input  logic [31:0]       b_wdata,
    output logic [31:0]       b_rdata
);
    (* ram_style = "block" *)
    logic [31:0] mem [WORDS];

    // Port A (READ_FIRST byte-write template)
    always @(posedge clk) begin
        if (a_en) begin
            a_rdata <= mem[a_addr];
            for (int i = 0; i < 4; i++) begin
                if (a_we[i]) begin
                    mem[a_addr][8*i +: 8] <= a_wdata[8*i +: 8];
                end
            end
        end
    end

    // Port B (READ_FIRST byte-write template)
    always @(posedge clk) begin
        if (b_en) begin
            b_rdata <= mem[b_addr];
            for (int i = 0; i < 4; i++) begin
                if (b_we[i]) begin
                    mem[b_addr][8*i +: 8] <= b_wdata[8*i +: 8];
                end
            end
        end
    end
endmodule
