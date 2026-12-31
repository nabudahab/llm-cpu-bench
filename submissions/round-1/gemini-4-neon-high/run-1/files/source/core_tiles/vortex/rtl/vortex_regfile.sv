`include "riscv_pkg.vh"

// 4R3W integer register file built from three 4R1W lut_ram banks and a 2-bit
// Live Value Table (LVT). Port 0 = Lane 0 WB, Port 1 = Lane 1 WB, Port 2 = FPU/Div WB.
// Same-cycle write-to-read bypass is included; x0 is hardwired to zero.
module vortex_int_rf (
    input  logic              clk,
    input  logic              n_rst,
    input  logic [3:0][4:0]   raddr,
    output logic [3:0][31:0]  rdata,
    output logic [31:0]       rdata0_raw,
    input  logic              we0,
    input  logic              bypass_w0,
    input  logic [4:0]        waddr0,
    input  logic [31:0]       wdata0,
    input  logic              we1,
    input  logic [4:0]        waddr1,
    input  logic [31:0]       wdata1,
    input  logic              we2,
    input  logic [4:0]        waddr2,
    input  logic [31:0]       wdata2
);
    logic [1:0] lvt [32];
    logic [3:0][31:0] b0_data;
    logic [3:0][31:0] b1_data;
    logic [3:0][31:0] b2_data;
    logic w0_eff;
    logic w1_eff;
    logic w2_eff;

    assign w0_eff = we0 && (waddr0 != 5'd0);
    assign w1_eff = we1 && (waddr1 != 5'd0);
    assign w2_eff = we2 && (waddr2 != 5'd0);

    lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5), .READ_PORTS(4)) bank0 (
        .clk(clk),
        .write_enable(w0_eff),
        .write_address(waddr0),
        .write_data(wdata0),
        .read_address(raddr),
        .read_data(b0_data)
    );

    lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5), .READ_PORTS(4)) bank1 (
        .clk(clk),
        .write_enable(w1_eff),
        .write_address(waddr1),
        .write_data(wdata1),
        .read_address(raddr),
        .read_data(b1_data)
    );

    lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5), .READ_PORTS(4)) bank2 (
        .clk(clk),
        .write_enable(w2_eff),
        .write_address(waddr2),
        .write_data(wdata2),
        .read_address(raddr),
        .read_data(b2_data)
    );

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int i = 0; i < 32; i++) begin
                lvt[i] <= 2'd0;
            end
        end
        else begin
            if (w0_eff) begin
                lvt[waddr0] <= 2'd0;
            end
            if (w1_eff) begin
                lvt[waddr1] <= 2'd1;
            end
            if (w2_eff) begin
                lvt[waddr2] <= 2'd2;
            end
        end
    end

    // Unbypassed bank read of port 0 for serializing CSR reads (pipe_empty guaranteed).
    always_comb begin
        if (raddr[0] == 5'd0) begin
            rdata0_raw = 32'b0;
        end
        else begin
            case (lvt[raddr[0]])
                2'd1:    rdata0_raw = b1_data[0];
                2'd2:    rdata0_raw = b2_data[0];
                default: rdata0_raw = b0_data[0];
            endcase
        end
    end

    // Port 2 (div/FPU int WB) is protected by int_sb until the cycle after write,
    // so only WB ports 0 and 1 need same-cycle read bypass.
    for (genvar p = 0; p < 4; p++) begin : rport
        always_comb begin
            if (raddr[p] == 5'd0) begin
                rdata[p] = 32'b0;
            end
            else if (w1_eff && (waddr1 == raddr[p])) begin
                rdata[p] = wdata1;
            end
            else if (w0_eff && bypass_w0 && (waddr0 == raddr[p])) begin
                rdata[p] = wdata0;
            end
            else begin
                case (lvt[raddr[p]])
                    2'd1:    rdata[p] = b1_data[p];
                    2'd2:    rdata[p] = b2_data[p];
                    default: rdata[p] = b0_data[p];
                endcase
            end
        end
    end
endmodule

// 32x64-bit floating-point register file with 3 read ports (for FMA) and 2
// write ports (FPU writeback + FP load writeback), using LVT + lut_ram.
module vortex_fp_rf (
    input  logic              clk,
    input  logic              n_rst,
    input  logic [2:0][4:0]   raddr,
    output logic [2:0][63:0]  rdata,
    input  logic              we0,
    input  logic [4:0]        waddr0,
    input  logic [63:0]       wdata0,
    input  logic              we1,
    input  logic [4:0]        waddr1,
    input  logic [63:0]       wdata1
);
    logic [31:0] lvt;
    logic [2:0][63:0] b0_data;
    logic [2:0][63:0] b1_data;

    lut_ram #(.WIDTH(64), .ADDRESS_WIDTH(5), .READ_PORTS(3)) bank0 (
        .clk(clk),
        .write_enable(we0),
        .write_address(waddr0),
        .write_data(wdata0),
        .read_address(raddr),
        .read_data(b0_data)
    );

    lut_ram #(.WIDTH(64), .ADDRESS_WIDTH(5), .READ_PORTS(3)) bank1 (
        .clk(clk),
        .write_enable(we1),
        .write_address(waddr1),
        .write_data(wdata1),
        .read_address(raddr),
        .read_data(b1_data)
    );

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            lvt <= 32'b0;
        end
        else begin
            if (we0) begin
                lvt[waddr0] <= 1'b0;
            end
            if (we1) begin
                lvt[waddr1] <= 1'b1;
            end
        end
    end

    for (genvar p = 0; p < 3; p++) begin : rport
        always_comb begin
            if (we1 && (waddr1 == raddr[p])) begin
                rdata[p] = wdata1;
            end
            else if (we0 && (waddr0 == raddr[p])) begin
                rdata[p] = wdata0;
            end
            else begin
                rdata[p] = lvt[raddr[p]] ? b1_data[p] : b0_data[p];
            end
        end
    end
endmodule
