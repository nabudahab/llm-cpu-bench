// High-speed 4R3W Integer (31x32b) and 4R3W Floating-Point (32x64b) Register Files
// implemented with Xilinx Artix-7 Distributed RAM (LUTRAM) + 2-bit Live Value Tables.
// Three dedicated write ports eliminate all writeback conflicts between M1 Lane 0,
// M1 Lane 1, and pipelined multi-cycle units (MUL/DIV/FMA/CVT/FDIV).
// Same-cycle write-to-read bypass gives priority: Port 1 > Port 0 > Port 2
// (WAW between multi-cycle Port 2 and younger Port 0/1 is prevented by the scoreboard).
module nova_regfile (
    input  logic        clk,
    input  logic        n_rst,

    // Integer RF: 4 Read Ports, 3 Write Ports
    input  logic [4:0]  int_raddr0,
    input  logic [4:0]  int_raddr1,
    input  logic [4:0]  int_raddr2,
    input  logic [4:0]  int_raddr3,
    output logic [31:0] int_rdata0,
    output logic [31:0] int_rdata1,
    output logic [31:0] int_rdata2,
    output logic [31:0] int_rdata3,

    input  logic        int_we0,
    input  logic [4:0]  int_waddr0,
    input  logic [31:0] int_wdata0,
    input  logic        int_we1,
    input  logic [4:0]  int_waddr1,
    input  logic [31:0] int_wdata1,
    (* max_fanout = 16 *) input  logic        int_we2,
    (* max_fanout = 16 *) input  logic [4:0]  int_waddr2,
    input  logic [31:0] int_wdata2,

    // FP RF: 4 Read Ports, 3 Write Ports
    input  logic [4:0]  fp_raddr0,
    input  logic [4:0]  fp_raddr1,
    input  logic [4:0]  fp_raddr2,
    input  logic [4:0]  fp_raddr3,
    output logic [63:0] fp_rdata0,
    output logic [63:0] fp_rdata1,
    output logic [63:0] fp_rdata2,
    output logic [63:0] fp_rdata3,

    input  logic        fp_we0,
    input  logic [4:0]  fp_waddr0,
    input  logic [63:0] fp_wdata0,
    input  logic        fp_we1,
    input  logic [4:0]  fp_waddr1,
    input  logic [63:0] fp_wdata1,
    (* max_fanout = 16 *) input  logic        fp_we2,
    (* max_fanout = 16 *) input  logic [4:0]  fp_waddr2,
    input  logic [63:0] fp_wdata2
);
    // =========================================================================
    // Integer RF (3 banks of distributed RAM + 32x2b LVT)
    // =========================================================================
    (* ram_style = "distributed" *) logic [31:0] int_bank0 [0:31];
    (* ram_style = "distributed" *) logic [31:0] int_bank1 [0:31];
    (* ram_style = "distributed" *) logic [31:0] int_bank2 [0:31];
    logic [1:0] int_lvt [0:31];

    // read_int(5'd0) always returns 0, so bank/LVT writes skip redundant != 0 comparators
    // (cuts 5-input NOR from every LUTRAM WE and LVT FF path!).
    always_ff @(posedge clk) begin
        if (int_we0) int_bank0[int_waddr0] <= int_wdata0;
    end
    always_ff @(posedge clk) begin
        if (int_we1) int_bank1[int_waddr1] <= int_wdata1;
    end
    always_ff @(posedge clk) begin
        if (int_we2) int_bank2[int_waddr2] <= int_wdata2;
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int i = 0; i < 32; i++) begin
                int_lvt[i] <= 2'd0;
            end
        end
        else begin
            if (int_we2) begin
                int_lvt[int_waddr2] <= 2'd2;
            end
            if (int_we0) begin
                int_lvt[int_waddr0] <= 2'd0;
            end
            if (int_we1) begin
                int_lvt[int_waddr1] <= 2'd1;
            end
        end
    end

    function automatic logic [31:0] read_int(input logic [4:0] ra);
        if (ra == 5'd0) begin
            return 32'd0;
        end
        else if (int_we1 && (int_waddr1 == ra)) begin
            return int_wdata1;
        end
        else if (int_we0 && (int_waddr0 == ra)) begin
            return int_wdata0;
        end
        else begin
            case (int_lvt[ra])
                2'd1:    return int_bank1[ra];
                2'd2:    return int_bank2[ra];
                default: return int_bank0[ra];
            endcase
        end
    endfunction

    assign int_rdata0 = read_int(int_raddr0);
    assign int_rdata1 = read_int(int_raddr1);
    assign int_rdata2 = read_int(int_raddr2);
    assign int_rdata3 = read_int(int_raddr3);

    // =========================================================================
    // Floating-Point RF (3 banks of distributed RAM + 32x2b LVT)
    // =========================================================================
    (* ram_style = "distributed" *) logic [63:0] fp_bank0 [0:31];
    (* ram_style = "distributed" *) logic [63:0] fp_bank1 [0:31];
    (* ram_style = "distributed" *) logic [63:0] fp_bank2 [0:31];
    logic [1:0] fp_lvt [0:31];

    always_ff @(posedge clk) begin
        if (fp_we0) fp_bank0[fp_waddr0] <= fp_wdata0;
    end
    always_ff @(posedge clk) begin
        if (fp_we1) fp_bank1[fp_waddr1] <= fp_wdata1;
    end
    always_ff @(posedge clk) begin
        if (fp_we2) fp_bank2[fp_waddr2] <= fp_wdata2;
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int i = 0; i < 32; i++) begin
                fp_lvt[i] <= 2'd0;
            end
        end
        else begin
            if (fp_we2) begin
                fp_lvt[fp_waddr2] <= 2'd2;
            end
            if (fp_we0) begin
                fp_lvt[fp_waddr0] <= 2'd0;
            end
            if (fp_we1) begin
                fp_lvt[fp_waddr1] <= 2'd1;
            end
        end
    end

    function automatic logic [63:0] read_fp(input logic [4:0] ra);
        if (fp_we1 && (fp_waddr1 == ra)) begin
            return fp_wdata1;
        end
        else if (fp_we0 && (fp_waddr0 == ra)) begin
            return fp_wdata0;
        end
        else begin
            case (fp_lvt[ra])
                2'd1:    return fp_bank1[ra];
                2'd2:    return fp_bank2[ra];
                default: return fp_bank0[ra];
            endcase
        end
    endfunction

    assign fp_rdata0 = read_fp(fp_raddr0);
    assign fp_rdata1 = read_fp(fp_raddr1);
    assign fp_rdata2 = read_fp(fp_raddr2);
    assign fp_rdata3 = read_fp(fp_raddr3);
endmodule
