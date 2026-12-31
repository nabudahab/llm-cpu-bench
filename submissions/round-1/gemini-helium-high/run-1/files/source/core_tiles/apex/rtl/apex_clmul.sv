`ifndef APEX_CLMUL_SV
`define APEX_CLMUL_SV
`include "core_uarch_pkg.vh"

// Carry-less multiply unit (Zbc: clmul, clmulh, clmulr).
// Computes 8 bits per cycle (4 cycles total) to keep LUT count low and Fmax high.
module apex_clmul (
    input  logic        clk,
    input  logic        n_rst,
    input  logic        start,
    input  logic [1:0]  mode,   // 0=clmul, 1=clmulh, 2=clmulr
    input  logic [31:0] a,
    input  logic [31:0] b,
    output logic        busy,
    output logic        done,
    output logic [31:0] result
);
    logic        active;
    logic [1:0]  step;
    logic [1:0]  mode_r;
    logic [31:0] a_r;
    logic [31:0] b_r;
    logic [63:0] acc;

    logic [63:0] partial;
    always_comb begin
        partial = acc;
        for (int i = 0; i < 8; i++) begin
            int idx;
            idx = {step, 3'b000} + i;
            if (b_r[idx]) begin
                partial = partial ^ ({32'd0, a_r} << idx);
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            active <= 1'b0;
            done   <= 1'b0;
            step   <= 2'd0;
            mode_r <= 2'd0;
            a_r    <= 32'd0;
            b_r    <= 32'd0;
            acc    <= 64'd0;
            result <= 32'd0;
        end
        else begin
            done <= 1'b0;
            if (start) begin
                active <= 1'b1;
                step   <= 2'd0;
                mode_r <= mode;
                a_r    <= a;
                b_r    <= b;
                acc    <= 64'd0;
            end
            else if (active) begin
                acc <= partial;
                if (step == 2'd3) begin
                    active <= 1'b0;
                    done   <= 1'b1;
                    case (mode_r)
                        2'd0:    result <= partial[31:0];  // clmul
                        2'd1:    result <= partial[63:32]; // clmulh
                        default: result <= partial[62:31]; // clmulr
                    endcase
                end
                else begin
                    step <= step + 2'd1;
                end
            end
        end
    end

    assign busy = active;
endmodule
`endif
