`include "cache_fabric_if.vh"

// Synchronous BRAM instruction cache delivering 64-bit aligned instruction pairs.
// Default: 64 KiB direct-mapped (2048 sets x 32-byte line = 16 BRAM36s for data).
// Valid bit is packed into tag_ram ({valid, tag}) and cleared by IC_RESET on
// reset and fence.i so Vivado infers zero valid-bit muxes or flip-flops.
// Lookup is synchronous (1 cycle): req_pc in IF1 produces hit/pair in IF2.
module apex_icache #(
    parameter int IDX_W      = 10, // 1024 sets (core_tile overrides to 11 for 64 KiB)
    parameter int LINE_BYTES = 32  // 32 bytes = 4 x 64-bit beats
) (
    input  logic        clk,
    input  logic        n_rst,

    // Fetch port (IF1 -> IF2)
    input  logic        req_en,
    input  logic [31:0] req_pc,
    output logic        resp_valid,
    output logic        resp_hit,
    output logic        resp_fault,
    output logic [63:0] resp_pair,     // aligned 64-bit pair at {resp_pc[31:3], 3'b0}
    output logic [31:0] resp_pc,
    output logic        ready,

    // Maintenance (fence.i)
    input  logic        inv_req,
    output logic        inv_done,

    // Fabric instruction channel
    cache_fabric_if.icache bus
);
    localparam int SETS       = 1 << IDX_W;
    localparam int OFF_W      = $clog2(LINE_BYTES);          // 5 for 32B
    localparam int BEATS      = LINE_BYTES / 8;              // 4 for 32B
    localparam int BEAT_W     = $clog2(BEATS);               // 2 for 32B
    localparam int TAG_W      = 32 - IDX_W - OFF_W;          // 16 for 64 KiB
    localparam int DATA_DEPTH = SETS * BEATS;                // 8192 x 64b = 64 KiB
    localparam int DATA_IDX_W = IDX_W + BEAT_W;              // 13

    // BRAM storage for instruction beats and {valid, tag} entries.
    (* ram_style = "block" *) logic [63:0]    data_ram [0:DATA_DEPTH-1];
    (* ram_style = "block" *) logic [TAG_W:0] tag_ram  [0:SETS-1];

    initial begin
        for (int i = 0; i < SETS; i++) begin
            tag_ram[i] = '0;
        end
    end

    logic [63:0]    data_q;
    logic [TAG_W:0] tag_q;
    logic [31:0]    pc_q;
    logic           req_q;

    typedef enum logic [1:0] {
        IC_RESET = 2'd0,
        IC_READY = 2'd1,
        IC_FILL  = 2'd2
    } state_t;

    state_t            state;
    logic [IDX_W-1:0]  rst_idx;
    logic              rst_for_inv;
    logic [31:0]       fill_line_addr;
    logic [IDX_W-1:0]  fill_idx;
    logic [TAG_W-1:0]  fill_tag;
    logic [BEAT_W-1:0] fill_beat;
    logic [31:0]       fault_line_addr;
    logic              fault_valid;
    logic              inv_pending;

    wire [IDX_W-1:0]      req_idx   = req_pc[OFF_W +: IDX_W];
    wire [DATA_IDX_W-1:0] req_didx  = req_pc[3 +: DATA_IDX_W];
    wire [DATA_IDX_W-1:0] fill_didx = {fill_idx, fill_beat};

    assign bus.instruction_read    = (state == IC_FILL);
    assign bus.instruction_address = fill_line_addr + {29'd0, fill_beat, 3'b000};

    wire fill_beat_done = (state == IC_FILL) && !bus.instruction_wait;
    wire fill_last_beat = (fill_beat == BEAT_W'(BEATS - 1));

    logic             tag_we;
    logic [IDX_W-1:0] tag_waddr;
    logic [TAG_W:0]   tag_wdata;

    always_comb begin
        tag_we    = 1'b0;
        tag_waddr = fill_idx;
        tag_wdata = '0;

        if (state == IC_RESET) begin
            tag_we    = 1'b1;
            tag_waddr = rst_idx;
            tag_wdata = '0;
        end
        else if (fill_beat_done) begin
            if (bus.instruction_error || (fill_beat == '0 && !fill_last_beat)) begin
                tag_we    = 1'b1;
                tag_waddr = fill_idx;
                tag_wdata = '0;
            end
            else if (fill_last_beat && !inv_pending && !inv_req) begin
                tag_we    = 1'b1;
                tag_waddr = fill_idx;
                tag_wdata = {1'b1, fill_tag};
            end
        end
    end

    wire [IDX_W-1:0] tag_addr = (state == IC_RESET) ? rst_idx : (tag_we ? tag_waddr : req_idx);

    always_ff @(posedge clk) begin
        if (fill_beat_done && !bus.instruction_error) begin
            data_ram[fill_didx] <= bus.instruction_data;
        end
        if (req_en) begin
            data_q <= data_ram[req_didx];
        end
    end

    always_ff @(posedge clk) begin
        if (tag_we) begin
            tag_ram[tag_waddr] <= tag_wdata;
        end
        if (req_en) begin
            tag_q <= tag_ram[tag_addr];
        end
    end

    wire cache_hit = tag_q[TAG_W] && (tag_q[TAG_W-1:0] == pc_q[31 -: TAG_W]);
    wire fault_hit = fault_valid && (fault_line_addr[31:OFF_W] == pc_q[31:OFF_W]);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            pc_q            <= '0;
            req_q           <= 1'b0;
            state           <= IC_RESET;
            rst_idx         <= '0;
            rst_for_inv     <= 1'b0;
            fill_line_addr  <= '0;
            fill_idx        <= '0;
            fill_tag        <= '0;
            fill_beat       <= '0;
            fault_line_addr <= '0;
            fault_valid     <= 1'b0;
            inv_pending     <= 1'b0;
            inv_done        <= 1'b0;
        end
        else begin
            inv_done <= 1'b0;

            if (req_en && state == IC_READY && !inv_req) begin
                req_q <= 1'b1;
                pc_q  <= req_pc;
            end
            else begin
                req_q <= 1'b0;
            end

            case (state)
                IC_RESET: begin
                    if (rst_idx == IDX_W'(SETS - 1)) begin
                        rst_idx <= '0;
                        if (rst_for_inv) begin
                            inv_done    <= 1'b1;
                            rst_for_inv <= 1'b0;
                        end
                        state <= IC_READY;
                    end
                    else begin
                        rst_idx <= rst_idx + 1'b1;
                    end
                end

                IC_READY: begin
                    if (inv_req) begin
                        fault_valid <= 1'b0;
                        inv_pending <= 1'b0;
                        rst_idx     <= '0;
                        rst_for_inv <= 1'b1;
                        state       <= IC_RESET;
                    end
                    else if (req_q && !fault_hit && !cache_hit) begin
                        fault_valid    <= 1'b0;
                        fill_line_addr <= {pc_q[31:OFF_W], {OFF_W{1'b0}}};
                        fill_idx       <= pc_q[OFF_W +: IDX_W];
                        fill_tag       <= pc_q[31 -: TAG_W];
                        fill_beat      <= '0;
                        state          <= IC_FILL;
                    end
                    else if (req_q && !fault_hit && cache_hit) begin
                        fault_valid <= 1'b0;
                    end
                end

                IC_FILL: begin
                    if (inv_req) begin
                        inv_pending <= 1'b1;
                    end
                    if (fill_beat_done) begin
                        if (bus.instruction_error) begin
                            fault_valid     <= 1'b1;
                            fault_line_addr <= fill_line_addr;
                            if (inv_pending || inv_req) begin
                                fault_valid <= 1'b0;
                                inv_pending <= 1'b0;
                                rst_idx     <= '0;
                                rst_for_inv <= 1'b1;
                                state       <= IC_RESET;
                            end
                            else begin
                                state <= IC_READY;
                            end
                        end
                        else if (fill_last_beat || inv_pending || inv_req) begin
                            if (inv_pending || inv_req) begin
                                fault_valid <= 1'b0;
                                inv_pending <= 1'b0;
                                rst_idx     <= '0;
                                rst_for_inv <= 1'b1;
                                state       <= IC_RESET;
                            end
                            else begin
                                state <= IC_READY;
                            end
                        end
                        else begin
                            fill_beat <= fill_beat + 1'b1;
                        end
                    end
                end

                default: begin
                    state <= IC_READY;
                end
            endcase
        end
    end

    assign resp_valid = (state == IC_READY) && req_q;
    assign resp_pc    = pc_q;
    assign resp_pair  = data_q;
    assign resp_hit   = (state == IC_READY) && req_q && cache_hit && !fault_hit && !inv_req;
    assign resp_fault = (state == IC_READY) && req_q && fault_hit && !inv_req;
    assign ready      = (state == IC_READY) && !inv_req;
endmodule
