`include "vortex_bus_pkg.vh"
`include "vortex_bus_if.vh"

// Per-tile Channel A arbiter connecting one vortex_icache and one vortex_dcache
// to one vortex_tile_bus_if port. Channel B snoops wire directly to vortex_dcache.
// Holds a granted Channel A request stable until resp_valid pulses.
module vortex_tile_arb (
    input  logic clk,
    input  logic n_rst,

    // I-cache Channel A side
    input  logic         ic_req_valid,
    input  logic [31:0]  ic_req_addr,
    output logic         ic_resp_valid,
    output logic [255:0] ic_resp_data,
    output logic         ic_resp_err,

    // D-cache Channel A side
    input  logic                    dc_req_valid,
    input  vortex_bus_pkg::vreq_op_t dc_req_op,
    input  logic [31:0]             dc_req_addr,
    input  logic [255:0]            dc_req_wdata,
    input  logic [7:0]              dc_req_mask,
    output logic                    dc_resp_valid,
    output logic [255:0]            dc_resp_data,
    output logic                    dc_resp_shared,
    output logic                    dc_resp_refill,
    output logic                    dc_resp_err,

    // D-cache Channel B snoop side (direct pass-through)
    output logic                    dc_snoop_valid,
    output vortex_bus_pkg::vsnoop_cmd_t dc_snoop_cmd,
    output logic [31:0]             dc_snoop_addr,
    input  logic                    dc_snoop_ack,
    input  logic                    dc_snoop_dirty,
    input  logic [255:0]            dc_snoop_data,

    // Fabric-facing tile bus
    vortex_tile_bus_if.tile         vbus
);
    import vortex_bus_pkg::*;

    typedef enum logic [1:0] {
        ARB_IDLE = 2'd0,
        ARB_IC   = 2'd1,
        ARB_DC   = 2'd2
    } arb_state_t;

    arb_state_t state;
    logic       last_was_dc;

    // Registered tile-boundary Channel A request (severs cross-chip tile D$/I$ -> fabric arbiter!)
    logic        req_valid_r;
    vreq_op_t    req_op_r;
    logic [31:0] req_addr_r;
    logic [255:0] req_wdata_r;
    logic [7:0]  req_mask_r;

    // Direct snoop pass-through
    assign dc_snoop_valid   = vbus.snoop_valid;
    assign dc_snoop_cmd     = vbus.snoop_cmd;
    assign dc_snoop_addr    = vbus.snoop_addr;
    assign vbus.snoop_ack   = dc_snoop_ack;
    assign vbus.snoop_dirty = dc_snoop_dirty;
    assign vbus.snoop_data  = dc_snoop_data;

    // Idle arbitration decision
    logic pick_ic;
    logic pick_dc;

    always_comb begin
        pick_ic = 1'b0;
        pick_dc = 1'b0;
        if (state == ARB_IDLE) begin
            if (dc_req_valid && ic_req_valid) begin
                if (last_was_dc) begin
                    pick_ic = 1'b1;
                end
                else begin
                    pick_dc = 1'b1;
                end
            end
            else if (dc_req_valid) begin
                pick_dc = 1'b1;
            end
            else if (ic_req_valid) begin
                pick_ic = 1'b1;
            end
        end
    end

    assign vbus.req_valid = req_valid_r;
    assign vbus.req_op    = req_op_r;
    assign vbus.req_addr  = req_addr_r;
    assign vbus.req_wdata = req_wdata_r;
    assign vbus.req_mask  = req_mask_r;

    assign ic_resp_valid  = (state == ARB_IC) && vbus.resp_valid;
    assign ic_resp_data   = vbus.resp_data;
    assign ic_resp_err    = vbus.resp_error;

    assign dc_resp_valid  = (state == ARB_DC) && vbus.resp_valid;
    assign dc_resp_data   = vbus.resp_data;
    assign dc_resp_shared = vbus.resp_shared;
    assign dc_resp_refill = vbus.resp_refill;
    assign dc_resp_err    = vbus.resp_error;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state       <= ARB_IDLE;
            last_was_dc <= 1'b0;
            req_valid_r <= 1'b0;
            req_op_r    <= VREQ_NONE;
            req_addr_r  <= 32'd0;
            req_wdata_r <= 256'd0;
            req_mask_r  <= 8'hff;
        end
        else begin
            case (state)
                ARB_IDLE: begin
                    if (pick_dc) begin
                        state       <= ARB_DC;
                        req_valid_r <= 1'b1;
                        req_op_r    <= dc_req_op;
                        req_addr_r  <= dc_req_addr;
                        req_wdata_r <= dc_req_wdata;
                        req_mask_r  <= dc_req_mask;
                    end
                    else if (pick_ic) begin
                        state       <= ARB_IC;
                        req_valid_r <= 1'b1;
                        req_op_r    <= VREQ_IFETCH;
                        req_addr_r  <= ic_req_addr;
                        req_wdata_r <= 256'd0;
                        req_mask_r  <= 8'hff;
                    end
                end

                ARB_IC: begin
                    if (vbus.resp_valid) begin
                        req_valid_r <= 1'b0;
                        last_was_dc <= 1'b0;
                        state       <= ARB_IDLE;
                    end
                end

                ARB_DC: begin
                    if (vbus.resp_valid) begin
                        req_valid_r <= 1'b0;
                        last_was_dc <= 1'b1;
                        state       <= ARB_IDLE;
                    end
                end

                default: begin
                    req_valid_r <= 1'b0;
                    state       <= ARB_IDLE;
                end
            endcase
        end
    end
endmodule
