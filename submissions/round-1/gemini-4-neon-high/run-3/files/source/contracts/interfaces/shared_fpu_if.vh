`ifndef SHARED_FPU_IF_VH
`define SHARED_FPU_IF_VH

// Point-to-point request/response interface between a core tile and a
// cluster-shared pipelined IEEE-754 FPU hub. All handshakes are synchronous to
// the cluster clock with registered request and response boundaries so cross-tile
// wires start and end at flip-flops.
interface shared_fpu_if;
    logic        req_valid;
    logic        req_ready;
    logic [4:0]  req_op;
    logic        req_double;
    logic [2:0]  req_rm;
    logic [63:0] req_a;
    logic [63:0] req_b;
    logic [63:0] req_c;
    logic [31:0] req_int_a;
    logic [5:0]  req_tag;

    logic        resp_valid;
    logic        resp_to_fp;
    logic [63:0] resp_fp_data;
    logic [31:0] resp_int_data;
    logic [4:0]  resp_fflags;
    logic [5:0]  resp_tag;

    modport client (
        output req_valid, req_op, req_double, req_rm, req_a, req_b, req_c, req_int_a, req_tag,
        input  req_ready, resp_valid, resp_to_fp, resp_fp_data, resp_int_data, resp_fflags, resp_tag
    );

    modport hub (
        input  req_valid, req_op, req_double, req_rm, req_a, req_b, req_c, req_int_a, req_tag,
        output req_ready, resp_valid, resp_to_fp, resp_fp_data, resp_int_data, resp_fflags, resp_tag
    );
endinterface
`endif
