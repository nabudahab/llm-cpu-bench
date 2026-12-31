`ifndef BRAM_WIDE_SV
`define BRAM_WIDE_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"

// Single-cycle 256-bit (32-byte line) banked on-chip BRAM target for Phoenix.
// Uses 4 parallel 64-bit byte-enabled Simple Dual Port BRAM banks (64 RAMB36E1
// for 256 KiB, zero BRAM duplication!) supporting:
// 1. Direct 256-bit 1-cycle wide port for dir_mesh_bus.
// 2. Standard Prism 64-bit memory_port_if (test_port, fallback bus, DMA).
// 3. Standard Prism 32-bit physical debug port (dbg_addr/dbg_write/dbg_data).
// 4. Simulation helpers inspect_word, poke_word, load_image, MEM_INIT_FILE.
module bram_wide #(
    parameter logic [31:0] BAD           = 32'hBAD1BAD1,
    parameter int          LAT           = 1,
    parameter string       MEM_INIT_FILE = "meminit.mem"
) (
    input  logic clk,
    input  logic n_rst,
    memory_port_if.target ramif,
    input  logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr,
    input  logic dbg_write,
    input  logic [31:0] dbg_data_in,
    output logic [31:0] dbg_data_out,
    // Optional direct 256-bit wide port for dir_mesh_bus (defaults idle when omitted)
    input  tri0          wide_req,
    input  tri0          wide_write,
    input  tri0  [26:0]  wide_addr,
    input  tri0  [255:0] wide_wdata,
    input  tri0  [31:0]  wide_wstrb,
    output logic         wide_ready,
    output logic         wide_rvalid,
    output logic [255:0] wide_rdata
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;

    localparam int WORD_DEPTH  = soc_config_pkg::RAM_BYTES / WBYTES;
    localparam int LINE_DEPTH  = soc_config_pkg::RAM_BYTES / 32; // 8192 for 256 KiB
    localparam int LINE_ADDR_W = (LINE_DEPTH > 1) ? $clog2(LINE_DEPTH) : 1;

    (* ASYNC_REG = "TRUE" *) logic reset_pending = 1'b1;
    (* ASYNC_REG = "TRUE" *) logic reset_active  = 1'b1;
    logic protocol_active;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            reset_pending <= 1'b1;
        end
        else begin
            reset_pending <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        reset_active <= reset_pending;
    end

    assign protocol_active = !reset_pending && !reset_active;

    // 4 parallel 64-bit byte-enabled SDP BRAM banks = 256-bit single-cycle line!
    logic [LINE_ADDR_W-1:0] bank_waddr;
    logic [3:0][7:0]        bank_we;
    beat_t [3:0]            bank_wdata;
    logic                   bank_re;
    logic [LINE_ADDR_W-1:0] bank_raddr;
    beat_t [3:0]            bank_rdata;

    for (genvar b = 0; b < 4; b++) begin : gen_bank
        (* ram_style = "block" *) logic [63:0] storage [0:LINE_DEPTH-1];

        always @(posedge clk) begin
            for (int lane = 0; lane < 8; lane++) begin
                if (bank_we[b][lane]) begin
                    storage[bank_waddr][8*lane +: 8] <= bank_wdata[b][8*lane +: 8];
                end
            end
        end

        always_ff @(posedge clk) begin
            if (bank_re) begin
                bank_rdata[b] <= storage[bank_raddr];
            end
        end
    end

`ifndef SYNTHESIS
    initial begin
        if (MEM_INIT_FILE != "") begin
            load_image(MEM_INIT_FILE);
        end
    end

    function automatic word_t inspect_word(input int unsigned word_address);
        int unsigned line_i;
        int unsigned beat_i;
        beat_t       bt;
        line_i = word_address >> 3;
        beat_i = (word_address >> 1) & 3;
        case (beat_i)
            0: bt = gen_bank[0].storage[line_i];
            1: bt = gen_bank[1].storage[line_i];
            2: bt = gen_bank[2].storage[line_i];
            default: bt = gen_bank[3].storage[line_i];
        endcase
        return word_address[0] ? bt[63:32] : bt[31:0];
    endfunction

    task automatic poke_word(input int unsigned word_address, input word_t value);
        int unsigned line_i;
        int unsigned beat_i;
        line_i = word_address >> 3;
        beat_i = (word_address >> 1) & 3;
        case (beat_i)
            0: begin
                if (word_address[0]) gen_bank[0].storage[line_i][63:32] = value;
                else                 gen_bank[0].storage[line_i][31:0]  = value;
            end
            1: begin
                if (word_address[0]) gen_bank[1].storage[line_i][63:32] = value;
                else                 gen_bank[1].storage[line_i][31:0]  = value;
            end
            2: begin
                if (word_address[0]) gen_bank[2].storage[line_i][63:32] = value;
                else                 gen_bank[2].storage[line_i][31:0]  = value;
            end
            default: begin
                if (word_address[0]) gen_bank[3].storage[line_i][63:32] = value;
                else                 gen_bank[3].storage[line_i][31:0]  = value;
            end
        endcase
    endtask

    task automatic load_image(input string path);
        word_t image [0:WORD_DEPTH-1];
        $readmemh(path, image);
        for (int i = 0; i < WORD_DEPTH; i++) begin
            poke_word(i, image[i]);
        end
    endtask
`endif

    // 64-bit memory_port_if (ramif) FSM (serves test_port / system_bus).
    typedef enum logic [1:0] {
        R64_IDLE    = 2'd0,
        R64_DELAY   = 2'd1,
        R64_RESPOND = 2'd2,
        R64_REJECT  = 2'd3
    } r64_state_t;

    r64_state_t             r64_state;
    logic [3:0]             r64_cnt;
    logic                   r64_is_write;
    logic [1:0]             r64_beat_sel;
    logic [LINE_ADDR_W-1:0] r64_line_addr;
    byte_mask_t             r64_mask;
    beat_t                  r64_wdata;
    beat_t                  r64_q;
    logic                   r64_rd_cap_d1;

    logic r64_read_req;
    logic r64_write_req;
    logic r64_capture;
    logic r64_stage_write;

    assign r64_read_req    = (ramif.operation == MEMORY_READ || ramif.operation == MEMORY_FETCH);
    assign r64_write_req   = (ramif.operation == MEMORY_WRITE);
    assign r64_capture     = !reset_active && (r64_state == R64_IDLE) && ramif.valid;
    assign r64_stage_write = !reset_active && (r64_state == R64_DELAY) && (r64_cnt == 4'd1) && r64_is_write;

    logic debug_addr_valid;
    logic debug_write_sel;
    logic debug_read_sel;
    logic debug_valid_d1;
    logic [1:0] debug_beat_d1;
    logic debug_hi_d1;

    assign debug_addr_valid = (32'(dbg_addr) < WORD_DEPTH);
    assign debug_write_sel  = dbg_write && reset_active && debug_addr_valid;

    logic r64_doing_write;
    logic r64_doing_read;
    logic wide_accept;
    logic wide_rvalid_r;

    assign r64_doing_write = (r64_capture && (LAT == 1) && r64_write_req) || r64_stage_write;
    assign r64_doing_read  = protocol_active && r64_capture && r64_read_req;
    assign wide_accept     = protocol_active && wide_req &&
                             !(wide_write ? (debug_write_sel || r64_doing_write) : r64_doing_read);
    assign debug_read_sel  = debug_addr_valid && !r64_doing_read && !(wide_accept && !wide_write);

    always_comb begin
        logic [1:0] bsel;
        logic [7:0] msk;
        beat_t      wd;

        bsel       = 2'd0;
        msk        = 8'h00;
        wd         = 64'd0;
        bank_waddr = '0;
        bank_we    = '0;
        bank_wdata = '0;
        bank_re    = 1'b0;
        bank_raddr = '0;

        if (debug_write_sel) begin
            bank_waddr = LINE_ADDR_W'(dbg_addr >> 3);
            for (int b = 0; b < 4; b++) begin
                if (dbg_addr[2:1] == 2'(b)) begin
                    bank_we[b]    = dbg_addr[0] ? 8'hF0 : 8'h0F;
                    bank_wdata[b] = {dbg_data_in, dbg_data_in};
                end
            end
        end
        else if (r64_doing_write) begin
            if (r64_capture) begin
                bank_waddr = LINE_ADDR_W'(ramif.address >> 5);
                bsel       = ramif.address[4:3];
                msk        = ramif.byte_enable;
                wd         = ramif.write_data;
            end
            else begin
                bank_waddr = r64_line_addr;
                bsel       = r64_beat_sel;
                msk        = r64_mask;
                wd         = r64_wdata;
            end
            for (int b = 0; b < 4; b++) begin
                if (bsel == 2'(b)) begin
                    bank_we[b]    = msk;
                    bank_wdata[b] = wd;
                end
            end
        end
        else if (wide_accept && wide_write) begin
            bank_waddr = LINE_ADDR_W'(wide_addr);
            for (int b = 0; b < 4; b++) begin
                bank_we[b]    = wide_wstrb[8*b +: 8];
                bank_wdata[b] = wide_wdata[64*b +: 64];
            end
        end

        if (r64_doing_read) begin
            bank_re    = 1'b1;
            bank_raddr = LINE_ADDR_W'(ramif.address >> 5);
        end
        else if (wide_accept && !wide_write) begin
            bank_re    = 1'b1;
            bank_raddr = LINE_ADDR_W'(wide_addr);
        end
        else if (debug_read_sel) begin
            bank_re    = 1'b1;
            bank_raddr = LINE_ADDR_W'(dbg_addr >> 3);
        end
    end

    assign wide_ready  = wide_accept;
    assign wide_rvalid = protocol_active && wide_rvalid_r;
    assign wide_rdata  = {bank_rdata[3], bank_rdata[2], bank_rdata[1], bank_rdata[0]};

    assign ramif.read_data = (protocol_active && r64_state == R64_RESPOND)
                           ? (r64_rd_cap_d1 ? bank_rdata[r64_beat_sel] : r64_q)
                           : {BAD, BAD};
    assign ramif.complete  = protocol_active && (r64_state == R64_RESPOND || r64_state == R64_REJECT);
    assign ramif.error     = protocol_active && (r64_state == R64_REJECT);

    always_comb begin
        beat_t db;
        db           = 64'd0;
        dbg_data_out = '0;
        if (debug_valid_d1) begin
            db           = bank_rdata[debug_beat_d1];
            dbg_data_out = debug_hi_d1 ? db[63:32] : db[31:0];
        end
    end

    always_ff @(posedge clk) begin
        wide_rvalid_r  <= wide_accept && !wide_write;
        r64_rd_cap_d1  <= r64_doing_read;
        debug_valid_d1 <= debug_read_sel;
        debug_beat_d1  <= dbg_addr[2:1];
        debug_hi_d1    <= dbg_addr[0];

        if (r64_rd_cap_d1) begin
            r64_q <= bank_rdata[r64_beat_sel];
        end

        if (reset_active) begin
            r64_state     <= R64_IDLE;
            r64_cnt       <= '0;
            r64_is_write  <= 1'b0;
            r64_beat_sel  <= '0;
            r64_line_addr <= '0;
            r64_mask      <= '0;
            r64_wdata     <= '0;
        end
        else if (r64_state == R64_DELAY) begin
            if (r64_cnt != 4'd0) begin
                r64_cnt <= r64_cnt - 4'd1;
            end
            else begin
                r64_state <= R64_RESPOND;
            end
        end
        else if (r64_state == R64_RESPOND || r64_state == R64_REJECT) begin
            r64_state <= R64_IDLE;
        end
        else if (r64_capture) begin
            r64_is_write  <= r64_write_req;
            r64_beat_sel  <= ramif.address[4:3];
            r64_line_addr <= LINE_ADDR_W'(ramif.address >> 5);
            r64_mask      <= ramif.byte_enable;
            r64_wdata     <= ramif.write_data;
            if (r64_read_req) begin
                r64_cnt   <= 4'((LAT > 1) ? (LAT - 2) : 0);
                r64_state <= (LAT == 1) ? R64_RESPOND : R64_DELAY;
            end
            else if (r64_write_req) begin
                r64_cnt   <= 4'(LAT - 1);
                r64_state <= R64_DELAY;
            end
            else begin
                r64_state <= R64_REJECT;
            end
        end
    end
endmodule
`endif
