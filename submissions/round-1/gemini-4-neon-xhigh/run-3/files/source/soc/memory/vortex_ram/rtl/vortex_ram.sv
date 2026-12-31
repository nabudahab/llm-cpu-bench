`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"
`include "vortex_bus_pkg.vh"
`include "vortex_bus_if.vh"

// 2-bank 256-bit True Dual-Port on-chip BRAM for Vortex SoCs.
//
// Address striping:
//   - Byte offset within 32-byte line: addr[4:0]  (word lane = addr[4:2])
//   - Bank select (0..1):              addr[5]
//   - Row within bank:                 addr[BANK_ROW_MSB:6]
//
// Port A: 2 independent 256-bit bank ports (vortex_ram_bank_if) serving
//   vortex_dir_fabric concurrently (2-cycle read latency including output reg
//   so Vivado packs DOA_REG inside RAMB36E1 for 200+ MHz).
// Port B: standard Prism 64-bit memory_port_if (test_port / fallback) plus
//   32-bit physical debug port (dbg_addr/dbg_write/dbg_data_in/dbg_data_out)
//   and simulation helpers (inspect_word, poke_word, load_image).
module vortex_ram #(
    parameter logic [31:0] BAD = 32'hBAD1BAD1,
    parameter int          LAT = 1,
    parameter string       MEM_INIT_FILE = "meminit.mem"
) (
    input  logic clk,
    input  logic n_rst,
    memory_port_if.target ramif,
    vortex_ram_bank_if.target banks[2],

    input  logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr,
    input  logic                                        dbg_write,
    input  logic [31:0]                                 dbg_data_in,
    output logic [31:0]                                 dbg_data_out
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import vortex_bus_pkg::*;

    localparam int BANKS        = 2;
    localparam int WORD_DEPTH   = soc_config_pkg::RAM_BYTES / 4;
    localparam int LINE_DEPTH   = soc_config_pkg::RAM_BYTES / 32;
    localparam int BANK_ROWS    = LINE_DEPTH / BANKS; // 4096 rows/bank for 256 KiB
    localparam int BANK_ADDR_W  = (BANK_ROWS > 1) ? $clog2(BANK_ROWS) : 1;

    if (LAT < 1 || LAT > 16) begin : invalid_latency
        initial begin
            $fatal(1, "vortex_ram LAT=%0d is outside 1..16", LAT);
        end
    end

    // ---- Reset synchronization (matches Prism ram.sv contract) ----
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

    // ---- Port B: standard Prism 64-bit memory_port_if + 32-bit debug port ----
    typedef enum logic [1:0] {IDLE, DELAY, RESPOND, REJECT} ram_state_t;

    ram_state_t  state;
    logic [3:0]  count;
    logic        captured_write;
    byte_mask_t  captured_mask;
    logic [31:0] write_address;
    beat_t       write_payload;
    byte_mask_t  write_lanes = '0;

    logic read_request;
    logic write_request;
    logic capture_command;
    logic capture_read;
    logic stage_write;

    assign read_request    = ramif.operation inside {MEMORY_READ, MEMORY_FETCH};
    assign write_request   = (ramif.operation == MEMORY_WRITE);
    assign capture_command = !reset_active && (state == IDLE) && ramif.valid;
    assign capture_read    = protocol_active && capture_command && read_request;
    assign stage_write     = !reset_active && (state == DELAY) && (count == 4'd1) && captured_write;

    always_ff @(posedge clk) begin
        write_lanes <= '0;
        if (capture_command) begin
            write_address <= ramif.address;
            write_payload <= ramif.write_data;
            if ((LAT == 1) && write_request) begin
                write_lanes <= ramif.byte_enable;
            end
        end
        else if (stage_write) begin
            write_lanes <= captured_mask;
        end
    end

    // Arbitrate Port B between staged ramif write, ramif read, and debug port.
    // Debug writes occur only during reset; debug reads run whenever ramif is idle.
    logic        debug_address_valid;
    logic        debug_write_selected;
    logic        ramif_write_active;
    logic        ramif_read_active;
    logic        b_bank_sel;
    logic [BANK_ADDR_W-1:0] b_row_sel;
    logic [1:0]  b_beat_sel; // 64-bit beat index (0..3) inside 256-bit line

    logic        ramif_rd_bank_r;
    logic [1:0]  ramif_rd_beat_r;
    logic        ramif_rd_valid_r;
    logic        debug_rd_valid_r;
    logic        debug_rd_bank_r;
    logic [2:0]  debug_rd_lane_r;
    beat_t       ramif_q_r;

    assign debug_address_valid  = (32'(dbg_addr) < WORD_DEPTH);
    assign ramif_write_active   = (write_lanes != '0);
    assign ramif_read_active    = capture_read && !ramif_write_active;
    assign debug_write_selected = dbg_write && reset_active && debug_address_valid && !ramif_write_active;

    always_comb begin
        if (ramif_write_active) begin
            b_bank_sel = write_address[5];
            b_row_sel  = write_address[6 +: BANK_ADDR_W];
            b_beat_sel = write_address[4:3];
        end
        else if (ramif_read_active) begin
            b_bank_sel = ramif.address[5];
            b_row_sel  = ramif.address[6 +: BANK_ADDR_W];
            b_beat_sel = ramif.address[4:3];
        end
        else begin
            b_bank_sel = dbg_addr[3];
            b_row_sel  = dbg_addr[4 +: BANK_ADDR_W];
            b_beat_sel = dbg_addr[2:1];
        end
    end

    // ---- 2 Independent 256-bit Banks (8 x 32-bit TDP BRAMs per bank) ----
    logic [255:0] bank_a_rdata_raw [BANKS];
    logic [255:0] bank_b_rdata_raw [BANKS];

    for (genvar b = 0; b < BANKS; b++) begin : g_bank
        logic                  a_en_b;
        logic                  a_we_b;
        logic [BANK_ADDR_W-1:0] a_row_b;
        logic [255:0]          a_wdata_b;
        logic [255:0]          a_rdata_pipe;

        assign a_en_b    = banks[b].en && !reset_active;
        assign a_we_b    = banks[b].we && !reset_active;
        assign a_row_b   = banks[b].row[BANK_ADDR_W-1:0];
        assign a_wdata_b = banks[b].wdata;

        // Output pipeline register absorbs into RAMB36E1/RAMB18E1 DOA_REG for 200+ MHz.
        always_ff @(posedge clk) begin
            a_rdata_pipe <= bank_a_rdata_raw[b];
        end
        assign banks[b].rdata = a_rdata_pipe;

        for (genvar w = 0; w < 8; w++) begin : g_word
            logic        b_en_w;
            logic [3:0]  b_we_w;
            logic [31:0] b_wdata_w;

            always_comb begin
                b_en_w    = (b_bank_sel == 1'(b));
                b_we_w    = 4'b0000;
                b_wdata_w = 32'd0;

                if (ramif_write_active && (b_bank_sel == 1'(b))) begin
                    if (b_beat_sel == 2'(w >> 1)) begin
                        if (w[0] == 1'b0) begin
                            b_we_w    = write_lanes[3:0];
                            b_wdata_w = write_payload[31:0];
                        end
                        else begin
                            b_we_w    = write_lanes[7:4];
                            b_wdata_w = write_payload[63:32];
                        end
                    end
                end
                else if (debug_write_selected && (b_bank_sel == 1'(b))) begin
                    if (dbg_addr[2:0] == 3'(w)) begin
                        b_we_w    = 4'b1111;
                        b_wdata_w = dbg_data_in;
                    end
                end
            end

            vortex_tdp_ram32 #(
                .WORDS (BANK_ROWS)
            ) u_ram (
                .clk     (clk),
                .a_en    (a_en_b),
                .a_we    ({4{a_we_b}}),
                .a_addr  (a_row_b),
                .a_wdata (a_wdata_b[32*w +: 32]),
                .a_rdata (bank_a_rdata_raw[b][32*w +: 32]),
                .b_en    (b_en_w),
                .b_we    (b_we_w),
                .b_addr  (b_row_sel),
                .b_wdata (b_wdata_w),
                .b_rdata (bank_b_rdata_raw[b][32*w +: 32])
            );
        end
    end

    // Port B read response muxes
    always_ff @(posedge clk) begin
        ramif_rd_valid_r <= ramif_read_active;
        ramif_rd_bank_r  <= ramif.address[5];
        ramif_rd_beat_r  <= ramif.address[4:3];

        debug_rd_valid_r <= debug_address_valid && !ramif_write_active && !ramif_read_active && !debug_write_selected;
        debug_rd_bank_r  <= dbg_addr[3];
        debug_rd_lane_r  <= dbg_addr[2:0];

        if (ramif_rd_valid_r) begin
            ramif_q_r <= bank_b_rdata_raw[ramif_rd_bank_r][64*ramif_rd_beat_r +: 64];
        end
    end

    // On LAT=1, return combinational bank_b_rdata_raw on the RESPOND cycle immediately after capture_read.
    beat_t ramif_q_live;
    assign ramif_q_live = (LAT == 1) ? bank_b_rdata_raw[ramif_rd_bank_r][64*ramif_rd_beat_r +: 64] : ramif_q_r;

    always_comb begin
        dbg_data_out = 32'd0;
        if (debug_rd_valid_r) begin
            dbg_data_out = bank_b_rdata_raw[debug_rd_bank_r][32*debug_rd_lane_r +: 32];
        end
    end

    assign ramif.read_data = (protocol_active && (state == RESPOND)) ? ramif_q_live : {BAD, BAD};
    assign ramif.complete  = protocol_active && (state inside {RESPOND, REJECT});
    assign ramif.error     = protocol_active && (state == REJECT);

    always_ff @(posedge clk) begin
        if (reset_active) begin
            captured_write <= 1'b0;
            captured_mask  <= '0;
            count          <= '0;
            state          <= IDLE;
        end
        else if (state == DELAY) begin
            if (count != 4'd0) begin
                count <= count - 4'd1;
            end
            else begin
                state <= RESPOND;
            end
        end
        else if (state inside {RESPOND, REJECT}) begin
            state <= IDLE;
        end
        else if (capture_command) begin
            captured_write <= write_request;
            captured_mask  <= ramif.byte_enable;
            if (read_request) begin
                count <= 4'((LAT > 1) ? (LAT - 2) : 0);
                state <= (LAT == 1) ? RESPOND : DELAY;
            end
            else if (write_request) begin
                count <= 4'(LAT - 1);
                state <= DELAY;
            end
            else begin
                state <= REJECT;
            end
        end
    end

`ifndef SYNTHESIS
    // Simulation initialization and Prism testbench inspection helpers.
    function automatic word_t inspect_word(input int unsigned word_address);
        int unsigned b;
        int unsigned r;
        int unsigned l;
        b = (word_address >> 3) & 1;
        r = (word_address >> 4);
        l = word_address & 7;
        case ({b[0], l[2:0]})
            4'd0:  return g_bank[0].g_word[0].u_ram.mem[r];
            4'd1:  return g_bank[0].g_word[1].u_ram.mem[r];
            4'd2:  return g_bank[0].g_word[2].u_ram.mem[r];
            4'd3:  return g_bank[0].g_word[3].u_ram.mem[r];
            4'd4:  return g_bank[0].g_word[4].u_ram.mem[r];
            4'd5:  return g_bank[0].g_word[5].u_ram.mem[r];
            4'd6:  return g_bank[0].g_word[6].u_ram.mem[r];
            4'd7:  return g_bank[0].g_word[7].u_ram.mem[r];
            4'd8:  return g_bank[1].g_word[0].u_ram.mem[r];
            4'd9:  return g_bank[1].g_word[1].u_ram.mem[r];
            4'd10: return g_bank[1].g_word[2].u_ram.mem[r];
            4'd11: return g_bank[1].g_word[3].u_ram.mem[r];
            4'd12: return g_bank[1].g_word[4].u_ram.mem[r];
            4'd13: return g_bank[1].g_word[5].u_ram.mem[r];
            4'd14: return g_bank[1].g_word[6].u_ram.mem[r];
            default: return g_bank[1].g_word[7].u_ram.mem[r];
        endcase
    endfunction

    task automatic poke_word(input int unsigned word_address, input word_t value);
        int unsigned b;
        int unsigned r;
        int unsigned l;
        b = (word_address >> 3) & 1;
        r = (word_address >> 4);
        l = word_address & 7;
        case ({b[0], l[2:0]})
            4'd0:  g_bank[0].g_word[0].u_ram.mem[r] = value;
            4'd1:  g_bank[0].g_word[1].u_ram.mem[r] = value;
            4'd2:  g_bank[0].g_word[2].u_ram.mem[r] = value;
            4'd3:  g_bank[0].g_word[3].u_ram.mem[r] = value;
            4'd4:  g_bank[0].g_word[4].u_ram.mem[r] = value;
            4'd5:  g_bank[0].g_word[5].u_ram.mem[r] = value;
            4'd6:  g_bank[0].g_word[6].u_ram.mem[r] = value;
            4'd7:  g_bank[0].g_word[7].u_ram.mem[r] = value;
            4'd8:  g_bank[1].g_word[0].u_ram.mem[r] = value;
            4'd9:  g_bank[1].g_word[1].u_ram.mem[r] = value;
            4'd10: g_bank[1].g_word[2].u_ram.mem[r] = value;
            4'd11: g_bank[1].g_word[3].u_ram.mem[r] = value;
            4'd12: g_bank[1].g_word[4].u_ram.mem[r] = value;
            4'd13: g_bank[1].g_word[5].u_ram.mem[r] = value;
            4'd14: g_bank[1].g_word[6].u_ram.mem[r] = value;
            default: g_bank[1].g_word[7].u_ram.mem[r] = value;
        endcase
    endtask

    task automatic load_image(input string path);
        word_t image [0:WORD_DEPTH-1];
        $readmemh(path, image);
        for (int i = 0; i < WORD_DEPTH; i++) begin
            poke_word(i, image[i]);
        end
    endtask

    if (MEM_INIT_FILE != "") begin : g_init
        initial begin
            load_image(MEM_INIT_FILE);
        end
    end
`endif
endmodule
