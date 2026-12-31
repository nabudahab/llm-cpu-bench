`ifndef APEX_RAM_SV
`define APEX_RAM_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"
`include "core_uarch_pkg.vh"
`include "apex_ram_if.vh"

// Banked True-Dual-Port 64-bit BRAM coherent shared memory for Prism-Apex.
//  - NUM_BANKS (default 4) interleaved 64-bit BRAM banks (interleaved by addr[4:3]).
//  - Bank Port A: independent read-only access for per-hart cache refill crossbar (1 beat/cycle/bank).
//  - Bank Port B: global serialized commit/write/atomic/test_port/debug port.
//  - Global Commit Arbiter: strict round-robin over NUM_HARTS + test_port (ramif).
//    Handles WRITE (1 cycle), LR (1 cycle), SC (1 cycle), AMO (2 cycles: read + ALU + write).
//  - Reservation Table: per-hart naturally aligned line reservations, cleared by any store/SC/AMO/ext write.
//  - Broadcast Snoop Invalidation: emits inv_* on every store, successful SC, AMO, or external write.
//  - Preserves Prism's ramif (test_port), dbg_* debug port, and simulation helpers (inspect_word/poke_word/load_image).
module apex_ram #(
    parameter int NUM_HARTS = 8,
    parameter int NUM_BANKS = 4,
    parameter int LAT       = 1,
    parameter logic [31:0] BAD = 32'hBAD1BAD1,
    parameter string MEM_INIT_FILE = "meminit.mem"
) (
    input  logic clk,
    input  logic n_rst,
    memory_port_if.target ramif,
    apex_ram_if.ram apex_if,

    input  logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr,
    input  logic        dbg_write,
    input  logic [31:0] dbg_data_in,
    output logic [31:0] dbg_data_out
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import core_uarch_pkg::*;

    localparam int WORD_DEPTH   = soc_config_pkg::RAM_BYTES / 4;
    localparam int BEAT_DEPTH   = WORD_DEPTH / 2;
    localparam int BANK_W       = $clog2(NUM_BANKS);
    localparam int BANK_BEATS   = BEAT_DEPTH / NUM_BANKS;
    localparam int BANK_ADDR_W  = $clog2(BANK_BEATS);
    localparam int HART_W       = (NUM_HARTS > 1) ? $clog2(NUM_HARTS) : 1;

    // NUM_BANKS separate True-Dual-Port 64-bit BRAM arrays (stays under Vivado's 1M-bit variable limit).
    logic [63:0] bank_rd_q    [0:NUM_BANKS-1];
    logic [63:0] bank_b_q     [0:NUM_BANKS-1];
    logic [NUM_BANKS-1:0]   bank_b_we;
    logic [BANK_ADDR_W-1:0] bank_b_addr [0:NUM_BANKS-1];
    logic [63:0]            bank_b_wdata [0:NUM_BANKS-1];
    logic [7:0]             bank_b_wmask [0:NUM_BANKS-1];
    logic [BANK_ADDR_W-1:0] bank_rd_addr [0:NUM_BANKS-1];
    logic [NUM_BANKS-1:0]   bank_rd_en;
    logic [63:0]            rd_fwd_data  [0:NUM_BANKS-1];
    logic [7:0]             rd_fwd_mask  [0:NUM_BANKS-1];
    logic [NUM_BANKS-1:0]   rd_fwd_hit;

    // External ramif response registers (declared before ext_is_rd/ext_is_wr)
    logic        ext_resp_v_r;
    logic        ext_resp_err_r;
    logic [63:0] ext_resp_data_r;
    logic [BANK_W-1:0] ext_bank_r;

    for (genvar b = 0; b < NUM_BANKS; b++) begin : g_bank
        for (genvar by = 0; by < 8; by++) begin : g_byte
            (* ram_style = "block" *) logic [7:0] mem [0:BANK_BEATS-1];
            logic [7:0] rd_q;
            logic [7:0] b_q;

            // Port A: read-only refill access
            always_ff @(posedge clk) begin
                rd_q <= mem[bank_rd_addr[b]];
            end

            // Port B: commit/write/atomic/ext/debug access
            always_ff @(posedge clk) begin
                b_q <= mem[bank_b_addr[b]];
                if (bank_b_we[b] && bank_b_wmask[b][by]) begin
                    mem[bank_b_addr[b]] <= bank_b_wdata[b][8*by +: 8];
                end
            end

            assign bank_rd_q[b][8*by +: 8] = rd_q;
            assign bank_b_q[b][8*by +: 8]  = b_q;
        end
    end

    // Synchronous reset alignment (same safety pattern as Prism's ram.sv)
    (* ASYNC_REG = "TRUE" *) logic reset_pending = 1'b1;
    (* ASYNC_REG = "TRUE" *) logic reset_active  = 1'b1;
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

`ifndef SYNTHESIS
    // Initial memory loading for simulation
    initial begin
        if (MEM_INIT_FILE != "") begin
            logic [31:0] init_words [0:WORD_DEPTH-1];
            int fh;
            fh = $fopen(MEM_INIT_FILE, "r");
            if (fh != 0) begin
                $fclose(fh);
                $readmemh(MEM_INIT_FILE, init_words);
                for (int i = 0; i < BEAT_DEPTH; i++) begin
                    poke_word(2 * i,     init_words[2 * i]);
                    poke_word(2 * i + 1, init_words[2 * i + 1]);
                end
            end
        end
    end
`endif

    // =========================================================================
    // Port A: Per-bank read-miss crossbar (round-robin per bank!)
    // =========================================================================
    logic [HART_W-1:0] rd_rr [0:NUM_BANKS-1];
    logic [NUM_HARTS-1:0] rd_grant;
    logic [NUM_HARTS-1:0]   rd_resp_v_r;
    logic [BANK_W-1:0]      rd_resp_bank_r [0:NUM_HARTS-1];

    always_comb begin
        rd_grant = '0;
        for (int b = 0; b < NUM_BANKS; b++) begin
            bank_rd_en[b]   = 1'b0;
            bank_rd_addr[b] = '0;
            for (int k = 0; k < NUM_HARTS; k++) begin
                int h;
                logic [31:0] local_off;
                h = (int'(rd_rr[b]) + k) % NUM_HARTS;
                local_off = apex_if.rd_addr[h] - memory_map_pkg::RAM_BASE;
                if (!bank_rd_en[b] && apex_if.rd_valid[h] &&
                    local_off[3 + BANK_W - 1 : 3] == BANK_W'(b)) begin
                    bank_rd_en[b]   = 1'b1;
                    bank_rd_addr[b] = local_off[3 + BANK_W + BANK_ADDR_W - 1 : 3 + BANK_W];
                    rd_grant[h]     = 1'b1;
                end
            end
        end
    end

    // Note: Read-during-write forwarding when Port B writes the same bank/beat on the same edge!
    always_ff @(posedge clk) begin
        for (int b = 0; b < NUM_BANKS; b++) begin
            rd_fwd_hit[b]  <= bank_rd_en[b] && bank_b_we[b] && (bank_rd_addr[b] == bank_b_addr[b]);
            rd_fwd_data[b] <= bank_b_wdata[b];
            rd_fwd_mask[b] <= bank_b_wmask[b];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            rd_resp_v_r <= '0;
            for (int b = 0; b < NUM_BANKS; b++) begin
                rd_rr[b] <= '0;
            end
            for (int h = 0; h < NUM_HARTS; h++) begin
                rd_resp_bank_r[h] <= '0;
            end
        end
        else begin
            rd_resp_v_r <= rd_grant;
            for (int h = 0; h < NUM_HARTS; h++) begin
                if (rd_grant[h]) begin
                    logic [31:0] loff;
                    loff = apex_if.rd_addr[h] - memory_map_pkg::RAM_BASE;
                    rd_resp_bank_r[h] <= loff[3 + BANK_W - 1 : 3];
                    rd_rr[loff[3 + BANK_W - 1 : 3]] <= HART_W'((h + 1) % NUM_HARTS);
                end
            end
        end
    end

    always_comb begin
        apex_if.rd_ready      = rd_grant;
        apex_if.rd_resp_valid = rd_resp_v_r;
        for (int h = 0; h < NUM_HARTS; h++) begin
            logic [63:0] d;
            d = bank_rd_q[rd_resp_bank_r[h]];
            if (rd_fwd_hit[rd_resp_bank_r[h]]) begin
                for (int by = 0; by < 8; by++) begin
                    if (rd_fwd_mask[rd_resp_bank_r[h]][by]) begin
                        d[8*by +: 8] = rd_fwd_data[rd_resp_bank_r[h]][8*by +: 8];
                    end
                end
            end
            apex_if.rd_resp_data[h] = d;
        end
    end

    // =========================================================================
    // Port B: Global Commit / Atomic / test_port / Debug Serialization Arbiter
    // =========================================================================
    // Reservation table: one per hart, naturally aligned cache-line granule (16 bytes).
    logic [NUM_HARTS-1:0] res_valid;
    logic [31:4]          res_line [0:NUM_HARTS-1];

    // Commit FSM: AMOs take 2 cycles (read beat into bank_b_q, then compute+write).
    typedef enum logic [1:0] {CM_IDLE, CM_AMO_EXEC, CM_EXT_READ, CM_EXT_WRITE} cm_state_t;
    cm_state_t cm_state;
    logic [HART_W-1:0]      cm_rr;
    logic [HART_W-1:0]      cm_owner;
    logic [BANK_W-1:0]      cm_bank_r;
    logic [BANK_ADDR_W-1:0] cm_baddr_r;
    logic [31:0]            cm_addr_r;
    logic [31:0]            cm_wdata_r;
    apex_amo_op_t           cm_amo_r;

    // Debug port (writes during reset_active, reads anytime Port B idle)
    logic dbg_addr_ok;
    logic dbg_wr_sel;
    logic dbg_hi_r;
    logic dbg_ok_r;
    logic [BANK_W-1:0] dbg_bank_r;
    assign dbg_addr_ok = 32'(dbg_addr) < WORD_DEPTH;
    assign dbg_wr_sel  = dbg_write && reset_active && dbg_addr_ok;

    // Arbitrate commit winner in CM_IDLE (harts round-robin, then external ramif/test_port)
    logic              pick_hart;
    logic [HART_W-1:0] pick_h;
    logic              pick_ext;
    logic              ext_is_rd;
    logic              ext_is_wr;

    assign ext_is_rd = !reset_active && !ext_resp_v_r && ramif.valid && (ramif.operation inside {MEMORY_READ, MEMORY_FETCH});
    assign ext_is_wr = !reset_active && !ext_resp_v_r && ramif.valid && (ramif.operation == MEMORY_WRITE);

    always_comb begin
        int h;
        pick_hart = 1'b0;
        pick_h    = '0;
        pick_ext  = 1'b0;
        h         = 0;
        if (!reset_active && cm_state == CM_IDLE) begin
            for (int k = 0; k < NUM_HARTS; k++) begin
                h = (int'(cm_rr) + k) % NUM_HARTS;
                if (!pick_hart && apex_if.cm_cmd[h] != COMMIT_IDLE && !apex_if.cm_ack[h]) begin
                    pick_hart = 1'b1;
                    pick_h    = HART_W'(h);
                end
            end
            if (!pick_hart && (ext_is_rd || ext_is_wr)) begin
                pick_ext = 1'b1;
            end
        end
    end

    // AMO ALU helper
    function automatic logic [31:0] calc_amo(input apex_amo_op_t op, input logic [31:0] old_v, input logic [31:0] src_v);
        case (op)
            AMO_SWAP: return src_v;
            AMO_ADD:  return old_v + src_v;
            AMO_XOR:  return old_v ^ src_v;
            AMO_AND:  return old_v & src_v;
            AMO_OR:   return old_v | src_v;
            AMO_MIN:  return ($signed(src_v) < $signed(old_v)) ? src_v : old_v;
            AMO_MAX:  return ($signed(src_v) > $signed(old_v)) ? src_v : old_v;
            AMO_MINU: return (src_v < old_v) ? src_v : old_v;
            AMO_MAXU: return (src_v > old_v) ? src_v : old_v;
            default:  return old_v;
        endcase
    endfunction

    // Drive Port B bank writes & reads
    logic [31:0] amo_old_word;
    logic [31:0] amo_new_word;
    logic        amo_sc_ok;

    assign amo_old_word = cm_addr_r[2] ? bank_b_q[cm_bank_r][63:32] : bank_b_q[cm_bank_r][31:0];
    assign amo_sc_ok    = res_valid[cm_owner] && (res_line[cm_owner] == cm_addr_r[31:4]);
    assign amo_new_word = (cm_amo_r == AMO_SC) ? cm_wdata_r : calc_amo(cm_amo_r, amo_old_word, cm_wdata_r);

    always_comb begin
        logic [31:0] loff;
        logic [BANK_W-1:0] pb;
        logic [BANK_ADDR_W-1:0] pa;
        loff = 32'd0;
        pb   = '0;
        pa   = '0;
        bank_b_we = '0;
        for (int b = 0; b < NUM_BANKS; b++) begin
            bank_b_addr[b]  = dbg_addr[1 + BANK_W + BANK_ADDR_W - 1 : 1 + BANK_W];
            bank_b_wdata[b] = {dbg_data_in, dbg_data_in};
            bank_b_wmask[b] = dbg_addr[0] ? 8'hF0 : 8'h0F;
        end

        if (dbg_wr_sel) begin
            bank_b_we[dbg_addr[1 + BANK_W - 1 : 1]] = 1'b1;
        end
        else if (cm_state == CM_AMO_EXEC) begin
            bank_b_addr[cm_bank_r]  = cm_baddr_r;
            bank_b_wdata[cm_bank_r] = cm_addr_r[2] ? {amo_new_word, 32'd0} : {32'd0, amo_new_word};
            bank_b_wmask[cm_bank_r] = cm_addr_r[2] ? 8'hF0 : 8'h0F;
            if ((cm_amo_r == AMO_SC && amo_sc_ok) || (cm_amo_r != AMO_LR && cm_amo_r != AMO_SC)) begin
                bank_b_we[cm_bank_r] = 1'b1;
            end
        end
        else if (cm_state == CM_IDLE && pick_hart) begin
            loff = apex_if.cm_addr[pick_h] - memory_map_pkg::RAM_BASE;
            pb   = loff[3 + BANK_W - 1 : 3];
            pa   = loff[3 + BANK_W + BANK_ADDR_W - 1 : 3 + BANK_W];
            bank_b_addr[pb]  = pa;
            bank_b_wdata[pb] = apex_if.cm_wdata[pick_h];
            bank_b_wmask[pb] = apex_if.cm_mask[pick_h];
            if (apex_if.cm_cmd[pick_h] == COMMIT_WRITE) begin
                bank_b_we[pb] = 1'b1;
            end
        end
        else if (cm_state == CM_IDLE && pick_ext) begin
            pb = ramif.address[3 + BANK_W - 1 : 3];
            pa = ramif.address[3 + BANK_W + BANK_ADDR_W - 1 : 3 + BANK_W];
            bank_b_addr[pb]  = pa;
            bank_b_wdata[pb] = ramif.write_data;
            bank_b_wmask[pb] = ramif.byte_enable;
            if (ext_is_wr) begin
                bank_b_we[pb] = 1'b1;
            end
        end
    end

    // Capture debug read control registers (memory array itself lives inside g_bank generate).
    always_ff @(posedge clk) begin
        dbg_hi_r   <= dbg_addr[0];
        dbg_ok_r   <= dbg_addr_ok;
        dbg_bank_r <= dbg_addr[1 + BANK_W - 1 : 1];
    end

    assign dbg_data_out = dbg_ok_r ? (dbg_hi_r ? bank_b_q[dbg_bank_r][63:32] : bank_b_q[dbg_bank_r][31:0]) : 32'd0;

    assign ramif.complete  = !reset_active && (ext_resp_v_r || (cm_state == CM_EXT_READ));
    assign ramif.error     = !reset_active && ext_resp_err_r;
    assign ramif.read_data = !reset_active ? ((cm_state == CM_EXT_READ) ? bank_b_q[ext_bank_r] : (ext_resp_v_r ? ext_resp_data_r : {BAD, BAD})) : {BAD, BAD};

    // Commit FSM + reservation table + snoop invalidation broadcast
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            cm_state            <= CM_IDLE;
            cm_rr               <= '0;
            cm_owner            <= '0;
            cm_bank_r           <= '0;
            cm_baddr_r          <= '0;
            cm_addr_r           <= 32'd0;
            cm_wdata_r          <= 32'd0;
            cm_amo_r            <= AMO_NONE;
            res_valid           <= '0;
            apex_if.cm_ack      <= '0;
            apex_if.cm_rdata    <= '0;
            apex_if.inv_valid   <= 1'b0;
            apex_if.inv_addr    <= 32'd0;
            apex_if.inv_src_hart <= 8'd0;
            apex_if.inv_from_ext <= 1'b0;
            apex_if.inv_wdata   <= 64'd0;
            apex_if.inv_mask    <= 8'd0;
            ext_resp_v_r        <= 1'b0;
            ext_resp_err_r      <= 1'b0;
            ext_resp_data_r     <= 64'd0;
            ext_bank_r          <= '0;
            for (int h = 0; h < NUM_HARTS; h++) begin
                res_line[h] <= '0;
            end
        end
        else begin
            apex_if.cm_ack    <= '0;
            apex_if.inv_valid <= 1'b0;
            ext_resp_v_r      <= 1'b0;
            ext_resp_err_r    <= 1'b0;

            case (cm_state)
                CM_IDLE: begin
                    if (pick_hart) begin
                        logic [31:0] loff;
                        cm_rr    <= HART_W'((int'(pick_h) + 1) % NUM_HARTS);
                        cm_owner <= pick_h;
                        loff     = apex_if.cm_addr[pick_h] - memory_map_pkg::RAM_BASE;

                        if (apex_if.cm_cmd[pick_h] == COMMIT_WRITE) begin
                            apex_if.cm_ack[pick_h] <= 1'b1;
                            apex_if.inv_valid      <= 1'b1;
                            apex_if.inv_addr       <= apex_if.cm_addr[pick_h];
                            apex_if.inv_src_hart   <= 8'(pick_h);
                            apex_if.inv_from_ext   <= 1'b0;
                            apex_if.inv_wdata      <= apex_if.cm_wdata[pick_h];
                            apex_if.inv_mask       <= apex_if.cm_mask[pick_h];
                            // Clear any reservation matching this line
                            for (int h = 0; h < NUM_HARTS; h++) begin
                                if (res_valid[h] && res_line[h] == apex_if.cm_addr[pick_h][31:4]) begin
                                    res_valid[h] <= 1'b0;
                                end
                            end
                        end
                        else begin
                            // COMMIT_ATOMIC: read beat into bank_b_q, execute next cycle
                            cm_bank_r  <= loff[3 + BANK_W - 1 : 3];
                            cm_baddr_r <= loff[3 + BANK_W + BANK_ADDR_W - 1 : 3 + BANK_W];
                            cm_addr_r  <= apex_if.cm_addr[pick_h];
                            cm_wdata_r <= apex_if.cm_wdata[pick_h][31:0];
                            cm_amo_r   <= apex_if.cm_amo_op[pick_h];
                            cm_state   <= CM_AMO_EXEC;
                        end
                    end
                    else if (pick_ext) begin
                        ext_bank_r <= ramif.address[3 + BANK_W - 1 : 3];
                        if (ext_is_wr) begin
                            // Delay external write completion 1 cycle to match ram.sv bus latency.
                            cm_state             <= CM_EXT_WRITE;
                            apex_if.inv_valid    <= 1'b1;
                            apex_if.inv_addr     <= memory_map_pkg::RAM_BASE + ramif.address;
                            apex_if.inv_src_hart <= 8'd0;
                            apex_if.inv_from_ext <= 1'b1;
                            apex_if.inv_wdata    <= ramif.write_data;
                            apex_if.inv_mask     <= ramif.byte_enable;
                            for (int h = 0; h < NUM_HARTS; h++) begin
                                if (res_valid[h] && res_line[h] == (memory_map_pkg::RAM_BASE + ramif.address) >> 4) begin
                                    res_valid[h] <= 1'b0;
                                end
                            end
                        end
                        else begin
                            cm_state <= CM_EXT_READ;
                        end
                    end
                    else if (!reset_active && ramif.valid) begin
                        ext_resp_v_r   <= 1'b1;
                        ext_resp_err_r <= 1'b1;
                    end
                end

                CM_AMO_EXEC: begin
                    apex_if.cm_ack[cm_owner] <= 1'b1;
                    cm_state                 <= CM_IDLE;

                    if (cm_amo_r == AMO_LR) begin
                        apex_if.cm_rdata[cm_owner] <= amo_old_word;
                        res_valid[cm_owner]        <= 1'b1;
                        res_line[cm_owner]         <= cm_addr_r[31:4];
                    end
                    else if (cm_amo_r == AMO_SC) begin
                        apex_if.cm_rdata[cm_owner] <= amo_sc_ok ? 32'd0 : 32'd1;
                        res_valid[cm_owner]        <= 1'b0;
                        if (amo_sc_ok) begin
                            apex_if.inv_valid    <= 1'b1;
                            apex_if.inv_addr     <= cm_addr_r;
                            apex_if.inv_src_hart <= 8'(cm_owner);
                            apex_if.inv_from_ext <= 1'b1; // invalidate ALL harts incl owner (simpler & safe)
                            apex_if.inv_wdata    <= cm_addr_r[2] ? {amo_new_word, 32'd0} : {32'd0, amo_new_word};
                            apex_if.inv_mask     <= cm_addr_r[2] ? 8'hF0 : 8'h0F;
                            for (int h = 0; h < NUM_HARTS; h++) begin
                                if (res_valid[h] && res_line[h] == cm_addr_r[31:4]) begin
                                    res_valid[h] <= 1'b0;
                                end
                            end
                        end
                    end
                    else begin
                        apex_if.cm_rdata[cm_owner] <= amo_old_word;
                        apex_if.inv_valid          <= 1'b1;
                        apex_if.inv_addr           <= cm_addr_r;
                        apex_if.inv_src_hart       <= 8'(cm_owner);
                        apex_if.inv_from_ext       <= 1'b1; // invalidate ALL harts incl owner
                        apex_if.inv_wdata          <= cm_addr_r[2] ? {amo_new_word, 32'd0} : {32'd0, amo_new_word};
                        apex_if.inv_mask           <= cm_addr_r[2] ? 8'hF0 : 8'h0F;
                        for (int h = 0; h < NUM_HARTS; h++) begin
                            if (res_valid[h] && res_line[h] == cm_addr_r[31:4]) begin
                                res_valid[h] <= 1'b0;
                            end
                        end
                    end
                end

                CM_EXT_READ: begin
                    cm_state <= CM_IDLE;
                end

                CM_EXT_WRITE: begin
                    ext_resp_v_r <= 1'b1;
                    cm_state     <= CM_IDLE;
                end

                default: cm_state <= CM_IDLE;
            endcase
        end
    end

`ifndef SYNTHESIS
    // Simulation helpers matching Prism's ram.sv contract
    function automatic word_t inspect_word(input int unsigned word_address);
        int beat_idx;
        int bank_idx;
        int row_idx;
        logic [63:0] v;
        beat_idx = word_address >> 1;
        bank_idx = beat_idx % NUM_BANKS;
        row_idx  = beat_idx / NUM_BANKS;
        case (bank_idx)
            0: v = {g_bank[0].g_byte[7].mem[row_idx], g_bank[0].g_byte[6].mem[row_idx],
                    g_bank[0].g_byte[5].mem[row_idx], g_bank[0].g_byte[4].mem[row_idx],
                    g_bank[0].g_byte[3].mem[row_idx], g_bank[0].g_byte[2].mem[row_idx],
                    g_bank[0].g_byte[1].mem[row_idx], g_bank[0].g_byte[0].mem[row_idx]};
            1: v = {g_bank[1].g_byte[7].mem[row_idx], g_bank[1].g_byte[6].mem[row_idx],
                    g_bank[1].g_byte[5].mem[row_idx], g_bank[1].g_byte[4].mem[row_idx],
                    g_bank[1].g_byte[3].mem[row_idx], g_bank[1].g_byte[2].mem[row_idx],
                    g_bank[1].g_byte[1].mem[row_idx], g_bank[1].g_byte[0].mem[row_idx]};
            2: v = {g_bank[2].g_byte[7].mem[row_idx], g_bank[2].g_byte[6].mem[row_idx],
                    g_bank[2].g_byte[5].mem[row_idx], g_bank[2].g_byte[4].mem[row_idx],
                    g_bank[2].g_byte[3].mem[row_idx], g_bank[2].g_byte[2].mem[row_idx],
                    g_bank[2].g_byte[1].mem[row_idx], g_bank[2].g_byte[0].mem[row_idx]};
            default: v = {g_bank[3].g_byte[7].mem[row_idx], g_bank[3].g_byte[6].mem[row_idx],
                          g_bank[3].g_byte[5].mem[row_idx], g_bank[3].g_byte[4].mem[row_idx],
                          g_bank[3].g_byte[3].mem[row_idx], g_bank[3].g_byte[2].mem[row_idx],
                          g_bank[3].g_byte[1].mem[row_idx], g_bank[3].g_byte[0].mem[row_idx]};
        endcase
        return word_address[0] ? v[63:32] : v[31:0];
    endfunction

    task automatic poke_word(input int unsigned word_address, input word_t value);
        int beat_idx;
        int bank_idx;
        int row_idx;
        beat_idx = word_address >> 1;
        bank_idx = beat_idx % NUM_BANKS;
        row_idx  = beat_idx / NUM_BANKS;
        case (bank_idx)
            0: begin
                if (word_address[0]) begin
                    g_bank[0].g_byte[4].mem[row_idx] = value[7:0];
                    g_bank[0].g_byte[5].mem[row_idx] = value[15:8];
                    g_bank[0].g_byte[6].mem[row_idx] = value[23:16];
                    g_bank[0].g_byte[7].mem[row_idx] = value[31:24];
                end
                else begin
                    g_bank[0].g_byte[0].mem[row_idx] = value[7:0];
                    g_bank[0].g_byte[1].mem[row_idx] = value[15:8];
                    g_bank[0].g_byte[2].mem[row_idx] = value[23:16];
                    g_bank[0].g_byte[3].mem[row_idx] = value[31:24];
                end
            end
            1: begin
                if (word_address[0]) begin
                    g_bank[1].g_byte[4].mem[row_idx] = value[7:0];
                    g_bank[1].g_byte[5].mem[row_idx] = value[15:8];
                    g_bank[1].g_byte[6].mem[row_idx] = value[23:16];
                    g_bank[1].g_byte[7].mem[row_idx] = value[31:24];
                end
                else begin
                    g_bank[1].g_byte[0].mem[row_idx] = value[7:0];
                    g_bank[1].g_byte[1].mem[row_idx] = value[15:8];
                    g_bank[1].g_byte[2].mem[row_idx] = value[23:16];
                    g_bank[1].g_byte[3].mem[row_idx] = value[31:24];
                end
            end
            2: begin
                if (word_address[0]) begin
                    g_bank[2].g_byte[4].mem[row_idx] = value[7:0];
                    g_bank[2].g_byte[5].mem[row_idx] = value[15:8];
                    g_bank[2].g_byte[6].mem[row_idx] = value[23:16];
                    g_bank[2].g_byte[7].mem[row_idx] = value[31:24];
                end
                else begin
                    g_bank[2].g_byte[0].mem[row_idx] = value[7:0];
                    g_bank[2].g_byte[1].mem[row_idx] = value[15:8];
                    g_bank[2].g_byte[2].mem[row_idx] = value[23:16];
                    g_bank[2].g_byte[3].mem[row_idx] = value[31:24];
                end
            end
            default: begin
                if (word_address[0]) begin
                    g_bank[3].g_byte[4].mem[row_idx] = value[7:0];
                    g_bank[3].g_byte[5].mem[row_idx] = value[15:8];
                    g_bank[3].g_byte[6].mem[row_idx] = value[23:16];
                    g_bank[3].g_byte[7].mem[row_idx] = value[31:24];
                end
                else begin
                    g_bank[3].g_byte[0].mem[row_idx] = value[7:0];
                    g_bank[3].g_byte[1].mem[row_idx] = value[15:8];
                    g_bank[3].g_byte[2].mem[row_idx] = value[23:16];
                    g_bank[3].g_byte[3].mem[row_idx] = value[31:24];
                end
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
endmodule
`endif
