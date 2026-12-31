`timescale 1ns/1ps
`include "tandem_pkg.vh"

// Predecoder on one encoding of each instruction format, with every register
// field set and with every one naming x0, against a table of expected classes; on
// encodings that must be illegal; and on transfers whose target leaves memory.
// Table columns: assembly class {lane0, lane1, special, late}, then the operands
// read and written {rs1, rs2, rs3, rd}, first in general, then when each names x0.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_predecoder_tb.sv
module tandem_predecoder_tb;
    import tandem_pkg::*;

    typedef struct {
        logic [31:0] instruction; // with register fields clear
        logic [3:0] group;
        logic [3:0] operands;
        logic [3:0] with_zero;
        string name;
    } entry_t;
    // rs1 = 9, rs2 = 10, rs3 = 11, rd = 12, for the operands that an entry has.
    localparam logic [31:0] RS1 = 32'd9 << 15;
    localparam logic [31:0] RS2 = 32'd10 << 20;
    localparam logic [31:0] RS3 = 32'd11 << 27;
    localparam logic [31:0] RD = 32'd12 << 7;
    entry_t entries [] = '{
        '{32'h12345037, 4'b0000, 4'b0001, 4'b0000, "lui"},
        '{32'h12345017, 4'b0000, 4'b0001, 4'b0000, "auipc"},
        '{32'h0080006f, 4'b0100, 4'b0001, 4'b0000, "jal"},
        '{32'h00400067, 4'b0100, 4'b1001, 4'b0000, "jalr"},
        '{32'h00000463, 4'b0101, 4'b1100, 4'b0000, "beq"},
        '{32'h00007463, 4'b0101, 4'b1100, 4'b0000, "bgeu"},
        '{32'h00402003, 4'b1000, 4'b1001, 4'b0000, "lw"},
        '{32'h00000003, 4'b1000, 4'b1001, 4'b0000, "lb"},
        '{32'h00005003, 4'b1000, 4'b1001, 4'b0000, "lhu"},
        '{32'h00002023, 4'b1001, 4'b1100, 4'b0000, "sw"},
        '{32'h00403007, 4'b1000, 4'b1001, 4'b0001, "fld"},
        '{32'h00002027, 4'b1000, 4'b1100, 4'b0100, "fsw"},
        '{32'h00500013, 4'b0001, 4'b1001, 4'b0000, "addi"},
        '{32'h00000033, 4'b0001, 4'b1101, 4'b0000, "add"},
        '{32'h40005033, 4'b0001, 4'b1101, 4'b0000, "sra"},
        '{32'h20006033, 4'b0001, 4'b1101, 4'b0000, "sh3add"},
        '{32'h48001033, 4'b0001, 4'b1101, 4'b0000, "bclr"},
        '{32'h02000033, 4'b0100, 4'b1101, 4'b0000, "mul"},
        '{32'h02007033, 4'b0100, 4'b1101, 4'b0000, "remu"},
        '{32'h0a004033, 4'b0000, 4'b1101, 4'b0000, "min"},
        '{32'h0e005033, 4'b0000, 4'b1101, 4'b0000, "czero.eqz"},
        '{32'h60001013, 4'b0100, 4'b1001, 4'b0000, "clz"},
        '{32'h60401013, 4'b0001, 4'b1001, 4'b0000, "sext.b"},
        '{32'h08004033, 4'b0001, 4'b1001, 4'b0000, "zext.h"},
        '{32'h0330000f, 4'b1000, 4'b0000, 4'b0000, "fence rw,rw"},
        '{32'h8330000f, 4'b0000, 4'b0000, 4'b0000, "fence.tso"},
        '{32'h0000100f, 4'b1000, 4'b0000, 4'b0000, "fence.i"},
        '{32'h30001073, 4'b1000, 4'b1001, 4'b0000, "csrrw"},
        '{32'h30005073, 4'b1000, 4'b0001, 4'b0000, "csrrwi"},
        '{32'h0000202f, 4'b1000, 4'b1101, 4'b0000, "amoadd.w"},
        '{32'h1000202f, 4'b1000, 4'b1001, 4'b0000, "lr.w"},
        '{32'h02000043, 4'b0110, 4'b1111, 4'b1111, "fmadd.d"},
        '{32'h02007053, 4'b0110, 4'b1011, 4'b1011, "fadd.d"}, // rs2 is read as the addend
        '{32'h12000053, 4'b0110, 4'b1101, 4'b1101, "fmul.d"},
        '{32'h5a000053, 4'b0110, 4'b1001, 4'b1001, "fsqrt.d"},
        '{32'h20001053, 4'b0100, 4'b1101, 4'b1101, "fsgnjn.s"},
        '{32'ha2002053, 4'b0100, 4'b1101, 4'b1100, "feq.d"},
        '{32'hc2001053, 4'b0110, 4'b1001, 4'b1000, "fcvt.w.d"},
        '{32'hd2000053, 4'b0111, 4'b1001, 4'b0001, "fcvt.d.w"},
        '{32'h42000053, 4'b0110, 4'b0011, 4'b0011, "fcvt.d.s"},
        '{32'he0001053, 4'b0100, 4'b1001, 4'b1000, "fclass.s"},
        '{32'hf0000053, 4'b0101, 4'b1001, 4'b0001, "fmv.w.x"}
    };
    // Reserved encodings and those of absent extensions.
    localparam logic [31:0] ILLEGAL [18] = '{
        32'h00000000, 32'hffffffff, 32'h00002063, 32'h00003003, 32'h00006003, 32'h00003023, 32'h00001007,
        32'h02001013, 32'h60301013, 32'h60601013, 32'h20000033, 32'h08104033, 32'h00200073, 32'h00004073,
        32'h1010202f, 32'h0000302f, 32'h06000053, 32'he2000053
    };
    logic [31:0] instruction;
    cpc_t address;
    predecoded_t predecoded;
    predecoded_t expected;
    tandem_predecoder DUT (.instruction(instruction), .address(address), .predecoded(predecoded));

    task automatic check(input string name);
        #1;
        if (predecoded !== expected) begin
            $fatal(1, "%s (%h) at %h: %b, expected %b", name, instruction, full_pc(address), predecoded, expected);
        end
    endtask

    function automatic predecoded_t classify(input logic [3:0] group, input logic [3:0] operands);
        predecoded_t result;
        {result.lane0, result.lane1, result.special, result.late} = group;
        {result.use1, result.use2, result.use3, result.write} = operands;
        return result;
    endfunction

    initial begin
        address = 17'h10100; // 0x80000400
        foreach (entries[i]) begin
            instruction = entries[i].instruction;
            expected = classify(entries[i].group, entries[i].with_zero);
            check(entries[i].name);
            if (entries[i].operands[3]) begin
                instruction = instruction | RS1;
            end
            // An operand in rs2's field: rs2 itself or the addend of an addition.
            if (entries[i].operands[2] || entries[i].name == "fadd.d") begin
                instruction = instruction | RS2;
            end
            if (entries[i].operands[0]) begin
                instruction = instruction | RD;
            end
            if (entries[i].name == "fmadd.d") begin
                instruction = instruction | RS3;
            end
            expected = classify(entries[i].group, entries[i].operands);
            check(entries[i].name);
        end
        expected = classify(4'b1010, 4'b0000);
        foreach (ILLEGAL[i]) begin
            instruction = ILLEGAL[i];
            check("illegal encoding");
        end
        // A dynamic rounding mode may be legal; modes 5 and 6 never are.
        instruction = 32'h02005053;
        check("fadd.d with rounding mode 5");
        // Branch and jal from the first RAM word to before it, and to a
        // halfword address, keep their operands for slow_unit.
        address = 17'h10000;
        instruction = 32'hfe000ee3 | RS1 | RS2; // beq -4
        expected = classify(4'b1010, 4'b1100);
        check("beq to below RAM");
        instruction = 32'hffdff06f | RD; // jal -4
        expected = classify(4'b1010, 4'b0001);
        check("jal to below RAM");
        address = 17'h10100;
        instruction = 32'h0020006f; // jal +2
        expected = classify(4'b1010, 4'b0000);
        check("jal to a halfword");
        $display("PASS tandem_predecoder_tb: %0d instructions, %0d illegal encodings", entries.size(), $size(ILLEGAL) + 1);
        $finish;
    end
endmodule
