// Drive each Zba and Zbb encoding with x2 and, for binary forms, x3.
// Check EX forwarding, source selection and illegal-instruction traps when
// an extension is absent or a fixed immediate field has a reserved value.
// Run: make sim source/core_tiles/base/core.toml BENCH=control_tb
        import datapath_packets_pkg::*;

        control_if request();
        control dut(request);
        bit done;

        task automatic check(
            input word_t instruction,
            input bit enabled,
            input bit read_rs2,
            input bitmanip_op_t op
        );
            control_tb.bitmanip.request.instruction.raw = instruction;
            #1;
            if (enabled) begin
                assert (!control_tb.bitmanip.request.exception_valid &&
                    control_tb.bitmanip.request.control.bitmanip == op &&
                    control_tb.bitmanip.request.control.read_rs1 &&
                    control_tb.bitmanip.request.control.read_rs2 == read_rs2 &&
                    control_tb.bitmanip.request.control.writeback.source == BITMANIP_OUT &&
                    control_tb.bitmanip.request.control.writeback.mem_forwardable)
                else begin
                    $fatal(1, "Incorrect bit manipulation decode for %08x", instruction);
                end
            end
            else begin
                assert (control_tb.bitmanip.request.exception_valid &&
                    control_tb.bitmanip.request.exception_cause == trap_causes_pkg::ILLEGAL_INSTRUCTION[7:0] &&
                    control_tb.bitmanip.request.exception_mtval == instruction &&
                    control_tb.bitmanip.request.control == '0)
                else begin
                    $fatal(1, "Expected cleared controls and a decode exception for %08x", instruction);
                end
            end
        endtask

        initial begin
            check(32'h203120b3, ZBA_EXTENSION, 1, SH1ADD); // sh1add x1,x2,x3
            check(32'h203140b3, ZBA_EXTENSION, 1, SH2ADD); // sh2add x1,x2,x3
            check(32'h203160b3, ZBA_EXTENSION, 1, SH3ADD); // sh3add x1,x2,x3
            check(32'h403170b3, ZBB_EXTENSION, 1, ANDN); // andn x1,x2,x3
            check(32'h403160b3, ZBB_EXTENSION, 1, ORN); // orn x1,x2,x3
            check(32'h403140b3, ZBB_EXTENSION, 1, XNOR); // xnor x1,x2,x3
            check(32'h60011093, ZBB_EXTENSION, 0, CLZ); // clz x1,x2
            check(32'h60111093, ZBB_EXTENSION, 0, CTZ); // ctz x1,x2
            check(32'h60211093, ZBB_EXTENSION, 0, CPOP); // cpop x1,x2
            check(32'h60311093, 0, 0, BITMANIP_NONE); // reserved unary OP-IMM, imm=0x603
            check(32'h0a3140b3, ZBB_EXTENSION, 1, MIN); // min x1,x2,x3
            check(32'h0a3150b3, ZBB_EXTENSION, 1, MINU); // minu x1,x2,x3
            check(32'h0a3160b3, ZBB_EXTENSION, 1, MAX); // max x1,x2,x3
            check(32'h0a3170b3, ZBB_EXTENSION, 1, MAXU); // maxu x1,x2,x3
            check(32'h60411093, ZBB_EXTENSION, 0, SEXT_B); // sext.b x1,x2
            check(32'h60511093, ZBB_EXTENSION, 0, SEXT_H); // sext.h x1,x2
            check(32'h080140b3, ZBB_EXTENSION, 1, ZEXT_H); // zext.h x1,x2 (rs2=x0)
            check(32'h083140b3, 0, 0, BITMANIP_NONE); // OP with zext.h funct7/funct3 and rs2=x3
            check(32'h603110b3, ZBB_EXTENSION, 1, ROL); // rol x1,x2,x3
            check(32'h603150b3, ZBB_EXTENSION, 1, ROR); // ror x1,x2,x3
            check(32'h61f15093, ZBB_EXTENSION, 0, ROR); // rori x1,x2,31
            check(32'h28715093, ZBB_EXTENSION, 0, ORC_B); // orc.b x1,x2
            check(32'h69815093, ZBB_EXTENSION, 0, REV8); // rev8 x1,x2
            check(32'h6b815093, 0, 0, BITMANIP_NONE); // RV64 rev8 encoding
            done = 1;
        end
