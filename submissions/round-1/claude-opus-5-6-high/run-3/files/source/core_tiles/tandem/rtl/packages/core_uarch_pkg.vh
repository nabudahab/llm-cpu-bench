`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH

// Instruction set of the Tandem core, which its RTL fixes.
package core_uarch_pkg;
    // MISA.A/D/F/I/M are bits 0/3/5/8/12. Zba, Zbb and Zbs together form B, bit 1.
    localparam logic [25:0] ISA_EXTENSIONS = (26'd1 << 0) | (26'd1 << 1) | (26'd1 << 3) | (26'd1 << 5) |
        (26'd1 << 8) | (26'd1 << 12);
    localparam string ISA_MARCH = "rv32imafdb_zicsr_zifencei_zicond_zba_zbb_zbs";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    localparam bit C_EXTENSION = 1'b0;
    // LR/SC reservation set: the word that LR reads. Spike comparison
    // reserves the same block.
    localparam int RESERVATION_BYTES = 4;
endpackage
`endif // CORE_UARCH_PKG_VH
