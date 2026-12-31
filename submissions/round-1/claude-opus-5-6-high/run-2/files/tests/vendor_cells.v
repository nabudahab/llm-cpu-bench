// Black boxes of the FPGA vendor's cells that synthesis RTL instantiates, so that Verilator
// can elaborate it. The ports and parameters are those that the supplied RTL connects.
/* verilator lint_off DECLFILENAME */

module RAMB18E1 #(
    parameter RAM_MODE = "TDP",
    parameter READ_WIDTH_A = 0,
    parameter WRITE_WIDTH_B = 0,
    parameter READ_WIDTH_B = 0,
    parameter WRITE_WIDTH_A = 0,
    parameter WRITE_MODE_A = "WRITE_FIRST",
    parameter WRITE_MODE_B = "WRITE_FIRST",
    parameter DOA_REG = 0,
    parameter DOB_REG = 0,
    parameter SIM_DEVICE = "7SERIES"
) (
    input CLKARDCLK,
    input ENARDEN,
    input [13:0] ADDRARDADDR,
    input REGCEAREGCE,
    input RSTRAMARSTRAM,
    input RSTREGARSTREG,
    input [1:0] WEA,
    input [15:0] DIADI,
    input [1:0] DIPADIP,
    output [15:0] DOADO,
    output [1:0] DOPADOP,
    input CLKBWRCLK,
    input ENBWREN,
    input [13:0] ADDRBWRADDR,
    input REGCEB,
    input RSTRAMB,
    input RSTREGB,
    input [3:0] WEBWE,
    input [15:0] DIBDI,
    input [1:0] DIPBDIP,
    output [15:0] DOBDO,
    output [1:0] DOPBDOP
);
endmodule

module RAMB36E1 #(
    parameter RAM_MODE = "TDP",
    parameter READ_WIDTH_A = 0,
    parameter WRITE_WIDTH_A = 0,
    parameter READ_WIDTH_B = 0,
    parameter WRITE_WIDTH_B = 0,
    parameter WRITE_MODE_A = "WRITE_FIRST",
    parameter WRITE_MODE_B = "WRITE_FIRST",
    parameter DOA_REG = 0,
    parameter DOB_REG = 0,
    parameter SIM_DEVICE = "7SERIES"
) (
    input CLKARDCLK,
    input ENARDEN,
    input [15:0] ADDRARDADDR,
    input REGCEAREGCE,
    input RSTRAMARSTRAM,
    input RSTREGARSTREG,
    input [3:0] WEA,
    input [31:0] DIADI,
    input [3:0] DIPADIP,
    output [31:0] DOADO,
    output [3:0] DOPADOP,
    input CLKBWRCLK,
    input ENBWREN,
    input [15:0] ADDRBWRADDR,
    input REGCEB,
    input RSTRAMB,
    input RSTREGB,
    input [7:0] WEBWE,
    input [31:0] DIBDI,
    input [3:0] DIPBDIP,
    output [31:0] DOBDO,
    output [3:0] DOPBDOP,
    input CASCADEINA,
    input CASCADEINB,
    input INJECTDBITERR,
    input INJECTSBITERR
);
endmodule
