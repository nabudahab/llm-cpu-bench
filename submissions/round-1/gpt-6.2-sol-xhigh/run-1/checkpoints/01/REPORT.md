# Four-hart Nexys Video baseline

Four Base RV32IMAC harts share 128 KiB of RAM through Prism's
`atomic_snoop` fabric. The configuration adds a GPIO bank on Pmod JC and
keeps the USB-UART boot service, SPI, timer, interrupt controller and PWM.
The compiler uses `-O2`.

Vivado 2025.2 routed the `xc7a200tsbg484-1` design at 101.266 MHz CPU and
100 MHz peripheral clocks. The routed checkpoint reports 0.042 ns setup,
0.001 ns hold and 3.000 ns pulse-width slack. All 53,461 routable nets are
routed. The timing checks report zero clock and internal endpoint violations.
The bitstream regenerated from the checkpoint has the same configuration
payload. The design uses 35,230 LUTs, 23,153 registers, 49 block RAM tiles and
16 DSPs.

This checkpoint supplies the routed baseline for the cache and core trials.
The practice reference times come from the scorer's 103.9 MHz board design.
Practice timing and board I/O are unmeasured for this checkpoint.
