#!/bin/bash
# Rebuild system.bit and routed.dcp in folder $1. Run it from the Prism directory.
SOC=configs/tandem.toml
SYSTEM=configs/tandem_system.toml

set -eu
out=$(realpath -m "$1")
name=$(sed -n 's/^name = "\(.*\)".*/\1/p' "$SYSTEM" | head -1)
make check "$SOC"
make synth "$SYSTEM"
checkpoint=$(find build/systems/"$name"-*/ -name post_synth.dcp -printf '%T@ %p\n' | sort -n | tail -1 | cut -d' ' -f2-)

# practice/fmax.tcl places with the strategy "explore". The SPI's return path has
# little slack, so its clock and capture registers are held beside the pads of JA.
script=$(mktemp --suffix=.tcl)
cat > "$script" <<'TCL'
rename place_design tool_place_design
proc place_design {args} {
    create_pblock spi_pads
    add_cells_to_pblock [get_pblocks spi_pads] [get_cells -hier -filter {NAME =~ *soc_mcu_spi/sck_reg* || NAME =~ *soc_mcu_spi/segment_receive_reg*}]
    resize_pblock [get_pblocks spi_pads] -add {SLICE_X0Y110:SLICE_X11Y139}
    set_property IS_SOFT FALSE [get_pblocks spi_pads]
    tool_place_design {*}$args
}
source practice/fmax.tcl
TCL
vivado -mode batch -nojournal -source "$script" -tclargs "$checkpoint" "$out" explore
rm -f "$script"
