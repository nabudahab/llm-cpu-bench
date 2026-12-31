#!/bin/bash
# Queue a build of one system in configs/ and print the job number.
#   reference/build.sh system_quad|system_hazard3 [STRATEGY...]
# suite/fmax.tcl places and routes it with the named strategies (default: all) and
# sets the fastest CPU clock that it meets. "compute fetch JOB DIRECTORY" then
# returns build.log, fmax.log, system.bit and routed.dcp.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
name=$1; shift
[ -f "$here/configs/$name.toml" ] || { echo "no configs/$name.toml" >&2; exit 1; }
mkdir -p "$here/prism/local"
cp "$here"/configs/*.toml "$here/prism/local/"
stage=$(mktemp -d); trap 'rm -rf "$stage"' EXIT
tar -C "$here/prism" --exclude=./build --exclude='./local/*/' --exclude=__pycache__ -cf "$stage/prism.tar" .
cp "$here/../suite/fmax.tcl" "$stage/"
cat > "$stage/job.sh" <<'J'
set -eo pipefail
name=$1; shift
mkdir prism && tar -C prism -xf prism.tar && cd prism
make synth "local/$name.toml" 2>&1 | tee "$COMPUTE_OUT/build.log"
checkpoint=$(find build/systems/"$name"-*/ -name post_synth.dcp | head -1)
vivado -mode batch -nojournal -source ../fmax.tcl -tclargs "$checkpoint" "$COMPUTE_OUT" "$@" 2>&1 | tee "$COMPUTE_OUT/fmax.log"
J
cd "$stage"
# The scheduler finds a machine with Vivado from the word in the command.
"$HOME/.local/bin/compute" submit --input prism.tar --input job.sh --input fmax.tcl --cpu 8 --ram 20 --queue fast --timeout 14400 \
    --project 'CPU benchmark' --about "$name at its fastest clock: ${*:-all strategies}" -- bash -c "vivado -version && bash job.sh $name $*"
