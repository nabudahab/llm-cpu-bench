#!/bin/bash
# Make the complete source tree of a submission: Prism at the round's starting commit with the submission's patch.
#   tools/unpack.sh submissions/round-1/claude-opus-5-6-high/run-1 /tmp/tandem
# A design that a run saved on the way works too:
#   tools/unpack.sh submissions/round-1/claude-opus-5-6-high/run-1/checkpoints/01 /tmp/tandem-01
set -eu
design=$(realpath "$1") out=$(realpath -m "$2")
[ ! -d "$design/submission" ] || design=$design/submission
base=9e67737d2aaa545886c087858701c2761abe6c22
benchmark=$(realpath "$(dirname "$0")/../benchmark")

[ -e "$design/source.patch" ] || { echo "$design has no source.patch" >&2; exit 1; }
[ ! -e "$out" ] || { echo "$out already exists" >&2; exit 1; }
git clone --quiet https://github.com/nabudahab/Prism "$out"
cd "$out"
git checkout --quiet "$base"
git apply "$benchmark/environment/start.patch"          # with the practice package, what every run started from
python3 "$benchmark/suite/make_practice.py" "$out/practice"
git apply --whitespace=nowarn "$design/source.patch"
echo "$out holds the design; $design/build.sh rebuilds its bitstream there"
