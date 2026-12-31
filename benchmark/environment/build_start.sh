#!/bin/bash
# Build the folder that every contestant run of one track is copied from: Prism
# at the benchmark's commit, without history, plus the track's practice package.
#   build_start.sh [cpu|codesign]     start/ or start-codesign/
# The codesign track also gets the simulation files in codesign/overlay/.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
track=${1:-cpu}
commit=9e67737d2aaa545886c087858701c2761abe6c22
prism=${PRISM:-$here/../reference/prism}
hazard3=source/core_tiles/hazard3/upstream
case $track in
    cpu) start=$here/start ;;
    codesign) start=$here/start-codesign ;;
    *) echo "unknown track $track" >&2; exit 1 ;;
esac
rm -rf "$start.new"; mkdir "$start.new"

export GIT_CONFIG_GLOBAL=/dev/null GIT_AUTHOR_NAME=bench GIT_AUTHOR_EMAIL=bench@localhost GIT_COMMITTER_NAME=bench \
    GIT_COMMITTER_EMAIL=bench@localhost GIT_AUTHOR_DATE='2026-01-01T00:00:00Z' GIT_COMMITTER_DATE='2026-01-01T00:00:00Z'
git -C "$prism" archive "$commit" | tar -C "$start.new" -xf -
# Test tools only, for systems with four harts: Prism's own later commit d0590d95,
# longer limits on host time, and a cap on the time spent measuring the output
# folder, which otherwise stops the comparison with Spike late in a full run.
[ "$track" != cpu ] || patch -s -d "$start.new" -p1 < "$here/start.patch"
[ "$track" = cpu ] || cp -r "$here/../codesign/overlay/." "$start.new"
cd "$start.new"
git init -q -b main

# Prism builds Hazard3 from the submodule commit in its index, so the submodule
# stays one. It holds one commit, no remote, and every file of the pinned commit
# except a README with benchmark results.
pin=$(git -C "$prism" rev-parse "$commit:$hazard3")
git init -q "$hazard3"
git -C "$hazard3" fetch -q --depth 1 "$(git -C "$prism/$hazard3" rev-parse --absolute-git-dir)" "$pin"
git -C "$hazard3" checkout -q --detach "$pin"
git -C "$hazard3" rm -q test/sim/embench/Readme.md
pin=$(git -C "$hazard3" commit-tree -m 'Hazard3 8af99293' "$(git -C "$hazard3" write-tree)")
git -C "$hazard3" checkout -q --detach "$pin"
rm -f "$hazard3"/.git/{FETCH_HEAD,ORIG_HEAD,shallow}
git -C "$hazard3" reflog expire --expire=now --all
git -C "$hazard3" gc -q --prune=now
git -c advice.addEmbeddedRepo=false add -A 2>/dev/null
git submodule absorbgitdirs "$hazard3" 2>/dev/null
[ "$(git ls-files -s "$hazard3")" = "160000 $pin 0	$hazard3" ]
git commit -q -m 'Prism 9e67737d'
git tag start
printf '/practice/\n/checkpoints/\n/submission/\n' >> .git/info/exclude
rm -rf .git/logs .git/hooks/*.sample

if [ "$track" = cpu ]; then
    python3 "$here/../suite/make_practice.py" "$start.new/practice"
else
    cp -r "$here/../codesign/practice" "$start.new/practice"
    rm -rf "$start.new/practice/__pycache__"
fi
[ -z "$(git status --porcelain)" ]
list=$here/../suite/programs/hidden.toml  # not published
if [ -e "$list" ]; then
    hidden=$(python3 -c 'import sys, tomllib; print("\n".join(tomllib.load(open(sys.argv[1], "rb"))))' "$list")
    if grep -rIiF -l "$hidden" . ; then echo "the files above name a hidden program" >&2; exit 1; fi
fi
if grep -rIl "$HOME" . ; then echo "the files above mention $HOME" >&2; exit 1; fi
rm -rf "$start"; mv "$start.new" "$start"
git -C "$start" log --oneline; du -sh "$start"
