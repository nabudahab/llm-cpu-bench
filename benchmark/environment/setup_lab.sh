#!/bin/bash
# Set up the folder that official runs are started from, or repair it. Safe to repeat.
#   setup_lab.sh [FOLDER]     default: $BENCH_LAB_DIR or ~/bench-lab
# It takes the committed state of this repository, and copies what is slow or
# impossible to rebuild from the folder that this script is in: the container
# image, the starting folders and the scored reference systems. When run from
# FOLDER itself, for example after copying FOLDER to another machine, it unpacks
# the saved image. Needs bwrap, git, squashfs-tools, and the compute command.
set -euo pipefail
source=$(dirname "$(dirname "$(realpath "$0")")")
default=${BENCH_LAB_DIR:-$HOME/bench-lab}
[ ! -f "$source/../image/rootfs.sqsh" ] || default=$source/..
lab=$(realpath -m "${1:-$default}")
here=$lab/benchmark/environment
mkdir -p "$lab/rounds" "$lab/image"
if [ "$source" != "$lab/benchmark" ]; then
    [ -d "$lab/benchmark" ] || git clone -q "$source" "$lab/benchmark"
    [ -z "$(git -C "$lab/benchmark" status --porcelain)" ] || { echo "$lab/benchmark has changes" >&2; exit 1; }
    git -C "$lab/benchmark" pull -q --ff-only "$source" main
    runs=$source/../bench-runs
    for pair in cpu:reference codesign:codesign-reference; do
        [ -d "$lab/reference/${pair%%:*}" ] || { mkdir -p "$lab/reference"; cp -a "$runs/${pair##*:}" "$lab/reference/${pair%%:*}"; }
    done
    if ! cmp -s "$source/environment/image/job.sha256" "$lab/image/job.sha256"; then
        rm -f "$lab"/image/*
        mksquashfs "$source/environment/image/rootfs" "$lab/image/rootfs.sqsh" -comp zstd -all-root -no-progress -quiet
        rm -rf "$here/image"; mkdir "$here/image"
        # Both folders share the files of one image where they can. build_image.sh replaces a program or library and never writes into the old one.
        cp -al "$source/environment/image/rootfs" "$here/image/rootfs" 2>/dev/null || { rm -rf "$here/image/rootfs"; cp -a "$source/environment/image/rootfs" "$here/image/"; }
        for folder in "$lab/image" "$here/image"; do
            cp "$source"/environment/image/{job.sha256,agents.json,packages.txt} "$folder/"
            cp -l "$source/environment/image/job.sqsh" "$folder/" 2>/dev/null || cp "$source/environment/image/job.sqsh" "$folder/"
        done
    fi
    for track in start start-codesign; do
        rm -rf "${here:?}/$track"; cp -a "$source/environment/$track" "$here/$track"
    done
fi
if [ ! -d "$here/image/rootfs" ]; then
    mkdir -p "$here/image"
    unsquashfs -q -no-progress -d "$here/image/rootfs" "$lab/image/rootfs.sqsh"
    cp "$lab"/image/{job.sqsh,job.sha256,agents.json,packages.txt} "$here/image/"
fi
ln -sfn benchmark/environment/lab.py "$lab/bench"
ln -sfn benchmark/environment/setup_lab.sh "$lab/setup.sh"
echo "$lab: ready at commit $(git -C "$lab/benchmark" rev-parse --short HEAD)"
