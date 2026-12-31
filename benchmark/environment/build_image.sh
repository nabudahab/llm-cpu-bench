#!/bin/bash
# Build the root filesystem that contestant runs use, in image/rootfs.
# It starts from the Ubuntu base release and adds packages from Ubuntu's archive,
# PlatformIO from PyPI, and the GCC, Spike and agent programs named below.
# Nothing else is copied from this machine. Vivado stays outside the image
# and is mounted read-only by run.py. Needs bwrap and a network connection.
#
# build_image.sh agents   only replaces the agent programs in the finished image,
# after a change to their versions in versions.sh. Do it between runs, not during one.
# build_image.sh job      only replaces our own commands in the finished image and
# makes job.sqsh again: the image without the agent programs, for the cloud machines.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
. "$here/versions.sh"
image=$here/image root=$here/image/rootfs.new
downloads=$image/downloads
mkdir -p "$downloads"

fetch() { # url sha256 file
    [ -f "$downloads/$3" ] || curl --retry 3 -fsSL "$1" -o "$downloads/$3"
    echo "$2  $downloads/$3" | sha256sum -c --quiet
}

install_agents() { # root
    mkdir -p "$1/opt/agents"
    install -m 755 "$CLAUDE_BIN" "$1/opt/agents/claude"
    install -m 755 "$ANTIGRAVITY_BIN" "$1/opt/agents/antigravity"
    install -m 755 "$OPENCODE_BIN" "$1/opt/agents/opencode"
    rm -rf "$1/opt/agents/codex" "$1/opt/agents/pi"
    cp -aL "$CODEX_DIR" "$1/opt/agents/codex"
    fetch "$PI_URL" "$PI_SHA256" "pi-$PI_SHA256.tar.gz"
    tar -C "$1/opt/agents" --no-same-owner -xzf "$downloads/pi-$PI_SHA256.tar.gz"
    for name in claude antigravity opencode pi/pi; do ln -sfn "/opt/agents/$name" "$1/usr/local/bin/$(basename "$name")"; done
    install -m 755 "$here/container/codex" "$1/usr/local/bin/"
    install -m 755 "$here/container/api_bridge.py" "$1/opt/agents/"
}
install_commands() { # root
    mkdir -p "$1/opt/snippy/bin"
    for name in llvm-snippy ld.lld; do
        cmp -s "$SNIPPY_DIR/bin/$name" "$image/snippy/$name" || { mkdir -p "$image/snippy"; cp "$SNIPPY_DIR/bin/$name" "$image/snippy/"; }
        rm -f "$1/opt/snippy/bin/$name" # the file may be shared with the folder for official runs
        strip -p -o "$1/opt/snippy/bin/$name" "$image/snippy/$name"
    done
    # Its linker needs XML libraries of Ubuntu 24.04 that nothing else in the image uses.
    mkdir -p "$1/opt/snippy/lib"
    for name in libxml2.so.2 libicuuc.so.74 libicudata.so.74 liblzma.so.5; do
        [ -f "$image/snippy/$name" ] || cp -L "/usr/lib/x86_64-linux-gnu/$name" "$image/snippy/"
        install -p -m 644 "$image/snippy/$name" "$1/opt/snippy/lib/"
    done
    bwrap --bind "$1" / --dev /dev --proc /proc patchelf --force-rpath --set-rpath '$ORIGIN/../lib' /opt/snippy/bin/ld.lld
    ln -sfn /opt/snippy/bin/llvm-snippy "$1/usr/local/bin/llvm-snippy"
    install -m 755 "$here/container/vivado" "$here/container/compute" "$1/usr/local/bin/"
}
job_image() {
    # It is sent to every cloud machine, so it holds only what a job needs. The RISC-V GCC is the
    # machines' own copy of the same release; container/job.py compares its compiler with opt/riscv-gcc.sha256.
    # Equal contents give an equal file, so that a machine does not get the same image twice.
    (cd "$image/rootfs/opt/riscv-gcc" && sha256sum bin/riscv-none-elf-{gcc,as,ld} libexec/gcc/riscv-none-elf/15.2.0/{cc1,cc1plus}) > "$image/rootfs/opt/riscv-gcc.sha256"
    touch -h -d @0 "$image"/rootfs/{opt,opt/riscv-gcc.sha256,opt/snippy,opt/snippy/bin,opt/snippy/bin/ld.lld,opt/snippy/lib,usr/local/bin,usr/local/bin/{vivado,llvm-snippy}}
    (cd "$image/rootfs" && mksquashfs . "$image/job.sqsh.new" -comp zstd -Xcompression-level 19 -b 1M -all-root -mkfs-time 0 -no-progress -quiet \
        -noappend -wildcards -e opt/agents 'opt/riscv-gcc/*' usr/local/bin/compute usr/share/{doc,man} 'var/cache/*' 'usr/bin/*lto-dump*' \
        usr/bin/verilator_bin_dbg 'usr/libexec/gcc/x86_64-linux-gnu/13/lto1')
    mv "$image/job.sqsh.new" "$image/job.sqsh"
    sha256sum "$image/job.sqsh" | cut -d' ' -f1 > "$image/job.sha256"
}
record_agents() { # agents.json: the version that each agent program reports
    for name in claude codex antigravity opencode pi; do
        printf '%s\t%s\n' "$name" "$(bwrap --ro-bind "$image/rootfs" / --dev /dev --proc /proc --tmpfs /tmp --tmpfs /home/agent --unshare-all \
            --clearenv --setenv PATH /usr/local/bin:/usr/bin:/bin --setenv HOME /home/agent "$name" --version 2>&1 | tail -1)"
    done | python3 -c 'import json, sys; print(json.dumps(dict(line.rstrip("\n").split("\t", 1) for line in sys.stdin), indent=1))' > "$image/agents.json"
}
if [ "${1:-}" = agents ]; then install_agents "$image/rootfs"; record_agents; exit; fi
if [ "${1:-}" = job ]; then install_commands "$image/rootfs"; job_image; record_agents; exit; fi

rm -rf "$root"; mkdir -p "$root"
fetch "$UBUNTU_URL" "$UBUNTU_SHA256" ubuntu-base.tar.gz
tar -C "$root" --no-same-owner --exclude='dev/*' -xzf "$downloads/ubuntu-base.tar.gz"

# The build runs in a user namespace that has one user, shown as root inside, so
# giving a file to any other user fails. Packages only need the attempt to
# succeed: this library, preloaded during the build, accepts and ignores it.
cat > "$downloads/chown.c" <<'C'
#include <sys/types.h>
int chown(const char *p, uid_t u, gid_t g) { return 0; }
int lchown(const char *p, uid_t u, gid_t g) { return 0; }
int fchown(int f, uid_t u, gid_t g) { return 0; }
int fchownat(int d, const char *p, uid_t u, gid_t g, int f) { return 0; }
C
gcc -shared -fPIC -o "$root/usr/lib/ignore-chown.so" "$downloads/chown.c"
echo /usr/lib/ignore-chown.so > "$root/etc/ld.so.preload"

inside() { # run as root in the image, with the network
    bwrap --bind "$root" / --dev /dev --proc /proc --tmpfs /tmp --ro-bind /etc/resolv.conf /etc/resolv.conf \
        --unshare-user --uid 0 --gid 0 --unshare-pid --unshare-uts --hostname image --clearenv \
        --setenv PATH /usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin --setenv HOME /root --setenv LC_ALL C.UTF-8 \
        --setenv DEBIAN_FRONTEND noninteractive "$@"
}
rm -f "$root/etc/resolv.conf"; touch "$root/etc/resolv.conf"
echo 'APT::Sandbox::User "root";' > "$root/etc/apt/apt.conf.d/10-single-user"
# shellcheck disable=SC2086
inside bash -c "apt-get -qq update && apt-get -qq install -y --no-install-recommends $(echo $PACKAGES)" \
    > "$image/packages.log" 2>&1 || { tail -30 "$image/packages.log"; exit 1; }
inside bash -c "rm -rf /var/lib/apt/lists/* /var/cache/apt/archives/*.deb; ldconfig; locale-gen en_US.UTF-8 >/dev/null"

inside bash -c "python3 -m venv /opt/platformio && /opt/platformio/bin/pip -q install --no-cache-dir platformio==$PLATFORMIO_VERSION pyserial==$PYSERIAL_VERSION"
ln -sfn /opt/platformio/bin/pio "$root/usr/local/bin/pio"

cp -a "$GCC_DIR" "$root/opt/riscv-gcc"
cp -a "$SPIKE_DIR" "$root/opt/spike"
grep -rIl "$HOME" "$root/opt/riscv-gcc" "$root/opt/spike" 2>/dev/null | xargs -r sed -i "s|$SPIKE_DIR|/opt/spike|g; s|$GCC_DIR|/opt/riscv-gcc|g"
echo /opt/spike/lib > "$root/etc/ld.so.conf.d/spike.conf"
inside ldconfig
inside bash -c 'for f in /opt/spike/bin/* /opt/spike/lib/*.so; do patchelf --remove-rpath "$f" 2>/dev/null || true; done'
for name in spike spike-dasm elf2hex; do ln -sfn /opt/spike/bin/$name "$root/usr/local/bin/$name"; done
for tool in "$root"/opt/riscv-gcc/bin/riscv-none-elf-*; do ln -sfn "/opt/riscv-gcc/bin/$(basename "$tool")" "$root/usr/local/bin/"; done

install_agents "$root"
install_commands "$root"

# PlatformIO downloads its SCons package on first use; runs have no network.
inside env PLATFORMIO_CORE_DIR=/opt/platformio-home pio pkg install -g -t "platformio/tool-scons@$SCONS_VERSION" >> "$image/packages.log" 2>&1

echo "agent:x:1000:1000:agent:/home/agent:/bin/bash" >> "$root/etc/passwd"
echo "agent:x:1000:" >> "$root/etc/group"
rm "$root/etc/ld.so.preload" "$root/usr/lib/ignore-chown.so"
mkdir -p "$root"/{eval/suite,eval/evaluator,eval/codesign,work/prism,home/agent,tools/Xilinx/2025.2,run}
inside dpkg-query -W > "$image/packages.txt"
if grep -rIl --exclude-dir=proc "$HOME" "$root"/{etc,opt/spike,opt/riscv-gcc,opt/platformio,home,root,usr/local} 2>/dev/null; then
    echo "the files above mention $HOME" >&2; exit 1
fi
rm -rf "$image/rootfs"; mv "$root" "$image/rootfs"
job_image
record_agents
du -sh "$image/rootfs"
