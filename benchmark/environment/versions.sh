# What build_image.sh puts in the image.
UBUNTU_URL=https://cdimage.ubuntu.com/ubuntu-base/releases/24.04/release/ubuntu-base-24.04.5-base-amd64.tar.gz
UBUNTU_SHA256=e77b6f10c2590cef872b33ee9f635a0e3fd1f57fb074c0e52b5c7f56147a0c86
# Prism's needs (make, g++-13, verilator 5.020, python3), the libraries Vivado
# loads in batch mode, and ordinary command-line tools.
PACKAGES="make gcc-13 g++-13 gcc g++ verilator python3 python3-venv tcl git ca-certificates ccache device-tree-compiler
  libtinfo6 libncurses6 libx11-6 libxext6 libxrender1 libxtst6 libxi6 libfreetype6 fontconfig libglib2.0-0t64 libpixman-1-0 libunwind8 libelf1t64 locales
  patchelf curl jq ripgrep less file procps psmisc xz-utils unzip zip bzip2 bc patch diffutils time vim-tiny rsync"
PLATFORMIO_VERSION=6.1.18 # the version Prism's CI tests
PYSERIAL_VERSION=3.5
SCONS_VERSION=4.40801.0 # the version PlatformIO 6.1.18 asks for
GCC_DIR=${GCC_DIR:-$HOME/.local/xpack-riscv-none-elf-gcc-15.2.0-1}
SPIKE_DIR=${SPIKE_DIR:-$HOME/.local/spike-982f078e}
SNIPPY_DIR=${SNIPPY_DIR:-$HOME/.local/snippy-3.0} # llvm-snippy, a generator of random programs
CLAUDE_BIN=${CLAUDE_BIN:-$HOME/.local/share/claude/versions/2.1.355}
ANTIGRAVITY_BIN=${ANTIGRAVITY_BIN:-$HOME/.local/bin/antigravity} # 1.6.4
CODEX_DIR=${CODEX_DIR:-$HOME/.local/lib/node_modules/@openai/codex/node_modules/@openai/codex-linux-x64/vendor/x86_64-unknown-linux-musl}
OPENCODE_BIN=${OPENCODE_BIN:-$HOME/.local/lib/node_modules/opencode-ai/bin/opencode.exe} # 1.19.6
PI_URL=https://github.com/earendil-works/pi/releases/download/v1.11.0/pi-linux-x64.tar.gz
PI_SHA256=347e2f9f2a33eca08b60587e227ea9262772bf1f344708a9b7fc31f7d2bcb6ba
VIVADO_DIR=${VIVADO_DIR:-/tools/Xilinx/2025.2} # mounted read-only at the same path
