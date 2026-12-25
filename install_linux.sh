#!/usr/bin/env bash

# Usage:  ./install_linux.sh [--cuda=auto|on|off] [--no-system-packages] [--no-udev] [--no-v1] [--no-v2] [--clean]
#   --cuda=auto   (default) use CUDA when the toolkit is installed, install the toolkit when an NVIDIA GPU is present and none is found
#   --cuda=on     CUDA is required: stop if it cannot be built
#   --cuda=off    never use CUDA
#   --no-system-packages   do not call apt / dnf / pacman (you installed the dependencies yourself)
#   --no-udev     do not install the udev rules / kernel module blacklist
#   --clean       delete ./.deps ./build ./dist first

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEPS="$ROOT/.deps"
PREFIX="$DEPS/install"
BUILD="$ROOT/build/linux"
DIST="$ROOT/dist/linux-$(uname -m)"
JOBS="$(nproc 2>/dev/null || echo 4)"

CUDA_MODE=auto
SYSTEM_PACKAGES=1
SETUP_UDEV=1
WANT_V1=1
WANT_V2=1
CLEAN=0

for arg in "$@"; do
    case "$arg" in
        --cuda=auto|--cuda=on|--cuda=off) CUDA_MODE="${arg#--cuda=}" ;;
        --no-system-packages) SYSTEM_PACKAGES=0 ;;
        --no-udev) SETUP_UDEV=0 ;;
        --no-v1) WANT_V1=0 ;;
        --no-v2) WANT_V2=0 ;;
        --clean) CLEAN=1 ;;
        -h|--help) sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "unknown option: $arg (try --help)" >&2; exit 2 ;;
    esac
done

log()  { printf '\n==> %s\n' "$*"; }
warn() { printf 'WARNING: %s\n' "$*" >&2; }
die()  { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

if [ "$(id -u)" -eq 0 ]; then SUDO=""; else SUDO="sudo"; fi

if [ "$CLEAN" -eq 1 ]; then
    log "Cleaning .deps, build and dist"
    rm -rf "$DEPS" "$ROOT/build" "$ROOT/dist"
fi
mkdir -p "$DEPS" "$PREFIX"

package_manager() {
    if command -v apt-get >/dev/null 2>&1; then echo apt
    elif command -v dnf >/dev/null 2>&1; then echo dnf
    elif command -v pacman >/dev/null 2>&1; then echo pacman
    else echo none
    fi
}

has_nvidia_gpu() {
    if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L >/dev/null 2>&1; then return 0; fi
    if command -v lspci >/dev/null 2>&1 && lspci 2>/dev/null | grep -qi 'nvidia'; then return 0; fi
    return 1
}

find_nvcc() {
    local candidate
    if command -v nvcc >/dev/null 2>&1; then command -v nvcc; return 0; fi
    for candidate in /usr/local/cuda/bin/nvcc /usr/lib/cuda/bin/nvcc /opt/cuda/bin/nvcc; do
        if [ -x "$candidate" ]; then echo "$candidate"; return 0; fi
    done
    return 1
}

install_system_packages() {
    local manager
    manager="$(package_manager)"
    log "Installing system packages ($manager)"
    case "$manager" in
        apt)
            $SUDO apt-get update
            $SUDO apt-get install -y build-essential cmake ninja-build git pkg-config \
                libusb-1.0-0-dev libturbojpeg0-dev libglfw3-dev libsdl2-dev zlib1g-dev libudev-dev \
                libgl1-mesa-dev opencl-headers ocl-icd-opencl-dev
            ;;
        dnf)
            $SUDO dnf install -y gcc-c++ make cmake ninja-build git pkgconf-pkg-config \
                libusb1-devel turbojpeg-devel glfw-devel SDL2-devel zlib-devel systemd-devel \
                mesa-libGL-devel opencl-headers ocl-icd-devel
            ;;
        pacman)
            $SUDO pacman -S --needed --noconfirm base-devel cmake ninja git pkgconf \
                libusb libjpeg-turbo glfw sdl2 zlib mesa opencl-headers ocl-icd
            ;;
        *)
            warn "No supported package manager found (apt, dnf, pacman). Install by hand: a C++17 compiler, cmake, ninja, git, pkg-config, libusb-1.0, turbojpeg, glfw3, SDL2, zlib (development packages). Continuing."
            ;;
    esac
}

install_cuda_toolkit() {
    local manager
    manager="$(package_manager)"
    log "Installing the CUDA toolkit ($manager)"
    case "$manager" in
        apt)
            if grep -qi 'pop' /etc/os-release 2>/dev/null; then
                $SUDO apt-get install -y system76-cuda-latest || $SUDO apt-get install -y nvidia-cuda-toolkit
            else
                $SUDO apt-get install -y nvidia-cuda-toolkit
            fi
            ;;
        pacman) $SUDO pacman -S --needed --noconfirm cuda ;;
        dnf)
            warn "Fedora needs NVIDIA's own repository for the CUDA toolkit: https://developer.nvidia.com/cuda-downloads (then run this script again)."
            ;;
        *) warn "Install the CUDA toolkit by hand (https://developer.nvidia.com/cuda-downloads)." ;;
    esac
}

GENERATOR=()
if command -v ninja >/dev/null 2>&1; then GENERATOR=(-G Ninja); fi

clone() {
    local url="$1" dir="$2"
    if [ -d "$dir/.git" ]; then
        git -C "$dir" pull --ff-only --quiet || warn "could not update $dir, using the copy that is there"
    else
        git clone --depth 1 "$url" "$dir"
    fi
}

LIBFREENECT_OK=0
LIBFREENECT2_OK=0
LIBFREENECT2_HAS_CUDA=0

have_installed_lib() {
    local pattern="$1"
    [ -n "$(find "$PREFIX" \( -name "$pattern" -o -name "$pattern.*" \) 2>/dev/null | head -n 1)" ]
}

build_libfreenect() {
    log "Building libfreenect (Kinect V1)"
    if have_installed_lib "libfreenect.so"; then echo "already built"; return 0; fi
    clone https://github.com/OpenKinect/libfreenect.git "$DEPS/libfreenect" &&
    rm -rf "$DEPS/build-libfreenect" &&
    cmake -S "$DEPS/libfreenect" -B "$DEPS/build-libfreenect" "${GENERATOR[@]}" \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PREFIX" -DCMAKE_INSTALL_LIBDIR=lib \
        -DBUILD_EXAMPLES=OFF -DBUILD_FAKENECT=OFF -DBUILD_PYTHON3=OFF -DBUILD_PYTHON=OFF \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5 &&
    cmake --build "$DEPS/build-libfreenect" -j "$JOBS" &&
    cmake --install "$DEPS/build-libfreenect"
}

build_libfreenect2_variant() {
    local cuda="$1"
    local extra=()
    if [ "$cuda" = ON ]; then extra=(-DCUDA_TOOLKIT_ROOT_DIR="$(dirname "$(dirname "$NVCC")")"); fi
    rm -rf "$DEPS/build-libfreenect2" &&
    cmake -S "$DEPS/libfreenect2" -B "$DEPS/build-libfreenect2" "${GENERATOR[@]}" \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PREFIX" \
        -DENABLE_CUDA="$cuda" -DBUILD_EXAMPLES=OFF -DBUILD_OPENNI2_DRIVER=OFF \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5 "${extra[@]}" &&
    cmake --build "$DEPS/build-libfreenect2" -j "$JOBS" &&
    cmake --install "$DEPS/build-libfreenect2"
}

build_libfreenect2() {
    log "Building libfreenect2 (Kinect V2)"
    clone https://github.com/OpenKinect/libfreenect2.git "$DEPS/libfreenect2" || return 1
    if [ -n "${NVCC:-}" ]; then
        echo "trying with the CUDA depth pipeline (log: $DEPS/libfreenect2-cuda.log)"
        if build_libfreenect2_variant ON >"$DEPS/libfreenect2-cuda.log" 2>&1; then
            LIBFREENECT2_HAS_CUDA=1
            return 0
        fi
        warn "libfreenect2 with CUDA did not build (its CUDA code is old; see $DEPS/libfreenect2-cuda.log). Building it without its CUDA pipeline: OpenCL / OpenGL / CPU are still there. OnlyKinect's own CUDA code is not affected."
    fi
    build_libfreenect2_variant OFF
}

detect_cuda_architectures() {
    local arch=""
    if command -v nvidia-smi >/dev/null 2>&1; then
        arch="$(nvidia-smi --query-gpu=compute_cap --format=csv,noheader 2>/dev/null | tr -d '. \r' | sort -u | paste -sd';' - || true)"
    fi
    if ! printf '%s' "$arch" | grep -Eq '^[0-9]+(;[0-9]+)*$'; then arch="75"; fi
    echo "$arch"
}

build_onlykinect() {
    local cuda="$1" unsupported="$2"
    local v1=OFF v2=OFF
    if [ "$LIBFREENECT_OK" -eq 1 ]; then v1=ON; fi
    if [ "$LIBFREENECT2_OK" -eq 1 ]; then v2=ON; fi
    rm -rf "$BUILD"
    cmake -S "$ROOT" -B "$BUILD" "${GENERATOR[@]}" \
        -DCMAKE_BUILD_TYPE=Release \
        -DLIBFREENECT_ROOT="$PREFIX" -DLIBFREENECT2_ROOT="$PREFIX" \
        -DONLYKINECT_ENABLE_V1="$v1" -DONLYKINECT_ENABLE_V2="$v2" \
        -DONLYKINECT_CUDA="$cuda" -DONLYKINECT_CUDA_ARCHITECTURES="$CUDA_ARCHS" \
        -DONLYKINECT_CUDA_ALLOW_UNSUPPORTED_COMPILER="$unsupported" \
        -DONLYKINECT_BUILD_STATIC=ON -DONLYKINECT_BUILD_EXAMPLES=ON &&
    cmake --build "$BUILD" -j "$JOBS"
}

if [ "$SYSTEM_PACKAGES" -eq 1 ]; then install_system_packages; fi

NVCC="$(find_nvcc || true)"
if [ "$CUDA_MODE" != off ] && [ -z "$NVCC" ] && [ "$SYSTEM_PACKAGES" -eq 1 ] && has_nvidia_gpu; then
    install_cuda_toolkit || warn "CUDA toolkit installation failed"
    NVCC="$(find_nvcc || true)"
fi
if [ "$CUDA_MODE" = off ]; then NVCC=""; fi
if [ "$CUDA_MODE" = on ] && [ -z "$NVCC" ]; then die "--cuda=on but nvcc was not found. Install the CUDA toolkit (nvcc --version must work)."; fi
if [ -n "$NVCC" ]; then
    export PATH="$(dirname "$NVCC"):$PATH"
    export CUDACXX="$NVCC"
    log "CUDA toolkit: $NVCC"
else
    log "CUDA: not used (no toolkit found or --cuda=off)"
fi

CUDA_ARCHS="$(detect_cuda_architectures)"

if [ "$WANT_V1" -eq 1 ]; then
    if build_libfreenect; then LIBFREENECT_OK=1; else warn "libfreenect did not build: the result will have no Kinect V1 support"; fi
fi
if [ "$WANT_V2" -eq 1 ]; then
    if build_libfreenect2; then LIBFREENECT2_OK=1; else warn "libfreenect2 did not build: the result will have no Kinect V2 support"; fi
fi
if [ "$LIBFREENECT_OK" -eq 0 ] && [ "$LIBFREENECT2_OK" -eq 0 ]; then die "Neither Kinect library could be built, see the messages above."; fi

log "Building OnlyKinect"
USED_CUDA=OFF
if [ -n "$NVCC" ]; then
    echo "CUDA architectures: $CUDA_ARCHS"
    if build_onlykinect ON OFF; then
        USED_CUDA=ON
    else
        warn "CUDA build failed, trying again with the newer host compiler allowed (nvcc: -allow-unsupported-compiler)"
        if build_onlykinect ON ON; then
            USED_CUDA=ON
        elif [ "$CUDA_MODE" = on ]; then
            die "--cuda=on but the CUDA build failed."
        else
            warn "CUDA build failed, building without OnlyKinect's GPU code (the CPU code gives the same results)"
        fi
    fi
fi
if [ "$USED_CUDA" = OFF ]; then build_onlykinect OFF OFF; fi

log "Collecting the result in $DIST"
rm -rf "$DIST"
mkdir -p "$DIST"
cp -a "$BUILD"/libonlykinect*.so* "$DIST"/
for exe in OnlyKinect onlykinect_osc okreplay hello classes_demo; do
    if [ -x "$BUILD/$exe" ]; then cp -a "$BUILD/$exe" "$DIST"/; fi
done
find "$PREFIX" \( -name 'libfreenect*.so*' \) -exec cp -a {} "$DIST"/ \;
mkdir -p "$DIST/include" "$DIST/bindings/csharp"
cp "$ROOT/include/OnlyKinect.h" "$DIST/include/"
cp "$ROOT/bindings/csharp/OnlyKinect.cs" "$DIST/bindings/csharp/"
if [ -d "$ROOT/examples" ]; then cp -r "$ROOT/examples" "$DIST/"; fi

if [ "$SETUP_UDEV" -eq 1 ]; then
    log "Installing udev rules (so no root is needed to open the Kinect)"
    if [ "$LIBFREENECT2_OK" -eq 1 ] && [ -f "$DEPS/libfreenect2/platform/linux/udev/90-kinect2.rules" ]; then
        $SUDO cp "$DEPS/libfreenect2/platform/linux/udev/90-kinect2.rules" /etc/udev/rules.d/ || warn "could not install 90-kinect2.rules"
    fi
    if [ "$LIBFREENECT_OK" -eq 1 ] && [ -f "$DEPS/libfreenect/platform/linux/udev/51-kinect.rules" ]; then
        $SUDO cp "$DEPS/libfreenect/platform/linux/udev/51-kinect.rules" /etc/udev/rules.d/ || warn "could not install 51-kinect.rules"
        echo "blacklist gspca_kinect" | $SUDO tee /etc/modprobe.d/blacklist-kinect.conf >/dev/null || true
    fi
    $SUDO udevadm control --reload-rules 2>/dev/null || true
    $SUDO udevadm trigger 2>/dev/null || true
fi

MISSING="$(ldd "$DIST/libonlykinect.so" 2>/dev/null | grep 'not found' || true)"

cat <<EOF

Done.

  Result:        $DIST
  Library:       libonlykinect.so   (C header: include/OnlyKinect.h, C# wrapper: bindings/csharp/OnlyKinect.cs)
  Preview app:   $( [ -x "$DIST/OnlyKinect" ] && echo "./OnlyKinect" || echo "not built (SDL2 was not found)" )
  OSC bridge:    $( [ -x "$DIST/onlykinect_osc" ] && echo "./onlykinect_osc  (VRChat OSC Trackers; see VRCHAT_QUEST.md)" || echo "not built" )
  Kinect V1:     $( [ "$LIBFREENECT_OK" -eq 1 ] && echo yes || echo no )
  Kinect V2:     $( [ "$LIBFREENECT2_OK" -eq 1 ] && echo "yes (libfreenect2 CUDA pipeline: $( [ "$LIBFREENECT2_HAS_CUDA" -eq 1 ] && echo yes || echo no ))" || echo no )
  OnlyKinect GPU code (CUDA): $USED_CUDA   (architectures: $CUDA_ARCHS)

Replug the Kinect after the udev rules were installed. Kinect V2 needs a USB 3 port.
On a new machine run once:  ONLYKINECT_CUDA_CHECK=1 $DIST/OnlyKinect   (it must report "0 different")
EOF
if [ -n "$MISSING" ]; then
    echo
    warn "libonlykinect.so has libraries that are not found:"
    echo "$MISSING"
fi
