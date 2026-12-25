#!/usr/bin/env bash

# Usage:  ./install_macos.sh [--metal=auto|on|off] [--universal] [--no-bundle] [--clean]
#   --metal=auto   (default) Metal GPU code when the Metal framework is there
#   --universal    build arm64 + x86_64 (only if the Homebrew libraries are universal too, which they usually are not)
#   --no-bundle    do not copy the Homebrew libraries into dist/ (the result then needs Homebrew on the machine that runs it)
#   --clean        delete ./build ./dist first
#
# libfreenect2 (Kinect V2) is NOT a Homebrew core formula. Unless LIBFREENECT2_ROOT points at an existing
# install, this script builds it from source into .deps/ (set LIBFREENECT2_SOURCE to use a local checkout;
# ../libfreenect2 next to this project is picked up automatically).

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD="$ROOT/build/macos"
CPU="$(uname -m)"
DIST="$ROOT/dist/macos-$CPU"
JOBS="$(sysctl -n hw.ncpu 2>/dev/null || echo 4)"

METAL_MODE=auto
UNIVERSAL=0
BUNDLE=1
CLEAN=0

for arg in "$@"; do
    case "$arg" in
        --metal=auto|--metal=on|--metal=off) METAL_MODE="${arg#--metal=}" ;;
        --universal) UNIVERSAL=1 ;;
        --no-bundle) BUNDLE=0 ;;
        --clean) CLEAN=1 ;;
        -h|--help) sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "unknown option: $arg (try --help)" >&2; exit 2 ;;
    esac
done

log()  { printf '\n==> %s\n' "$*"; }
warn() { printf 'WARNING: %s\n' "$*" >&2; }
die()  { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

if [ "$(uname -s)" != "Darwin" ]; then die "This script is for macOS. Use install_linux.sh or install_windows.ps1."; fi

if [ "$CLEAN" -eq 1 ]; then
    log "Cleaning build and dist"
    rm -rf "$ROOT/build" "$ROOT/dist"
fi

log "Checking the Xcode command line tools"
if ! xcode-select -p >/dev/null 2>&1; then
    echo "The Xcode command line tools are not installed. A window will ask to install them."
    xcode-select --install || true
    die "Finish that installation, then run this script again."
fi

log "Checking Homebrew"
BREW="$(command -v brew || true)"
if [ -z "$BREW" ]; then
    for candidate in /opt/homebrew/bin/brew /usr/local/bin/brew; do
        if [ -x "$candidate" ]; then BREW="$candidate"; break; fi
    done
fi
if [ -z "$BREW" ]; then
    echo "Homebrew is not installed, installing it (https://brew.sh)"
    NONINTERACTIVE=1 /bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"
    for candidate in /opt/homebrew/bin/brew /usr/local/bin/brew; do
        if [ -x "$candidate" ]; then BREW="$candidate"; break; fi
    done
fi
if [ -z "$BREW" ]; then die "Homebrew could not be found or installed."; fi
eval "$("$BREW" shellenv)"
PREFIX="$("$BREW" --prefix)"

log "Installing libraries with Homebrew"
"$BREW" update >/dev/null || warn "brew update failed, continuing"
"$BREW" install cmake ninja pkg-config libusb glfw jpeg-turbo sdl2 libfreenect
if [ "$BUNDLE" -eq 1 ]; then "$BREW" install dylibbundler; fi

LIBFREENECT_ROOT="$("$BREW" --prefix libfreenect)"

# Homebrew core only has libfreenect (Kinect V1). libfreenect2 was proposed in 2016 but never merged, so build it ourselves.
LIBFREENECT2_ROOT="${LIBFREENECT2_ROOT:-}"
if [ -n "$LIBFREENECT2_ROOT" ] && [ ! -f "$LIBFREENECT2_ROOT/include/libfreenect2/libfreenect2.hpp" ]; then
    warn "LIBFREENECT2_ROOT=$LIBFREENECT2_ROOT does not contain libfreenect2; building a local copy instead"
    LIBFREENECT2_ROOT=""
fi
if [ -z "$LIBFREENECT2_ROOT" ]; then
    FREENECT2_SOURCE="${LIBFREENECT2_SOURCE:-}"
    if [ -z "$FREENECT2_SOURCE" ] && [ -f "$ROOT/../libfreenect2/CMakeLists.txt" ]; then
        FREENECT2_SOURCE="$ROOT/../libfreenect2"
    fi
    if [ -z "$FREENECT2_SOURCE" ]; then
        FREENECT2_SOURCE="$ROOT/.deps/libfreenect2-src"
        if [ ! -f "$FREENECT2_SOURCE/CMakeLists.txt" ]; then
            log "libfreenect2 is not in Homebrew: cloning upstream source into $FREENECT2_SOURCE"
            mkdir -p "$ROOT/.deps"
            git clone --depth 1 https://github.com/OpenKinect/libfreenect2.git "$FREENECT2_SOURCE" || die "Could not clone libfreenect2. Clone it manually and set LIBFREENECT2_SOURCE."
        fi
    fi
    if [ ! -f "$FREENECT2_SOURCE/CMakeLists.txt" ]; then
        die "LIBFREENECT2_SOURCE=$FREENECT2_SOURCE is not a libfreenect2 checkout (CMakeLists.txt missing)"
    fi
    FREENECT2_BUILD="$ROOT/.deps/libfreenect2-build"
    FREENECT2_PREFIX="$ROOT/.deps/libfreenect2"
    log "Building libfreenect2 from source (CPU depth pipeline): $FREENECT2_SOURCE"
    mkdir -p "$ROOT/.deps"
    # CMAKE_POLICY_VERSION_MINIMUM lets the upstream 2020 CMakeLists configure with CMake 4.x; ignored by older CMake.
    cmake -S "$FREENECT2_SOURCE" -B "$FREENECT2_BUILD" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$FREENECT2_PREFIX" \
        -DCMAKE_PREFIX_PATH="$PREFIX" \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
        -DDEPENDS_DIR=false \
        -DBUILD_EXAMPLES=OFF -DBUILD_OPENNI2_DRIVER=OFF \
        -DENABLE_CXX11=ON \
        -DENABLE_CUDA=OFF -DENABLE_OPENCL=OFF -DENABLE_OPENGL=OFF -DENABLE_VAAPI=OFF -DENABLE_TEGRAJPEG=OFF \
        || die "libfreenect2 configure failed. Clone a working libfreenect2 checkout and rerun with LIBFREENECT2_SOURCE=/path/to/libfreenect2 ./install_macos.sh"
    cmake --build "$FREENECT2_BUILD" -j "$JOBS" || die "libfreenect2 build failed, see the messages above"
    cmake --install "$FREENECT2_BUILD" || die "libfreenect2 install failed"
    LIBFREENECT2_ROOT="$FREENECT2_PREFIX"
fi

build_onlykinect() {
    local metal="$1"
    local osx_arch=()
    if [ "$UNIVERSAL" -eq 1 ]; then osx_arch=(-DCMAKE_OSX_ARCHITECTURES="arm64;x86_64"); fi
    rm -rf "$BUILD"
    cmake -S "$ROOT" -B "$BUILD" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_PREFIX_PATH="$PREFIX" \
        -DLIBFREENECT_ROOT="$LIBFREENECT_ROOT" -DLIBFREENECT2_ROOT="$LIBFREENECT2_ROOT" \
        -DONLYKINECT_CUDA=OFF -DONLYKINECT_METAL="$metal" \
        -DONLYKINECT_BUILD_STATIC=ON -DONLYKINECT_BUILD_EXAMPLES=ON \
        ${osx_arch[@]+"${osx_arch[@]}"} &&
    cmake --build "$BUILD" -j "$JOBS"
}

log "Building OnlyKinect (Metal: $METAL_MODE)"
USED_METAL=OFF
if [ "$METAL_MODE" != off ]; then
    if build_onlykinect "$METAL_MODE"; then
        USED_METAL=ON
    elif [ "$METAL_MODE" = on ]; then
        die "--metal=on but the build failed."
    else
        warn "The build with Metal failed, building without it (the CPU code gives the same results)"
    fi
fi
if [ "$USED_METAL" = OFF ]; then build_onlykinect OFF || die "The build failed, see the messages above."; fi

log "Collecting the result in $DIST"
rm -rf "$DIST"
mkdir -p "$DIST/include" "$DIST/bindings/csharp"
cp -a "$BUILD"/libonlykinect*.dylib "$DIST"/
for exe in OnlyKinect onlykinect_osc okreplay hello classes_demo; do
    if [ -x "$BUILD/$exe" ]; then cp -a "$BUILD/$exe" "$DIST"/; fi
done
cp "$ROOT/include/OnlyKinect.h" "$DIST/include/"
cp "$ROOT/bindings/csharp/OnlyKinect.cs" "$DIST/bindings/csharp/"
if [ -d "$ROOT/examples" ]; then cp -r "$ROOT/examples" "$DIST/"; fi

if [ "$BUNDLE" -eq 1 ]; then
    log "Bundling the Homebrew libraries into $DIST/libs"
    ARGS=()
    for file in "$DIST"/libonlykinect*.dylib "$DIST/OnlyKinect" "$DIST/onlykinect_osc" "$DIST/okreplay" "$DIST/hello" "$DIST/classes_demo"; do
        if [ -f "$file" ] && [ ! -L "$file" ]; then ARGS+=(-x "$file"); fi
    done
    dylibbundler -b -cd -of -od "${ARGS[@]}" -d "$DIST/libs" -p "@loader_path/libs/"
    log "Signing (ad hoc, required on Apple Silicon after the libraries were changed)"
    find "$DIST" \( -name '*.dylib' -o -perm -u+x -type f \) -type f -exec codesign --force --sign - {} \; 2>/dev/null || true
fi

cat <<EOF

Done.

  Result:        $DIST
  Library:       $(basename "$(ls "$DIST"/libonlykinect*.dylib | head -n 1)")   (C header: include/OnlyKinect.h, C# wrapper: bindings/csharp/OnlyKinect.cs)
  Preview app:   $( [ -x "$DIST/OnlyKinect" ] && echo "./OnlyKinect" || echo "not built (SDL2 was not found)" )
  OSC bridge:    $( [ -x "$DIST/onlykinect_osc" ] && echo "./onlykinect_osc  (VRChat OSC Trackers; see VRCHAT_QUEST.md)" || echo "not built" )
  GPU code:      $( [ "$USED_METAL" = ON ] && echo "Metal (macOS has no CUDA; this is its equivalent)" || echo "none, the CPU code is used" )
  Libraries:     $( [ "$BUNDLE" -eq 1 ] && echo "bundled in libs/" || echo "from Homebrew (not bundled)" )

On a new machine run once:  ONLYKINECT_CUDA_CHECK=1 $DIST/OnlyKinect   (it must report "0 different"; the variable name is the same for Metal)
Kinect V2 needs a USB 3 port. No driver is needed on macOS.
EOF
