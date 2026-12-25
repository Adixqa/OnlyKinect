# Building OnlyKinect

## Quick start: installer scripts

One script per platform. Each one installs what is missing, builds the Kinect libraries, builds OnlyKinect and leaves ready binaries
(library, preview program, headers, C# wrapper, every library it needs) in `dist/<platform>/`.

| platform | run | GPU code of OnlyKinect | what it uses for the Kinect libraries |
| --- | --- | --- | --- |
| Linux (apt / dnf / pacman) | `./install_linux.sh` | CUDA, when `nvcc` is there (it installs the toolkit if an NVIDIA GPU is found) | libfreenect and libfreenect2 built from source (libfreenect2 with its CUDA pipeline when possible) |
| Windows 10 / 11 x64 | `install_windows.bat` or `powershell -ExecutionPolicy Bypass -File install_windows.ps1` (first time as administrator) | CUDA, when the toolkit is there (winget installs it if an NVIDIA GPU is found) | vcpkg (libusb, SDL2, libjpeg-turbo, GLFW), libfreenect2 and libfreenect built from source |
| macOS (Apple Silicon / Intel) | `./install_macos.sh` | Metal (macOS has no CUDA) | Homebrew for tools, `libusb`, `glfw`, `jpeg-turbo`, `sdl2` and Kinect V1 `libfreenect`; **Kinect V2 `libfreenect2` is built from source into `.deps/`** because it is not in Homebrew core |

Options: `--cuda=auto|on|off` (Linux) / `-Cuda Auto|On|Off` (Windows), `--metal=auto|on|off` (macOS), `--no-v1`, `--clean`, `--help`. All of them fall back
step by step: CUDA / Metal fails -> the CPU build (same results), libfreenect fails -> the Kinect V2 only. Nothing is installed outside the project folder except
what the package manager (apt, winget, Homebrew) installs, and the udev rules on Linux (`--no-udev` skips them).

On Windows the Kinect's USB driver still has to be replaced by hand (UsbDk or libusbK with Zadig), see `WINDOWS_SETUP.md`; `-InstallZadig` installs the tool.

The rest of this page is the manual route.

OnlyKinect is compiled **against** the Kinect libraries on your machine:

- **libfreenect** (Kinect V1) and **libfreenect2** (Kinect V2). Each is optional: build with the one(s) you have.
- Which Kinect V2 **depth pipelines** the library contains (CPU, OpenGL, OpenCL, **CUDA**) is exactly what *your libfreenect2* was
  built with. So "with CUDA" means: build libfreenect2 with CUDA, then build OnlyKinect against it. "Without CUDA" means: build it
  against a libfreenect2 without CUDA, or add `-DONLYKINECT_V2_CUDA=OFF`.
- CMake prints what it found: `Kinect V2 depth pipelines in this library: CPU, OpenGL, CUDA`.

What was actually tested: Kinect V1 on Windows and Linux, Kinect V2 on Windows and Linux. CPU, OpenCL, OpenGL and CUDA.
MacOS is unverified at the moment.

Common options (all platforms)

| option | meaning |
| --- | --- |
| `-DLIBFREENECT2_ROOT=<dir>` | where libfreenect2 is installed (it contains `include/libfreenect2/` and `lib/`) |
| `-DLIBFREENECT_ROOT=<dir>` | where libfreenect (V1) is installed |
| `-DONLYKINECT_ENABLE_V1=AUTO\|ON\|OFF`, `-DONLYKINECT_ENABLE_V2=...` | use a backend when found / require it / leave it out |
| `-DONLYKINECT_V2_CUDA=AUTO\|OFF`, `_OPENCL`, `_OPENGL` | leave a pipeline out even if libfreenect2 has it |
| `-DONLYKINECT_OUTPUT_SUFFIX=-cuda` | `libonlykinect-cuda.so`, to keep builds apart |
| `-DONLYKINECT_BUILD_STATIC=ON` | also a static library with the C++ classes |
| `-DONLYKINECT_BUILD_EXAMPLES=ON` | `examples/hello.c` and (with static) `examples/cpp/ClassesDemo.cpp` |
| `-DONLYKINECT_BUILD_TEST_APP=OFF` | skip the SDL2 preview program |
| `-DONLYKINECT_BUILD_OSC=OFF` | skip `onlykinect_osc`, the headless VRChat OSC Trackers sender (built by default) |
| `-DONLYKINECT_BUILD_TESTS=OFF` | skip the OSC encoder/mapper tests (`ctest --test-dir build --output-on-failure`) |

## Linux (Ubuntu, Pop!_OS, Debian)

```bash
sudo apt install build-essential cmake git pkg-config libusb-1.0-0-dev libturbojpeg0-dev libglfw3-dev libsdl2-dev
```

**Kinect V1 (libfreenect)**

```bash
sudo apt install libfreenect-dev                       # or build it from https://github.com/OpenKinect/libfreenect
echo "blacklist gspca_kinect" | sudo tee /etc/modprobe.d/blacklist-kinect.conf     # the kernel driver would grab the camera
# udev rules so you do not need root: the file 51-kinect.rules from libfreenect/platform/linux/udev/ into /etc/udev/rules.d/
```

**Kinect V2 (libfreenect2)** - needs a USB 3 port (Intel or Renesas controller). Pick the flavour:

```bash
git clone https://github.com/OpenKinect/libfreenect2.git && cd libfreenect2 && mkdir build && cd build

# without CUDA (CPU, plus OpenGL / OpenCL if available):
cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/f2-nocuda -DENABLE_CUDA=OFF
# with CUDA: install the NVIDIA driver and the CUDA toolkit first (`nvcc --version` must work)
cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/f2-cuda -DENABLE_CUDA=ON -DCUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda

make -j$(nproc) && make install
sudo cp ../platform/linux/udev/90-kinect2.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules   # then replug
```

libfreenect2's CUDA code is old. With a recent CUDA toolkit it may need a newer `CUDA_ARCH` setting or a small patch; if the
CUDA build is a fight, the OpenCL or OpenGL pipeline is the usual fallback. (A GTX 1650 is compute capability 7.5.)

**OnlyKinect**

```bash
# CUDA flavour
cmake -S . -B build-cuda -DCMAKE_BUILD_TYPE=Release -DLIBFREENECT2_ROOT=$HOME/f2-cuda -DONLYKINECT_OUTPUT_SUFFIX=-cuda
cmake --build build-cuda -j
# non-CUDA flavour
cmake -S . -B build-cpu  -DCMAKE_BUILD_TYPE=Release -DLIBFREENECT2_ROOT=$HOME/f2-nocuda
cmake --build build-cpu -j
```

The result is `build-*/libonlykinect[-suffix].so` (and `OnlyKinect`, the SDL2 preview program). The folder of libfreenect2 is
added to the run path, so no `LD_LIBRARY_PATH` is needed. Both flavours can exist side by side.

## Windows (Visual Studio 2022)

Detailed libfreenect2 / libfreenect steps, drivers (Zadig) and DLL notes are in **`WINDOWS_SETUP.md`**. In short:

1. Install Visual Studio 2022 ("Desktop development with C++"), CMake, git, and [vcpkg](https://github.com/microsoft/vcpkg).
2. Replace the Kinect's driver with libusbK using Zadig (V2: "Xbox NUI Sensor"; V1: its Motor, Camera and Audio devices).
3. Build libfreenect2 (`vcpkg install libusb glfw3 libjpeg-turbo`, then CMake as above with `-DENABLE_CUDA=ON` after installing the
   **CUDA Toolkit** with its Visual Studio integration, or `-DENABLE_CUDA=OFF`). Install it somewhere, e.g. `C:\f2-cuda`.
4. The Kinect V1 backend (libfreenect) is awkward on Windows; most people build **V2 only**: `-DONLYKINECT_ENABLE_V1=OFF`.

```bat
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DLIBFREENECT2_ROOT=C:/f2-cuda -DONLYKINECT_ENABLE_V1=OFF ^
      -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
```

`build\Release\onlykinect.dll` appears with the DLLs it needs next to it (`freenect2.dll`, `libusb-1.0.dll`, ...). Ship them
together; the architecture (x64) must match your program. For a non-CUDA DLL use a libfreenect2 built without CUDA (or
`-DONLYKINECT_V2_CUDA=OFF`).

## macOS

CUDA does not exist on macOS, so the Kinect V2 depth pipeline is the CPU one or (deprecated by Apple, but present) OpenCL / OpenGL.
OnlyKinect's own GPU code has a macOS version written for **Metal** (`src/MetalAccel.mm`), which CMake builds by default (`-DONLYKINECT_METAL=AUTO`).

```bash
brew install cmake ninja pkg-config libusb glfw jpeg-turbo sdl2 libfreenect
```

**`libfreenect2` is not available in Homebrew.** The installer script and docs used to say `brew install libfreenect2`, but that formula is not in `homebrew/core` (a 2016 proposal was never merged). Homebrew's `libfreenect` is the Kinect **V1** driver only. Build V2 from source. The easiest route is `./install_macos.sh`: it uses an existing `LIBFREENECT2_ROOT` if you set one, otherwise a checkout at `../libfreenect2` (or `LIBFREENECT2_SOURCE`), otherwise it clones upstream into `.deps/libfreenect2-src`, builds it, and installs it into `.deps/libfreenect2`. The OSC sender is then built automatically.

To do the same by hand with the upstream checkout next to this project:

```bash
# from the OnlyKinect directory; adjust CMAKE_PREFIX_PATH if brew --prefix differs
cmake -S ../libfreenect2 -B .deps/libfreenect2-build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$(brew --prefix)" \
  -DCMAKE_INSTALL_PREFIX="$PWD/.deps/libfreenect2" \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DDEPENDS_DIR=false \
  -DBUILD_EXAMPLES=OFF -DBUILD_OPENNI2_DRIVER=OFF -DENABLE_CXX11=ON \
  -DENABLE_CUDA=OFF -DENABLE_OPENCL=OFF -DENABLE_OPENGL=OFF -DENABLE_VAAPI=OFF -DENABLE_TEGRAJPEG=OFF
cmake --build .deps/libfreenect2-build -j
cmake --install .deps/libfreenect2-build

cmake -S . -B build-v2 -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$(brew --prefix)" \
  -DLIBFREENECT2_ROOT="$PWD/.deps/libfreenect2" -DONLYKINECT_ENABLE_V1=OFF \
  -DONLYKINECT_BUILD_TEST_APP=OFF
cmake --build build-v2 --target onlykinect onlykinect_osc -j
ctest --test-dir build-v2 --output-on-failure
```

The upstream 2020 tree configures with CMake 4 here because of `CMAKE_POLICY_VERSION_MINIMUM=3.5`, and builds its CPU depth pipeline plus VideoToolbox JPEG decoding. Its macOS/Apple Silicon runtime support is less current than the maintained forks: [`stosumarte/libfreenect2`](https://github.com/stosumarte/libfreenect2/tree/metal) (the library behind FreenectTD) and [`hbmartin/libfreenect2-metal`](https://github.com/hbmartin/libfreenect2-metal) add a Metal depth pipeline. OnlyKinect does not yet instantiate `MetalPacketPipeline`, so passing one of those as `LIBFREENECT2_ROOT` currently still selects the CPU pipeline. Modern Apple Silicon runtime behavior has not been verified here on hardware.

The result is `build/libonlykinect.dylib` (run path `@loader_path`). Build for the architecture you run (arm64 or x86_64) and
use libraries of the same one. Prefer the OpenCL or OpenGL pipeline if it works on your Mac (the CPU one is the slowest); pick it
at run time (below).

## Choosing the pipeline at run time

The library contains whatever pipelines it was built with (`okLibrary_GetPipelines()` / `OnlyKinectLibrary.AvailablePipelines`).
`Auto` tries CUDA, OpenGL, OpenCL, then CPU; an unavailable choice falls back to the CPU. Set it BEFORE the first stream opens
the device:

```c
okDevice_SetDepthPipeline(device, OK_PIPELINE_CUDA);        /* C */
```
```csharp
device.DepthPipeline = DepthPipeline.Cuda;                  // C#
```
```cpp
device->SetDepthPipeline(KinectDevice::DepthPipeline::Cuda);   // C++
```

`okDevice_GetActiveDepthPipeline` tells what was really used. Without changing code, `LIBFREENECT2_PIPELINE=cuda|gl|cl|cpu`
in the environment does the same when the pipeline is left on Auto.

## Using the build

| you write | you do |
| --- | --- |
| C | `cc app.c -Iinclude -Lbuild -lonlykinect -lm` (Windows: link `onlykinect.lib`); the library next to the program |
| C# | add `bindings/csharp/OnlyKinect.cs` to the project; the native library next to the program |
| C++ | build with `-DONLYKINECT_BUILD_STATIC=ON`, link `onlykinect_static` (CMake: `target_link_libraries(app PRIVATE onlykinect_static)`) |

Examples: `examples/hello.c` (C), `examples/csharp/Quickstart.cs` (C#), `examples/cpp/ClassesDemo.cpp` (C++ classes).

## If something does not work

- `no Kinect found`: USB 3 port for the V2, the udev rules / Zadig driver, and no other program holding the device.
- `... failed to load library`: the Kinect libraries are not found at run time (Windows: the DLLs next to the program).
- CMake says a backend or pipeline is missing: read its `-- ...` lines; point `LIBFREENECT2_ROOT` at the install folder.
- A pipeline is "not available in this build": it was not in the libfreenect2 you built against; rebuild against one that has it.


## GPU acceleration of OnlyKinect itself (CUDA on Linux / Windows, Metal on macOS)

This is separate from the libfreenect2 pipelines above (those decode the Kinect V2's raw data, OnlyKinect's own code runs after that). OnlyKinect has its own CUDA code,
`src/CudaAccel.cu`. Today it runs the detector's **clustering step** (connected components of the point grid, about 15-17 % of the CPU time per frame on a laptop) on the GPU.
Everything works without it; with it the result is identical (verified bit for bit on the V1 and V2 recordings, see `tools/cuda_emu`).

Install the toolkit (`nvcc --version` must work). Pop!_OS / Ubuntu: `sudo apt install nvidia-cuda-toolkit` (or `system76-cuda-latest`), with the NVIDIA driver already installed.

- **CMake:** `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release` finds nvcc by itself (`-DONLYKINECT_CUDA=AUTO`, the default). `-DONLYKINECT_CUDA=ON` fails if it is not found,
  `-DONLYKINECT_CUDA=OFF` leaves it out. GTX 1650 = architecture 75, the default; other cards: `-DONLYKINECT_CUDA_ARCHITECTURES=86` (RTX 30xx), `89` (RTX 40xx). Needs CMake 3.18+.
  CMake prints `CUDA x.y found: OnlyKinect is built with GPU clustering`.
- **Code::Blocks:** pick the target **Release-CUDA** (or Debug-CUDA) instead of Release. A pre-build step runs `tools/build_cuda_object.sh`, which calls nvcc on `src/CudaAccel.cu`
  and the linker adds `-lcudart`. If nvcc is not on the PATH: `NVCC=/path/to/nvcc`, other card: `CUDA_ARCH=86`; "unsupported GNU version" = your gcc is newer than the toolkit
  supports: `NVCC_FLAGS="-ccbin g++-12"` (start Code::Blocks from a terminal with these variables set, or `export` them in `~/.profile`).
- **At run time** the library looks for a GPU once; `OnlyKinect: clustering on the GPU (NVIDIA GeForce GTX 1650 ...)` appears on stderr when it is used. No GPU / driver problem = it quietly uses the CPU.
  `ONLYKINECT_NO_CUDA=1` switches it off, `HumanoidDetector::useCuda = false` too. `ONLYKINECT_CUDA_CHECK=1` runs the CPU clustering as well and prints a line with the number of
  frames that differ (should always say `0 different`): do this once on a new machine.
- Test without a GPU: `make -f tools/cuda_emu/Makefile test SESSION=<recording folder>` runs the CUDA kernels on the CPU through a small stand-in for the CUDA runtime.

### CUDA on Windows

Same code, same CMake options. What is different from Linux:

1. Install **Visual Studio 2022** (Desktop development with C++, or just the Build Tools) first, then the **CUDA Toolkit** from https://developer.nvidia.com/cuda-downloads
   (`winget install Nvidia.CUDA`). The toolkit's own installer adds `CUDA_PATH` and `nvcc` to the PATH.
2. Configure and build either way:
   - **Ninja from a "x64 Native Tools Command Prompt for VS 2022"** (works with the Build Tools alone):
     `cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DONLYKINECT_CUDA=ON -DONLYKINECT_CUDA_ARCHITECTURES=75 ...` then `cmake --build build`
   - **Visual Studio generator**: needs the toolkit's "Visual Studio integration" (installed with the toolkit when Visual Studio was there first):
     `cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DONLYKINECT_CUDA=ON ...` then `cmake --build build --config Release`
3. `nvcc` refuses a Visual Studio that is newer than the toolkit knows ("unsupported Microsoft Visual Studio version"): add `-DONLYKINECT_CUDA_ALLOW_UNSUPPORTED_COMPILER=ON`
   or install a newer toolkit.
4. Nothing extra to ship: the CUDA runtime is linked statically (`cudart_static`); the machine that runs the DLL only needs the NVIDIA driver. No NVIDIA GPU /
   driver there = the CPU code is used quietly.
5. Architecture: `nvidia-smi --query-gpu=compute_cap --format=csv,noheader` (7.5 -> `75`), or `-DONLYKINECT_CUDA_ARCHITECTURES=native` with CMake 3.24+.

The CUDA pipeline of **libfreenect2** is a different thing (by default it is built without CUDA, the OpenGL pipeline is the GPU option there);
`install_windows.ps1 -Libfreenect2Cuda` tries to build libfreenect2 itself with CUDA and falls back to the build without CUDA.

### Metal on macOS

Metal is the macOS counterpart of CUDA: `src/MetalAccel.mm` runs the same clustering step as Metal compute shaders on the GPU of the Mac (Apple Silicon, or AMD / Intel
GPUs on older Macs). The shader source is compiled by the system at run time, so no `metal` compiler step or Xcode project is needed, only the Command Line Tools.

- CMake: `-DONLYKINECT_METAL=AUTO|ON|OFF` (default AUTO = on for macOS). CMake prints `Metal found: OnlyKinect is built with GPU clustering on macOS`.
- Run time: `OnlyKinect: clustering on the GPU (Apple M2 (Metal))` appears on stderr when it is used. `ONLYKINECT_NO_METAL=1` (or `ONLYKINECT_NO_CUDA=1`) switches it off,
  `HumanoidDetector::useCuda = false` too (the field keeps its old name). `ONLYKINECT_CUDA_CHECK=1` also works: it runs the CPU clustering as well and prints how many frames differ.
  `ONLYKINECT_METAL_VERBOSE=1` prints the shader compiler's message if the shaders do not compile.
- The distance test is compiled with fast math off and floating point contraction off, so it rounds like the CPU code. If a Metal compiler does not accept the
  contraction pragma, the shaders are compiled without it; in that case run the `ONLYKINECT_CUDA_CHECK=1` test once, it should say `0 different`.
- No Metal device / driver problem = the CPU code is used quietly.
