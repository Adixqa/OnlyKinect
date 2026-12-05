# Building and running OnlyKinect on Windows

**Short way:** `install_windows.bat` (first time: right click, Run as administrator). Builds everything and puts the result in `dist\windows-x64\`. Only the USB driver step below is left to you.
The rest of this page is the manual way.

Windows needs a special driver before libfreenect can talk to the kinect.
Also you need to disable smart app control or else windows will block the helper script - which will result in a failure.


## Requirements

- Windows 10 or 11 (64-bit), Visual Studio 2019 or newer with "Desktop development with C++", CMake 3.16+, Git
- Kinect V2: a **USB 3.0** port. If the V2 is not found or the image stays black, see the Troubleshooting page of the libfreenect2 wiki.
- Kinect V1: any USB 2 port.

## Getting the USB drivers

You only need the driver for the Kinect you actually own.

### Kinect V2 (libfreenect2)

Pick **one** of these. Do not install both.

**Option A: UsbDk (the libfreenect2 docs list this first).**
Download the latest x64 installer from https://github.com/daynix/UsbDk/releases and install it.
This does not interfere with Microsoft's Kinect SDK.

**Option B: libusbK with Zadig. (tested and recommended)**

1. Download Zadig from https://zadig.akeo.ie
2. Run it. In the Options menu tick "List All Devices" and untick "Ignore Hubs or Composite Parents".
3. In the drop-down choose **Xbox NUI Sensor (composite parent)**. Ignore anything called "NuiSensor Adaptor". The USB ID is 045E:02C4 or 045E:02D8.
4. Choose **libusbK** as the replacement driver and click "Replace Driver".

To go back to the official Kinect SDK driver: Device Manager, right-click the
"Xbox NUI Sensor (Composite Parent)" under "libusbK USB Devices", Uninstall,
tick "Delete the driver software for this device", then Action > Scan for hardware changes.

### Kinect V1 (libfreenect)

Use Zadig as above and install **libusbK** for each V1 device you want to use
(the camera and the motor show up as separate "Xbox NUI ..." entries). libfreenect
needs libusb 1.0.22 or newer on Windows.

For V1 you first need to install the driver for NUI Motor, then the Camera interface will show up after (install the driver for it too)

## Getting the kinect libraries

OnlyKinect needs both libraries to compile, even if you only own one of the two Kinects.
Use **one** copy of `libusb-1.0.dll` for both libraries. The easiest way to
guarantee that is to take libusb from vcpkg for both.

### vcpkg, libusb and libfreenect2 (Kinect V2)

vcpkg has **no** `libfreenect2` port, so libfreenect2 is built from source. Take its dependencies from vcpkg. Install vcpkg once:

```
git clone https://github.com/microsoft/vcpkg.git C:\vcpkg
C:\vcpkg\bootstrap-vcpkg.bat
C:\vcpkg\vcpkg install libusb:x64-windows sdl2:x64-windows libjpeg-turbo:x64-windows glfw3:x64-windows zlib:x64-windows
```

Then build libfreenect2 (https://github.com/OpenKinect/libfreenect2) with CMake. Its find modules do not know the vcpkg layout, so pass
`-DLibUSB_INCLUDE_DIRS`, `-DLibUSB_LIBRARIES`, `-DLibUSB_DLL`, `-DTurboJPEG_INCLUDE_DIRS`, `-DTurboJPEG_LIBRARIES`, `-DTurboJPEG_DLL`,
`-DGLFW3_INCLUDE_DIRS`, `-DGLFW3_LIBRARIES` and `-DGLFW3_DLL` (see `Build-Freenect2` in install_windows.ps1 for the exact paths).
This gives the OpenGL depth pipeline. For CUDA, install the CUDA Toolkit first and add `-DENABLE_CUDA=ON` (NVIDIA GPUs only).

### libfreenect (Kinect V1)

```
git clone https://github.com/OpenKinect/libfreenect.git
cd libfreenect
mkdir build && cd build
cmake .. -G "Visual Studio 17 2022" -A x64 ^
  -DCMAKE_INSTALL_PREFIX=C:/kinect/libfreenect ^
  -DLIBUSB_1_INCLUDE_DIR="C:/vcpkg/installed/x64-windows/include/libusb-1.0" ^
  -DLIBUSB_1_LIBRARY="C:/vcpkg/installed/x64-windows/lib/libusb-1.0.lib"
cmake --build . --config Release --target install
```

The libusb paths above assume the vcpkg install from the step before. libfreenect has no
vcpkg port, so it has to be built from source.
If CMake asks for pthreads, install pthreads4w and point CMake at it.

## Building

```
cd OnlyKinect
mkdir build && cd build
cmake .. -G "Visual Studio 17 2022" -A x64 ^
  -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake ^
  -DLIBFREENECT2_ROOT=C:/vcpkg/installed/x64-windows ^
  -DLIBFREENECT_ROOT=C:/kinect/libfreenect
cmake --build . --config Release
```

After the build, the DLLs from both libraries' `bin` folders (and `SDL2.dll`) are
copied next to `OnlyKinect.exe`. If the program complains about a missing DLL
when you start it, copy that DLL there by hand.

Run `build\Release\OnlyKinect.exe`.

## Choosing computing method

The V2 does its depth maths on the PC. The program tries CUDA, then OpenGL,
then OpenCL, then the CPU, and prints which one it picked. To force one,
set an environment variable before starting:

```
set LIBFREENECT2_PIPELINE=cpu
```

Valid values are `cuda`, `gl`, `cl` and `cpu`. The CPU option always works but
uses a lot of processor time. A GPU option is only available if libfreenect2
was built with it (the default build here: `gl`).

## Building as a library

The same CMake build also produces `onlykinect.dll` (next to `OnlyKinect.exe`). Everything it offers is declared in
`include/OnlyKinect.h` (plain C), and `bindings/csharp` has a C# wrapper (plain .NET). See `README.md`.

- Ship `onlykinect.dll` **together with** the DLLs it needs: `freenect2.dll`, `libusb-1.0.dll` (and `glfw3.dll`,
  `turbojpeg.dll` if your libfreenect2 was built with them) for the Kinect V2, `freenect.dll` for the V1. The CMake build copies
  the ones it finds next to the library.
- Only have one of the two Kinects? Build with `-DONLYKINECT_ENABLE_V1=OFF` or `-DONLYKINECT_ENABLE_V2=OFF`. The library then
  does not need the other backend's DLLs at all.
- CUDA: build libfreenect2 with CUDA and point `-DLIBFREENECT2_ROOT` at it. The DLL will then have the CUDA pipeline. A libfreenect2
  without CUDA produces a non-CUDA DLL.
- OnlyKinect's own CUDA code (the detector's clustering step on the GPU) is separate from that and is built whenever the CUDA Toolkit is found,
  see "CUDA on Windows" in `BUILDING.md` (Ninja from a Visual Studio developer prompt, `-DONLYKINECT_CUDA=ON`).
- Important! DLL architecture should match whatever your program is using.

## Troubleshooting

- **No device found, V2:** wrong or missing driver, or the Kinect is on a USB 2 port. Run Protonect first.
- **No device found, V1:** libusbK must be installed for the V1 camera and motor in Zadig. Make sure the sensor's power adapter is plugged in.
- **Both Kinects at once:** they use different drivers (V2 for the NUI Sensor, V1 for NUI Camera and Motor), so they do not conflict.
- **Crash or "libusb" errors at start:** the two libraries were built against different libusb versions. Rebuild both with the same libusb.
- **Official Kinect SDK apps stop working** after switching to libusbK: use the "go back" steps in section 1.
