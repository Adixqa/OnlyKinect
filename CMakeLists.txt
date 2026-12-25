# Linux / macOS:  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
# Windows:        see WINDOWS_SETUP.md (CUDA: use the Ninja generator from a Visual Studio developer prompt, or the VS generator with the CUDA toolkit's
#                 Visual Studio integration installed)
# One-step installers that fetch every dependency and produce ready binaries in dist/: install_linux.sh, install_macos.sh, install_windows.ps1
#
# Kinect V2 depth pipelines (AUTO = use it when the libfreenect2 you build against has it, OFF = leave it out of the library;
# the CPU pipeline is always there):
#   -DONLYKINECT_V2_CUDA=AUTO|OFF   -DONLYKINECT_V2_OPENCL=AUTO|OFF   -DONLYKINECT_V2_OPENGL=AUTO|OFF
#   -DONLYKINECT_OUTPUT_SUFFIX=-cuda   appended to the library's name (libonlykinect-cuda.so), to keep builds apart
#
# GPU acceleration of OnlyKinect's own processing (the detector's clustering step; needs the CUDA toolkit, nvcc). This is separate from the libfreenect2 pipelines above:
#   -DONLYKINECT_CUDA=AUTO|ON|OFF   AUTO = use it when nvcc is found, ON = required, OFF = leave it out
#   -DONLYKINECT_CUDA_ARCHITECTURES=75   75 = GTX 16xx / RTX 20xx, 86 = RTX 30xx, 89 = RTX 40xx (several: "75;86"; "native" = the GPU in this machine, CMake 3.24+)
#   -DONLYKINECT_CUDA_ALLOW_UNSUPPORTED_COMPILER=ON   lets nvcc use a host compiler (gcc / Visual Studio) newer than the toolkit officially supports
#   CUDA works on Linux and Windows. Toolkit not found automatically: -DCUDAToolkit_ROOT=<toolkit folder> or the CUDACXX environment variable (full path of nvcc).
#
# GPU acceleration on macOS (there is no CUDA on macOS; Metal is the equivalent, the same clustering step runs as Metal compute shaders, src/MetalAccel.mm):
#   -DONLYKINECT_METAL=AUTO|ON|OFF   AUTO = use it on macOS, ON = required, OFF = leave it out
#
# Backends (each AUTO = use it when found, ON = required, OFF = leave it out):
#   -DONLYKINECT_ENABLE_V1=AUTO|ON|OFF    Kinect for Xbox 360 / Kinect for Windows   (libfreenect)
#   -DONLYKINECT_ENABLE_V2=AUTO|ON|OFF    Kinect for Xbox One                        (libfreenect2)
#
# If CMake cannot find libfreenect or libfreenect2, tell it where they are:
#   -DLIBFREENECT2_ROOT=/path/to/libfreenect2/install   (or its build folder)
#   -DLIBFREENECT_ROOT=/path/to/libfreenect/install
#
#   -DONLYKINECT_BUILD_LIBRARY=ON|OFF     the shared library (default ON)
#   -DONLYKINECT_BUILD_TEST_APP=AUTO|ON|OFF   the preview program (default AUTO: when SDL2 is found)
#   -DONLYKINECT_BUILD_OSC=ON|OFF         onlykinect_osc, the headless VRChat OSC Trackers sender (default ON)
#   -DONLYKINECT_BUILD_TESTS=ON|OFF       unit tests for the OSC encoder and tracker mapping (default ON)
#   -DONLYKINECT_BUILD_EXAMPLES=ON|OFF    examples/hello.c, the smallest program using the library (default OFF)
cmake_minimum_required(VERSION 3.16)
project(OnlyKinect VERSION 2.1.4 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(LIBFREENECT2_ROOT "" CACHE PATH "Folder with libfreenect2")
set(LIBFREENECT_ROOT "" CACHE PATH "Folder with libfreenect")
set(ONLYKINECT_ENABLE_V1 "AUTO" CACHE STRING "Kinect V1 backend (libfreenect): AUTO, ON or OFF")
set(ONLYKINECT_ENABLE_V2 "AUTO" CACHE STRING "Kinect V2 backend (libfreenect2): AUTO, ON or OFF")
set(ONLYKINECT_BUILD_TEST_APP "AUTO" CACHE STRING "Preview test program (needs SDL2): AUTO, ON or OFF")
set(ONLYKINECT_V2_CUDA "AUTO" CACHE STRING "Use the CUDA pipeline of libfreenect2 if it has one: AUTO or OFF")
set(ONLYKINECT_V2_OPENCL "AUTO" CACHE STRING "Use the OpenCL pipeline of libfreenect2 if it has one: AUTO or OFF")
set(ONLYKINECT_V2_OPENGL "AUTO" CACHE STRING "Use the OpenGL pipeline of libfreenect2 if it has one: AUTO or OFF")
set(ONLYKINECT_OUTPUT_SUFFIX "" CACHE STRING "Appended to the name of the library, e.g. -cuda")
set(ONLYKINECT_CUDA "AUTO" CACHE STRING "GPU acceleration of the detector with CUDA (needs the CUDA toolkit): AUTO, ON or OFF")
set(ONLYKINECT_CUDA_ARCHITECTURES "75" CACHE STRING "GPU architectures to build for: 75 = GTX 16xx / RTX 20xx, 86 = RTX 30xx, 89 = RTX 40xx")
set(ONLYKINECT_METAL "AUTO" CACHE STRING "GPU acceleration of the detector with Metal (macOS only): AUTO, ON or OFF")
option(ONLYKINECT_CUDA_ALLOW_UNSUPPORTED_COMPILER "nvcc: accept a host compiler newer than the CUDA toolkit supports" OFF)
set_property(CACHE ONLYKINECT_CUDA PROPERTY STRINGS AUTO ON OFF)
set_property(CACHE ONLYKINECT_METAL PROPERTY STRINGS AUTO ON OFF)
option(ONLYKINECT_BUILD_LIBRARY "Build the shared library" ON)
option(ONLYKINECT_BUILD_STATIC "Also build onlykinect_static for C++ programs" OFF)
option(ONLYKINECT_BUILD_EXAMPLES "Build examples/hello.c" OFF)
option(ONLYKINECT_BUILD_OSC "Build onlykinect_osc, the VRChat OSC Trackers sender" ON)
option(ONLYKINECT_BUILD_TESTS "Build the OSC unit tests" ON)
option(ONLYKINECT_TRACE "Debug: record a detailed trace of every estimator decision into the recording (trace.jsonl.gz)" OFF)
set_property(CACHE ONLYKINECT_ENABLE_V1 PROPERTY STRINGS AUTO ON OFF)
set_property(CACHE ONLYKINECT_ENABLE_V2 PROPERTY STRINGS AUTO ON OFF)
set_property(CACHE ONLYKINECT_BUILD_TEST_APP PROPERTY STRINGS AUTO ON OFF)

find_package(Threads REQUIRED)

#libfreenect2 (Kinect V2)
set(ONLYKINECT_HAS_V2 0)
if(NOT ONLYKINECT_ENABLE_V2 STREQUAL "OFF")
    find_path(FREENECT2_INCLUDE_DIR libfreenect2/libfreenect2.hpp HINTS "${LIBFREENECT2_ROOT}/include")
    find_path(FREENECT2_CONFIG_DIR libfreenect2/config.h
        HINTS "${LIBFREENECT2_ROOT}/include" "${LIBFREENECT2_ROOT}" "${LIBFREENECT2_ROOT}/build")
    find_library(FREENECT2_LIBRARY NAMES freenect2
        HINTS "${LIBFREENECT2_ROOT}/lib" "${LIBFREENECT2_ROOT}/lib64" "${LIBFREENECT2_ROOT}/build/lib")
    if(FREENECT2_INCLUDE_DIR AND FREENECT2_CONFIG_DIR AND FREENECT2_LIBRARY)
        set(ONLYKINECT_HAS_V2 1)
    elseif(ONLYKINECT_ENABLE_V2 STREQUAL "ON")
        message(FATAL_ERROR "Kinect V2 support was requested but libfreenect2 was not found. Set LIBFREENECT2_ROOT.")
    else()
        message(STATUS "libfreenect2 not found: building WITHOUT Kinect V2 support (set LIBFREENECT2_ROOT to add it)")
    endif()
endif()

#libfreenect (Kinect V1)
set(ONLYKINECT_HAS_V1 0)
if(NOT ONLYKINECT_ENABLE_V1 STREQUAL "OFF")
    find_path(FREENECT_INCLUDE_DIR libfreenect.h HINTS "${LIBFREENECT_ROOT}/include" PATH_SUFFIXES libfreenect)
    find_library(FREENECT_LIBRARY NAMES freenect HINTS "${LIBFREENECT_ROOT}/lib" "${LIBFREENECT_ROOT}/lib64")
    if(FREENECT_INCLUDE_DIR AND FREENECT_LIBRARY)
        set(ONLYKINECT_HAS_V1 1)
    elseif(ONLYKINECT_ENABLE_V1 STREQUAL "ON")
        message(FATAL_ERROR "Kinect V1 support was requested but libfreenect was not found. Set LIBFREENECT_ROOT.")
    else()
        message(STATUS "libfreenect not found: building WITHOUT Kinect V1 support (set LIBFREENECT_ROOT to add it)")
    endif()
endif()

set(ONLYKINECT_PIPELINES "CPU")
set(ONLYKINECT_PIPELINE_DEFINITIONS "")
if(ONLYKINECT_HAS_V2)
    file(READ "${FREENECT2_CONFIG_DIR}/libfreenect2/config.h" ONLYKINECT_F2_CONFIG)
    foreach(pipeline CUDA OPENCL OPENGL)
        if(ONLYKINECT_F2_CONFIG MATCHES "#define[ \t]+LIBFREENECT2_WITH_${pipeline}_SUPPORT")
            if(ONLYKINECT_V2_${pipeline} STREQUAL "OFF")
                list(APPEND ONLYKINECT_PIPELINE_DEFINITIONS ONLYKINECT_DISABLE_${pipeline})
                message(STATUS "Kinect V2 ${pipeline} pipeline: present in libfreenect2, left out on request")
            else()
                list(APPEND ONLYKINECT_PIPELINES ${pipeline})
            endif()
        elseif(NOT ONLYKINECT_V2_${pipeline} STREQUAL "OFF")
            message(STATUS "Kinect V2 ${pipeline} pipeline: not in this libfreenect2")
        endif()
    endforeach()
    string(REPLACE ";" ", " ONLYKINECT_PIPELINES_TEXT "${ONLYKINECT_PIPELINES}")
    message(STATUS "Kinect V2 depth pipelines in this library: ${ONLYKINECT_PIPELINES_TEXT}")
endif()
message(STATUS "OnlyKinect backends: Kinect V1 = ${ONLYKINECT_HAS_V1}, Kinect V2 = ${ONLYKINECT_HAS_V2}")


#CUDA (OnlyKinect's own GPU code, src/CudaAccel.cu): the library works without it, with it the detector's clustering runs on the GPU when one is found at run time.
#Linux and Windows. macOS has no CUDA: it gets the Metal backend below.
set(ONLYKINECT_HAS_CUDA 0)
if(APPLE)
    if(ONLYKINECT_CUDA STREQUAL "ON")
        message(FATAL_ERROR "CUDA does not exist on macOS. Use the Metal backend instead (-DONLYKINECT_METAL=AUTO|ON, the default) and -DONLYKINECT_CUDA=OFF.")
    endif()
elseif(NOT ONLYKINECT_CUDA STREQUAL "OFF" AND CMAKE_VERSION VERSION_LESS 3.18)
    message(STATUS "CMake ${CMAKE_VERSION} is too old for OnlyKinect's CUDA code (needs 3.18): building WITHOUT it")
elseif(NOT ONLYKINECT_CUDA STREQUAL "OFF")
    include(CheckLanguage)
    set(ONLYKINECT_CUDA_ARCH_VALUE "${ONLYKINECT_CUDA_ARCHITECTURES}")
    if(ONLYKINECT_CUDA_ARCH_VALUE STREQUAL "native" AND CMAKE_VERSION VERSION_LESS 3.24)
        message(STATUS "CUDA architectures 'native' needs CMake 3.24, using 75")
        set(ONLYKINECT_CUDA_ARCH_VALUE "75")
    endif()
    if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
        set(CMAKE_CUDA_ARCHITECTURES "${ONLYKINECT_CUDA_ARCH_VALUE}")
    endif()
    if(ONLYKINECT_CUDA_ALLOW_UNSUPPORTED_COMPILER)
        set(ENV{CUDAFLAGS} "-allow-unsupported-compiler $ENV{CUDAFLAGS}")
        set(CMAKE_CUDA_FLAGS "${CMAKE_CUDA_FLAGS} -allow-unsupported-compiler")
    endif()
    check_language(CUDA)
    if(CMAKE_CUDA_COMPILER)
        enable_language(CUDA)
        find_package(CUDAToolkit QUIET)
        if(CUDAToolkit_FOUND)
            set(ONLYKINECT_HAS_CUDA 1)
            message(STATUS "CUDA ${CUDAToolkit_VERSION} found: OnlyKinect is built with GPU clustering (architectures: ${CMAKE_CUDA_ARCHITECTURES})")
        endif()
    endif()
    if(NOT ONLYKINECT_HAS_CUDA)
        if(ONLYKINECT_CUDA STREQUAL "ON")
            message(FATAL_ERROR "CUDA was requested (ONLYKINECT_CUDA=ON) but nvcc / the CUDA toolkit was not found. Install the toolkit (nvcc --version must work; on Windows use the Ninja generator from a Visual Studio developer prompt or install the toolkit's Visual Studio integration) or use -DONLYKINECT_CUDA=OFF.")
        endif()
        message(STATUS "CUDA toolkit not found: building WITHOUT OnlyKinect GPU clustering (the CPU code is used)")
    endif()
endif()

#Metal (OnlyKinect's own GPU code on macOS, src/MetalAccel.mm): the equivalent of the CUDA code above, same detector step, same result
set(ONLYKINECT_HAS_METAL 0)
if(NOT APPLE)
    if(ONLYKINECT_METAL STREQUAL "ON")
        message(FATAL_ERROR "Metal exists only on macOS. Use -DONLYKINECT_CUDA for NVIDIA GPUs on Linux / Windows.")
    endif()
elseif(NOT ONLYKINECT_METAL STREQUAL "OFF")
    find_library(ONLYKINECT_METAL_FRAMEWORK Metal)
    find_library(ONLYKINECT_FOUNDATION_FRAMEWORK Foundation)
    if(ONLYKINECT_METAL_FRAMEWORK AND ONLYKINECT_FOUNDATION_FRAMEWORK)
        enable_language(OBJCXX)
        set(CMAKE_OBJCXX_STANDARD 17)
        set(CMAKE_OBJCXX_STANDARD_REQUIRED ON)
        set(ONLYKINECT_HAS_METAL 1)
        message(STATUS "Metal found: OnlyKinect is built with GPU clustering on macOS")
    elseif(ONLYKINECT_METAL STREQUAL "ON")
        message(FATAL_ERROR "Metal was requested (ONLYKINECT_METAL=ON) but the Metal framework was not found (install Xcode or the Command Line Tools).")
    else()
        message(STATUS "Metal framework not found: building WITHOUT OnlyKinect GPU clustering (the CPU code is used)")
    endif()
endif()

set(ONLYKINECT_INCLUDE_DIRS include)
set(ONLYKINECT_LINK_LIBS Threads::Threads)
if(ONLYKINECT_HAS_V2)
    list(APPEND ONLYKINECT_INCLUDE_DIRS ${FREENECT2_INCLUDE_DIR} ${FREENECT2_CONFIG_DIR})
    list(APPEND ONLYKINECT_LINK_LIBS ${FREENECT2_LIBRARY})
endif()
if(ONLYKINECT_HAS_V1)
    list(APPEND ONLYKINECT_INCLUDE_DIRS ${FREENECT_INCLUDE_DIR})
    list(APPEND ONLYKINECT_LINK_LIBS ${FREENECT_LIBRARY})
endif()

add_library(onlykinect_objects OBJECT
    src/BodyCutout.cpp
    src/FrameStream.cpp
    src/Humanoid.cpp
    src/HumanoidDetector.cpp
    src/HumanoidTracker.cpp
    src/KinectDevice.cpp
    src/KinectHandler.cpp
    src/KinectStream.cpp
    src/LedIndicator.cpp
    src/OkLog.cpp
    src/OnlyKinectApi.cpp
    src/Photo.cpp
    src/SessionRecorder.cpp
    src/SkeletonEstimator.cpp
    src/SkeletonPost.cpp)

#zlib is optional: with it the session recorder writes compressed files (about 5x smaller)
find_package(ZLIB QUIET)
if(ZLIB_FOUND)
    message(STATUS "zlib found: session recordings will be compressed")
    list(APPEND ONLYKINECT_LINK_LIBS ZLIB::ZLIB)
    set(ONLYKINECT_ZLIB_DEFINITION ONLYKINECT_HAS_ZLIB)
    #the objects are compiled without linking, so they need zlib's include folder themselves (not in a system path on Windows / vcpkg)
    target_include_directories(onlykinect_objects PRIVATE ${ZLIB_INCLUDE_DIRS})
else()
    message(STATUS "zlib not found: session recordings will be uncompressed (install zlib1g-dev for smaller files)")
endif()

target_include_directories(onlykinect_objects PUBLIC ${ONLYKINECT_INCLUDE_DIRS})
if(ONLYKINECT_HAS_CUDA)
    target_sources(onlykinect_objects PRIVATE src/CudaAccel.cu)
    target_compile_definitions(onlykinect_objects PUBLIC ONLYKINECT_CUDA)
    # --fmad=false: the distance test must round exactly like the CPU code
    target_compile_options(onlykinect_objects PRIVATE $<$<COMPILE_LANGUAGE:CUDA>:--fmad=false>)
    list(APPEND ONLYKINECT_LINK_LIBS CUDA::cudart_static)
endif()
if(ONLYKINECT_HAS_METAL)
    target_sources(onlykinect_objects PRIVATE src/MetalAccel.mm)
    set_source_files_properties(src/MetalAccel.mm PROPERTIES COMPILE_OPTIONS "-fobjc-arc")
    target_compile_definitions(onlykinect_objects PUBLIC ONLYKINECT_METAL)
    list(APPEND ONLYKINECT_LINK_LIBS "-framework Metal" "-framework Foundation")
endif()
target_compile_definitions(onlykinect_objects PUBLIC
    ONLYKINECT_HAS_V1=${ONLYKINECT_HAS_V1}
    ONLYKINECT_HAS_V2=${ONLYKINECT_HAS_V2}
    ${ONLYKINECT_ZLIB_DEFINITION}
    $<$<BOOL:${ONLYKINECT_TRACE}>:ONLYKINECT_TRACE>
    ${ONLYKINECT_PIPELINE_DEFINITIONS})
set_target_properties(onlykinect_objects PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    CXX_VISIBILITY_PRESET hidden
    CUDA_VISIBILITY_PRESET hidden
    OBJCXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON)

if(MSVC)
    # only for the C++ compiler: nvcc does not understand /W3 and /utf-8 (the host compiler options for it are below)
    target_compile_options(onlykinect_objects PRIVATE $<$<COMPILE_LANGUAGE:CXX>:/W3> $<$<COMPILE_LANGUAGE:CXX>:/utf-8>)
    if(ONLYKINECT_HAS_CUDA)
        target_compile_options(onlykinect_objects PRIVATE $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=/utf-8>)
    endif()
    # NOMINMAX: windows.h otherwise defines min/max macros that break std::min/std::max.
    target_compile_definitions(onlykinect_objects PUBLIC NOMINMAX _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(onlykinect_objects PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra>)
endif()

# found without LD_LIBRARY_PATH.
set(ONLYKINECT_RPATH_DIRS "")
foreach(kinect_lib ${FREENECT2_LIBRARY} ${FREENECT_LIBRARY})
    if(kinect_lib)
        get_filename_component(kinect_lib_dir "${kinect_lib}" DIRECTORY)
        if(NOT kinect_lib_dir MATCHES "^/(usr/)?lib")
            list(APPEND ONLYKINECT_RPATH_DIRS "${kinect_lib_dir}")
        endif()
    endif()
endforeach()
list(REMOVE_DUPLICATES ONLYKINECT_RPATH_DIRS)

if(ONLYKINECT_BUILD_LIBRARY)
    add_library(onlykinect SHARED $<TARGET_OBJECTS:onlykinect_objects>)
    target_link_libraries(onlykinect PRIVATE ${ONLYKINECT_LINK_LIBS})
    target_include_directories(onlykinect INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
    set_target_properties(onlykinect PROPERTIES
        OUTPUT_NAME "onlykinect${ONLYKINECT_OUTPUT_SUFFIX}"
        VERSION ${PROJECT_VERSION}
        SOVERSION ${PROJECT_VERSION_MAJOR}
        MACOSX_RPATH ON
        BUILD_RPATH_USE_ORIGIN ON)
    if(UNIX AND NOT APPLE)
        if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/onlykinect.map")
            target_link_options(onlykinect PRIVATE "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/onlykinect.map")
        endif()
        set_target_properties(onlykinect PROPERTIES BUILD_RPATH "$ORIGIN;${ONLYKINECT_RPATH_DIRS}" INSTALL_RPATH "$ORIGIN;${ONLYKINECT_RPATH_DIRS}")
    elseif(APPLE)
        set_target_properties(onlykinect PROPERTIES BUILD_RPATH "@loader_path;${ONLYKINECT_RPATH_DIRS}" INSTALL_RPATH "@loader_path;${ONLYKINECT_RPATH_DIRS}")
    endif()

    install(TARGETS onlykinect RUNTIME DESTINATION bin LIBRARY DESTINATION lib ARCHIVE DESTINATION lib)
    install(FILES include/OnlyKinect.h DESTINATION include)
    install(DIRECTORY bindings/csharp DESTINATION share/onlykinect)
endif()

if(ONLYKINECT_BUILD_STATIC)
    add_library(onlykinect_static STATIC $<TARGET_OBJECTS:onlykinect_objects>)
    target_include_directories(onlykinect_static PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> ${ONLYKINECT_INCLUDE_DIRS})
    target_compile_definitions(onlykinect_static PUBLIC
        ONLYKINECT_HAS_V1=${ONLYKINECT_HAS_V1}
        ONLYKINECT_HAS_V2=${ONLYKINECT_HAS_V2}
        ${ONLYKINECT_PIPELINE_DEFINITIONS}
        $<$<BOOL:${ONLYKINECT_HAS_CUDA}>:ONLYKINECT_CUDA>
        $<$<BOOL:${ONLYKINECT_HAS_METAL}>:ONLYKINECT_METAL>
        ONLYKINECT_STATIC)
    target_link_libraries(onlykinect_static PUBLIC ${ONLYKINECT_LINK_LIBS})
    install(TARGETS onlykinect_static ARCHIVE DESTINATION lib)
    install(DIRECTORY include/ DESTINATION include/onlykinect FILES_MATCHING PATTERN "*.h")
endif()

if(ONLYKINECT_BUILD_EXAMPLES AND ONLYKINECT_BUILD_LIBRARY)
    enable_language(C)
    add_executable(hello examples/hello.c)
    target_link_libraries(hello PRIVATE onlykinect)
    if(NOT MSVC)
        target_link_libraries(hello PRIVATE m)
    endif()
endif()
if(ONLYKINECT_BUILD_EXAMPLES AND ONLYKINECT_BUILD_STATIC)
    add_executable(classes_demo examples/cpp/ClassesDemo.cpp)         # the C++ classes used directly
    target_link_libraries(classes_demo PRIVATE onlykinect_static)
    if(MSVC)
        target_compile_definitions(classes_demo PRIVATE NOMINMAX)   # windows.h (pulled in by libfreenect) defines min/max macros
    endif()
endif()

#the test program
set(ONLYKINECT_TEST_APP_WANTED OFF)
if(NOT ONLYKINECT_BUILD_TEST_APP STREQUAL "OFF")
    # SDL2: Linux: sudo apt install libsdl2-dev     macOS: brew install sdl2     Windows: vcpkg install sdl2
    find_package(SDL2 CONFIG QUIET)
    if(NOT SDL2_FOUND)
        find_package(PkgConfig QUIET)
        if(PkgConfig_FOUND)
            pkg_check_modules(SDL2_PKG QUIET IMPORTED_TARGET sdl2)
            if(SDL2_PKG_FOUND)
                add_library(SDL2::SDL2 ALIAS PkgConfig::SDL2_PKG)
            endif()
        endif()
    endif()
    if(TARGET SDL2::SDL2)
        set(ONLYKINECT_SDL_TARGET SDL2::SDL2)
    elseif(TARGET SDL2::SDL2-static)
        set(ONLYKINECT_SDL_TARGET SDL2::SDL2-static)
    endif()
    if(ONLYKINECT_SDL_TARGET)
        set(ONLYKINECT_TEST_APP_WANTED ON)
    elseif(ONLYKINECT_BUILD_TEST_APP STREQUAL "ON")
        message(FATAL_ERROR "SDL2 not found (Linux: libsdl2-dev, macOS: brew install sdl2, Windows: vcpkg install sdl2).")
    else()
        message(STATUS "SDL2 not found: the preview test program is not built")
    endif()
endif()

if(ONLYKINECT_TEST_APP_WANTED)
    add_executable(OnlyKinect
        main.cpp
        src/Main.cpp
        src/PreviewWindow.cpp
        $<TARGET_OBJECTS:onlykinect_objects>)
    target_include_directories(OnlyKinect PRIVATE ${ONLYKINECT_INCLUDE_DIRS})
    target_compile_definitions(OnlyKinect PRIVATE
        ONLYKINECT_HAS_V1=${ONLYKINECT_HAS_V1}
        ONLYKINECT_HAS_V2=${ONLYKINECT_HAS_V2}
        ${ONLYKINECT_PIPELINE_DEFINITIONS})
    target_link_libraries(OnlyKinect PRIVATE ${ONLYKINECT_SDL_TARGET} ${ONLYKINECT_LINK_LIBS})
    if(APPLE)
        set_target_properties(OnlyKinect PROPERTIES INSTALL_RPATH "@executable_path;@loader_path")
    elseif(UNIX)
        set_target_properties(OnlyKinect PROPERTIES INSTALL_RPATH "$ORIGIN")
    endif()
    install(TARGETS OnlyKinect RUNTIME DESTINATION bin)
    if(APPLE)
        set_target_properties(OnlyKinect PROPERTIES BUILD_RPATH "@executable_path;${ONLYKINECT_RPATH_DIRS}")
    elseif(UNIX)
        set_target_properties(OnlyKinect PROPERTIES BUILD_RPATH "$ORIGIN;${ONLYKINECT_RPATH_DIRS}")
    endif()
    if(WIN32)
        # OnlyKinect.exe and onlykinect.dll differ only in letter case, and Windows file names are case-insensitive:
        # without this both link steps write the same OnlyKinect.lib / .exp / .pdb and fail with LNK1104.
        set_target_properties(OnlyKinect PROPERTIES
            ARCHIVE_OUTPUT_NAME OnlyKinectExe
            ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/exe-implib"
            PDB_NAME OnlyKinectExe)
    endif()
    if(MSVC)
        target_compile_options(OnlyKinect PRIVATE /W3 /utf-8)
        target_compile_definitions(OnlyKinect PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
    else()
        target_compile_options(OnlyKinect PRIVATE -Wall -Wextra)
    endif()
endif()

#onlykinect_osc: skeleton -> VRChat OSC Trackers (standalone Quest 3 or PC VRChat).
#It is headless and does not need SDL2. The OSC codec and mapper live in
#src/VrchatOsc.cpp; src/OscCli.cpp only handles arguments, the Kinect and the loop.
if(ONLYKINECT_BUILD_OSC)
    add_executable(onlykinect_osc
        src/OscCli.cpp
        src/VrchatOsc.cpp
        $<TARGET_OBJECTS:onlykinect_objects>)
    target_include_directories(onlykinect_osc PRIVATE ${ONLYKINECT_INCLUDE_DIRS})
    target_compile_definitions(onlykinect_osc PRIVATE
        ONLYKINECT_HAS_V1=${ONLYKINECT_HAS_V1}
        ONLYKINECT_HAS_V2=${ONLYKINECT_HAS_V2}
        ${ONLYKINECT_PIPELINE_DEFINITIONS})
    target_link_libraries(onlykinect_osc PRIVATE ${ONLYKINECT_LINK_LIBS})
    if(WIN32)
        target_link_libraries(onlykinect_osc PRIVATE ws2_32)
    endif()
    if(MSVC)
        target_compile_options(onlykinect_osc PRIVATE /W3 /utf-8)
        target_compile_definitions(onlykinect_osc PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
    else()
        target_compile_options(onlykinect_osc PRIVATE -Wall -Wextra)
    endif()
    install(TARGETS onlykinect_osc RUNTIME DESTINATION bin)
    if(APPLE)
        set_target_properties(onlykinect_osc PROPERTIES BUILD_RPATH "@executable_path;${ONLYKINECT_RPATH_DIRS}")
    elseif(UNIX)
        set_target_properties(onlykinect_osc PROPERTIES BUILD_RPATH "$ORIGIN;${ONLYKINECT_RPATH_DIRS}")
    endif()
endif()

if(ONLYKINECT_BUILD_TESTS)
    enable_testing()
    add_executable(osc_tests tests/osc_tests.cpp src/VrchatOsc.cpp)
    target_include_directories(osc_tests PRIVATE include src)
    if(WIN32)
        target_link_libraries(osc_tests PRIVATE ws2_32)
    elseif(NOT APPLE)
        target_link_libraries(osc_tests PRIVATE m)
    endif()
    if(MSVC)
        target_compile_options(osc_tests PRIVATE /W3 /utf-8)
        target_compile_definitions(osc_tests PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
    else()
        target_compile_options(osc_tests PRIVATE -Wall -Wextra)
    endif()
    add_test(NAME osc_tests COMMAND osc_tests)
endif()

#windows
# libusb-1.0.dll (and glfw3.dll / turbojpeg.dll if your libfreenect2 was built with
# them) must be there too; see WINDOWS_SETUP.md.
if(WIN32)
    set(ONLYKINECT_DLLS "")
    foreach(lib FREENECT2_LIBRARY FREENECT_LIBRARY)
        if(${lib})
            get_filename_component(libdir "${${lib}}" DIRECTORY)
            file(GLOB found_dlls "${libdir}/../bin/*.dll" "${libdir}/*.dll")
            list(APPEND ONLYKINECT_DLLS ${found_dlls})
        endif()
    endforeach()
    list(REMOVE_DUPLICATES ONLYKINECT_DLLS)
    foreach(target onlykinect OnlyKinect onlykinect_osc)
        if(TARGET ${target})
            foreach(dll ${ONLYKINECT_DLLS})
                add_custom_command(TARGET ${target} POST_BUILD
                    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${dll}" "$<TARGET_FILE_DIR:${target}>")
            endforeach()
        endif()
    endforeach()
endif()

#okreplay: runs recordings made by the session recorder through the detector and estimator again (needs no Kinect)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tools/Replay.cpp")
add_executable(okreplay
    tools/Replay.cpp
    src/SessionRecorder.cpp
    src/SkeletonEstimator.cpp
    src/HumanoidDetector.cpp
    src/Humanoid.cpp)
target_include_directories(okreplay PRIVATE include)
target_link_libraries(okreplay PRIVATE Threads::Threads)
if(ONLYKINECT_HAS_CUDA)
    target_sources(okreplay PRIVATE src/CudaAccel.cu)
    target_compile_definitions(okreplay PRIVATE ONLYKINECT_CUDA)
    target_compile_options(okreplay PRIVATE $<$<COMPILE_LANGUAGE:CUDA>:--fmad=false>)
    target_link_libraries(okreplay PRIVATE CUDA::cudart_static)
endif()
if(ONLYKINECT_HAS_METAL)
    target_sources(okreplay PRIVATE src/MetalAccel.mm)
    set_source_files_properties(src/MetalAccel.mm PROPERTIES COMPILE_OPTIONS "-fobjc-arc")
    target_compile_definitions(okreplay PRIVATE ONLYKINECT_METAL)
    target_link_libraries(okreplay PRIVATE "-framework Metal" "-framework Foundation")
endif()
if(ZLIB_FOUND)
    target_compile_definitions(okreplay PRIVATE ONLYKINECT_HAS_ZLIB)
    target_link_libraries(okreplay PRIVATE ZLIB::ZLIB)
endif()
endif()
