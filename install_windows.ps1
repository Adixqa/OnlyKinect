<#
RUN AS ADMIN!!!

.PARAMETER Cuda
    Auto (default): use CUDA when the toolkit is there, install it when an NVIDIA GPU is present. On: required. Off: never.

.PARAMETER NoPackages
    Do not call winget (you installed Git, CMake, Ninja, Visual Studio with the C++ workload and optionally CUDA yourself).

.PARAMETER NoV1
    Do not try to build libfreenect (Kinect V1).

.PARAMETER Libfreenect2Cuda
    Build libfreenect2 with its CUDA depth pipeline (it is always built from source, vcpkg has no libfreenect2 port). Experimental: when it
    fails libfreenect2 is built without CUDA. This is separate from OnlyKinect's own CUDA code, which is always built when CUDA is found.

.PARAMETER InstallZadig
    Install Zadig with winget (the tool that replaces the Kinect's USB driver, see WINDOWS_SETUP.md).

.PARAMETER Clean
    Delete .\.deps .\build .\dist first.
#>
[CmdletBinding()]
param(
    [ValidateSet('Auto', 'On', 'Off')]
    [string]$Cuda = 'Auto',
    [switch]$NoPackages,
    [switch]$NoV1,
    [switch]$Libfreenect2Cuda,
    [switch]$InstallZadig,
    [switch]$Clean
)

$ErrorActionPreference = 'Stop'

$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$Deps = Join-Path $Root '.deps'
$Vcpkg = Join-Path $Deps 'vcpkg'
$Prefix = Join-Path $Deps 'install'
$Build = Join-Path $Root 'build\windows'
$Dist = Join-Path $Root 'dist\windows-x64'
$Triplet = 'x64-windows'
$VcpkgInstalled = Join-Path $Vcpkg "installed\$Triplet"
$Jobs = [Environment]::ProcessorCount

function Write-Step([string]$Text) { Write-Host ""; Write-Host "==> $Text" -ForegroundColor Cyan }
function Write-Warn([string]$Text) { Write-Host "WARNING: $Text" -ForegroundColor Yellow }
function ToCMakePath([string]$Path) { return $Path.Replace('\', '/') }

function Test-Command([string]$Name) {
    return [bool](Get-Command $Name -ErrorAction SilentlyContinue)
}

function Invoke-Native {
    param([string]$File, [string[]]$Arguments)
    & $File @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$File failed with exit code $LASTEXITCODE" }
}

function Invoke-NativeLogged {
    param([string]$Log, [string]$File, [string[]]$Arguments)
    $previous = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        & $File @Arguments *>> $Log
        $code = $LASTEXITCODE
    } finally {
        $ErrorActionPreference = $previous
    }
    if ($code -ne 0) {
        Write-Host "---- last lines of $Log ----" -ForegroundColor Yellow
        if (Test-Path $Log) { Get-Content $Log -Tail 40 | ForEach-Object { Write-Host $_ } }
        Write-Host '----' -ForegroundColor Yellow
        throw "$File failed with exit code $code (see $Log)"
    }
}

function Update-SessionPath {
    $machine = [Environment]::GetEnvironmentVariable('Path', 'Machine')
    $user = [Environment]::GetEnvironmentVariable('Path', 'User')
    $env:Path = "$machine;$user"
    foreach ($name in @('CUDA_PATH')) {
        $value = [Environment]::GetEnvironmentVariable($name, 'Machine')
        if ($value) { [Environment]::SetEnvironmentVariable($name, $value, 'Process') }
    }
}

function Test-Admin {
    $identity = [Security.Principal.WindowsIdentity]::GetCurrent()
    $principal = New-Object Security.Principal.WindowsPrincipal($identity)
    return $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
}

function Install-WithWinget([string]$Id, [string[]]$Extra = @()) {
    if (-not (Test-Command 'winget')) {
        throw "winget was not found. Install 'App Installer' from the Microsoft Store, or install $Id by hand and run this script with -NoPackages."
    }
    if (-not (Test-Admin)) {
        throw "Installing $Id needs an elevated window. Open PowerShell with 'Run as administrator' and run this script again."
    }
    Write-Host "winget install $Id"
    $arguments = @('install', '--id', $Id, '-e', '--accept-package-agreements', '--accept-source-agreements') + $Extra
    & winget @arguments
    Update-SessionPath
}

function Find-VisualStudio {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
    if (-not (Test-Path $vswhere)) { return $null }
    $path = & $vswhere -latest -products '*' -requires 'Microsoft.VisualStudio.Component.VC.Tools.x86.x64' -property installationPath
    if ($path) { return ($path | Select-Object -First 1) }
    return $null
}

function Import-VisualStudioEnvironment {
    $vs = Find-VisualStudio
    if (-not $vs) { throw "Visual Studio with the 'Desktop development with C++' workload was not found." }
    $bat = Join-Path $vs 'VC\Auxiliary\Build\vcvars64.bat'
    if (-not (Test-Path $bat)) { throw "vcvars64.bat was not found in $vs" }
    $lines = & cmd.exe /c "`"$bat`" >nul 2>&1 && set"
    foreach ($line in $lines) {
        if ($line -match '^([^=]+)=(.*)$') {
            [Environment]::SetEnvironmentVariable($Matches[1], $Matches[2], 'Process')
        }
    }
    if (-not (Test-Command 'cl')) { throw "cl.exe is not available after loading $bat" }
}

function Find-Nvcc {
    $command = Get-Command 'nvcc' -ErrorAction SilentlyContinue
    if ($command) { return $command.Source }
    if ($env:CUDA_PATH) {
        $candidate = Join-Path $env:CUDA_PATH 'bin\nvcc.exe'
        if (Test-Path $candidate) { return $candidate }
    }
    $base = Join-Path $env:ProgramFiles 'NVIDIA GPU Computing Toolkit\CUDA'
    if (Test-Path $base) {
        $found = Get-ChildItem -Path $base -Directory -Filter 'v*' | Sort-Object Name -Descending | ForEach-Object { Join-Path $_.FullName 'bin\nvcc.exe' } | Where-Object { Test-Path $_ } | Select-Object -First 1
        if ($found) { return $found }
    }
    return $null
}

function Test-NvidiaGpu {
    try {
        $names = Get-CimInstance Win32_VideoController | ForEach-Object { $_.Name }
        return [bool]($names | Where-Object { $_ -match 'NVIDIA' })
    } catch {
        return $false
    }
}

function Get-CudaArchitectures {
    $arch = ''
    $smi = Get-Command 'nvidia-smi' -ErrorAction SilentlyContinue
    if (-not $smi) {
        $fallback = Join-Path $env:SystemRoot 'System32\nvidia-smi.exe'
        if (Test-Path $fallback) { $smi = Get-Item $fallback }
    }
    if ($smi) {
        try {
            $path = if ($smi.Source) { $smi.Source } else { $smi.FullName }
            $values = & $path --query-gpu=compute_cap --format=csv,noheader 2>$null
            $arch = (($values | ForEach-Object { $_.Trim().Replace('.', '') } | Where-Object { $_ -match '^\d+$' } | Sort-Object -Unique) -join ';')
        } catch {
            $arch = ''
        }
    }
    if ($arch -notmatch '^\d+(;\d+)*$') { $arch = '75' }
    return $arch
}

function Get-OrUpdateRepo([string]$Url, [string]$Directory) {
    if (Test-Path (Join-Path $Directory '.git')) {
        try { Invoke-Native 'git' @('-C', $Directory, 'pull', '--ff-only', '--quiet') } catch { Write-Warn "could not update $Directory, using the copy that is there" }
    } else {
        Invoke-Native 'git' @('-c', 'advice.detachedHead=false', 'clone', '--depth', '1', '--quiet', $Url, $Directory)
    }
}

if ($Clean) {
    Write-Step 'Cleaning .deps, build and dist'
    foreach ($folder in @($Deps, (Join-Path $Root 'build'), (Join-Path $Root 'dist'))) {
        if (Test-Path $folder) { Remove-Item -Recurse -Force $folder }
    }
}
New-Item -ItemType Directory -Force -Path $Deps | Out-Null
New-Item -ItemType Directory -Force -Path $Prefix | Out-Null

if (-not [Environment]::Is64BitOperatingSystem) { throw 'Only 64-bit Windows is supported.' }

if (-not $NoPackages) {
    Write-Step 'Checking build tools'
    Update-SessionPath
    if (-not (Test-Command 'git')) { Install-WithWinget 'Git.Git' }
    if (-not (Test-Command 'cmake')) { Install-WithWinget 'Kitware.CMake' }
    if (-not (Test-Command 'ninja')) { Install-WithWinget 'Ninja-build.Ninja' }
    if (-not (Find-VisualStudio)) {
        Install-WithWinget 'Microsoft.VisualStudio.2022.BuildTools' @('--override', '--wait --passive --norestart --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended')
    }
}

foreach ($tool in @('git', 'cmake', 'ninja')) {
    if (-not (Test-Command $tool)) { throw "$tool was not found on PATH. Install it (or open a new PowerShell window if it was just installed) and run this script again." }
}

Write-Step 'Loading the Visual Studio C++ environment'
Import-VisualStudioEnvironment

$Nvcc = $null
if ($Cuda -ne 'Off') {
    $Nvcc = Find-Nvcc
    if (-not $Nvcc -and -not $NoPackages -and (Test-NvidiaGpu)) {
        Write-Step 'Installing the CUDA Toolkit (large download)'
        try {
            Install-WithWinget 'Nvidia.CUDA'
            Import-VisualStudioEnvironment
        } catch {
            Write-Warn "CUDA Toolkit installation failed: $($_.Exception.Message)"
        }
        $Nvcc = Find-Nvcc
    }
}
if ($Cuda -eq 'On' -and -not $Nvcc) { throw '-Cuda On but nvcc was not found. Install the CUDA Toolkit (https://developer.nvidia.com/cuda-downloads).' }
if ($Nvcc) {
    $env:CUDACXX = $Nvcc
    $env:Path = (Split-Path -Parent $Nvcc) + ';' + $env:Path
    Write-Host "CUDA toolkit: $Nvcc"
    $CudaArchitectures = Get-CudaArchitectures
    Write-Host "CUDA architectures: $CudaArchitectures"
} else {
    Write-Host 'CUDA: not used (no toolkit found or -Cuda Off)'
    $CudaArchitectures = '75'
}

if ($InstallZadig -and -not $NoPackages) {
    Write-Step 'Installing Zadig'
    try { Install-WithWinget 'akeo.ie.Zadig' } catch { Write-Warn "Zadig was not installed: $($_.Exception.Message)" }
}

Write-Step 'Setting up vcpkg'
Get-OrUpdateRepo 'https://github.com/microsoft/vcpkg.git' $Vcpkg
$VcpkgExe = Join-Path $Vcpkg 'vcpkg.exe'
if (-not (Test-Path $VcpkgExe)) {
    Invoke-Native (Join-Path $Vcpkg 'bootstrap-vcpkg.bat') @('-disableMetrics')
}
$env:VCPKG_ROOT = $Vcpkg
$Toolchain = ToCMakePath (Join-Path $Vcpkg 'scripts\buildsystems\vcpkg.cmake')

Write-Step 'Installing libusb, SDL2, libjpeg-turbo (with TurboJPEG), glfw3 and zlib with vcpkg (the first time this takes a while)'
# vcpkg has no libfreenect2 port, so libfreenect2 is built from source below, against these libraries.
$packages = @('libusb', 'sdl2', 'libjpeg-turbo[turbojpeg]', 'glfw3', 'zlib') | ForEach-Object { "$($_):$Triplet" }
Invoke-Native $VcpkgExe (@('install', '--recurse', '--clean-after-build') + $packages)

function Build-Freenect2([bool]$WithCuda) {
    $f2Src = Join-Path $Deps 'libfreenect2'
    $suffix = if ($WithCuda) { '-cuda' } else { '' }
    $f2Build = Join-Path $Deps "build-libfreenect2$suffix"
    $f2Prefix = Join-Path $Deps "install-libfreenect2$suffix"
    $f2Log = Join-Path $Deps "libfreenect2$suffix.log"
    if (Test-Path $f2Log) { Remove-Item $f2Log -Force }
    Get-OrUpdateRepo 'https://github.com/OpenKinect/libfreenect2.git' $f2Src
    if (Test-Path $f2Build) { Remove-Item -Recurse -Force $f2Build }
    $inc = Join-Path $VcpkgInstalled 'include'
    $lib = Join-Path $VcpkgInstalled 'lib'
    $bin = Join-Path $VcpkgInstalled 'bin'
    foreach ($needed in @((Join-Path $inc 'libusb-1.0\libusb.h'), (Join-Path $lib 'libusb-1.0.lib'), (Join-Path $bin 'libusb-1.0.dll'),
            (Join-Path $inc 'turbojpeg.h'), (Join-Path $lib 'turbojpeg.lib'), (Join-Path $bin 'turbojpeg.dll'),
            (Join-Path $inc 'GLFW\glfw3.h'), (Join-Path $lib 'glfw3dll.lib'), (Join-Path $bin 'glfw3.dll'))) {
        if (-not (Test-Path $needed)) { throw "vcpkg did not install $needed (needed to build libfreenect2)" }
    }
    # libfreenect2's own Find modules do not know the vcpkg layout, so the results are given directly.
    $f2Args = @('-S', $f2Src, '-B', $f2Build, '-G', 'Ninja', '-DCMAKE_BUILD_TYPE=Release',
        "-DCMAKE_INSTALL_PREFIX=$(ToCMakePath $f2Prefix)",
        "-DCMAKE_TOOLCHAIN_FILE=$Toolchain", "-DVCPKG_TARGET_TRIPLET=$Triplet",
        "-DLibUSB_INCLUDE_DIRS=$(ToCMakePath (Join-Path $inc 'libusb-1.0'))",
        "-DLibUSB_LIBRARIES=$(ToCMakePath (Join-Path $lib 'libusb-1.0.lib'))",
        "-DLibUSB_DLL=$(ToCMakePath (Join-Path $bin 'libusb-1.0.dll'))",
        "-DTurboJPEG_INCLUDE_DIRS=$(ToCMakePath $inc)",
        "-DTurboJPEG_LIBRARIES=$(ToCMakePath (Join-Path $lib 'turbojpeg.lib'))",
        "-DTurboJPEG_DLL=$(ToCMakePath (Join-Path $bin 'turbojpeg.dll'))",
        "-DGLFW3_INCLUDE_DIRS=$(ToCMakePath $inc)",
        "-DGLFW3_LIBRARIES=$(ToCMakePath (Join-Path $lib 'glfw3dll.lib'))",
        "-DGLFW3_DLL=$(ToCMakePath (Join-Path $bin 'glfw3.dll'))",
        # vcpkg installs pkgconf; libfreenect2 would then look libusb and GLFW up through it and ignore the paths above
        '-DCMAKE_DISABLE_FIND_PACKAGE_PkgConfig=ON',
        '-DENABLE_OPENCL=OFF', '-DBUILD_EXAMPLES=OFF', '-DBUILD_OPENNI2_DRIVER=OFF',
        '-DCMAKE_POLICY_VERSION_MINIMUM=3.10')
    if ($WithCuda) {
        $cudaRoot = Split-Path -Parent (Split-Path -Parent $Nvcc)
        $f2Args += @('-DENABLE_CUDA=ON', "-DCUDA_TOOLKIT_ROOT_DIR=$(ToCMakePath $cudaRoot)")
    } else {
        $f2Args += '-DENABLE_CUDA=OFF'
    }
    Invoke-NativeLogged $f2Log 'cmake' $f2Args
    Invoke-NativeLogged $f2Log 'cmake' @('--build', $f2Build, '-j', "$Jobs")
    Invoke-NativeLogged $f2Log 'cmake' @('--install', $f2Build)
    New-Item -ItemType Directory -Force -Path (Join-Path $f2Prefix 'bin') | Out-Null
    foreach ($dll in (Get-ChildItem -Path $bin -Filter '*.dll')) {
        Copy-Item -Force $dll.FullName (Join-Path $f2Prefix 'bin')
    }
    return $f2Prefix
}

$Freenect2Root = $null
$Freenect2HasCuda = $false
if ($Libfreenect2Cuda -and $Nvcc) {
    Write-Step 'Building libfreenect2 with its CUDA depth pipeline (experimental)'
    try {
        $Freenect2Root = Build-Freenect2 $true
        $Freenect2HasCuda = $true
    } catch {
        Write-Warn "libfreenect2 with CUDA did not build ($($_.Exception.Message)). Building it without CUDA (OpenGL / CPU pipeline). OnlyKinect's own CUDA code is not affected."
    }
}
if (-not $Freenect2Root) {
    Write-Step 'Building libfreenect2 (Kinect V2)'
    $Freenect2Root = Build-Freenect2 $false
}

$Freenect1Root = $null
if (-not $NoV1) {
    Write-Step 'Building libfreenect (Kinect V1)'
    $f1Src = Join-Path $Deps 'libfreenect'
    $f1Build = Join-Path $Deps 'build-libfreenect'
    $f1Log = Join-Path $Deps 'libfreenect.log'
    if (Test-Path $f1Log) { Remove-Item $f1Log -Force }
    try {
        Invoke-Native (Join-Path $Vcpkg 'vcpkg.exe') @('install', '--clean-after-build', "pthreads:$Triplet")
        Get-OrUpdateRepo 'https://github.com/OpenKinect/libfreenect.git' $f1Src
        # libfreenect builds a shared and a static copy of freenect and of freenect_sync with the same file name (.lib): Ninja refuses that on Windows
        foreach ($relative in @('src\CMakeLists.txt', 'wrappers\c_sync\CMakeLists.txt')) {
            $f1Cmake = Join-Path $f1Src $relative
            if (-not (Test-Path $f1Cmake)) { continue }
            $f1Text = [System.IO.File]::ReadAllText($f1Cmake)
            if ($f1Text -match 'OUTPUT_NAME freenect(_sync)?\)') {
                $f1Text = $f1Text -replace 'OUTPUT_NAME (freenect(?:_sync)?)\)', 'OUTPUT_NAME $1_static)'
                [System.IO.File]::WriteAllText($f1Cmake, $f1Text, (New-Object System.Text.UTF8Encoding($false)))
            }
        }
        if (Test-Path $f1Build) { Remove-Item -Recurse -Force $f1Build }
        $f1Args = @('-S', $f1Src, '-B', $f1Build, '-G', 'Ninja', '-DCMAKE_BUILD_TYPE=Release',
            "-DCMAKE_INSTALL_PREFIX=$(ToCMakePath $Prefix)",
            "-DCMAKE_TOOLCHAIN_FILE=$Toolchain", "-DVCPKG_TARGET_TRIPLET=$Triplet",
            "-DLIBUSB_1_INCLUDE_DIR=$(ToCMakePath (Join-Path $VcpkgInstalled 'include\libusb-1.0'))",
            "-DLIBUSB_1_LIBRARY=$(ToCMakePath (Join-Path $VcpkgInstalled 'lib\libusb-1.0.lib'))",
            # vcpkg's pthreads is version 3 (pthreadVC3.lib); libfreenect's FindThreads only looks for pthreadVC2
            "-DTHREADS_PTHREADS_INCLUDE_DIR=$(ToCMakePath (Join-Path $VcpkgInstalled 'include'))",
            "-DTHREADS_PTHREADS_WIN32_LIBRARY=$(ToCMakePath (Join-Path $VcpkgInstalled 'lib\pthreadVC3.lib'))",
            '-DBUILD_EXAMPLES=OFF', '-DBUILD_FAKENECT=OFF', '-DBUILD_PYTHON3=OFF', '-DBUILD_PYTHON=OFF',
            '-DCMAKE_POLICY_VERSION_MINIMUM=3.10')
        Invoke-NativeLogged $f1Log 'cmake' $f1Args
        Invoke-NativeLogged $f1Log 'cmake' @('--build', $f1Build, '-j', "$Jobs")
        Invoke-NativeLogged $f1Log 'cmake' @('--install', $f1Build)
        $Freenect1Root = $Prefix
    } catch {
        Write-Warn "libfreenect (Kinect V1) did not build: $($_.Exception.Message). Continuing with the Kinect V2 only (details: $f1Log)."
    }
}

function Build-OnlyKinect([string]$CudaSwitch, [string]$AllowUnsupported) {
    if (Test-Path $Build) { Remove-Item -Recurse -Force $Build }
    $v1 = if ($Freenect1Root) { 'ON' } else { 'OFF' }
    $arguments = @('-S', $Root, '-B', $Build, '-G', 'Ninja', '-DCMAKE_BUILD_TYPE=Release',
        '-DCMAKE_C_COMPILER=cl', '-DCMAKE_CXX_COMPILER=cl',
        "-DCMAKE_TOOLCHAIN_FILE=$Toolchain", "-DVCPKG_TARGET_TRIPLET=$Triplet",
        "-DLIBFREENECT2_ROOT=$(ToCMakePath $Freenect2Root)",
        "-DONLYKINECT_ENABLE_V1=$v1", '-DONLYKINECT_ENABLE_V2=ON',
        "-DONLYKINECT_CUDA=$CudaSwitch", "-DONLYKINECT_CUDA_ARCHITECTURES=$CudaArchitectures",
        "-DONLYKINECT_CUDA_ALLOW_UNSUPPORTED_COMPILER=$AllowUnsupported",
        '-DONLYKINECT_BUILD_STATIC=ON', '-DONLYKINECT_BUILD_EXAMPLES=ON')
    if ($Freenect1Root) { $arguments += "-DLIBFREENECT_ROOT=$(ToCMakePath $Freenect1Root)" }
    Invoke-Native 'cmake' $arguments
    Invoke-Native 'cmake' @('--build', $Build, '-j', "$Jobs")
}

Write-Step 'Building OnlyKinect'
$UsedCuda = 'OFF'
if ($Nvcc) {
    try {
        Build-OnlyKinect 'ON' 'OFF'
        $UsedCuda = 'ON'
    } catch {
        Write-Warn "CUDA build failed ($($_.Exception.Message)), trying again with the newer Visual Studio allowed (nvcc: -allow-unsupported-compiler)"
        try {
            Build-OnlyKinect 'ON' 'ON'
            $UsedCuda = 'ON'
        } catch {
            if ($Cuda -eq 'On') { throw '-Cuda On but the CUDA build failed.' }
            Write-Warn 'CUDA build failed, building without OnlyKinect''s GPU code (the CPU code gives the same results)'
        }
    }
}
if ($UsedCuda -eq 'OFF') { Build-OnlyKinect 'OFF' 'OFF' }

Write-Step "Collecting the result in $Dist"
if (Test-Path $Dist) { Remove-Item -Recurse -Force $Dist }
New-Item -ItemType Directory -Force -Path $Dist | Out-Null
foreach ($pattern in @('onlykinect*.dll', 'onlykinect*.lib', 'OnlyKinect.exe', 'onlykinect_osc.exe', 'okreplay.exe', 'hello.exe', 'classes_demo.exe', '*.dll')) {
    Get-ChildItem -Path $Build -Filter $pattern -File -ErrorAction SilentlyContinue | ForEach-Object {
        Copy-Item -Force $_.FullName $Dist
    }
}
$runtimeBins = @((Join-Path $VcpkgInstalled 'bin'), (Join-Path $Freenect2Root 'bin'))
if ($Freenect1Root) { $runtimeBins += (Join-Path $Freenect1Root 'bin') }
foreach ($bin in ($runtimeBins | Select-Object -Unique)) {
    if (Test-Path $bin) {
        Get-ChildItem -Path $bin -Filter '*.dll' -File | ForEach-Object {
            $target = Join-Path $Dist $_.Name
            if (-not (Test-Path $target)) { Copy-Item -Force $_.FullName $target }
        }
    }
}
New-Item -ItemType Directory -Force -Path (Join-Path $Dist 'include') | Out-Null
New-Item -ItemType Directory -Force -Path (Join-Path $Dist 'bindings\csharp') | Out-Null
Copy-Item -Force (Join-Path $Root 'include\OnlyKinect.h') (Join-Path $Dist 'include')
Copy-Item -Force (Join-Path $Root 'bindings\csharp\OnlyKinect.cs') (Join-Path $Dist 'bindings\csharp')
if (Test-Path (Join-Path $Root 'examples')) { Copy-Item -Recurse -Force (Join-Path $Root 'examples') $Dist }

$previewApp = if (Test-Path (Join-Path $Dist 'OnlyKinect.exe')) { '.\OnlyKinect.exe' } else { 'not built (SDL2 was not found)' }
$v1Text = if ($Freenect1Root) { 'yes' } else { 'no' }
$f2CudaText = if ($Freenect2HasCuda) { 'yes' } else { 'no (OpenGL / CPU)' }

Write-Host ''
Write-Host 'Done.' -ForegroundColor Green
Write-Host ''
Write-Host "  Result:        $Dist"
Write-Host '  Library:       onlykinect.dll + onlykinect.lib   (C header: include\OnlyKinect.h, C# wrapper: bindings\csharp\OnlyKinect.cs)'
Write-Host "  Preview app:   $previewApp"
Write-Host '  OSC bridge:    onlykinect_osc.exe   (VRChat OSC Trackers; see VRCHAT_QUEST.md)'
Write-Host "  Kinect V1:     $v1Text"
Write-Host "  Kinect V2:     yes (libfreenect2 CUDA pipeline: $f2CudaText)"
Write-Host "  OnlyKinect GPU code (CUDA): $UsedCuda   (architectures: $CudaArchitectures)"
Write-Host ''
Write-Host 'The Kinect needs a replaced USB driver before it can be opened (UsbDk or libusbK with Zadig): see WINDOWS_SETUP.md.'
Write-Host 'Kinect V2 needs a USB 3 port. Keep all the DLLs next to onlykinect.dll / OnlyKinect.exe.'
Write-Host "On a new machine run once:  `$env:ONLYKINECT_CUDA_CHECK = '1'; $Dist\OnlyKinect.exe   (it must report '0 different')"
