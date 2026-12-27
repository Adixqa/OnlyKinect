#include "KinectDevice.h"
#include "OkLog.h"
#include <algorithm>

#include <string>
#include <cmath>
#include <iostream>
#include <utility>
#include <cstdlib>
#include <exception>

#if ONLYKINECT_HAS_V2
#include <libfreenect2/packet_pipeline.h>
#endif

KinectDevice::KinectDevice() {
}

KinectDevice::KinectDevice(int id, KinectType daType, std::string serial)
    : ID(id), Serial(serial), type(daType) {
    isConnected = true;
}

#if ONLYKINECT_HAS_V2
KinectDevice::KinectDevice(int id, KinectType daType, std::string serial,
                           std::shared_ptr<libfreenect2::Freenect2> sharedContext)
    : ID(id), Serial(std::move(serial)), type(daType), freenect2V2(std::move(sharedContext)) {
    isConnected = true;
}
#endif

KinectDevice::KinectDevice(KinectDevice&& other) noexcept {
    MoveFrom(std::move(other));
}

KinectDevice& KinectDevice::operator=(KinectDevice&& other) noexcept {
    if (this != &other) {
        Strip();
        MoveFrom(std::move(other));
    }
    return *this;
}

void KinectDevice::MoveFrom(KinectDevice&& other) noexcept {
    ID = other.ID;
    isConnected = other.isConnected;
    inUse = other.inUse;
    Serial = std::move(other.Serial);
    type = other.type;

    contextV1 = other.contextV1;
    deviceV1 = other.deviceV1;
    freenect2V2 = std::move(other.freenect2V2);
    deviceV2 = other.deviceV2;
    deviceV1Mutex = std::move(other.deviceV1Mutex);

    lastKnownAngle = other.lastKnownAngle;
    lastRequestedAngle = other.lastRequestedAngle;
    motorRequestPending = other.motorRequestPending;
    tiltFailures = other.tiltFailures;
    requestedPipeline = other.requestedPipeline;
    activePipeline = other.activePipeline;
    nearModeRequested = other.nearModeRequested;
    nextTiltAttempt = other.nextTiltAttempt;
    lastKnownStatus = other.lastKnownStatus;

    onConnect = std::move(other.onConnect);
    onDisconnect = std::move(other.onDisconnect);
    onMotorTilt = std::move(other.onMotorTilt);
    onMotorStuck = std::move(other.onMotorStuck);
    onMotorFinished = std::move(other.onMotorFinished);

    other.contextV1 = nullptr;
    other.deviceV1 = nullptr;
    other.deviceV2 = nullptr;
    other.inUse = false;
}

KinectDevice::~KinectDevice() {
#if ONLYKINECT_HAS_V1
    if (deviceV1 != nullptr) {
        freenect_close_device(deviceV1);
        deviceV1 = nullptr;
    }
    if (contextV1 != nullptr) {
        freenect_shutdown(contextV1);
        contextV1 = nullptr;
    }
#endif
#if ONLYKINECT_HAS_V2
    if (deviceV2 != nullptr) {
        // The libfreenect2 destructor stops and closes the device when needed.
        delete deviceV2;
        deviceV2 = nullptr;
    }
    freenect2V2.reset();
#endif
}

int KinectDevice::GetID() {
    return ID;
}

bool KinectDevice::IsConnected() {
    return isConnected;
}

bool KinectDevice::InUse() {
    return inUse;
}

std::string KinectDevice::GetSerial() {
    return Serial;
}

KinectDevice::KinectType KinectDevice::GetKinectType() {
    return type;
}

void KinectDevice::SetConnected(bool connected) {
    bool wasConnected = isConnected;
    isConnected = connected;

    if (connected && !wasConnected) {
        if (onConnect) onConnect(this);
    } else if (!connected && wasConnected) {
        if (onDisconnect) onDisconnect(this);
    }
}

void KinectDevice::SetInUse(bool used) {
    inUse = used;
}
bool KinectDevice::IsInitialized() const {
    if (type == KinectType::V1) return deviceV1 != nullptr;
    if (type == KinectType::V2) return deviceV2 != nullptr;
    return false;
}

bool KinectDevice::Init() {
    if (type == KinectType::V1) return InitV1();
    if (type == KinectType::V2) return InitV2();

    OK_LOG << "Cannot init KinectDevice of unknown type." << std::endl;
    return false;
}

#if ONLYKINECT_HAS_V1
bool KinectDevice::InitV1() {
    std::lock_guard<std::mutex> lock(*deviceV1Mutex);

    if (deviceV1 != nullptr) return true;

    if (freenect_init(&contextV1, nullptr) < 0) {
        OK_LOG << "Failed to init freenect context for V1 device " << ID << "." << std::endl;
        contextV1 = nullptr;
        return false;
    }

    freenect_set_log_level(contextV1, FREENECT_LOG_WARNING);
    freenect_select_subdevices(contextV1,
        static_cast<freenect_device_flags>(FREENECT_DEVICE_CAMERA | FREENECT_DEVICE_MOTOR));

    if (freenect_open_device(contextV1, &deviceV1, ID) < 0) {
        OK_LOG << "Failed to open Kinect V1 device " << ID << "." << std::endl;
        freenect_shutdown(contextV1);
        contextV1 = nullptr;
        deviceV1 = nullptr;
        return false;
    }

    if (nearModeRequested && freenect_set_flag(deviceV1, FREENECT_NEAR_MODE, FREENECT_ON) != 0) {
        OK_LOG << "Kinect V1 device " << ID << " did not accept near mode (only the Kinect for Windows has it)." << std::endl;
    }

    return true;
}
#else
bool KinectDevice::InitV1() {
    OK_LOG << "This build of OnlyKinect has no Kinect V1 support (libfreenect was not compiled in)." << std::endl;
    return false;
}
#endif

#if ONLYKINECT_HAS_V2
unsigned KinectDevice::AvailablePipelines() {
    unsigned mask = 1u << static_cast<int>(DepthPipeline::Cpu);
#if defined(ONLYKINECT_PIPELINE_OPENGL)
    mask |= 1u << static_cast<int>(DepthPipeline::OpenGL);
#endif
#if defined(ONLYKINECT_PIPELINE_OPENCL)
    mask |= 1u << static_cast<int>(DepthPipeline::OpenCL);
#endif
#if defined(ONLYKINECT_PIPELINE_CUDA)
    mask |= 1u << static_cast<int>(DepthPipeline::Cuda);
#endif
#if defined(ONLYKINECT_PIPELINE_METAL)
    mask |= 1u << static_cast<int>(DepthPipeline::Metal);
#endif
    return mask;
}

bool KinectDevice::InitV2() {
    if (deviceV2 != nullptr) return true;

    if (freenect2V2 == nullptr) {
        freenect2V2 = std::make_shared<libfreenect2::Freenect2>();
    }
    DepthPipeline wanted = requestedPipeline;
    if (wanted == DepthPipeline::Auto) {
        const char* forced = std::getenv("LIBFREENECT2_PIPELINE");
        const std::string name = forced != nullptr ? forced : "";
        if (name == "cuda") wanted = DepthPipeline::Cuda;
        else if (name == "gl") wanted = DepthPipeline::OpenGL;
        else if (name == "cl") wanted = DepthPipeline::OpenCL;
        else if (name == "metal") wanted = DepthPipeline::Metal;
        else if (name == "cpu") wanted = DepthPipeline::Cpu;
    }

    bool deviceOpenFailed = false;
    auto tryOpen = [&](libfreenect2::PacketPipeline* candidate, DepthPipeline kind) -> bool {
        if (candidate == nullptr) return false;
        const char* name = PipelineName(kind);

        libfreenect2::Freenect2Device* device = nullptr;
        try {
            device = freenect2V2->openDevice(Serial, candidate);
        } catch (const std::exception& e) {
            OK_LOG << "Kinect V2 " << name << " pipeline failed: " << e.what() << std::endl;
        } catch (...) {
            OK_LOG << "Kinect V2 " << name << " pipeline failed with an unknown exception." << std::endl;
        }

        if (device != nullptr) {
            libfreenect2::Freenect2Device::Config config;
            config.MinDepth = 0.5f;
            config.MaxDepth = 8.0f;
            device->setConfiguration(config);

            OK_LOG << "Kinect V2 depth pipeline: " << name << std::endl;
            deviceV2 = device;
            activePipeline = kind;
            return true;
        }

        deviceOpenFailed = true;

        // libfreenect2 takes ownership of the pipeline and deletes it on every
        // failed open (and when the device is later destroyed). Do not delete
        // it here as well.
        return false;
    };

    auto open = [&](DepthPipeline kind) -> bool {
        switch (kind) {
#if defined(ONLYKINECT_PIPELINE_CUDA)
            case DepthPipeline::Cuda: return tryOpen(new libfreenect2::CudaPacketPipeline(), kind);
#endif
#if defined(ONLYKINECT_PIPELINE_OPENGL)
            case DepthPipeline::OpenGL: return tryOpen(new libfreenect2::OpenGLPacketPipeline(), kind);
#endif
#if defined(ONLYKINECT_PIPELINE_OPENCL)
            case DepthPipeline::OpenCL: return tryOpen(new libfreenect2::OpenCLPacketPipeline(), kind);
#endif
#if defined(ONLYKINECT_PIPELINE_METAL)
            case DepthPipeline::Metal: return tryOpen(new libfreenect2::MetalPacketPipeline(), kind);
#endif
            case DepthPipeline::Cpu: return tryOpen(new libfreenect2::CpuPacketPipeline(), kind);
            default: return false;
        }
    };

    if (wanted != DepthPipeline::Auto) {
        if (open(wanted)) return true;
        if (!deviceOpenFailed) {
            OK_LOG << "Kinect V2 " << PipelineName(wanted) << " pipeline is not available in this build, using the CPU." << std::endl;
            if (wanted != DepthPipeline::Cpu && open(DepthPipeline::Cpu)) return true;
        }
    } else {
        const DepthPipeline order[] = { DepthPipeline::Cuda, DepthPipeline::Metal, DepthPipeline::OpenGL, DepthPipeline::OpenCL, DepthPipeline::Cpu };
        for (DepthPipeline kind : order) {
            if (open(kind)) return true;
            // A failed open is a device-level failure, not a reason to retry
            // other pipelines against the same busy or unavailable sensor.
            if (deviceOpenFailed) break;
        }
    }

    OK_LOG << "Failed to open Kinect V2 device with serial " << Serial << "." << std::endl;
    return false;
}
#else
unsigned KinectDevice::AvailablePipelines() {
    return 0;
}

bool KinectDevice::InitV2() {
    OK_LOG << "This build of OnlyKinect has no Kinect V2 support (libfreenect2 was not compiled in)." << std::endl;
    return false;
}
#endif

const char* KinectDevice::PipelineName(DepthPipeline pipeline) {
    switch (pipeline) {
        case DepthPipeline::Cpu: return "CPU";
        case DepthPipeline::OpenGL: return "OpenGL";
        case DepthPipeline::OpenCL: return "OpenCL";
        case DepthPipeline::Cuda: return "CUDA";
        case DepthPipeline::Metal: return "Metal";
        default: return "Auto";
    }
}

bool KinectDevice::Strip() {
    if (inUse) {
        OK_LOG << "Cannot strip device " << Serial << ", it is currently in use." << std::endl;
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(*deviceV1Mutex);

#if ONLYKINECT_HAS_V1
        if (deviceV1 != nullptr) {
            freenect_close_device(deviceV1);
            deviceV1 = nullptr;
        }
        if (contextV1 != nullptr) {
            freenect_shutdown(contextV1);
            contextV1 = nullptr;
        }
#endif
    }

#if ONLYKINECT_HAS_V2
    if (deviceV2 != nullptr) {
        delete deviceV2;
        deviceV2 = nullptr;
    }
#endif

    return true;
}

freenect_context* KinectDevice::GetContextV1() {
    return contextV1;
}

freenect_device* KinectDevice::GetDeviceV1() {
    return deviceV1;
}

libfreenect2::Freenect2Device* KinectDevice::GetDeviceV2() {
    return deviceV2;
}
#if ONLYKINECT_HAS_V1
bool KinectDevice::SetMotor(double angleDegrees) {
    if (type != KinectType::V1) return false;
    if (!Init()) return false;

    std::lock_guard<std::mutex> lock(*deviceV1Mutex);

    if (freenect_set_tilt_degs(deviceV1, angleDegrees) != 0) {
        OK_LOG << "Failed to set tilt angle on Kinect V1 device " << ID << "." << std::endl;
        return false;
    }

    lastRequestedAngle = angleDegrees;
    motorRequestPending = true;
    return true;
}

bool KinectDevice::SetLed(Led led) {
    if (type != KinectType::V1) return false;
    std::lock_guard<std::mutex> lock(*deviceV1Mutex);
    if (deviceV1 == nullptr) return false;
    freenect_led_options option = LED_OFF;
    switch (led) {
        case Led::Off: option = LED_OFF; break;
        case Led::Green: option = LED_GREEN; break;
        case Led::Red: option = LED_RED; break;
        case Led::Yellow: option = LED_YELLOW; break;
        case Led::BlinkGreen: option = LED_BLINK_GREEN; break;
        case Led::BlinkRedYellow: option = LED_BLINK_RED_YELLOW; break;
    }
    return freenect_set_led(deviceV1, option) == 0;
}

bool KinectDevice::SetNearMode(bool enabled) {
    if (type != KinectType::V1) return false;
    nearModeRequested = enabled;

    std::lock_guard<std::mutex> lock(*deviceV1Mutex);
    if (deviceV1 == nullptr) return true;

    if (freenect_set_flag(deviceV1, FREENECT_NEAR_MODE, enabled ? FREENECT_ON : FREENECT_OFF) != 0) {
        OK_LOG << "Kinect V1 device " << ID << " did not accept near mode (only the Kinect for Windows has it)." << std::endl;
        return false;
    }
    return true;
}
#else
bool KinectDevice::SetMotor(double) {
    return false;
}

bool KinectDevice::SetLed(Led) {
    return false;
}

bool KinectDevice::SetNearMode(bool) {
    return false;
}
#endif

double KinectDevice::GetMotor() {
    if (type != KinectType::V1) return 0.0;
    GetStatus();
    bool unreadable = false;
    if (deviceV1Mutex) {
        std::lock_guard<std::mutex> lock(*deviceV1Mutex);
        unreadable = tiltFailures > 0;
    }
    return unreadable ? lastRequestedAngle : lastKnownAngle;
}

#if ONLYKINECT_HAS_V1
KinectDevice::MotorStatus KinectDevice::GetStatus() {
    if (type != KinectType::V1) return MotorStatus::Standby;
    if (!Init()) return MotorStatus::Standby;

    MotorStatus newStatus;

    {
        std::lock_guard<std::mutex> lock(*deviceV1Mutex);
        if (tiltFailures > 0 && std::chrono::steady_clock::now() < nextTiltAttempt) {
            return MotorStatus::Standby;
        }

        if (freenect_update_tilt_state(deviceV1) != 0) {
            ++tiltFailures;
            const int shift = std::min(tiltFailures, 5);
            nextTiltAttempt = std::chrono::steady_clock::now() + std::min(std::chrono::milliseconds(5000), std::chrono::milliseconds(250 << shift));
            if (tiltFailures == 1) {
                OK_LOG << "Failed to update tilt state on Kinect V1 device " << ID << ". Retrying with growing pauses (up to 5 s) and "
                          << "assuming the last commanded angle meanwhile; this is printed only once." << std::endl;
            }
            return MotorStatus::Standby;
        }
        if (tiltFailures > 0) {
            OK_LOG << "Tilt state of Kinect V1 device " << ID << " can be read again (after " << tiltFailures << " failed attempts)." << std::endl;
            tiltFailures = 0;
        }

        freenect_raw_tilt_state* state = freenect_get_tilt_state(deviceV1);
        if (state == nullptr) {
            return MotorStatus::Standby;
        }

        lastKnownAngle = freenect_get_tilt_degs(state);
        freenect_tilt_status_code statusCode = freenect_get_tilt_status(state);

        switch (statusCode) {
            case TILT_STATUS_MOVING:
                motorRequestPending = true;
                newStatus = MotorStatus::Moving;
                break;

            case TILT_STATUS_LIMIT:
                if (motorRequestPending && std::fabs(lastKnownAngle - lastRequestedAngle) > 2.0) {
                    newStatus = MotorStatus::Stuck;
                } else {
                    motorRequestPending = false;
                    newStatus = MotorStatus::Standby;
                }
                break;

            case TILT_STATUS_STOPPED:
            default:
                motorRequestPending = false;
                newStatus = MotorStatus::Standby;
                break;
        }
    }
    if (newStatus == MotorStatus::Moving) {
        if (onMotorTilt) onMotorTilt(this, lastKnownAngle);
    } else if (newStatus == MotorStatus::Stuck && lastKnownStatus != MotorStatus::Stuck) {
        if (onMotorStuck) onMotorStuck(this);
    } else if (newStatus == MotorStatus::Standby && lastKnownStatus == MotorStatus::Moving) {
        if (onMotorFinished) onMotorFinished(this, lastKnownAngle);
    }

    lastKnownStatus = newStatus;
    return newStatus;
}
#else
KinectDevice::MotorStatus KinectDevice::GetStatus() {
    return MotorStatus::Standby;
}
#endif

bool KinectDevice::ResetMotor() {
    if (type != KinectType::V1) return false;

    return SetMotor(0.0);
}

void KinectDevice::SetOnConnect(ConnectionCallback callback) {
    onConnect = callback;
}

void KinectDevice::SetOnDisconnect(ConnectionCallback callback) {
    onDisconnect = callback;
}

void KinectDevice::SetOnMotorTilt(MotorTiltCallback callback) {
    onMotorTilt = callback;
}

void KinectDevice::SetOnMotorStuck(MotorStuckCallback callback) {
    onMotorStuck = callback;
}

void KinectDevice::SetOnMotorFinished(MotorFinishedCallback callback) {
    onMotorFinished = callback;
}
