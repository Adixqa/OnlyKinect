#include "KinectStream.h"
#include "OkLog.h"

#if ONLYKINECT_HAS_V2
#include <libfreenect2/registration.h>
#endif
#include <atomic>
#include <chrono>
#include <thread>
#include <cstring>
#include "KinectHandler.h"

#include <iostream>

KinectStream::KinectStream(KinectHandler& daKinectHandler)
    : kinectHandler(daKinectHandler) {

}

KinectStream::~KinectStream() {
    CloseStream();
}

void KinectStream::SetColorCallback(ColorCallback callback) {
    colorCallback = callback;
}

void KinectStream::SetIrCallback(IrCallback callback) {
    irCallback = callback;
}

bool KinectStream::IsStreaming() const {
    return streaming;
}

SensorKind KinectStream::GetSensorKind() const {
    if (kinectDevice == nullptr) return SensorKind::None;
    return kinectDevice->GetKinectType() == KinectDevice::KinectType::V2 ? SensorKind::KinectV2 : SensorKind::KinectV1;
}

void KinectStream::OpenStream(KinectDevice& streamDevice) {
    if (streamDevice.InUse()) {
        OK_LOG << "Device " << streamDevice.GetSerial() << " is in use. Cannot start stream." << std::endl;
        return;
    }

    if (kinectDevice != nullptr && kinectDevice->InUse()) {
        OK_LOG << "Cannot open stream. Device " << kinectDevice->GetSerial() << " is already using it. Stop the stream first or open another one." << std::endl;
        return;
    }

    if (!streamDevice.IsInitialized() && !streamDevice.Init()) {
        OK_LOG << "Failed to init device " << streamDevice.GetSerial() << ". Cannot open stream." << std::endl;
        return;
    }

    kinectDevice = &streamDevice;
    kinectDevice->SetInUse(true);
}

void KinectStream::Start() {
    if (kinectDevice == nullptr) {
        OK_LOG << "Cannot start stream, no KinectDevice was passed." << std::endl;
        return;
    }

    if (streaming) {
        OK_LOG << "Stream is already running." << std::endl;
        return;
    }

    KinectDevice::KinectType daKinectType = kinectDevice->GetKinectType();

    if (daKinectType == KinectDevice::KinectType::V2) {
        streaming = true;
        streamThread = std::thread(&KinectStream::RunV2, this);
    } else if (daKinectType == KinectDevice::KinectType::V1) {
        streaming = true;
        streamThread = std::thread(&KinectStream::RunV1, this);
    } else {
        OK_LOG << "Unknown Kinect type, cannot start stream." << std::endl;
        return;
    }
}

void KinectStream::Stop() {
    streaming = false;

    if (streamThread.joinable()) {
        streamThread.join();
    }

    NotifyStopped();
}

void KinectStream::CloseStream() {
    Stop();

    if (kinectDevice == nullptr) return;

    kinectDevice->SetInUse(false);
    kinectDevice = nullptr;
}

#if ONLYKINECT_HAS_V2
namespace {

bool PollForV2Frame(libfreenect2::SyncMultiFrameListener* listener, libfreenect2::FrameMap& frames, int timeoutMs, const std::atomic<bool>& keepRunning) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (keepRunning) {
        if (listener->hasNewFrame()) {
            listener->waitForNewFrame(frames);
            return true;
        }
        if (timeoutMs <= 0 || std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

}

void KinectStream::RunV2() {
    if (kinectDevice == nullptr) {
        streaming = false;
        return;
    }

    libfreenect2::Freenect2Device* dev2 = kinectDevice->GetDeviceV2();

    if (dev2 == nullptr) {
        OK_LOG << "Kinect V2 device " << kinectDevice->GetSerial() << " is not initialized. Cannot start stream." << std::endl;
        streaming = false;
        return;
    }
    bool colorOn = useColor;
    bool started = false;

    if (colorOn) {
        listener2 = new libfreenect2::SyncMultiFrameListener(libfreenect2::Frame::Color | libfreenect2::Frame::Depth);
        dev2->setColorFrameListener(listener2);
        dev2->setIrAndDepthFrameListener(listener2);
        started = dev2->startStreams(true, true);
        if (!started) {
            OK_LOG << "Kinect V2 color stream could not start. Using depth only." << std::endl;
            delete listener2;
            listener2 = nullptr;
            colorOn = false;
        }
    }

    if (!started) {
        listener2 = new libfreenect2::SyncMultiFrameListener(libfreenect2::Frame::Depth);
        dev2->setIrAndDepthFrameListener(listener2);
        started = dev2->startStreams(false, true);
    }

    if (!started) {
        OK_LOG << "Failed to start Kinect V2 device." << std::endl;
        delete listener2;
        listener2 = nullptr;
        streaming = false;
        return;
    }

    OK_LOG << "Kinect V2 stream started." << std::endl;
    const libfreenect2::Freenect2Device::IrCameraParams irParams = dev2->getIrCameraParams();

    libfreenect2::FrameMap frames;
    libfreenect2::Registration* registration = nullptr;
    libfreenect2::Frame undistorted(512, 424, 4);
    libfreenect2::Frame registered(512, 424, 4);
    std::shared_ptr<const std::vector<uint8_t>> colorAligned;
    int depthCounter = 0;
    if (colorOn) {
        registration = new libfreenect2::Registration(irParams, dev2->getColorCameraParams());
    }
    const int consecutiveTimeoutsBeforeDisconnect = 5;
    int consecutiveTimeouts = 0;
    int restartsLeft = 3;
    bool disconnected = false;

    while (streaming) {
        if (!PollForV2Frame(listener2, frames, 1000, streaming)) {
            if (!streaming) break;
            ++consecutiveTimeouts;
            if (consecutiveTimeouts >= consecutiveTimeoutsBeforeDisconnect) {
                if (restartsLeft > 0) {
                    --restartsLeft;
                    consecutiveTimeouts = 0;
                    OK_LOG << "Kinect V2 stopped sending frames. Restarting the stream." << std::endl;
                    dev2->stop();
                    if (dev2->startStreams(colorOn, true)) continue;
                }
                disconnected = true;
                break;
            }
            continue;
        }

        consecutiveTimeouts = 0;
        restartsLeft = 3;
        {
            libfreenect2::FrameMap newer;
            while (PollForV2Frame(listener2, newer, 0, streaming)) {
                listener2->release(frames);
                frames = newer;
                newer.clear();
            }
        }

        libfreenect2::Frame* depth = frames[libfreenect2::Frame::Depth];

        if (depth != nullptr) {
            DepthFrame frame;
            frame.width = static_cast<int>(depth->width);
            frame.height = static_cast<int>(depth->height);
            frame.isKinectV2 = true;
            frame.fx = irParams.fx;
            frame.fy = irParams.fy;
            frame.cx = static_cast<float>(frame.width - 1) - irParams.cx;
            frame.cy = irParams.cy;
            float* src = reinterpret_cast<float*>(depth->data);
            frame.data.resize(static_cast<size_t>(frame.width) * frame.height);
            for (int y = 0; y < frame.height; ++y) {
                const float* srcRow = src + static_cast<size_t>(y) * frame.width;
                float* dstRow = frame.data.data() + static_cast<size_t>(y) * frame.width;
                for (int x = 0; x < frame.width; ++x) {
                    dstRow[x] = srcRow[frame.width - 1 - x];
                }
            }
            libfreenect2::Frame* rgb = colorOn ? frames[libfreenect2::Frame::Color] : nullptr;
            if (rgb != nullptr && registration != nullptr && (depthCounter++ % 3) == 0) {
                registration->apply(rgb, depth, &undistorted, &registered);
                auto picture = std::make_shared<std::vector<uint8_t>>(static_cast<size_t>(frame.width) * frame.height * 3);
                for (int y = 0; y < frame.height; ++y) {
                    const uint8_t* srcRow = registered.data + static_cast<size_t>(y) * frame.width * 4;
                    uint8_t* dstRow = picture->data() + static_cast<size_t>(y) * frame.width * 3;
                    for (int x = 0; x < frame.width; ++x) {
                        const uint8_t* pixel = srcRow + static_cast<size_t>(frame.width - 1 - x) * 4;
                        dstRow[x * 3 + 0] = pixel[2];
                        dstRow[x * 3 + 1] = pixel[1];
                        dstRow[x * 3 + 2] = pixel[0];
                    }
                }
                colorAligned = picture;
            }
            frame.color = colorAligned;

            PublishDepthFrame(frame);
        }

        listener2->release(frames);
    }

    if (disconnected) {
        OK_LOG << "Kinect V2 device " << kinectDevice->GetSerial() << " appears to have been disconnected. Stopping stream." << std::endl;
        kinectDevice->SetConnected(false);
        streaming = false;
    }
    dev2->stop();

    delete registration;
    delete listener2;
    listener2 = nullptr;

    OK_LOG << "Kinect V2 stream stopped." << std::endl;
}
#else
void KinectStream::RunV2() {
    OK_LOG << "This build of OnlyKinect has no Kinect V2 support." << std::endl;
    streaming = false;
}
#endif

#if ONLYKINECT_HAS_V1
void KinectStream::DepthCallbackV1(freenect_device* dev, void* depth, uint32_t timestamp) {
    (void)timestamp;

    KinectStream* self = static_cast<KinectStream*>(freenect_get_user(dev));
    if (self == nullptr) return;
    self->lastDepthTimeV1 = std::chrono::steady_clock::now();

    const int width = 640;
    const int height = 480;
    uint16_t* src = static_cast<uint16_t*>(depth);

    DepthFrame frame;
    frame.width = width;
    frame.height = height;
    frame.isKinectV2 = false;
    frame.fx = 594.2f;
    frame.fy = 591.0f;
    frame.cx = 339.5f;
    frame.cy = 242.7f;
    frame.data.resize(width * height);

    for (int i = 0; i < width * height; ++i) {
        frame.data[i] = static_cast<float>(src[i]);
    }
    if (self->v1RgbIsNew && (self->v1DepthCounter++ % 3) == 0) {
        const float depthFx = frame.fx, depthFy = frame.fy, depthCx = frame.cx, depthCy = frame.cy;
        const float colorFx = 529.2f, colorFy = 525.6f, colorCx = 328.9f, colorCy = 267.5f;

        auto picture = std::make_shared<std::vector<uint8_t>>(static_cast<size_t>(width) * height * 3, 0);
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                const float z = frame.data[static_cast<size_t>(y) * width + x];
                if (!(z > 0.0f)) continue;

                const float u = ((static_cast<float>(x) - depthCx) / depthFx) * colorFx + colorCx;
                const float v = ((static_cast<float>(y) - depthCy) / depthFy) * colorFy + colorCy;
                const int cx = static_cast<int>(u + 0.5f);
                const int cy = static_cast<int>(v + 0.5f);
                if (cx < 0 || cy < 0 || cx >= 640 || cy >= 480) continue;

                const uint8_t* from = self->v1Rgb.data() + (static_cast<size_t>(cy) * 640 + cx) * 3;
                uint8_t* to = picture->data() + (static_cast<size_t>(y) * width + x) * 3;
                to[0] = from[0];
                to[1] = from[1];
                to[2] = from[2];
            }
        }
        self->v1ColorAligned = picture;
    }
    frame.color = self->v1ColorAligned;

    self->PublishDepthFrame(frame);
}
#else
void KinectStream::DepthCallbackV1(freenect_device*, void*, uint32_t) {
}
#endif

#if ONLYKINECT_HAS_V1
void KinectStream::VideoCallbackV1(freenect_device* dev, void* video, uint32_t timestamp) {
    (void)timestamp;

    KinectStream* self = static_cast<KinectStream*>(freenect_get_user(dev));
    if (self == nullptr) return;
    self->v1Rgb.resize(static_cast<size_t>(640) * 480 * 3);
    std::memcpy(self->v1Rgb.data(), video, self->v1Rgb.size());
    self->v1RgbIsNew = true;
}
#else
void KinectStream::VideoCallbackV1(freenect_device*, void*, uint32_t) {
}
#endif

#if ONLYKINECT_HAS_V1
void KinectStream::RunV1() {
    if (kinectDevice == nullptr) {
        streaming = false;
        return;
    }

    freenect_context* contextV1 = kinectDevice->GetContextV1();
    freenect_device* devV1 = kinectDevice->GetDeviceV1();

    if (contextV1 == nullptr || devV1 == nullptr) {
        OK_LOG << "Kinect V1 device " << kinectDevice->GetID() << " is not initialized. Cannot start stream." << std::endl;
        streaming = false;
        return;
    }

    freenect_set_user(devV1, this);

    freenect_set_depth_callback(devV1, DepthCallbackV1);
    freenect_set_depth_mode(devV1, freenect_find_depth_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_DEPTH_MM));
    freenect_start_depth(devV1);
    bool colorOnV1 = false;
    if (useColor) {
        freenect_set_video_callback(devV1, VideoCallbackV1);
        const freenect_frame_mode videoMode = freenect_find_video_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_VIDEO_RGB);
        if (freenect_set_video_mode(devV1, videoMode) == 0 && freenect_start_video(devV1) == 0) {
            colorOnV1 = true;
        } else {
            OK_LOG << "Kinect V1 color stream could not start. Using depth only." << std::endl;
        }
    }
    v1RgbIsNew = false;
    v1ColorAligned.reset();

    OK_LOG << "Kinect V1 stream started." << std::endl;

    bool disconnected = false;

    lastDepthTimeV1 = std::chrono::steady_clock::now();
    int restartsLeft = 3;

    while (streaming) {
        timeval timeout = { 0, 100000 };
        if (freenect_process_events_timeout(contextV1, &timeout) < 0) {
            disconnected = true;
            break;
        }

        const auto silence = std::chrono::steady_clock::now() - lastDepthTimeV1;

        if (silence < std::chrono::seconds(1)) {
            restartsLeft = 3;
        } else if (silence >= std::chrono::seconds(5)) {
            if (restartsLeft == 0) {
                disconnected = true;
                break;
            }

            --restartsLeft;
            OK_LOG << "Kinect V1 stopped sending frames. Restarting the stream." << std::endl;
            freenect_stop_depth(devV1);
            freenect_start_depth(devV1);
            if (colorOnV1) {
                freenect_stop_video(devV1);
                freenect_start_video(devV1);
            }
            lastDepthTimeV1 = std::chrono::steady_clock::now() - std::chrono::seconds(1);
        }
    }

    if (disconnected) {
        OK_LOG << "Kinect V1 device " << kinectDevice->GetID() << " appears to have been disconnected. Stopping stream." << std::endl;
        kinectDevice->SetConnected(false);
        streaming = false;
    }

    if (colorOnV1) freenect_stop_video(devV1);
    freenect_stop_depth(devV1);

    OK_LOG << "Kinect V1 stream stopped." << std::endl;
}
#else
void KinectStream::RunV1() {
    OK_LOG << "This build of OnlyKinect has no Kinect V1 support." << std::endl;
    streaming = false;
}
#endif
