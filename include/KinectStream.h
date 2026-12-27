#ifndef KINECTSTREAM_H
#define KINECTSTREAM_H

#include <chrono>
#include "KinectHandler.h"
#include "KinectDevice.h"
#include "KinectFrames.h"
#include "FrameStream.h"

#include <atomic>
#include <memory>
#include <vector>
#include <thread>
#include <functional>

#if ONLYKINECT_HAS_V2
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/frame_listener_impl.h>
#endif
#if ONLYKINECT_HAS_V1
#include <libfreenect.h>
#endif

class KinectStream : public FrameStream {
    public:
        using ColorCallback = std::function<void(const ColorFrame&)>;
        using IrCallback = std::function<void(const IrFrame&)>;

        KinectStream(KinectHandler& daKinectHandler);
        void OpenStream(KinectDevice& streamDevice);
        void Stop() override;
        void Start() override;
        void CloseStream();

        SensorKind GetSensorKind() const override;
        KinectDevice* GetDevice() const override { return kinectDevice; }

        void SetColorCallback(ColorCallback callback);
        void SetIrCallback(IrCallback callback);

        void SetUseColor(bool use) override { useColor = use; }

        bool IsStreaming() const override;

        ~KinectStream() override;

    protected:

    private:
        KinectHandler& kinectHandler;
        KinectDevice* kinectDevice = nullptr;

        bool useColor = true;
        std::atomic<bool> streaming{false};
        std::thread streamThread;

        ColorCallback colorCallback;
        IrCallback irCallback;

        libfreenect2::SyncMultiFrameListener* listener2 = nullptr;

        void RunV2();
        void RunV1();

        static void DepthCallbackV1(freenect_device* dev, void* depth, uint32_t timestamp);
        static void VideoCallbackV1(freenect_device* dev, void* video, uint32_t timestamp);

        std::vector<uint8_t> v1Rgb;
        bool v1RgbIsNew = false;
        int v1DepthCounter = 0;
        std::chrono::steady_clock::time_point lastDepthTimeV1;
        std::shared_ptr<const std::vector<uint8_t>> v1ColorAligned;
};

#endif