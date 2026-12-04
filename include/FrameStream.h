#ifndef FRAMESTREAM_H
#define FRAMESTREAM_H

#include "KinectFrames.h"
#include "Photo.h"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

class KinectDevice;

enum class SensorKind {
    None = 0,
    KinectV1 = 1,
    KinectV2 = 2,
    External = 3
};

class FrameStream {
    public:
        using DepthCallback = std::function<void(const DepthFrame&)>;

        virtual ~FrameStream() = default;

        virtual void Start() = 0;
        virtual void Stop() = 0;
        virtual bool IsStreaming() const = 0;
        virtual SensorKind GetSensorKind() const = 0;
        virtual KinectDevice* GetDevice() const { return nullptr; }

        virtual void SetUseColor(bool use) { (void)use; }
        void SetDepthCallback(DepthCallback callback);

        std::shared_ptr<const DepthFrame> GetLatestFrame() const;
        unsigned long long GetFrameCount() const;

        bool WaitForFrame(unsigned long long afterCount, int timeoutMs) const;

        Intrinsics GetIntrinsics() const;
        bool HasColor() const;
        bool GetDepthPicture(std::vector<uint16_t>& pixels, int& width, int& height) const;
        bool GetColorPicture(std::vector<uint8_t>& pixels, int& width, int& height, int channels = 3) const;

        std::vector<uint8_t> TakePhoto(PhotoFormat format = PhotoFormat::Png) const;

    protected:
        void PublishDepthFrame(const DepthFrame& frame);
        void NotifyStopped();

    private:
        mutable std::mutex mutex;
        mutable std::condition_variable cv;
        std::shared_ptr<const DepthFrame> latest;
        unsigned long long count = 0;

        mutable std::mutex callbackMutex;
        DepthCallback depthCallback;
};

class ExternalStream : public FrameStream {
    public:
        void Start() override;
        void Stop() override;
        bool IsStreaming() const override { return streaming; }
        SensorKind GetSensorKind() const override { return SensorKind::External; }

        bool PushDepthFrame(const DepthFrame& frame);

    private:
        std::atomic<bool> streaming{false};
};

#endif
