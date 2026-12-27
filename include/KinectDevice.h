#ifndef KINECTDEVICE_H
#define KINECTDEVICE_H

#include <string>
#include <functional>

#include "OnlyKinectConfig.h"

#if ONLYKINECT_HAS_V1
#include <libfreenect.h>
#else
struct _freenect_context;
typedef struct _freenect_context freenect_context;
struct _freenect_device;
typedef struct _freenect_device freenect_device;
#endif

#if ONLYKINECT_HAS_V2
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/config.h>

#if defined(LIBFREENECT2_WITH_CUDA_SUPPORT) && !defined(ONLYKINECT_DISABLE_CUDA)
#define ONLYKINECT_PIPELINE_CUDA 1
#endif
#if defined(LIBFREENECT2_WITH_OPENCL_SUPPORT) && !defined(ONLYKINECT_DISABLE_OPENCL)
#define ONLYKINECT_PIPELINE_OPENCL 1
#endif
#if defined(LIBFREENECT2_WITH_OPENGL_SUPPORT) && !defined(ONLYKINECT_DISABLE_OPENGL)
#define ONLYKINECT_PIPELINE_OPENGL 1
#endif
#if defined(LIBFREENECT2_WITH_METAL_SUPPORT) && !defined(ONLYKINECT_DISABLE_METAL)
#define ONLYKINECT_PIPELINE_METAL 1
#endif
#else
namespace libfreenect2 {
    class Freenect2;
    class Freenect2Device;
    class SyncMultiFrameListener;
}
#endif

#include <chrono>
#include <mutex>
#include <memory>

class KinectDevice {
    public:
        enum class KinectType {
            None,
            V1,
            V2
        };

        enum class MotorStatus {
            Standby,
            Moving,
            Stuck
        };

        KinectDevice();
        KinectDevice(int id, KinectType type, std::string serial = "None");
#if ONLYKINECT_HAS_V2
        KinectDevice(int id, KinectType type, std::string serial,
                     std::shared_ptr<libfreenect2::Freenect2> sharedContext);
#endif

        KinectDevice(const KinectDevice&) = delete;
        KinectDevice& operator=(const KinectDevice&) = delete;
        KinectDevice(KinectDevice&& other) noexcept;
        KinectDevice& operator=(KinectDevice&& other) noexcept;

        virtual ~KinectDevice();

        int GetID();
        bool IsConnected();
        bool InUse();
        std::string GetSerial();
        KinectType GetKinectType();

        void SetConnected(bool connected);
        void SetInUse(bool used);

        bool Init();
        bool IsInitialized() const;

        bool Strip();

        freenect_context* GetContextV1();
        freenect_device* GetDeviceV1();
        libfreenect2::Freenect2Device* GetDeviceV2();

        bool SetMotor(double angleDegrees);

        enum class Led { Off, Green, Red, Yellow, BlinkGreen, BlinkRedYellow };
        bool SetLed(Led led);

        bool SetNearMode(bool enabled);
        bool GetNearMode() const { return nearModeRequested; }

        enum class DepthPipeline {
            Auto = 0,
            Cpu = 1,
            OpenGL = 2,
            OpenCL = 3,
            Cuda = 4,
            Metal = 5
        };

        static unsigned AvailablePipelines();
        static const char* PipelineName(DepthPipeline pipeline);

        void SetDepthPipeline(DepthPipeline pipeline) { requestedPipeline = pipeline; }
        DepthPipeline GetRequestedDepthPipeline() const { return requestedPipeline; }

        DepthPipeline GetActiveDepthPipeline() const { return activePipeline; }

        double GetMotor();

        MotorStatus GetStatus();

        bool ResetMotor();

        using ConnectionCallback = std::function<void(KinectDevice*)>;
        using MotorTiltCallback = std::function<void(KinectDevice*, double currentAngleDegrees)>;
        using MotorStuckCallback = std::function<void(KinectDevice*)>;
        using MotorFinishedCallback = std::function<void(KinectDevice*, double finalAngleDegrees)>;

        void SetOnConnect(ConnectionCallback callback);
        void SetOnDisconnect(ConnectionCallback callback);
        void SetOnMotorTilt(MotorTiltCallback callback);

        void SetOnMotorStuck(MotorStuckCallback callback);

        void SetOnMotorFinished(MotorFinishedCallback callback);

    protected:

    private:
        int ID = -1;
        bool isConnected = false;
        bool inUse = false;
        std::string Serial = "None";
        KinectType type = KinectType::None;

        freenect_context* contextV1 = nullptr;
        freenect_device* deviceV1 = nullptr;

        std::shared_ptr<libfreenect2::Freenect2> freenect2V2;
        libfreenect2::Freenect2Device* deviceV2 = nullptr;

        double lastKnownAngle = 0.0;
        double lastRequestedAngle = 0.0;
        bool motorRequestPending = false;

        int tiltFailures = 0;

        DepthPipeline requestedPipeline = DepthPipeline::Auto;
        DepthPipeline activePipeline = DepthPipeline::Auto;
        bool nearModeRequested = false;
        std::chrono::steady_clock::time_point nextTiltAttempt{};

        MotorStatus lastKnownStatus = MotorStatus::Standby;

        ConnectionCallback onConnect;
        ConnectionCallback onDisconnect;
        MotorTiltCallback onMotorTilt;
        MotorStuckCallback onMotorStuck;
        MotorFinishedCallback onMotorFinished;

        std::unique_ptr<std::mutex> deviceV1Mutex = std::make_unique<std::mutex>();

        bool InitV1();
        bool InitV2();

        void MoveFrom(KinectDevice&& other) noexcept;
};

#endif
