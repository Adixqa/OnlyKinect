#ifndef HUMANOIDTRACKER_H
#define HUMANOIDTRACKER_H

#include "KinectDevice.h"
#include "KinectHandler.h"
#include "KinectStream.h"
#include "FrameStream.h"
#include "MotorPlanner.h"
#include "KinectFrames.h"
#include "Humanoid.h"
#include "SkeletonEstimator.h"
#include "HumanoidDetector.h"
#include "SessionRecorder.h"
#include "LedIndicator.h"
#include "LightMeter.h"

#include <mutex>
#include <condition_variable>
#include <thread>
#include <atomic>
#include <vector>
#include <functional>
#include <string>
#include <unordered_set>
#include <chrono>
#include <memory>

class HumanoidTracker {
    public:
        HumanoidTracker(KinectHandler& handlerRef, KinectDevice& kinectRef);

        explicit HumanoidTracker(FrameStream& streamRef);

        virtual ~HumanoidTracker();

        FrameStream& GetStream() { return *stream; }
        struct FrameResult {
            unsigned long long frameNumber = 0;
            std::shared_ptr<const DepthFrame> frame;
            std::shared_ptr<const HumanoidDetector::BodySegmentation> segmentation;
            std::shared_ptr<const std::vector<SkeletonEstimator::Skeleton>> skeletons;
            std::vector<HumanoidDetector::TrackedPerson> people;
        };

        std::shared_ptr<const FrameResult> GetFrameResult();

        void SetHandStatesEnabled(bool enabled) { handStatesEnabled = enabled; }

        enum class TrackingMode { Performance = 0, Quality = 1 };
        void SetTrackingMode(TrackingMode mode) { trackingMode = static_cast<int>(mode); }
        TrackingMode GetTrackingMode() const { return static_cast<TrackingMode>(trackingMode.load()); }
        void SetDetectionRange(float minMm, float maxMm) { pendingMinMm = minMm; pendingMaxMm = maxMm; rangeChanged = true; }

        void SetTargetFrameRate(int framesPerSecond) { targetFrameRate = (std::max)(0, framesPerSecond); }
        int GetTargetFrameRate() const { return targetFrameRate; }

        unsigned long long GetProcessedFrameCount() const { return processedFrames; }
        bool WaitForNewFrame(unsigned long long afterCount, int timeoutMs);

        void Start();
        void Stop();

        bool IsRunning() const;

        bool IsDeviceConnected();

        std::vector<Humanoid> GetTrackedHumanoids();

        bool followMotion = true;

        MotorPlanner::Priority followMotionPriority = MotorPlanner::Priority::Floor;

        std::vector<HumanoidDetector::TrackedPerson> GetTrackedPeople();

        std::shared_ptr<const std::vector<SkeletonEstimator::Skeleton>> GetSkeletons();

        std::vector<std::pair<double, SkeletonEstimator::Vec3>> GetJointHistory(int personId, Humanoid::JointType joint);

        void SetEstimateSkeletons(bool enabled) { estimateSkeletons = enabled; }

        void SetMaxSkeletons(int maximum) { maxSkeletons = (std::max)(0, maximum); }
        int GetMaxSkeletons() const { return maxSkeletons; }

        LightExposure GetLightExposure();

        bool lightIndicator = true;

        std::shared_ptr<const DepthFrame> GetProcessedDepthFrame();

        std::shared_ptr<const HumanoidDetector::BodySegmentation> GetBodySegmentation();

        std::vector<HumanoidDetector::Candidate> GetSearchers();

        const HumanoidDetector& GetHumanoidDetector() const { return humanoidDetector; }

        std::vector<HumanoidDetector::RejectedBlob> GetRejectedBlobs();

        using PersonCallback = std::function<void(Humanoid&)>;

        void SetOnPersonDetected(PersonCallback callback);
        void SetOnPersonLost(PersonCallback callback);

        bool useColor = true;

        bool StartRecording(const SessionRecorder::Settings& settings) { return recorder.Start(settings); }
        void StopRecording() { recorder.Stop(); }
        bool IsRecording() const { return recorder.IsRecording(); }
        int RecordingMegabytes() const { return recorder.MegabytesWritten(); }
        bool RecordingCapReached() const { return recorder.CapReached(); }
        unsigned long long RecordingDroppedDepth() const { return recorder.DroppedDepthFrames(); }
        unsigned long long RecordingDroppedColour() const { return recorder.DroppedColourFrames(); }
        std::string GetRecordingPath() const { return recorder.SessionPath(); }

    protected:

    private:
        KinectDevice* daKinect = nullptr;
        std::unique_ptr<KinectStream> ownedStream;
        FrameStream* stream = nullptr;
        bool startedStream = false;

        std::atomic<bool> running{false};
        std::thread processingThread;

        std::mutex frameMutex;
        std::condition_variable frameAvailable;

        DepthFrame pendingFrame;
        bool hasPendingFrame = false;

        std::mutex resultsMutex;
        std::vector<Humanoid> trackedHumanoids;
        std::vector<HumanoidDetector::TrackedPerson> trackedPeople;
        std::vector<HumanoidDetector::Candidate> trackedSearchers;
        std::vector<HumanoidDetector::RejectedBlob> trackedRejectedBlobs;
        std::shared_ptr<const HumanoidDetector::BodySegmentation> trackedSegmentation;
        std::shared_ptr<const DepthFrame> trackedFrame;
        std::shared_ptr<const std::vector<SkeletonEstimator::Skeleton>> trackedSkeletons;
        SkeletonEstimator skeletonEstimator;
        SessionRecorder recorder;
        std::mutex skeletonMutex;
        std::atomic<bool> estimateSkeletons{true};
        std::atomic<int> maxSkeletons{6};

        std::mutex lightMutex;
        LightMeter lightMeter;
        LightExposure lightExposure;
        void UpdateLightAndLed(const DepthFrame& frame);
        LedIndicator led;
        LedIndicator::Debounce ledDepthInvalid, ledFloorMissing, ledQualityDropped, ledLightBad;
        std::chrono::steady_clock::time_point lastFloorSearchStep{};
        std::chrono::steady_clock::time_point lastMotorPoll{};
        std::chrono::steady_clock::time_point motorStuckUntil{};
        bool ledWasUsed = false;
        std::shared_ptr<const FrameResult> trackedResult;
        std::atomic<int> targetFrameRate{30};
        std::chrono::steady_clock::time_point nextFrameTime{};
        std::atomic<bool> handStatesEnabled{true};
        std::atomic<int> trackingMode{0};
        std::atomic<bool> rangeChanged{false};
        std::atomic<float> pendingMinMm{500.0f};
        std::atomic<float> pendingMaxMm{6000.0f};
        std::atomic<unsigned long long> processedFrames{0};
        std::mutex processedMutex;
        std::condition_variable processedCv;
        std::chrono::steady_clock::time_point skeletonClockStart = std::chrono::steady_clock::now();

        HumanoidDetector humanoidDetector;

        PersonCallback onPersonDetected;
        PersonCallback onPersonLost;

        std::chrono::steady_clock::time_point lastFollowMotionUpdate;
        bool followMotionHasRun = false;
        float followMotionReferenceHeadHeightMm = 0.0f;
        std::chrono::steady_clock::time_point noPeopleSince;
        std::chrono::steady_clock::time_point lastSearchMove;
        size_t searchAngleIndex = 0;

        void ResetFollowMotionReference();
        void MoveMotorTo(double angleDegrees);
        double commandedMotorDegrees = 0.0;
#ifdef ONLYKINECT_TRACE
        std::vector<std::string> traceEvents;
#endif

        void UpdateFollowMotion(const DepthFrame& frame,
                                const std::vector<HumanoidDetector::TrackedPerson>& people);

        std::unordered_set<int> previouslyTrackedIds;

        void OnDepthFrame(const DepthFrame& frame);
        void Attach();

        void ProcessingLoop();

        void RunTrackingAlgorithm(const DepthFrame& frame);

        bool sensorAnnounced = false;
        bool announcedSensorWasV2 = false;
};

#endif