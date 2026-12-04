#ifndef SESSIONRECORDER_H
#define SESSIONRECORDER_H

#include "HumanoidDetector.h"
#include "KinectFrames.h"
#include "SkeletonEstimator.h"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

class SessionRecorder {
    public:
        struct Settings {
            std::string directory = "~/okrec";
            std::string note;
            bool colour = true;
            int maxMegabytes = 4000;
        };

        struct Frame {
            double seconds = 0.0;
            bool cameraMovedAfter = false;
            bool cameraTiltKnown = false;
            int cameraTiltCentidegrees = 0;
            void ApplyCameraMove(HumanoidDetector& detector) const {
                if (!cameraMovedAfter) return;
                if (cameraTiltKnown) detector.OnCameraTilted(static_cast<float>(cameraTiltCentidegrees) * 0.01f);
                else detector.OnCameraMoved();
            }
            DepthFrame frame;
        };

        class Reader {
            public:
                Reader();
                ~Reader();
                bool Open(const std::string& path, std::string& error);
                bool Next(Frame& out);
                int Width() const { return width; }
                int Height() const { return height; }
                bool IsV2() const { return v2; }
            private:
                struct Impl;
                std::unique_ptr<Impl> impl;
                int width = 0, height = 0;
                bool v2 = false;
                int depthShift = 0;
                float fx = 0, fy = 0, cx = 0, cy = 0;
        };

        SessionRecorder();
        ~SessionRecorder();

        bool Start(const Settings& settings);
        void Stop();
        bool IsRecording() const { return recording; }
        std::string SessionPath() const { return sessionDir; }
        int MegabytesWritten() const { return static_cast<int>((depthBytes.load() + colourBytes.load()) / (1024 * 1024)); }
        bool CapReached() const { return capReached; }
        unsigned long long DroppedDepthFrames() const { return droppedDepth.load(); }
        unsigned long long DroppedColourFrames() const { return droppedColour.load(); }

        void OnFrame(const DepthFrame& frame,
                     double seconds,
                     double processingMs,
                     const HumanoidDetector& detector,
                     const std::vector<HumanoidDetector::TrackedPerson>& people,
                     const std::vector<SkeletonEstimator::Skeleton>& skeletons,
                     int estimatorQuality = 0,
                     float estimatorMs = 0.0f,
                     const std::string* traceJson = nullptr);

    private:
        struct Job {
            std::vector<uint16_t> depth;
            int width = 0, height = 0;
            bool isV2 = false;
            int depthShift = 0;
            float fx = 0, fy = 0, cx = 0, cy = 0;
            double seconds = 0.0;
            bool cameraMoved = false;
            bool cameraTiltKnown = false;
            int cameraTiltCentidegrees = 0;
            std::string csvLine;
            std::string jsonLine;
            std::string traceLine;
        };

        struct ColourJob {
            std::shared_ptr<const std::vector<uint8_t>> rgb;
            int width = 0, height = 0;
            double seconds = 0.0;
        };

        void Worker();
        void ColourWorker();
        void WriteMeta(bool finished);

        Settings settings;
        std::string sessionDir;
        std::atomic<bool> recording{false};

        std::mutex mutex;
        std::condition_variable wake;
        std::condition_variable wakeColour;
        std::deque<Job> queue;
        std::deque<ColourJob> colourQueue;
        size_t queuedDepth = 0;
        std::thread worker;
        std::thread colourWorker;
        bool stopRequested = false;

        unsigned long long frameCount = 0;
        unsigned long long lastCameraMoves = 0;
        unsigned long long lastUnknownMoves = 0;
        long long lastTiltCentidegrees = 0;
        std::shared_ptr<const std::vector<uint8_t>> lastColour;
        std::atomic<unsigned long long> droppedDepth{0};
        std::atomic<unsigned long long> droppedColour{0};
        std::atomic<unsigned long long> depthBytes{0};
        std::atomic<unsigned long long> colourBytes{0};
        std::atomic<bool> capReached{false};
        double lastRssTime = -1e18;
        double lastRssMb = 0.0;
        int sensorWidth = 0, sensorHeight = 0;
        bool sensorV2 = false;
        std::string startedAt;
        double firstSeconds = 0.0, lastSeconds = 0.0;
};

#endif
