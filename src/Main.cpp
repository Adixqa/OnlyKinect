#include "Main.h"
#include "OkLog.h"
#include "KinectHandler.h"
#include "KinectDevice.h"
#include "HumanoidTracker.h"
#include "Humanoid.h"
#include "PreviewWindow.h"

#include <iostream>
#include <thread>
#include <chrono>
#include <atomic>

Main::Main() {
}

Main::~Main() {
}

int Main::Run() {
    ok::SetLogSink([](int, const char* message, void*) { std::cout << message << std::endl; }, nullptr);

    KinectHandler daHandler;
    int detected = daHandler.DetectKinect();

    if (detected == 0) {
        return 1;
    }

    std::vector<std::reference_wrapper<KinectDevice>> listedKinects = daHandler.GetKinect();
    KinectDevice& daKinect = listedKinects[0].get();
    std::atomic<bool> deviceDisconnected{false};

    daKinect.SetOnDisconnect([&deviceDisconnected](KinectDevice* device) {
        std::cout << "[Event] Kinect device " << device->GetSerial() << " disconnected." << std::endl;
        deviceDisconnected = true;
    });

    daKinect.SetOnConnect([](KinectDevice* device) {
        std::cout << "[Event] Kinect device " << device->GetSerial()
                  << " reconnected (stream/tracking NOT auto-restarted - call Start() yourself)." << std::endl;
    });

    daKinect.SetOnMotorStuck([](KinectDevice* device) {
        std::cout << "[Event] Kinect V1 device " << device->GetID() << " motor appears stuck." << std::endl;
    });

    daKinect.SetOnMotorFinished([](KinectDevice* device, double finalAngle) {
        std::cout << "[Event] Kinect V1 device " << device->GetID()
                  << " motor finished tilting, resting at " << finalAngle << " degrees." << std::endl;
    });

    daKinect.SetOnMotorTilt([](KinectDevice* device, double currentAngle) {
        std::cout << "[Event] Kinect V1 device " << device->GetID()
                  << " motor tilting, currently at " << currentAngle << " degrees." << std::endl;
    });

    HumanoidTracker tracker(daHandler, daKinect);

    tracker.SetOnPersonDetected([](Humanoid& person) {
        std::cout << "[Event] Person (tracking slot #" << person.GetID() << ") detected." << std::endl;
    });

    tracker.SetOnPersonLost([](Humanoid& person) {
        std::cout << "[Event] Person (tracking slot #" << person.GetID() << ") lost." << std::endl;
    });

    tracker.Start();
    if (!tracker.IsRunning()) {
        std::cerr << "error: Kinect tracking did not start; exiting without opening the preview." << std::endl;
        tracker.Stop();
        return 1;
    }

    PreviewWindow preview;
    if (!preview.Init()) {
        std::cout << "Failed to open preview window, running headless. Press Enter to stop." << std::endl;
        std::cin.get();
        tracker.Stop();
        return 0;
    }

    std::cout << "Preview open. O: toggle person boxes, S: toggle body segments, K: toggle skeletons, D: depth view (full / people only / none), Esc: quit." << std::endl;
    std::cout << "Body segment colours (L/R = left/right side of the IMAGE, brightness = depth, near = bright):\n"
              << "  head = yellow, torso = blue,\n"
              << "  arms: L = green, R = orange   (dark = upper arm, light = forearm + hand)\n"
              << "  legs: L = cyan,  R = purple   (dark = thigh,     light = shin + foot)\n"
              << "Recording: R starts / stops a full benchmark recording (every frame, saved in ~/okrec).\n"
              << "Skeleton (K): 23 joints. person's LEFT = light blue, RIGHT = orange, spine/head = white. Dim and thin = inferred.\n"
              << "  The square above the head: green = facing the camera, blue = facing away, yellow = sideways/turning." << std::endl;

    bool wasTrackerRunning = true;
    std::shared_ptr<const DepthFrame> lastDrawnFrame;
    auto lastRender = std::chrono::steady_clock::now();
    auto lastStatusPrint = std::chrono::steady_clock::now();
    while (preview.IsOpen()) {
        preview.PumpEvents();
        if (preview.ConsumeRecordToggle()) {
            if (tracker.IsRecording()) {
                tracker.StopRecording();
                preview.SetRecordingStatus(false);
                std::cout << "Recording stopped. Session folder: " << tracker.GetRecordingPath() << std::endl;
                std::cout << "Dropped while recording: depth frames " << tracker.RecordingDroppedDepth() << ", colour images " << tracker.RecordingDroppedColour() << std::endl;
            } else {
                SessionRecorder::Settings recording;
                if (tracker.StartRecording(recording)) {
                    std::cout << "RECORDING every frame to " << tracker.GetRecordingPath() << "  (press R again to stop)" << std::endl;
                } else {
                    std::cout << "Could not start recording in " << recording.directory << std::endl;
                }
            }
        }
        if (tracker.IsRecording()) {
            static auto lastTitle = std::chrono::steady_clock::time_point();
            const auto now = std::chrono::steady_clock::now();
            if (now - lastTitle > std::chrono::seconds(1)) {
                lastTitle = now;
                preview.SetRecordingStatus(true, tracker.RecordingMegabytes());
                if (tracker.RecordingCapReached()) std::cout << "Recording size limit reached: depth is no longer saved. Press R to stop." << std::endl;
            }
        }
        if (wasTrackerRunning && (deviceDisconnected || !tracker.IsRunning())) {
            std::cout << "Kinect stream is no longer running (device disconnected or failed to start)." << std::endl;
            tracker.Stop();
            wasTrackerRunning = false;
        }
        std::shared_ptr<const DepthFrame> processedFrame = tracker.GetProcessedDepthFrame();
        const bool newResult = processedFrame != lastDrawnFrame;
        lastDrawnFrame = processedFrame;
        if (processedFrame) preview.PushDepthFrame(processedFrame);
        std::vector<HumanoidDetector::TrackedPerson> currentPeople = tracker.GetTrackedPeople();
        preview.PushTrackedPeople(currentPeople);
        preview.PushBodySegmentation(tracker.GetBodySegmentation());
        preview.PushSkeletons(tracker.GetSkeletons());
        preview.SetDepthRange(tracker.GetHumanoidDetector().minDistanceMm, tracker.GetHumanoidDetector().maxDistanceMm);

        auto now = std::chrono::steady_clock::now();
        if (now - lastStatusPrint >= std::chrono::seconds(1)) {
            std::cout << "[Status] tracked=" << currentPeople.size()
                      << std::endl;
            lastStatusPrint = now;
        }
        const bool keyChanged = preview.ConsumeRedrawRequest();
        if (newResult || keyChanged || now - lastRender >= std::chrono::milliseconds(33)) {
            preview.Render();
            lastRender = now;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }

    preview.Shutdown();

    if (wasTrackerRunning) {
        tracker.Stop();
    }

    if (!daKinect.Strip()) {
        std::cout << "Note: could not strip Kinect device on shutdown (still marked in use)." << std::endl;
    }

    return 0;
}
