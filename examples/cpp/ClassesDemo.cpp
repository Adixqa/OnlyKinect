#include "BodyCutout.h"
#include "HumanoidTracker.h"
#include "KinectDevice.h"
#include "KinectHandler.h"
#include "OkLog.h"

#include <fstream>
#include <iostream>

int main() {
    ok::SetLogSink([](int, const char* message, void*) { std::cout << message << std::endl; }, nullptr);

    KinectHandler handler;
    if (handler.DetectKinect() == 0) {
        std::cout << "No Kinect found." << std::endl;
        return 1;
    }

    KinectDevice* device = nullptr;
    for (KinectDevice& candidate : handler.GetKinect()) {
        if (candidate.IsConnected()) { device = &candidate; break; }
    }
    if (device == nullptr) return 1;

    HumanoidTracker tracker(handler, *device);
    tracker.SetTargetFrameRate(30);
    tracker.Start();

    unsigned long long last = 0;
    for (int shown = 0; shown < 300;) {
        if (!tracker.WaitForNewFrame(last, 200)) continue;

        const auto result = tracker.GetFrameResult();
        if (!result) continue;
        last = result->frameNumber;
        ++shown;

        if (result->skeletons) {
            for (const SkeletonEstimator::Skeleton& skeleton : *result->skeletons) {
                if (!skeleton.valid) continue;
                const Vector3 head = SkeletonEstimator::ToSdkMeters(skeleton.Get(Humanoid::JointType::Head).position);
                std::cout << "person " << skeleton.id << " head (" << head.x << ", " << head.y << ", " << head.z << ") m" << std::endl;
            }
        }

        if (!result->people.empty() && shown == 30) {
            BodyCutout cutout(result->frame, result->segmentation);
            BodyCutout::Region region;
            const int id = result->people.front().id;
            const std::vector<uint8_t> png = cutout.TakePhoto(PhotoFormat::Png, BodyCutout::Selection::People(&id, 1), BodyCutout::Crop, region);
            if (!png.empty()) std::ofstream("person.png", std::ios::binary).write(reinterpret_cast<const char*>(png.data()), static_cast<std::streamsize>(png.size()));

            const std::vector<uint8_t> whole = tracker.GetStream().TakePhoto(PhotoFormat::Png);
            if (!whole.empty()) std::ofstream("whole.png", std::ios::binary).write(reinterpret_cast<const char*>(whole.data()), static_cast<std::streamsize>(whole.size()));
        }
    }

    tracker.Stop();
    return 0;
}
