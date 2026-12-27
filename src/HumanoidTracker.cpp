#include "HumanoidTracker.h"
#include "Trace.h"

#include <cstdlib>
#include "MotorPlanner.h"
#include "KinectDevice.h"
#include "OkLog.h"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <iterator>

namespace {
    bool IsDepthBlocked(const DepthFrame& frame) {
        const float nearestUsableMm = frame.isKinectV2 ? 500.0f : 700.0f;
        size_t samples = 0, usable = 0;

        for (int y = 0; y < frame.height; y += 7) {
            for (int x = 0; x < frame.width; x += 7) {
                ++samples;
                if (frame.data[static_cast<size_t>(y) * frame.width + x] > nearestUsableMm) ++usable;
            }
        }

        return samples > 0 && usable * 5 < samples;
    }
}

HumanoidTracker::HumanoidTracker(KinectHandler& handlerRef, KinectDevice& kinectRef) {
    daKinect = &kinectRef;
    ownedStream = std::make_unique<KinectStream>(handlerRef);
    stream = ownedStream.get();
    Attach();
}

HumanoidTracker::HumanoidTracker(FrameStream& streamRef) {
    stream = &streamRef;
    daKinect = streamRef.GetDevice();
    Attach();
}

void HumanoidTracker::Attach() {
    stream->SetDepthCallback([this](const DepthFrame& frame) {
        OnDepthFrame(frame);
    });
}

HumanoidTracker::~HumanoidTracker() {
    Stop();
}

void HumanoidTracker::Start() {
    if (running) {
        OK_LOG << "Tracker is already running." << std::endl;
        return;
    }

    if (ownedStream) {
        if (daKinect == nullptr) {
            OK_LOG << "Cannot start tracker, no KinectDevice was passed." << std::endl;
            return;
        }

        if (daKinect->GetKinectType() != KinectDevice::KinectType::V2 &&
            daKinect->GetKinectType() != KinectDevice::KinectType::V1) {
            OK_LOG << "Failed to start tracking, unknown kinect type." << std::endl;
            return;
        }
    }

    if (daKinect != nullptr && daKinect->GetKinectType() == KinectDevice::KinectType::V1) {
        OK_LOG << "Note: Kinect V1 does not provide IR alongside RGB, IR callback will not fire." << std::endl;

        if (followMotion) {
            OK_LOG << "Resetting Kinect V1 motor to level before starting stream..." << std::endl;
            if (!daKinect->ResetMotor()) {
                OK_LOG << "Warning: failed to reset Kinect V1 motor, continuing anyway." << std::endl;
            }
        }
    }

    humanoidDetector.ResetTracking();
    {
        std::lock_guard<std::mutex> skeletonLock(skeletonMutex);
        skeletonEstimator.Reset();
    }
    previouslyTrackedIds.clear();
    ResetFollowMotionReference();
    commandedMotorDegrees = 0.0;
    nextFrameTime = std::chrono::steady_clock::time_point();
    noPeopleSince = std::chrono::steady_clock::time_point();
    lastSearchMove = std::chrono::steady_clock::time_point();
    searchAngleIndex = 0;
    humanoidDetector.OnCameraMoved();

    running = true;
    processingThread = std::thread(&HumanoidTracker::ProcessingLoop, this);

    if (ownedStream) {
        ownedStream->OpenStream(*daKinect);
        ownedStream->SetUseColor(useColor);
        ownedStream->Start();
    } else if (!stream->IsStreaming()) {
        stream->SetUseColor(useColor);
        stream->Start();
        startedStream = true;
    }
}

bool HumanoidTracker::WaitForNewFrame(unsigned long long afterCount, int timeoutMs) {
    std::unique_lock<std::mutex> lock(processedMutex);
    return processedCv.wait_for(lock, std::chrono::milliseconds(std::max(0, timeoutMs)), [&] {
        return processedFrames.load() > afterCount || !running;
    }) && processedFrames.load() > afterCount;
}

void HumanoidTracker::Stop() {
    followMotionHasRun = false;
    followMotionReferenceHeadHeightMm = 0.0f;
    if (ownedStream) {
        ownedStream->CloseStream();
    } else if (startedStream) {
        stream->Stop();
        startedStream = false;
    }

    running = false;
    frameAvailable.notify_all();
    processedCv.notify_all();

    if (processingThread.joinable()) {
        processingThread.join();
    }
    recorder.Stop();
    if (ledWasUsed && daKinect != nullptr) {
        daKinect->SetLed(KinectDevice::Led::BlinkGreen);
        ledWasUsed = false;
        led.Forget();
    }
}

bool HumanoidTracker::IsRunning() const {
    return running && stream != nullptr && stream->IsStreaming();
}

bool HumanoidTracker::IsDeviceConnected() {
    if (daKinect == nullptr) return false;
    return daKinect->IsConnected();
}

void HumanoidTracker::OnDepthFrame(const DepthFrame& frame) {
    {
        std::lock_guard<std::mutex> lock(frameMutex);
        pendingFrame = frame;
        hasPendingFrame = true;
    }

    frameAvailable.notify_one();
}

void HumanoidTracker::ProcessingLoop() {
    while (running) {
        DepthFrame frame;

        {
            std::unique_lock<std::mutex> lock(frameMutex);
            frameAvailable.wait(lock, [this] {
                return hasPendingFrame || !running;
            });

            if (!running) return;

            frame = std::move(pendingFrame);
            hasPendingFrame = false;
        }
        const int framesPerSecond = targetFrameRate.load();
        if (framesPerSecond > 0) {
            const auto now = std::chrono::steady_clock::now();
            const auto interval = std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(1.0 / framesPerSecond));
            if (now + std::chrono::milliseconds(4) < nextFrameTime) continue;
            nextFrameTime = (now - nextFrameTime > interval) ? now + interval : nextFrameTime + interval;
        }

        RunTrackingAlgorithm(frame);
    }
}

std::vector<Humanoid> HumanoidTracker::GetTrackedHumanoids() {
    std::lock_guard<std::mutex> lock(resultsMutex);
    return trackedHumanoids;
}

std::vector<HumanoidDetector::TrackedPerson> HumanoidTracker::GetTrackedPeople() {
    std::lock_guard<std::mutex> lock(resultsMutex);
    return trackedPeople;
}

std::shared_ptr<const std::vector<SkeletonEstimator::Skeleton>> HumanoidTracker::GetSkeletons() {
    std::lock_guard<std::mutex> lock(resultsMutex);
    return trackedSkeletons;
}

std::vector<std::pair<double, SkeletonEstimator::Vec3>> HumanoidTracker::GetJointHistory(int personId, Humanoid::JointType joint) {
    std::lock_guard<std::mutex> lock(skeletonMutex);
    return skeletonEstimator.GetJointHistory(personId, joint);
}

std::shared_ptr<const HumanoidTracker::FrameResult> HumanoidTracker::GetFrameResult() {
    std::lock_guard<std::mutex> lock(resultsMutex);
    return trackedResult;
}

std::shared_ptr<const DepthFrame> HumanoidTracker::GetProcessedDepthFrame() {
    std::lock_guard<std::mutex> lock(resultsMutex);
    return trackedFrame;
}

std::shared_ptr<const HumanoidDetector::BodySegmentation> HumanoidTracker::GetBodySegmentation() {
    std::lock_guard<std::mutex> lock(resultsMutex);
    return trackedSegmentation;
}

std::vector<HumanoidDetector::Candidate> HumanoidTracker::GetSearchers() {
    std::lock_guard<std::mutex> lock(resultsMutex);
    return trackedSearchers;
}

std::vector<HumanoidDetector::RejectedBlob> HumanoidTracker::GetRejectedBlobs() {
    std::lock_guard<std::mutex> lock(resultsMutex);
    return trackedRejectedBlobs;
}

void HumanoidTracker::SetOnPersonDetected(PersonCallback callback) {
    onPersonDetected = callback;
}

void HumanoidTracker::SetOnPersonLost(PersonCallback callback) {
    onPersonLost = callback;
}

void HumanoidTracker::MoveMotorTo(double angleDegrees) {
    const bool moved = daKinect->SetMotor(angleDegrees);
#ifdef ONLYKINECT_TRACE
    { char b[160]; std::snprintf(b, sizeof(b), "motor command %.1f -> %.1f degrees: %s", commandedMotorDegrees, angleDegrees, moved ? "moved (the detector relearns floor and room)" : "nothing moved"); traceEvents.push_back(b); }
#endif
    if (!moved) return;
    humanoidDetector.OnCameraTilted(static_cast<float>(angleDegrees - commandedMotorDegrees));
    commandedMotorDegrees = angleDegrees;
}

void HumanoidTracker::ResetFollowMotionReference() {
    followMotionHasRun = false;
    followMotionReferenceHeadHeightMm = 0.0f;
}

void HumanoidTracker::UpdateFollowMotion(
    const DepthFrame& frame,
    const std::vector<HumanoidDetector::TrackedPerson>& people) {
    if (!followMotion || daKinect == nullptr) return;
    if (daKinect->GetKinectType() != KinectDevice::KinectType::V1) return;
    if (frame.height <= 0) return;

    if (IsDepthBlocked(frame)) {
        noPeopleSince = std::chrono::steady_clock::time_point();
        return;
    }

    if (people.empty()) {
        ResetFollowMotionReference();

        const auto now = std::chrono::steady_clock::now();
        if (noPeopleSince == std::chrono::steady_clock::time_point()) noPeopleSince = now;
        if (now - noPeopleSince < std::chrono::seconds(2)) return;
        if (now - lastFollowMotionUpdate < std::chrono::milliseconds(700)) return;

        for (const auto& candidate : humanoidDetector.GetSearchers()) {
            if (candidate.framesSeen < 90) return;
        }

        lastFollowMotionUpdate = now;

        const double currentAngle = daKinect->GetMotor();
        double targetAngle = currentAngle;
        float normalX = 0.0f, normalY = 0.0f, normalZ = 0.0f, cameraHeightMm = 0.0f;

        if (humanoidDetector.GetFloorPlane(normalX, normalY, normalZ, cameraHeightMm)) {
            targetAngle = MotorPlanner::IdleAngleDegrees(cameraHeightMm);
            searchAngleIndex = 0;
        } else if (now - lastSearchMove >= std::chrono::seconds(4)) {
            targetAngle = MotorPlanner::searchAngles[searchAngleIndex];
            searchAngleIndex = (searchAngleIndex + 1) % std::size(MotorPlanner::searchAngles);
            lastSearchMove = now;
            lastFloorSearchStep = now;
        }

        if (std::fabs(targetAngle - currentAngle) >= 3.0) {
#ifdef ONLYKINECT_TRACE
            { char b[160]; std::snprintf(b, sizeof(b), "no people: aiming from %.1f to %.1f degrees", currentAngle, targetAngle); traceEvents.push_back(b); }
#endif
            MoveMotorTo(targetAngle);
        }

        return;
    }

    noPeopleSince = std::chrono::steady_clock::time_point();

    if (!followMotionHasRun) {
        std::vector<float> heights;
        for (const auto& person : people) {
            if (person.groundValid && !person.suspectedFurniture) {
                heights.push_back(person.topAboveGroundMm);
            }
        }

        if (!heights.empty()) {
            std::sort(heights.begin(), heights.end());
            followMotionReferenceHeadHeightMm = heights[heights.size() / 2];
        }

        followMotionHasRun = true;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now - lastFollowMotionUpdate < std::chrono::milliseconds(700)) return;

    const float imageHeight = static_cast<float>(frame.height);
    float highest = 1.0f;
    float lowest = 0.0f;
    std::vector<float> currentHeights;
    bool anyFramed = false;
    for (const auto& person : people) {
        if (person.suspectedFurniture) continue;
        anyFramed = true;
        highest = std::min(highest, static_cast<float>(person.minY) / imageHeight);
        lowest = std::max(lowest, static_cast<float>(person.maxY) / imageHeight);
        if (person.groundValid) {
            currentHeights.push_back(person.topAboveGroundMm);
        }
    }

    if (!anyFramed) {
        lastFollowMotionUpdate = now;
        return;
    }

    float medianGroundHeadHeight = followMotionReferenceHeadHeightMm;
    if (!currentHeights.empty()) {
        std::sort(currentHeights.begin(), currentHeights.end());
        medianGroundHeadHeight = currentHeights[currentHeights.size() / 2];
    }
    if (followMotionReferenceHeadHeightMm > 0.0f &&
        medianGroundHeadHeight > followMotionReferenceHeadHeightMm + 250.0f) {
        lastFollowMotionUpdate = now;
        return;
    }
    const float imageShift = MotorPlanner::ImageShiftWanted(highest, 1.0f - lowest, humanoidDetector.HasFloor(), followMotionPriority);
#ifdef ONLYKINECT_TRACE
    { char b[200]; std::snprintf(b, sizeof(b), "follow motion: people span %.2f..%.2f of the image height, wanted image shift %.3f", highest, lowest, imageShift); traceEvents.push_back(b); }
#endif
    if (imageShift == 0.0f) {
        lastFollowMotionUpdate = now;
        return;
    }

    const double currentAngle = daKinect->GetMotor();
    const double nextAngle = std::clamp(currentAngle + MotorPlanner::TiltChangeDegrees(imageShift), -28.0, 28.0);

    if (std::fabs(nextAngle - currentAngle) >= 1.0) {
        MoveMotorTo(nextAngle);
    }

    lastFollowMotionUpdate = now;
}

LightExposure HumanoidTracker::GetLightExposure() {
    std::lock_guard<std::mutex> lock(lightMutex);
    return lightExposure;
}

void HumanoidTracker::UpdateLightAndLed(const DepthFrame& frame) {
    using Clock = std::chrono::steady_clock;
    const Clock::time_point now = Clock::now();

    {
        std::lock_guard<std::mutex> lock(lightMutex);
        lightMeter.UpdateDepth(frame);
        if (useColor && frame.color) lightMeter.UpdateColour(frame);
        lightExposure = lightMeter.Get();
    }

    if (daKinect == nullptr || daKinect->GetKinectType() != KinectDevice::KinectType::V1) return;
    if (!lightIndicator) {
        if (ledWasUsed) {
            daKinect->SetLed(KinectDevice::Led::BlinkGreen);
            ledWasUsed = false;
            led.Forget();
        }
        return;
    }

    LedIndicator::Status status;
    status.inUse = true;

    if (now - lastMotorPoll >= std::chrono::milliseconds(500)) {
        lastMotorPoll = now;
        if (daKinect->GetStatus() == KinectDevice::MotorStatus::Stuck) motorStuckUntil = now + std::chrono::seconds(5);
    }
    status.motorStuck = now < motorStuckUntil;

    size_t samples = 0, invalid = 0;
    for (int y = 0; y < frame.height; y += 7) {
        for (int x = 0; x < frame.width; x += 7) {
            ++samples;
            if (!(frame.data[static_cast<size_t>(y) * frame.width + x] > 0.0f)) ++invalid;
        }
    }
    const bool depthInvalid = samples > 0 && invalid * 10 > samples * 7;
    status.depthMostlyInvalid = ledDepthInvalid.Update(depthInvalid, now, 1500, 800);

    status.floorSearching = followMotion && now - lastFloorSearchStep < std::chrono::milliseconds(1500);
    status.floorMissing = ledFloorMissing.Update(!humanoidDetector.HasFloor(), now, 3000, 500);
    status.qualityDropped = estimateSkeletons && ledQualityDropped.Update(skeletonEstimator.GetQualityLevel() > 0, now, 1000, 3000);

    const LightExposure light = GetLightExposure();
    const bool lightBad = useColor && light.valid && light.state != LightExposure::State::Good && light.state != LightExposure::State::Unknown;
    status.colourLightBad = ledLightBad.Update(lightBad, now, 2000, 1000);

    LedIndicator::Hardware hardware;
    if (led.Next(status, now, hardware)) {
        static const KinectDevice::Led map[] = { KinectDevice::Led::Off, KinectDevice::Led::Green, KinectDevice::Led::Red,
                                                 KinectDevice::Led::Yellow, KinectDevice::Led::BlinkGreen, KinectDevice::Led::BlinkRedYellow };
        daKinect->SetLed(map[static_cast<int>(hardware)]);
        ledWasUsed = true;
    }
}

void HumanoidTracker::RunTrackingAlgorithm(const DepthFrame& frame) {
    if (rangeChanged.exchange(false)) {
        humanoidDetector.minDistanceMm = pendingMinMm;
        humanoidDetector.maxDistanceMm = pendingMaxMm;
    }
    skeletonEstimator.settings.handStates = handStatesEnabled;
    const bool keepFullEffort = GetTrackingMode() == TrackingMode::Quality;
    skeletonEstimator.settings.adaptiveQuality = !keepFullEffort;
    skeletonEstimator.settings.forceQualityLevel = keepFullEffort ? 0 : -1;
    const int skeletonLimit = maxSkeletons;
    humanoidDetector.maxSegmentedBodies = skeletonLimit;
    skeletonEstimator.settings.maximumSkeletons = skeletonLimit > 0 ? skeletonLimit : 1000;

    const auto processingStart = std::chrono::steady_clock::now();
    const double seconds = std::chrono::duration<double>(processingStart - skeletonClockStart).count();
#ifdef ONLYKINECT_TRACE
    const bool tracing = recorder.IsRecording();
    traceEvents.clear();
    humanoidDetector.SetTrace(tracing);
#endif
    const std::vector<HumanoidDetector::TrackedPerson>& people = humanoidDetector.Update(frame);
    (void)humanoidDetector.TakeDebugEvents();
#ifdef ONLYKINECT_TRACE
    const std::string detectorTrace = tracing ? humanoidDetector.TakeTrace() : std::string();
    std::string estimatorTrace;
#endif

    UpdateFollowMotion(frame, people);
    std::shared_ptr<const std::vector<SkeletonEstimator::Skeleton>> skeletons;
    if (estimateSkeletons) {
        std::lock_guard<std::mutex> lock(skeletonMutex);
#ifdef ONLYKINECT_TRACE
        skeletonEstimator.SetTrace(tracing);
#endif
        skeletonEstimator.Update(humanoidDetector.GetBodySegmentation(), frame, seconds);
#ifdef ONLYKINECT_TRACE
        if (tracing) estimatorTrace = skeletonEstimator.TakeTrace();
#endif
        skeletons = std::make_shared<const std::vector<SkeletonEstimator::Skeleton>>(skeletonEstimator.GetSkeletons());
    }

    UpdateLightAndLed(frame);

    if (recorder.IsRecording()) {
        static const std::vector<SkeletonEstimator::Skeleton> none;
        const double processingMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - processingStart).count();
#ifdef ONLYKINECT_TRACE
        TraceJson tracker;
        tracker.BeginObject();
        tracker.Num("seconds", seconds, 3); tracker.Num("processingMs", processingMs, 2); tracker.Bool("estimateSkeletons", estimateSkeletons); tracker.Bool("handStates", handStatesEnabled);
        tracker.Bool("followMotion", followMotion); tracker.Num("motorCommandedDegrees", commandedMotorDegrees, 1); tracker.Bool("hasFloor", humanoidDetector.HasFloor()); tracker.Int("people", static_cast<long long>(people.size()));
        tracker.Int("maxSkeletons", maxSkeletons); tracker.Int("frameWidth", frame.width); tracker.Int("frameHeight", frame.height);
        tracker.BeginArray("events");
        for (const std::string& e : traceEvents) tracker.Str(nullptr, e.c_str());
        tracker.EndArray();
        tracker.EndObject();
        const std::string traceLine = "{\"tracker\":" + tracker.Take() + ",\"detector\":" + (detectorTrace.empty() ? std::string("null") : detectorTrace) +
                                      ",\"estimator\":" + (estimatorTrace.empty() ? std::string("null") : estimatorTrace) + "}";
        recorder.OnFrame(frame, seconds, processingMs, humanoidDetector, people, skeletons ? *skeletons : none, skeletonEstimator.GetQualityLevel(), skeletonEstimator.GetAverageFrameMs(), &traceLine);
#else
        recorder.OnFrame(frame, seconds, processingMs, humanoidDetector, people, skeletons ? *skeletons : none, skeletonEstimator.GetQualityLevel(), skeletonEstimator.GetAverageFrameMs());
#endif
    }

    std::vector<Humanoid> results;
    results.reserve(people.size());

    std::unordered_set<int> currentIds;
    currentIds.reserve(people.size());

    for (const auto& person : people) {
        Humanoid humanoid;
        humanoid.SetID(person.id);
        humanoid.SetTracked(true);
        humanoid.SetDistanceStatus(person.distanceStatus);
        humanoid.SetGroundInfo(person.groundValid,
                               person.bottomAboveGroundMm,
                               person.centerAboveGroundMm,
                               person.topAboveGroundMm);
        if (skeletons) {
            for (const SkeletonEstimator::Skeleton& skeleton : *skeletons) {
                if (skeleton.id != person.id) continue;
                for (int j = 0; j < SkeletonEstimator::JointCount; ++j) {
                    const auto type = static_cast<Humanoid::JointType>(j);
                    if (!SkeletonEstimator::IsEstimated(type)) continue;
                    const SkeletonEstimator::JointData& data = skeleton.joints[static_cast<size_t>(j)];
                    Humanoid::Joint joint;
                    joint.position = SkeletonEstimator::ToSdkMeters(data.position);
                    if (data.state != Humanoid::TrackingState::NotTracked) {
                        joint.velocity = SkeletonEstimator::ToSdkMeters(data.velocity);
                        joint.acceleration = SkeletonEstimator::ToSdkMeters(data.acceleration);
                        joint.speed = data.speed / 1000.0f;
                    }
                    joint.trackingState = data.state;
                    joint.positionConfidence = data.confidence;
                    humanoid.SetJoint(type, joint);
                }
                Humanoid::Hand leftHand, rightHand;
                leftHand.state = skeleton.leftHand.state;
                leftHand.confidence = skeleton.leftHand.confidence;
                leftHand.trackingState = skeleton.Get(Humanoid::JointType::HandLeft).state;
                rightHand.state = skeleton.rightHand.state;
                rightHand.confidence = skeleton.rightHand.confidence;
                rightHand.trackingState = skeleton.Get(Humanoid::JointType::HandRight).state;
                humanoid.SetLeftHand(leftHand);
                humanoid.SetRightHand(rightHand);
                const Vector3 velocity = SkeletonEstimator::ToSdkMeters(skeleton.motion.bodyVelocity);
                humanoid.SetVelocity(velocity);
                humanoid.SetSpeed(skeleton.motion.bodySpeed / 1000.0f);
                humanoid.SetAcceleration(SkeletonEstimator::ToSdkMeters(skeleton.Get(Humanoid::JointType::SpineBase).acceleration));
                break;
            }
        }

        currentIds.insert(person.id);

        if (onPersonDetected && previouslyTrackedIds.find(person.id) == previouslyTrackedIds.end()) {
            onPersonDetected(humanoid);
        }

        results.push_back(std::move(humanoid));
    }

    if (onPersonLost) {
        std::vector<Humanoid> lost;

        {
            std::lock_guard<std::mutex> lock(resultsMutex);

            for (int oldId : previouslyTrackedIds) {
                if (currentIds.find(oldId) != currentIds.end()) continue;

                for (const Humanoid& previous : trackedHumanoids) {
                    if (previous.GetID() == oldId) {
                        lost.push_back(previous);
                        break;
                    }
                }
            }
        }

        for (Humanoid& person : lost) {
            onPersonLost(person);
        }
    }

    const bool personWasLost = currentIds.size() < previouslyTrackedIds.size();

    previouslyTrackedIds = std::move(currentIds);

    if (personWasLost) {
        ResetFollowMotionReference();
    }

    {
        std::lock_guard<std::mutex> lock(resultsMutex);
        trackedHumanoids = std::move(results);
        trackedPeople = people;
        trackedSearchers = humanoidDetector.GetSearchers();
        trackedRejectedBlobs = humanoidDetector.GetRejectedBlobs();
        trackedSegmentation = humanoidDetector.GetBodySegmentation();
        trackedFrame = std::make_shared<const DepthFrame>(frame);
        trackedSkeletons = skeletons;

        auto result = std::make_shared<FrameResult>();
        result->frameNumber = processedFrames.load() + 1;
        result->frame = trackedFrame;
        result->segmentation = trackedSegmentation;
        result->skeletons = trackedSkeletons;
        result->people = trackedPeople;
        trackedResult = std::move(result);
    }

    {
        std::lock_guard<std::mutex> lock(processedMutex);
        ++processedFrames;
    }
    processedCv.notify_all();
}
