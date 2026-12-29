#define ONLYKINECT_BUILDING 1
#include "OnlyKinect.h"

#include "BodyCutout.h"
#include "FrameStream.h"
#include "HumanoidTracker.h"
#include "KinectDevice.h"
#include "KinectHandler.h"
#include "KinectStream.h"
#include "OkLog.h"
#include "Photo.h"
#include "SkeletonPost.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct DeviceListImpl {
    KinectHandler handler;
    std::mutex mutex;
    std::vector<std::unique_ptr<OkDevice>> all;
    std::vector<OkDevice*> connected;
};

struct OkDeviceList {
    std::shared_ptr<DeviceListImpl> impl;
};

struct OkDevice {
    DeviceListImpl* owner = nullptr;
    KinectDevice* device = nullptr;
    int index = -1;
};

struct StreamImpl {
    std::shared_ptr<DeviceListImpl> list;
    std::unique_ptr<FrameStream> stream;
    ExternalStream* external = nullptr;
    OkDevice* device = nullptr;
};

struct OkStream {
    std::shared_ptr<StreamImpl> impl;
};

struct OkSegmentation {
    BodyCutout cutout;
    int sensor = 0;
    uint64_t frameNumber = 0;
    explicit OkSegmentation(BodyCutout c) : cutout(std::move(c)) {}
};

struct OkFrame {
    std::shared_ptr<const HumanoidTracker::FrameResult> result;
    std::shared_ptr<ok::SkeletonPost> filter;
    std::unique_ptr<OkSegmentation> segmentation;
};

struct OkSkeletonFilter {
    std::shared_ptr<ok::SkeletonPost> post;
};

struct OkTracker {
    OkStream stream;
    std::unique_ptr<HumanoidTracker> tracker;
    std::shared_ptr<ok::SkeletonPost> filter;
    std::mutex mutex;
    OkPersonCallback personCallback = nullptr;
    void* personUser = nullptr;
};

namespace {
    const char* kVersion = "2.2.8";

    thread_local std::string lastError;
    thread_local bool failedInThisCall = false;

    int Fail(int code, const char* message) {
        failedInThisCall = true;
        lastError = message;
        return code;
    }
    template <typename F>
    int Guard(F&& body) {
        try {
            failedInThisCall = false;
            const int result = body();
            if (result < 0 && !failedInThisCall) Fail(result, okResult_ToString(result));
            return result;
        } catch (const std::exception& e) {
            return Fail(OK_ERR_INTERNAL, e.what());
        } catch (...) {
            return Fail(OK_ERR_INTERNAL, "unknown error");
        }
    }

    int ConvertState(Humanoid::TrackingState s) {
        switch (s) {
            case Humanoid::TrackingState::Tracked: return OK_TRACKING_TRACKED;
            case Humanoid::TrackingState::Inferred: return OK_TRACKING_INFERRED;
            default: return OK_TRACKING_NOT_TRACKED;
        }
    }

    OkHand ConvertHand(const SkeletonEstimator::HandData& h) {
        OkHand out;
        out.state = h.state == Humanoid::HandState::Open ? OK_HAND_OPEN : (h.state == Humanoid::HandState::Closed ? OK_HAND_CLOSED : OK_HAND_UNKNOWN);
        out.confidence = out.state == OK_HAND_UNKNOWN ? 0.0f : h.confidence;
        return out;
    }

    void ConvertSkeleton(const SkeletonEstimator::Skeleton& s, OkSkeleton& out) {
        std::memset(&out, 0, sizeof(out));
        out.personId = s.id;
        out.trackedJoints = s.trackedJoints;
        out.inferredJoints = s.inferredJoints;
        out.facing = s.motion.facing == SkeletonEstimator::Facing::Toward ? OK_FACING_TOWARD
                   : (s.motion.facing == SkeletonEstimator::Facing::Away ? OK_FACING_AWAY : OK_FACING_SIDEWAYS);
        out.heightMeters = s.heightMm / 1000.0f;
        out.meanConfidence = s.meanConfidence;
        out.yawDegrees = s.motion.yawDegrees;
        out.speedMetersPerSecond = s.motion.bodySpeed / 1000.0f;
        out.walking = s.motion.walking ? 1 : 0;
        const Vector3 v = SkeletonEstimator::ToSdkMeters(s.motion.bodyVelocity);
        out.velocity = { v.x, v.y, v.z };
        out.leftHand = ConvertHand(s.leftHand);
        out.rightHand = ConvertHand(s.rightHand);
        for (int j = 0; j < OK_JOINT_COUNT; ++j) {
            const SkeletonEstimator::JointData& src = s.joints[static_cast<size_t>(j)];
            OkJoint& dst = out.joints[j];
            const Vector3 p = SkeletonEstimator::ToSdkMeters(src.position);
            dst.x = p.x; dst.y = p.y; dst.z = p.z;
            dst.pixelX = src.pixelX; dst.pixelY = src.pixelY;
            dst.confidence = src.confidence;
            dst.state = SkeletonEstimator::IsEstimated(static_cast<Humanoid::JointType>(j)) ? ConvertState(src.state) : OK_TRACKING_NOT_TRACKED;
            if (dst.state != OK_TRACKING_NOT_TRACKED) {
                //velocity and acceleration are vectors: same axis flip as the position, mm -> m
                const Vector3 vel = SkeletonEstimator::ToSdkMeters(src.velocity);
                const Vector3 acc = SkeletonEstimator::ToSdkMeters(src.acceleration);
                dst.velocity = { vel.x, vel.y, vel.z };
                dst.acceleration = { acc.x, acc.y, acc.z };
                dst.speed = src.speed / 1000.0f;
            }
        }
    }

    std::vector<OkSkeleton> SkeletonsOf(const OkFrame& frame) {
        std::vector<OkSkeleton> result;
        if (!frame.result || !frame.result->skeletons) return result;
        for (const SkeletonEstimator::Skeleton& s : *frame.result->skeletons) {
            if (!s.valid) continue;
            OkSkeleton out;
            ConvertSkeleton(s, out);
            if (frame.filter) frame.filter->Apply(out, frame.result->frameNumber);
            result.push_back(out);
        }
        return result;
    }

    BodyCutout::Selection SelectionOf(const int32_t* ids, int idCount) {
        if (idCount < 0) return BodyCutout::Selection::Whole();
        if (idCount == 0) return BodyCutout::Selection::Everybody();
        return BodyCutout::Selection::People(ids, idCount);
    }

    void FillInfo(OkFrameInfo* info, int width, int height, int offsetX, int offsetY, int fullWidth, int fullHeight,
                  int channels, int sensor, uint64_t frameNumber) {
        if (!info) return;
        info->width = width; info->height = height;
        info->offsetX = offsetX; info->offsetY = offsetY;
        info->fullWidth = fullWidth; info->fullHeight = fullHeight;
        info->channels = channels;
        info->sensor = sensor;
        info->frameNumber = frameNumber;
    }

    void FillInfo(OkFrameInfo* info, const BodyCutout::Region& r, const OkSegmentation& segmentation, int channels) {
        FillInfo(info, r.width, r.height, r.x, r.y, segmentation.cutout.GetWidth(), segmentation.cutout.GetHeight(), channels,
                 segmentation.sensor, segmentation.frameNumber);
    }
    int Deliver(const void* data, size_t bytes, void* out, long capacityBytes) {
        if (!out || capacityBytes < static_cast<long>(bytes)) return OK_ERR_BUFFER_TOO_SMALL;
        if (bytes > 0) std::memcpy(out, data, bytes);
        return OK_SUCCESS;
    }

}

extern "C" {

int okLibrary_GetApiVersion(void) { return OK_API_VERSION; }
const char* okLibrary_GetVersion(void) { return kVersion; }

int okLibrary_GetCapabilities(void) {
    int caps = 0;
#if ONLYKINECT_HAS_V1
    caps |= OK_CAP_KINECT_V1;
#endif
#if ONLYKINECT_HAS_V2
    caps |= OK_CAP_KINECT_V2;
#endif
    return caps;
}

unsigned okLibrary_GetPipelines(void) { return KinectDevice::AvailablePipelines(); }

const char* okLibrary_GetPipelineName(int pipeline) {
    return KinectDevice::PipelineName(static_cast<KinectDevice::DepthPipeline>(pipeline));
}

const char* okResult_ToString(int result) {
    switch (result) {
        case OK_SUCCESS: return "success";
        case OK_ERR_INVALID_ARGUMENT: return "invalid argument";
        case OK_ERR_NOT_RUNNING: return "not running";
        case OK_ERR_NO_DEVICE: return "no such device";
        case OK_ERR_ALREADY_RUNNING: return "already running";
        case OK_ERR_NOT_SUPPORTED: return "not supported";
        case OK_ERR_BUFFER_TOO_SMALL: return "buffer too small";
        case OK_ERR_NOT_FOUND: return "not found";
        case OK_ERR_NO_DATA: return "no data yet";
        case OK_ERR_NO_COLOR: return "no colour picture";
        default: return "internal error";
    }
}

const char* okLibrary_GetLastError(void) { return lastError.c_str(); }

void okLibrary_SetLogCallback(OkLogCallback callback, void* user) { ok::SetLogSink(callback, user); }

int okDeviceList_Create(OkDeviceList** list) {
    return Guard([&]() -> int {
        if (!list) return OK_ERR_INVALID_ARGUMENT;
        std::unique_ptr<OkDeviceList> l(new OkDeviceList());
        l->impl = std::make_shared<DeviceListImpl>();
        *list = l.release();
        return OK_SUCCESS;
    });
}

void okDeviceList_Destroy(OkDeviceList* list) {
    try { delete list; } catch (...) {}
}

int okDeviceList_Detect(OkDeviceList* list) {
    return Guard([&]() -> int {
        if (!list) return OK_ERR_INVALID_ARGUMENT;
        DeviceListImpl& impl = *list->impl;
        std::lock_guard<std::mutex> lock(impl.mutex);
        impl.handler.DetectKinect();
        impl.connected.clear();
        for (KinectDevice& d : impl.handler.GetKinect()) {
            if (!d.IsConnected()) continue;
            OkDevice* handle = nullptr;
            for (auto& existing : impl.all) if (existing->device == &d) handle = existing.get();
            if (!handle) {
                impl.all.emplace_back(new OkDevice());
                handle = impl.all.back().get();
                handle->owner = &impl;
                handle->device = &d;
            }
            handle->index = static_cast<int>(impl.connected.size());
            impl.connected.push_back(handle);
        }
        return static_cast<int>(impl.connected.size());
    });
}

int okDeviceList_GetCount(OkDeviceList* list) {
    if (!list) return 0;
    std::lock_guard<std::mutex> lock(list->impl->mutex);
    return static_cast<int>(list->impl->connected.size());
}

OkDevice* okDeviceList_GetDevice(OkDeviceList* list, int index) {
    if (!list) return nullptr;
    std::lock_guard<std::mutex> lock(list->impl->mutex);
    if (index < 0 || index >= static_cast<int>(list->impl->connected.size())) return nullptr;
    return list->impl->connected[static_cast<size_t>(index)];
}

int okDevice_GetInfo(OkDevice* device, OkDeviceInfo* info) {
    return Guard([&]() -> int {
        if (!device || !info) return OK_ERR_INVALID_ARGUMENT;
        std::memset(info, 0, sizeof(*info));
        info->sensor = device->device->GetKinectType() == KinectDevice::KinectType::V2 ? OK_SENSOR_KINECT_V2 : OK_SENSOR_KINECT_V1;
        info->id = device->index;
        info->connected = device->device->IsConnected() ? 1 : 0;
        info->inUse = device->device->InUse() ? 1 : 0;
        std::strncpy(info->serial, device->device->GetSerial().c_str(), sizeof(info->serial) - 1);
        return OK_SUCCESS;
    });
}

int okDevice_IsConnected(OkDevice* device) { return device && device->device->IsConnected() ? 1 : 0; }

int okDevice_SetNearMode(OkDevice* device, int enabled) {
    return Guard([&]() -> int {
        if (!device) return OK_ERR_INVALID_ARGUMENT;
        if (device->device->GetKinectType() != KinectDevice::KinectType::V1) return Fail(OK_ERR_NOT_SUPPORTED, "near mode exists only on the Kinect V1");
        if (!device->device->SetNearMode(enabled != 0)) return Fail(OK_ERR_NOT_SUPPORTED, "this Kinect refused near mode (only the Kinect for Windows has it)");
        return OK_SUCCESS;
    });
}

int okDevice_GetNearMode(OkDevice* device) { return device && device->device->GetNearMode() ? 1 : 0; }

int okDevice_SetTilt(OkDevice* device, float degrees) {
    return Guard([&]() -> int {
        if (!device) return OK_ERR_INVALID_ARGUMENT;
        if (device->device->GetKinectType() != KinectDevice::KinectType::V1) return Fail(OK_ERR_NOT_SUPPORTED, "only the Kinect V1 has a motor");
        return device->device->SetMotor(std::clamp(static_cast<double>(degrees), -28.0, 28.0)) ? OK_SUCCESS : Fail(OK_ERR_INTERNAL, "the motor did not accept the angle");
    });
}

int okDevice_GetTilt(OkDevice* device, float* degrees) {
    return Guard([&]() -> int {
        if (!device || !degrees) return OK_ERR_INVALID_ARGUMENT;
        if (device->device->GetKinectType() != KinectDevice::KinectType::V1) return Fail(OK_ERR_NOT_SUPPORTED, "only the Kinect V1 has a motor");
        *degrees = static_cast<float>(device->device->GetMotor());
        return OK_SUCCESS;
    });
}

int okDevice_SetDepthPipeline(OkDevice* device, int pipeline) {
    return Guard([&]() -> int {
        if (!device || pipeline < OK_PIPELINE_AUTO || pipeline > OK_PIPELINE_METAL) return OK_ERR_INVALID_ARGUMENT;
        if (device->device->GetKinectType() != KinectDevice::KinectType::V2) return Fail(OK_ERR_NOT_SUPPORTED, "depth pipelines exist only on the Kinect V2");
        device->device->SetDepthPipeline(static_cast<KinectDevice::DepthPipeline>(pipeline));
        return OK_SUCCESS;
    });
}

int okDevice_GetDepthPipeline(OkDevice* device) {
    return device ? static_cast<int>(device->device->GetRequestedDepthPipeline()) : 0;
}

int okDevice_GetActiveDepthPipeline(OkDevice* device) {
    return device ? static_cast<int>(device->device->GetActiveDepthPipeline()) : 0;
}

int okStream_CreateForDevice(OkDevice* device, OkStream** stream) {
    return Guard([&]() -> int {
        if (!device || !stream) return OK_ERR_INVALID_ARGUMENT;
        auto impl = std::make_shared<StreamImpl>();
        auto kinect = std::make_unique<KinectStream>(device->owner->handler);
        kinect->OpenStream(*device->device);
        if (kinect->GetDevice() == nullptr) return Fail(OK_ERR_NO_DEVICE, "the Kinect could not be opened (in use by another stream, or not available)");
        impl->device = device;
        impl->stream = std::move(kinect);
        *stream = new OkStream{ impl };
        return OK_SUCCESS;
    });
}

int okStream_CreateExternal(OkStream** stream) {
    return Guard([&]() -> int {
        if (!stream) return OK_ERR_INVALID_ARGUMENT;
        auto impl = std::make_shared<StreamImpl>();
        auto external = std::make_unique<ExternalStream>();
        impl->external = external.get();
        impl->stream = std::move(external);
        *stream = new OkStream{ impl };
        return OK_SUCCESS;
    });
}

void okStream_Destroy(OkStream* stream) {
    try { delete stream; } catch (...) {}
}

int okStream_SetUseColor(OkStream* stream, int enabled) {
    return Guard([&]() -> int {
        if (!stream) return OK_ERR_INVALID_ARGUMENT;
        stream->impl->stream->SetUseColor(enabled != 0);
        return OK_SUCCESS;
    });
}

int okStream_Start(OkStream* stream) {
    return Guard([&]() -> int {
        if (!stream) return OK_ERR_INVALID_ARGUMENT;
        FrameStream& s = *stream->impl->stream;
        if (s.IsStreaming()) return OK_ERR_ALREADY_RUNNING;
        s.Start();
        for (int i = 0; i < 100 && !s.IsStreaming(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        return s.IsStreaming() ? OK_SUCCESS : Fail(OK_ERR_NO_DEVICE, "the stream did not start");
    });
}

int okStream_Stop(OkStream* stream) {
    return Guard([&]() -> int {
        if (!stream) return OK_ERR_INVALID_ARGUMENT;
        stream->impl->stream->Stop();
        return OK_SUCCESS;
    });
}

int okStream_IsStreaming(OkStream* stream) { return stream && stream->impl->stream->IsStreaming() ? 1 : 0; }
int okStream_GetSensor(OkStream* stream) { return stream ? static_cast<int>(stream->impl->stream->GetSensorKind()) : OK_SENSOR_NONE; }
OkDevice* okStream_GetDevice(OkStream* stream) { return stream ? stream->impl->device : nullptr; }

uint64_t okStream_GetFrameCount(OkStream* stream) { return stream ? stream->impl->stream->GetFrameCount() : 0; }

int okStream_WaitForFrame(OkStream* stream, uint64_t afterCount, int timeoutMs) {
    return stream && stream->impl->stream->WaitForFrame(afterCount, timeoutMs) ? 1 : 0;
}

int okStream_GetIntrinsics(OkStream* stream, OkIntrinsics* intrinsics) {
    return Guard([&]() -> int {
        if (!stream || !intrinsics) return OK_ERR_INVALID_ARGUMENT;
        const Intrinsics k = stream->impl->stream->GetIntrinsics();
        if (k.width <= 0) return OK_ERR_NO_DATA;
        *intrinsics = { k.fx, k.fy, k.cx, k.cy, k.width, k.height };
        return OK_SUCCESS;
    });
}

int okStream_HasColor(OkStream* stream) { return stream && stream->impl->stream->HasColor() ? 1 : 0; }

int okStream_GetDepthFrame(OkStream* stream, uint16_t* out, int capacityPixels, OkFrameInfo* info) {
    return Guard([&]() -> int {
        if (!stream) return OK_ERR_INVALID_ARGUMENT;
        const auto frame = stream->impl->stream->GetLatestFrame();
        if (!frame) return OK_ERR_NO_DATA;
        std::vector<uint16_t> pixels;
        int w = 0, h = 0;
        if (!stream->impl->stream->GetDepthPicture(pixels, w, h)) return OK_ERR_NO_DATA;
        FillInfo(info, w, h, 0, 0, w, h, 1, static_cast<int>(stream->impl->stream->GetSensorKind()), stream->impl->stream->GetFrameCount());
        if (!out || capacityPixels < static_cast<long>(pixels.size())) return OK_ERR_BUFFER_TOO_SMALL;
        return Deliver(pixels.data(), pixels.size() * 2, out, static_cast<long>(capacityPixels) * 2);
    });
}

int okStream_GetColorFrame(OkStream* stream, int channels, uint8_t* out, int capacityBytes, OkFrameInfo* info) {
    return Guard([&]() -> int {
        if (!stream || (channels != 3 && channels != 4)) return OK_ERR_INVALID_ARGUMENT;
        FrameStream& s = *stream->impl->stream;
        if (!s.GetLatestFrame()) return OK_ERR_NO_DATA;
        std::vector<uint8_t> pixels;
        int w = 0, h = 0;
        if (!s.GetColorPicture(pixels, w, h, channels)) return OK_ERR_NO_COLOR;
        FillInfo(info, w, h, 0, 0, w, h, channels, static_cast<int>(s.GetSensorKind()), s.GetFrameCount());
        return Deliver(pixels.data(), pixels.size(), out, capacityBytes);
    });
}

int okStream_GetPhoto(OkStream* stream, int format, uint8_t* out, int capacityBytes, int* bytesWritten, OkFrameInfo* info) {
    return Guard([&]() -> int {
        if (!stream || format < OK_FORMAT_PNG || format > OK_FORMAT_RAW_RGBA) return OK_ERR_INVALID_ARGUMENT;
        FrameStream& s = *stream->impl->stream;
        const auto frame = s.GetLatestFrame();
        if (!frame) return OK_ERR_NO_DATA;
        if (!s.HasColor()) return OK_ERR_NO_COLOR;
        const std::vector<uint8_t> bytes = s.TakePhoto(static_cast<PhotoFormat>(format));
        if (bytes.empty()) return Fail(OK_ERR_INTERNAL, "the picture could not be encoded");
        FillInfo(info, frame->width, frame->height, 0, 0, frame->width, frame->height, format == OK_FORMAT_RAW_RGBA ? 4 : 3,
                 static_cast<int>(s.GetSensorKind()), s.GetFrameCount());
        if (bytesWritten) *bytesWritten = static_cast<int>(bytes.size());
        return Deliver(bytes.data(), bytes.size(), out, capacityBytes);
    });
}

int okStream_PushDepthFrame(OkStream* stream, const uint16_t* depthMm, int width, int height,
                            const OkIntrinsics* intrinsics, const uint8_t* rgb, int sensorHint) {
    return Guard([&]() -> int {
        if (!stream || !depthMm || width <= 0 || height <= 0 || width > 4096 || height > 4096) return OK_ERR_INVALID_ARGUMENT;
        if (!stream->impl->external) return Fail(OK_ERR_NOT_SUPPORTED, "only an external stream takes pushed frames");
        if (!stream->impl->external->IsStreaming()) return Fail(OK_ERR_NOT_RUNNING, "start the stream first");
        DepthFrame frame;
        frame.width = width;
        frame.height = height;
        frame.isKinectV2 = sensorHint == 2;
        frame.data.resize(static_cast<size_t>(width) * height);
        for (size_t i = 0; i < frame.data.size(); ++i) frame.data[i] = static_cast<float>(depthMm[i]);
        if (intrinsics) { frame.fx = intrinsics->fx; frame.fy = intrinsics->fy; frame.cx = intrinsics->cx; frame.cy = intrinsics->cy; }
        if (rgb) frame.color = std::make_shared<const std::vector<uint8_t>>(rgb, rgb + static_cast<size_t>(width) * height * 3);
        return stream->impl->external->PushDepthFrame(frame) ? OK_SUCCESS : OK_ERR_NOT_RUNNING;
    });
}

void okTracker_GetDefaultConfig(OkTrackerConfig* config) {
    if (!config) return;
    config->structSize = sizeof(OkTrackerConfig);
    config->estimateSkeletons = 1;
    config->handStates = 1;
    config->followMotion = OK_FOLLOW_FLOOR_FIRST;
    config->frameRate = 30;
    config->useColor = 1;
    config->maxSkeletons = 6;
    config->lightIndicator = 1;
}

namespace {
    void ApplyFollowMotion(HumanoidTracker& t, int mode) {
        t.followMotion = mode != OK_FOLLOW_OFF;
        t.followMotionPriority = mode == OK_FOLLOW_HEAD_FIRST ? MotorPlanner::Priority::Head : MotorPlanner::Priority::Floor;
    }
}

int okTracker_Create(OkStream* stream, const OkTrackerConfig* config, OkTracker** tracker) {
    return Guard([&]() -> int {
        if (!stream || !tracker) return OK_ERR_INVALID_ARGUMENT;
        OkTrackerConfig c;
        okTracker_GetDefaultConfig(&c);
        if (config != nullptr && config->structSize >= sizeof(uint32_t) * 2) {
            std::memcpy(&c, config, std::min<size_t>(config->structSize, sizeof(OkTrackerConfig)));
            c.structSize = sizeof(OkTrackerConfig);
        }
        std::unique_ptr<OkTracker> t(new OkTracker());
        t->stream = OkStream{ stream->impl };
        t->tracker = std::make_unique<HumanoidTracker>(*stream->impl->stream);
        HumanoidTracker& h = *t->tracker;
        h.useColor = c.useColor != 0;
        ApplyFollowMotion(h, c.followMotion);
        h.SetEstimateSkeletons(c.estimateSkeletons != 0);
        h.SetHandStatesEnabled(c.handStates != 0);
        h.SetTargetFrameRate(c.frameRate);
        h.SetMaxSkeletons(c.maxSkeletons);
        h.lightIndicator = c.lightIndicator != 0;
        OkTracker* raw = t.get();
        h.SetOnPersonDetected([raw](Humanoid& person) {
            OkPersonCallback cb; void* user;
            { std::lock_guard<std::mutex> lock(raw->mutex); cb = raw->personCallback; user = raw->personUser; }
            if (cb) cb(person.GetID(), 1, user);
        });
        h.SetOnPersonLost([raw](Humanoid& person) {
            OkPersonCallback cb; void* user;
            { std::lock_guard<std::mutex> lock(raw->mutex); cb = raw->personCallback; user = raw->personUser; }
            if (cb) cb(person.GetID(), 0, user);
        });
        *tracker = t.release();
        return OK_SUCCESS;
    });
}

void okTracker_Destroy(OkTracker* tracker) {
    try { delete tracker; } catch (...) {}
}

int okTracker_Start(OkTracker* tracker) {
    return Guard([&]() -> int {
        if (!tracker) return OK_ERR_INVALID_ARGUMENT;
        HumanoidTracker& h = *tracker->tracker;
        if (h.IsRunning()) return OK_ERR_ALREADY_RUNNING;
        h.Start();
        for (int i = 0; i < 100 && !h.IsRunning(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if (!h.IsRunning()) {
            h.Stop();
            return Fail(OK_ERR_NO_DEVICE, "the sensor did not start streaming");
        }
        return OK_SUCCESS;
    });
}

int okTracker_Stop(OkTracker* tracker) {
    return Guard([&]() -> int {
        if (!tracker) return OK_ERR_INVALID_ARGUMENT;
        tracker->tracker->Stop();
        return OK_SUCCESS;
    });
}

int okTracker_IsRunning(OkTracker* tracker) { return tracker && tracker->tracker->IsRunning() ? 1 : 0; }
OkStream* okTracker_GetStream(OkTracker* tracker) { return tracker ? &tracker->stream : nullptr; }

int okTracker_SetEstimateSkeletons(OkTracker* tracker, int enabled) {
    return Guard([&]() -> int { if (!tracker) return OK_ERR_INVALID_ARGUMENT; tracker->tracker->SetEstimateSkeletons(enabled != 0); return OK_SUCCESS; });
}

int okTracker_SetTrackingMode(OkTracker* tracker, int mode) {
    return Guard([&]() -> int {
        if (!tracker || (mode != OK_TRACKING_PERFORMANCE && mode != OK_TRACKING_QUALITY)) return OK_ERR_INVALID_ARGUMENT;
        tracker->tracker->SetTrackingMode(mode == OK_TRACKING_QUALITY ? HumanoidTracker::TrackingMode::Quality : HumanoidTracker::TrackingMode::Performance);
        return OK_SUCCESS;
    });
}

int okTracker_GetTrackingMode(OkTracker* tracker) {
    if (!tracker) return OK_TRACKING_PERFORMANCE;
    return tracker->tracker->GetTrackingMode() == HumanoidTracker::TrackingMode::Quality ? OK_TRACKING_QUALITY : OK_TRACKING_PERFORMANCE;
}

int okTracker_SetHandStates(OkTracker* tracker, int enabled) {
    return Guard([&]() -> int { if (!tracker) return OK_ERR_INVALID_ARGUMENT; tracker->tracker->SetHandStatesEnabled(enabled != 0); return OK_SUCCESS; });
}

int okTracker_SetFollowMotion(OkTracker* tracker, int mode) {
    return Guard([&]() -> int {
        if (!tracker || mode < OK_FOLLOW_OFF || mode > OK_FOLLOW_HEAD_FIRST) return OK_ERR_INVALID_ARGUMENT;
        ApplyFollowMotion(*tracker->tracker, mode);
        return OK_SUCCESS;
    });
}

int okTracker_SetDetectionRange(OkTracker* tracker, float minMeters, float maxMeters) {
    return Guard([&]() -> int {
        if (!tracker || !(minMeters >= 0.0f) || !(maxMeters > minMeters)) return OK_ERR_INVALID_ARGUMENT;
        tracker->tracker->SetDetectionRange(minMeters * 1000.0f, maxMeters * 1000.0f);
        return OK_SUCCESS;
    });
}

int okTracker_SetFrameRate(OkTracker* tracker, int framesPerSecond) {
    return Guard([&]() -> int {
        if (!tracker || framesPerSecond < 0) return OK_ERR_INVALID_ARGUMENT;
        tracker->tracker->SetTargetFrameRate(framesPerSecond);
        return OK_SUCCESS;
    });
}

int okTracker_GetFrameRate(OkTracker* tracker) { return tracker ? tracker->tracker->GetTargetFrameRate() : 0; }

int okTracker_SetMaxSkeletons(OkTracker* tracker, int maximum) {
    return Guard([&]() -> int {
        if (!tracker || maximum < 0) return OK_ERR_INVALID_ARGUMENT;
        tracker->tracker->SetMaxSkeletons(maximum);
        return OK_SUCCESS;
    });
}

int okTracker_GetMaxSkeletons(OkTracker* tracker) { return tracker ? tracker->tracker->GetMaxSkeletons() : 0; }

int okTracker_SetLightIndicator(OkTracker* tracker, int enabled) {
    return Guard([&]() -> int {
        if (!tracker) return OK_ERR_INVALID_ARGUMENT;
        tracker->tracker->lightIndicator = enabled != 0;
        return OK_SUCCESS;
    });
}

int okTracker_GetLightIndicator(OkTracker* tracker) { return tracker && tracker->tracker->lightIndicator ? 1 : 0; }

int okTracker_GetLight(OkTracker* tracker, OkLight* light) {
    return Guard([&]() -> int {
        if (!tracker || !light) return OK_ERR_INVALID_ARGUMENT;
        const LightExposure e = tracker->tracker->GetLightExposure();
        light->structSize = sizeof(OkLight);
        light->state = static_cast<int32_t>(e.state);
        light->level = e.level;
        light->darkFraction = e.darkFraction;
        light->brightFraction = e.brightFraction;
        light->depthInvalidFraction = e.depthInvalidFraction;
        return OK_SUCCESS;
    });
}

int okTracker_SetSkeletonFilter(OkTracker* tracker, OkSkeletonFilter* filter) {
    return Guard([&]() -> int {
        if (!tracker) return OK_ERR_INVALID_ARGUMENT;
        std::lock_guard<std::mutex> lock(tracker->mutex);
        tracker->filter = filter ? filter->post : nullptr;
        return OK_SUCCESS;
    });
}

int okTracker_SetPersonCallback(OkTracker* tracker, OkPersonCallback callback, void* user) {
    return Guard([&]() -> int {
        if (!tracker) return OK_ERR_INVALID_ARGUMENT;
        std::lock_guard<std::mutex> lock(tracker->mutex);
        tracker->personCallback = callback;
        tracker->personUser = user;
        return OK_SUCCESS;
    });
}

uint64_t okTracker_GetFrameCount(OkTracker* tracker) { return tracker ? tracker->tracker->GetProcessedFrameCount() : 0; }

int okTracker_WaitForFrame(OkTracker* tracker, uint64_t afterCount, int timeoutMs) {
    return tracker && tracker->tracker->WaitForNewFrame(afterCount, timeoutMs) ? 1 : 0;
}

int okTracker_AcquireFrame(OkTracker* tracker, OkFrame** frame) {
    return Guard([&]() -> int {
        if (!tracker || !frame) return OK_ERR_INVALID_ARGUMENT;
        const auto result = tracker->tracker->GetFrameResult();
        if (!result || !result->frame) return OK_ERR_NO_DATA;
        std::unique_ptr<OkFrame> f(new OkFrame());
        f->result = result;
        {
            std::lock_guard<std::mutex> lock(tracker->mutex);
            f->filter = tracker->filter;
        }
        f->segmentation.reset(new OkSegmentation(BodyCutout(result->frame, result->segmentation)));
        f->segmentation->sensor = tracker->tracker->GetStream().GetSensorKind() == SensorKind::External ? OK_SENSOR_EXTERNAL
                                : (result->frame->isKinectV2 ? OK_SENSOR_KINECT_V2 : OK_SENSOR_KINECT_V1);
        f->segmentation->frameNumber = result->frameNumber;
        *frame = f.release();
        return OK_SUCCESS;
    });
}

void okFrame_Release(OkFrame* frame) {
    try { delete frame; } catch (...) {}
}

uint64_t okFrame_GetNumber(OkFrame* frame) { return frame && frame->result ? frame->result->frameNumber : 0; }

int okFrame_GetIntrinsics(OkFrame* frame, OkIntrinsics* intrinsics) {
    return Guard([&]() -> int {
        if (!frame || !intrinsics) return OK_ERR_INVALID_ARGUMENT;
        const Intrinsics k = IntrinsicsOf(*frame->result->frame);
        *intrinsics = { k.fx, k.fy, k.cx, k.cy, k.width, k.height };
        return OK_SUCCESS;
    });
}

int okFrame_GetPeople(OkFrame* frame, OkPerson* people, int capacity) {
    return Guard([&]() -> int {
        if (!frame) return OK_ERR_INVALID_ARGUMENT;
        const auto& list = frame->result->people;
        for (int i = 0; i < static_cast<int>(list.size()) && i < capacity && people; ++i) {
            const HumanoidDetector::TrackedPerson& p = list[static_cast<size_t>(i)];
            OkPerson& o = people[i];
            std::memset(&o, 0, sizeof(o));
            o.id = p.id;
            o.minX = p.minX; o.minY = p.minY; o.maxX = p.maxX; o.maxY = p.maxY;
            o.distanceMeters = p.depthMm / 1000.0f;
            o.heightMeters = p.groundValid ? p.topAboveGroundMm / 1000.0f : 0.0f;
            o.hiddenFrames = p.framesSinceSeen;
            o.distanceStatus = static_cast<int32_t>(p.distanceStatus);
            if (frame->result->skeletons) for (const auto& s : *frame->result->skeletons) if (s.valid && s.id == p.id) o.hasSkeleton = 1;
        }
        return static_cast<int>(list.size());
    });
}

int okFrame_GetSkeletons(OkFrame* frame, OkSkeleton* skeletons, int capacity) {
    return Guard([&]() -> int {
        if (!frame) return OK_ERR_INVALID_ARGUMENT;
        const std::vector<OkSkeleton> list = SkeletonsOf(*frame);
        for (int i = 0; i < static_cast<int>(list.size()) && i < capacity && skeletons; ++i) skeletons[i] = list[static_cast<size_t>(i)];
        return static_cast<int>(list.size());
    });
}

int okFrame_GetSkeleton(OkFrame* frame, int personId, OkSkeleton* skeleton) {
    return Guard([&]() -> int {
        if (!frame || !skeleton) return OK_ERR_INVALID_ARGUMENT;
        for (const OkSkeleton& s : SkeletonsOf(*frame)) {
            if (s.personId == personId) { *skeleton = s; return OK_SUCCESS; }
        }
        return Fail(OK_ERR_NOT_FOUND, "that person has no skeleton in this frame");
    });
}

int okFrame_GetJoint(OkFrame* frame, int personId, int joint, OkJoint* out) {
    return Guard([&]() -> int {
        if (!out || joint < 0 || joint >= OK_JOINT_COUNT) return OK_ERR_INVALID_ARGUMENT;
        OkSkeleton s;
        const int r = okFrame_GetSkeleton(frame, personId, &s);
        if (r != OK_SUCCESS) return r;
        *out = s.joints[joint];
        return OK_SUCCESS;
    });
}

int okFrame_GetHand(OkFrame* frame, int personId, int side, OkHand* out) {
    return Guard([&]() -> int {
        if (!out || (side != OK_SIDE_LEFT && side != OK_SIDE_RIGHT)) return OK_ERR_INVALID_ARGUMENT;
        OkSkeleton s;
        const int r = okFrame_GetSkeleton(frame, personId, &s);
        if (r != OK_SUCCESS) return r;
        *out = side == OK_SIDE_LEFT ? s.leftHand : s.rightHand;
        return OK_SUCCESS;
    });
}

int okFrame_GetClosestPerson(OkFrame* frame) {
    if (!frame) return -1;
    int best = -1;
    float bestDistance = 1e9f;
    for (const auto& p : frame->result->people) {
        if (p.framesSinceSeen == 0 && p.depthMm < bestDistance) { bestDistance = p.depthMm; best = p.id; }
    }
    return best;
}

OkSegmentation* okFrame_GetSegmentation(OkFrame* frame) { return frame ? frame->segmentation.get() : nullptr; }

int okSegmentation_GetSize(OkSegmentation* segmentation, int* width, int* height) {
    return Guard([&]() -> int {
        if (!segmentation || !width || !height) return OK_ERR_INVALID_ARGUMENT;
        *width = segmentation->cutout.GetWidth();
        *height = segmentation->cutout.GetHeight();
        return OK_SUCCESS;
    });
}

int okSegmentation_HasColor(OkSegmentation* segmentation) { return segmentation && segmentation->cutout.HasColor() ? 1 : 0; }
int okSegmentation_CountPixels(OkSegmentation* segmentation, int personId) { return segmentation ? segmentation->cutout.CountPixels(personId) : 0; }

int okSegmentation_GetBodyIndex(OkSegmentation* segmentation, uint8_t* out, int capacityPixels, OkFrameInfo* info) {
    return Guard([&]() -> int {
        if (!segmentation) return OK_ERR_INVALID_ARGUMENT;
        const BodyCutout& c = segmentation->cutout;
        if (!c.HasSegmentation()) return OK_ERR_NO_DATA;
        FillInfo(info, c.GetWidth(), c.GetHeight(), 0, 0, c.GetWidth(), c.GetHeight(), 1, segmentation->sensor, segmentation->frameNumber);
        const std::vector<uint8_t> pixels = c.BodyIndex();
        if (!out || capacityPixels < static_cast<long>(pixels.size())) return OK_ERR_BUFFER_TOO_SMALL;
        return Deliver(pixels.data(), pixels.size(), out, capacityPixels);
    });
}

int okSegmentation_GetDepth(OkSegmentation* segmentation, const int32_t* personIds, int idCount, int flags,
                            uint16_t* out, int capacityPixels, OkFrameInfo* info) {
    return Guard([&]() -> int {
        if (!segmentation || (idCount > 0 && !personIds)) return OK_ERR_INVALID_ARGUMENT;
        const BodyCutout& c = segmentation->cutout;
        BodyCutout::Region region;
        if (!c.FindRegion(SelectionOf(personIds, idCount), flags, region)) return OK_ERR_NO_DATA;
        FillInfo(info, region, *segmentation, 1);
        const long needed = static_cast<long>(region.width) * region.height;
        if (!out || capacityPixels < needed) return needed > 0 || !out ? OK_ERR_BUFFER_TOO_SMALL : OK_SUCCESS;
        const std::vector<uint16_t> pixels = c.Depth(SelectionOf(personIds, idCount), flags, region);
        return Deliver(pixels.data(), pixels.size() * 2, out, static_cast<long>(capacityPixels) * 2);
    });
}

int okSegmentation_GetColor(OkSegmentation* segmentation, const int32_t* personIds, int idCount, int flags, int channels,
                            uint8_t* out, int capacityBytes, OkFrameInfo* info) {
    return Guard([&]() -> int {
        if (!segmentation || (channels != 3 && channels != 4) || (idCount > 0 && !personIds)) return OK_ERR_INVALID_ARGUMENT;
        const BodyCutout& c = segmentation->cutout;
        if (!c.HasColor()) return OK_ERR_NO_COLOR;
        BodyCutout::Region region;
        if (!c.FindRegion(SelectionOf(personIds, idCount), flags, region)) return OK_ERR_NO_DATA;
        FillInfo(info, region, *segmentation, channels);
        const long needed = static_cast<long>(region.width) * region.height * channels;
        if (!out || capacityBytes < needed) return OK_ERR_BUFFER_TOO_SMALL;
        const std::vector<uint8_t> pixels = c.Color(SelectionOf(personIds, idCount), flags, channels, region);
        return Deliver(pixels.data(), pixels.size(), out, capacityBytes);
    });
}

int okSegmentation_GetPhoto(OkSegmentation* segmentation, int format, const int32_t* personIds, int idCount, int flags,
                            uint8_t* out, int capacityBytes, int* bytesWritten, OkFrameInfo* info) {
    return Guard([&]() -> int {
        if (!segmentation || format < OK_FORMAT_PNG || format > OK_FORMAT_RAW_RGBA || (idCount > 0 && !personIds)) return OK_ERR_INVALID_ARGUMENT;
        const BodyCutout& c = segmentation->cutout;
        if (!c.HasColor()) return OK_ERR_NO_COLOR;
        BodyCutout::Region region;
        if (!c.FindRegion(SelectionOf(personIds, idCount), flags, region)) return OK_ERR_NO_DATA;
        if (region.width <= 0 || region.height <= 0) return Fail(OK_ERR_NOT_FOUND, "none of the requested people is in the picture");
        const std::vector<uint8_t> bytes = c.TakePhoto(static_cast<PhotoFormat>(format), SelectionOf(personIds, idCount), flags, region);
        if (bytes.empty()) return Fail(OK_ERR_INTERNAL, "the picture could not be encoded");
        const bool masked = idCount >= 0;
        FillInfo(info, region, *segmentation, (format == OK_FORMAT_RAW_RGBA || (format == OK_FORMAT_PNG && masked)) ? 4 : 3);
        if (bytesWritten) *bytesWritten = static_cast<int>(bytes.size());
        return Deliver(bytes.data(), bytes.size(), out, capacityBytes);
    });
}

int okSkeletonFilter_Create(OkSkeletonFilter** filter) {
    return Guard([&]() -> int {
        if (!filter) return OK_ERR_INVALID_ARGUMENT;
        std::unique_ptr<OkSkeletonFilter> f(new OkSkeletonFilter());
        f->post = std::make_shared<ok::SkeletonPost>();
        *filter = f.release();
        return OK_SUCCESS;
    });
}

void okSkeletonFilter_Destroy(OkSkeletonFilter* filter) {
    try { delete filter; } catch (...) {}
}

int okSkeletonFilter_SetAnchor(OkSkeletonFilter* filter, int personId, int flags, const OkVec3* position) {
    return Guard([&]() -> int {
        if (!filter || personId > OK_MAX_PERSON_ID) return OK_ERR_INVALID_ARGUMENT;
        filter->post->SetAnchor(personId, static_cast<uint32_t>(flags), position != nullptr, position ? *position : OkVec3{ 0, 0, 0 });
        return OK_SUCCESS;
    });
}

int okSkeletonFilter_Freeze(OkSkeletonFilter* filter, int personId, uint32_t parts, int flags) {
    return Guard([&]() -> int {
        if (!filter || personId > OK_MAX_PERSON_ID) return OK_ERR_INVALID_ARGUMENT;
        filter->post->Freeze(personId, ok::SkeletonPost::PartsToJoints(parts), static_cast<uint32_t>(flags));
        return OK_SUCCESS;
    });
}

int okSkeletonFilter_Unfreeze(OkSkeletonFilter* filter, int personId, uint32_t parts) {
    return Guard([&]() -> int {
        if (!filter || personId > OK_MAX_PERSON_ID) return OK_ERR_INVALID_ARGUMENT;
        filter->post->Unfreeze(personId, ok::SkeletonPost::PartsToJoints(parts));
        return OK_SUCCESS;
    });
}

int okSkeletonFilter_FreezeJoint(OkSkeletonFilter* filter, int personId, int joint, int frozen, int flags) {
    return Guard([&]() -> int {
        if (!filter || personId > OK_MAX_PERSON_ID || joint < 0 || joint >= OK_JOINT_COUNT) return OK_ERR_INVALID_ARGUMENT;
        if (frozen) filter->post->Freeze(personId, 1u << joint, static_cast<uint32_t>(flags));
        else filter->post->Unfreeze(personId, 1u << joint);
        return OK_SUCCESS;
    });
}

uint32_t okSkeletonFilter_GetFrozenJoints(OkSkeletonFilter* filter, int personId) {
    return filter ? filter->post->FrozenJoints(personId) : 0;
}

uint32_t okSkeletonFilter_GetFrozenParts(OkSkeletonFilter* filter, int personId) {
    return filter ? ok::SkeletonPost::JointsToParts(filter->post->FrozenJoints(personId)) : 0;
}

int okSkeletonFilter_Clear(OkSkeletonFilter* filter) {
    return Guard([&]() -> int { if (!filter) return OK_ERR_INVALID_ARGUMENT; filter->post->Clear(); return OK_SUCCESS; });
}

int okSkeletonFilter_Apply(OkSkeletonFilter* filter, OkSkeleton* skeleton, uint64_t frameNumber) {
    return Guard([&]() -> int {
        if (!filter || !skeleton) return OK_ERR_INVALID_ARGUMENT;
        filter->post->Apply(*skeleton, frameNumber);
        return OK_SUCCESS;
    });
}

const char* okSkeleton_GetJointName(int joint) {
    if (joint < 0 || joint >= OK_JOINT_COUNT) return "";
    return SkeletonEstimator::JointName(static_cast<Humanoid::JointType>(joint));
}

int okSkeleton_GetBone(int index, int* parentJoint, int* childJoint) {
    const auto& bones = SkeletonEstimator::Bones();
    if (index < 0 || index >= static_cast<int>(bones.size()) || !parentJoint || !childJoint) return OK_ERR_INVALID_ARGUMENT;
    *parentJoint = static_cast<int>(bones[static_cast<size_t>(index)].first);
    *childJoint = static_cast<int>(bones[static_cast<size_t>(index)].second);
    return OK_SUCCESS;
}

float okSkeleton_GetJointAngle(const OkJoint* a, const OkJoint* b, const OkJoint* c) {
    if (!a || !b || !c) return 0.0f;
    const float ux = a->x - b->x, uy = a->y - b->y, uz = a->z - b->z;
    const float vx = c->x - b->x, vy = c->y - b->y, vz = c->z - b->z;
    const float lu = std::sqrt(ux * ux + uy * uy + uz * uz), lv = std::sqrt(vx * vx + vy * vy + vz * vz);
    if (!(lu > 1e-6f) || !(lv > 1e-6f)) return 0.0f;
    return std::acos(std::clamp((ux * vx + uy * vy + uz * vz) / (lu * lv), -1.0f, 1.0f)) * 57.29577951308232f;
}

float okVec3_GetDistance(const OkVec3* a, const OkVec3* b) {
    if (!a || !b) return 0.0f;
    const float dx = a->x - b->x, dy = a->y - b->y, dz = a->z - b->z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

float okJoint_GetDistance(const OkJoint* a, const OkJoint* b) {
    if (!a || !b) return 0.0f;
    const OkVec3 pa = { a->x, a->y, a->z }, pb = { b->x, b->y, b->z };
    return okVec3_GetDistance(&pa, &pb);
}

const char* okHand_GetStateName(int state) {
    return state == OK_HAND_OPEN ? "Open" : (state == OK_HAND_CLOSED ? "Closed" : "Unknown");
}

int okIntrinsics_PixelToSpace(const OkIntrinsics* k, float pixelX, float pixelY, float depthMm, OkVec3* meters) {
    return Guard([&]() -> int {
        if (!k || !meters || !(depthMm > 0.0f) || !(k->fx > 0.0f) || !(k->fy > 0.0f)) return OK_ERR_INVALID_ARGUMENT;
        SkeletonEstimator::Vec3 camera;
        camera.x = (pixelX - k->cx) * depthMm / k->fx;
        camera.y = (pixelY - k->cy) * depthMm / k->fy;
        camera.z = depthMm;
        const Vector3 v = SkeletonEstimator::ToSdkMeters(camera);
        *meters = { v.x, v.y, v.z };
        return OK_SUCCESS;
    });
}

int okIntrinsics_SpaceToPixel(const OkIntrinsics* k, const OkVec3* meters, float* pixelX, float* pixelY) {
    return Guard([&]() -> int {
        if (!k || !meters || !pixelX || !pixelY || !(meters->z > 0.0f)) return OK_ERR_INVALID_ARGUMENT;
        const Vector3 one = SkeletonEstimator::ToSdkMeters(SkeletonEstimator::Vec3{ 0.0f, 1000.0f, 1000.0f });
        const float ySign = one.y >= 0.0f ? 1.0f : -1.0f;
        const float xCam = meters->x * 1000.0f;
        const float yCam = (ySign > 0.0f ? meters->y : -meters->y) * 1000.0f;
        *pixelX = k->cx + xCam * k->fx / (meters->z * 1000.0f);
        *pixelY = k->cy + yCam * k->fy / (meters->z * 1000.0f);
        return OK_SUCCESS;
    });
}

}
