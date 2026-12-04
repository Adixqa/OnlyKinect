#include "FrameStream.h"

#include <algorithm>
#include <chrono>

void FrameStream::SetDepthCallback(DepthCallback callback) {
    std::lock_guard<std::mutex> lock(callbackMutex);
    depthCallback = std::move(callback);
}

void FrameStream::PublishDepthFrame(const DepthFrame& frame) {
    auto shared = std::make_shared<const DepthFrame>(frame);
    {
        std::lock_guard<std::mutex> lock(mutex);
        latest = shared;
        ++count;
    }
    cv.notify_all();

    DepthCallback callback;
    {
        std::lock_guard<std::mutex> lock(callbackMutex);
        callback = depthCallback;
    }
    if (callback) callback(*shared);
}

void FrameStream::NotifyStopped() {
    std::lock_guard<std::mutex> lock(mutex);
    cv.notify_all();
}

std::shared_ptr<const DepthFrame> FrameStream::GetLatestFrame() const {
    std::lock_guard<std::mutex> lock(mutex);
    return latest;
}

unsigned long long FrameStream::GetFrameCount() const {
    std::lock_guard<std::mutex> lock(mutex);
    return count;
}

bool FrameStream::WaitForFrame(unsigned long long afterCount, int timeoutMs) const {
    std::unique_lock<std::mutex> lock(mutex);
    return cv.wait_for(lock, std::chrono::milliseconds(std::max(0, timeoutMs)), [&] {
        return count > afterCount || !IsStreaming();
    }) && count > afterCount;
}

Intrinsics FrameStream::GetIntrinsics() const {
    const auto frame = GetLatestFrame();
    return frame ? IntrinsicsOf(*frame) : Intrinsics();
}

bool FrameStream::HasColor() const {
    const auto frame = GetLatestFrame();
    return frame && frame->color && frame->color->size() >= static_cast<size_t>(frame->width) * frame->height * 3;
}

bool FrameStream::GetDepthPicture(std::vector<uint16_t>& pixels, int& width, int& height) const {
    const auto frame = GetLatestFrame();
    if (!frame || frame->width <= 0 || frame->height <= 0) return false;
    width = frame->width;
    height = frame->height;
    pixels.assign(static_cast<size_t>(width) * height, 0);
    for (size_t i = 0; i < pixels.size(); ++i) {
        const float d = frame->data[i];
        pixels[i] = d > 0.0f ? static_cast<uint16_t>(std::min(d, 65535.0f)) : 0;
    }
    return true;
}

bool FrameStream::GetColorPicture(std::vector<uint8_t>& pixels, int& width, int& height, int channels) const {
    if (channels != 3 && channels != 4) return false;
    const auto frame = GetLatestFrame();
    if (!frame || !frame->color || frame->color->size() < static_cast<size_t>(frame->width) * frame->height * 3) return false;
    width = frame->width;
    height = frame->height;
    const size_t n = static_cast<size_t>(width) * height;
    pixels.assign(n * channels, 255);
    const std::vector<uint8_t>& rgb = *frame->color;
    for (size_t i = 0; i < n; ++i) {
        for (int c = 0; c < 3; ++c) pixels[i * channels + c] = rgb[i * 3 + c];
    }
    return true;
}

std::vector<uint8_t> FrameStream::TakePhoto(PhotoFormat format) const {
    std::vector<uint8_t> pixels;
    int width = 0, height = 0;
    if (!GetColorPicture(pixels, width, height, format == PhotoFormat::RawRgba ? 4 : 3)) return std::vector<uint8_t>();
    return Photo::Encode(format, pixels.data(), width, height, format == PhotoFormat::RawRgba ? 4 : 3);
}

void ExternalStream::Start() {
    streaming = true;
}

void ExternalStream::Stop() {
    streaming = false;
    NotifyStopped();
}

bool ExternalStream::PushDepthFrame(const DepthFrame& frame) {
    if (!streaming || frame.width <= 0 || frame.height <= 0 || frame.data.size() < static_cast<size_t>(frame.width) * frame.height) return false;
    PublishDepthFrame(frame);
    return true;
}
