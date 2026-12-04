#ifndef LIGHTMETER_H
#define LIGHTMETER_H

#include <algorithm>
#include <cstdint>
#include <vector>

#include "KinectFrames.h"

struct LightExposure {
    enum class State { Unknown = 0, TooDark = 1, Good = 2, TooBright = 3 };
    State state = State::Unknown;
    float level = 0.0f;
    float darkFraction = 0.0f;
    float brightFraction = 0.0f;
    bool valid = false;
    float depthInvalidFraction = 0.0f;
};

class LightMeter {
    public:
        float darkBelow = 0.16f, darkBackAbove = 0.20f;
        float brightAbove = 0.84f, brightBackBelow = 0.80f;
        float darkPixelLevel = 0.06f, brightPixelLevel = 0.96f;
        float smoothing = 0.1f;

        void Update(const DepthFrame& frame) {
            UpdateDepth(frame);
            UpdateColour(frame);
        }

        void UpdateDepth(const DepthFrame& frame) {
            if (frame.width <= 0 || frame.height <= 0 || frame.data.size() < static_cast<size_t>(frame.width) * static_cast<size_t>(frame.height)) return;
            size_t count = 0, invalid = 0;
            for (int y = 0; y < frame.height; y += 6) {
                for (int x = 0; x < frame.width; x += 6) {
                    ++count;
                    if (!(frame.data[static_cast<size_t>(y) * frame.width + x] > 0.0f)) ++invalid;
                }
            }
            if (count == 0) return;
            const float share = static_cast<float>(invalid) / static_cast<float>(count);
            current.depthInvalidFraction = depthSeen ? current.depthInvalidFraction + 0.05f * (share - current.depthInvalidFraction) : share;
            depthSeen = true;
            current.valid = true;
        }

        void UpdateColour(const DepthFrame& frame) {
            if (!frame.color || frame.width <= 0 || frame.height <= 0) return;
            const std::vector<uint8_t>& rgb = *frame.color;
            const size_t pixels = static_cast<size_t>(frame.width) * static_cast<size_t>(frame.height);
            if (rgb.size() < pixels * 3) return;
            double sum = 0.0;
            size_t count = 0, dark = 0, bright = 0;
            for (int y = 0; y < frame.height; y += 6) {
                const uint8_t* row = rgb.data() + static_cast<size_t>(y) * frame.width * 3;
                for (int x = 0; x < frame.width; x += 6) {
                    const float luma = (0.299f * row[x * 3] + 0.587f * row[x * 3 + 1] + 0.114f * row[x * 3 + 2]) / 255.0f;
                    sum += luma;
                    if (luma < darkPixelLevel) ++dark;
                    if (luma > brightPixelLevel) ++bright;
                    ++count;
                }
            }
            if (count == 0) return;
            const float level = static_cast<float>(sum / static_cast<double>(count));
            const float darkShare = static_cast<float>(dark) / static_cast<float>(count);
            const float brightShare = static_cast<float>(bright) / static_cast<float>(count);
            if (!colourSeen) {
                colourSeen = true;
                current.level = level; current.darkFraction = darkShare; current.brightFraction = brightShare;
            } else {
                current.level += smoothing * (level - current.level);
                current.darkFraction += smoothing * (darkShare - current.darkFraction);
                current.brightFraction += smoothing * (brightShare - current.brightFraction);
            }
            current.valid = true;
            const bool darkNow = current.level < (current.state == LightExposure::State::TooDark ? darkBackAbove : darkBelow) || current.darkFraction > 0.75f;
            const bool brightNow = current.level > (current.state == LightExposure::State::TooBright ? brightBackBelow : brightAbove) || current.brightFraction > 0.6f;
            current.state = darkNow ? LightExposure::State::TooDark : (brightNow ? LightExposure::State::TooBright : LightExposure::State::Good);
        }

        void Reset() { current = LightExposure(); colourSeen = false; depthSeen = false; }
        const LightExposure& Get() const { return current; }

    private:
        LightExposure current;
        bool colourSeen = false;
        bool depthSeen = false;
};

#endif
