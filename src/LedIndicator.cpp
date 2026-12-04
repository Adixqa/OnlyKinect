#include "LedIndicator.h"

#include <cstdint>

using Clock = std::chrono::steady_clock;

LedIndicator::Pattern LedIndicator::Choose(const Status& s) {
    if (!s.inUse) return Pattern::Idle;
    if (s.motorStuck) return Pattern::MotorStuck;
    if (s.depthMostlyInvalid) return Pattern::DepthInvalid;
    if (s.floorSearching) return Pattern::FloorSearching;
    if (s.floorMissing) return Pattern::FloorNotFound;
    if (s.qualityDropped) return Pattern::QualityDropped;
    if (s.colourLightBad) return Pattern::LightBad;
    return Pattern::Ok;
}

LedIndicator::Hardware LedIndicator::Show(Pattern pattern, Clock::time_point now) {
    const long long ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
    auto blink = [&](Hardware colour, long long periodMs) { return (ms % periodMs) < periodMs / 2 ? colour : Hardware::Off; };
    switch (pattern) {
        case Pattern::Idle: return Hardware::BlinkGreen;
        case Pattern::Ok: return Hardware::Green;
        case Pattern::LightBad: return Hardware::Yellow;
        case Pattern::QualityDropped: return blink(Hardware::Red, 1000);
        case Pattern::FloorNotFound: return Hardware::BlinkRedYellow;
        case Pattern::FloorSearching: return blink(Hardware::Yellow, 500);
        case Pattern::DepthInvalid: return blink(Hardware::Yellow, 1000);
        case Pattern::MotorStuck: return Hardware::Red;
    }
    return Hardware::Green;
}

const char* LedIndicator::Name(Pattern pattern) {
    switch (pattern) {
        case Pattern::Idle: return "idle";
        case Pattern::Ok: return "ok";
        case Pattern::LightBad: return "light bad";
        case Pattern::QualityDropped: return "quality dropped";
        case Pattern::FloorNotFound: return "floor not found";
        case Pattern::FloorSearching: return "floor searching";
        case Pattern::DepthInvalid: return "depth mostly invalid";
        case Pattern::MotorStuck: return "motor stuck";
    }
    return "?";
}

bool LedIndicator::Next(const Status& status, Clock::time_point now, Hardware& out, int minGapMs) {
    const Hardware wanted = Show(Choose(status), now);
    if (haveSent && wanted == lastSent) return false;
    if (haveSent && now - lastSentTime < std::chrono::milliseconds(minGapMs)) return false;
    out = wanted;
    lastSent = wanted;
    lastSentTime = now;
    haveSent = true;
    return true;
}

bool LedIndicator::Debounce::Update(bool raw, Clock::time_point now, int onMs, int offMs) {
    if (raw == state) {
        pending = false;
        return state;
    }
    if (!pending) {
        pending = true;
        since = now;
    }
    const int needed = raw ? onMs : offMs;
    if (now - since >= std::chrono::milliseconds(needed)) {
        state = raw;
        pending = false;
    }
    return state;
}
