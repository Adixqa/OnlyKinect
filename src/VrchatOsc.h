#ifndef ONLYKINECT_VRCHATOSC_H
#define ONLYKINECT_VRCHATOSC_H

// VRChat OSC Trackers output for OnlyKinect.
//
// VRChat (including the standalone Quest/Android client) receives OSC on UDP
// port 9000 by default. The addresses below are the tracker API documented at
// https://docs.vrchat.com/docs/osc-trackers :
//
//   /tracking/trackers/1/position   hip
//   /tracking/trackers/2/position   left foot
//   /tracking/trackers/3/position   right foot
//   /tracking/trackers/4/position   left knee / upper leg
//   /tracking/trackers/5/position   right knee / upper leg
//   /tracking/trackers/6/position   chest
//   /tracking/trackers/7/position   left elbow / upper arm
//   /tracking/trackers/8/position   right elbow / upper arm
//   /tracking/trackers/head/position
//
// Each .../position and .../rotation message carries three floats. Positions
// are in metres in Unity's coordinate system (+Y up, +Z forward). Rotations
// are Euler angles in degrees in Unity's order (Z, X, Y). This module has no
// dependency on VRChat or on any OSC library.

#include "OnlyKinect.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace vrchat_osc {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// Unity-style Euler angles in degrees: X = pitch, Y = yaw, Z = roll.
struct Euler {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// The numeric value is the tracker slot in the OSC address.
enum class TrackerRole : uint8_t {
    Hip = 1,
    LeftFoot = 2,
    RightFoot = 3,
    LeftKnee = 4,
    RightKnee = 5,
    Chest = 6,
    LeftElbow = 7,
    RightElbow = 8,
    Head = 9 // address uses the word "head", not a number
};

// Roles are numbered 1..9 (there is no tracker 0); bit 0 is unused.
constexpr uint32_t kAllTrackersMask = 0x3FEu;

struct MapperOptions {
    // Rotation of the sender's world around +Y, in degrees. OnlyKinect's
    // coordinates are already +X right, +Y up, +Z away from the sensor. The
    // default turns that camera frame around so a person standing in front of
    // the sensor and facing it has their anatomical forward along +Z, as
    // VRChat expects. The rotation is constant; it is not a per-frame yaw.
    float yawDegrees = 180.0f;
    // Multiplies positions around the sensor origin. Use this to match an
    // avatar's proportions when needed. Rotations are unaffected.
    float scale = 1.0f;
    // Joints below this confidence (or not tracked / inferred) are not sent.
    float minConfidence = 0.05f;
    // Bit (1u << role) for each tracker to emit. Head is role Head.
    uint32_t rolesMask = kAllTrackersMask;
};

struct TrackerPose {
    TrackerRole role = TrackerRole::Hip;
    bool valid = false;
    Vec3 position;      // metres, sender world -> VRChat
    Euler rotation;     // degrees, Unity order
};

struct OscMessage {
    std::string address;
    float args[3] = {0.0f, 0.0f, 0.0f};
};

// One entry for every selected role, in slot order 1..8 followed by head.
// Invalid entries have valid == false; callers should not send those.
std::vector<TrackerPose> MapSkeleton(const OkSkeleton& skeleton, const MapperOptions& options);

// Human-readable tracker names, e.g. "hip", "left_foot", ..., "head".
const char* RoleName(TrackerRole role);

// Parses a comma-separated selection such as "hip,feet,chest". Empty means
// all trackers. Returns false and fills error on an unknown name. Names are
// case-insensitive. Groups: all, upper, lower, feet, knees, elbows.
bool ParseRoles(const std::string& text, uint32_t& mask, std::string& error);
std::string DescribeRoles(uint32_t mask);

// The OSC address for a tracker's position or rotation.
std::string TrackerAddress(TrackerRole role, bool rotation);

// Encode an OSC 1.0 message. The only argument type emitted is 'f'.
std::vector<uint8_t> EncodeOscMessage(const std::string& address, const float* args, std::size_t argCount);
inline std::vector<uint8_t> EncodeOscMessage(const OscMessage& message) {
    return EncodeOscMessage(message.address, message.args, 3);
}

// Turn one skeleton into the OSC messages for the selected, valid trackers.
// Numeric trackers send position and rotation; the head sends position only
// (VRChat uses head position to align the OSC tracking space to the avatar).
std::vector<OscMessage> BuildMessages(const OkSkeleton& skeleton, const MapperOptions& options);

// Minimal dependency-free UDP sender. Resolves IPv4 or IPv6 host names.
class UdpSender {
public:
    UdpSender() = default;
    ~UdpSender();
    UdpSender(const UdpSender&) = delete;
    UdpSender& operator=(const UdpSender&) = delete;

    bool Open(const std::string& host, uint16_t port, std::string& error);
    bool Send(const uint8_t* data, std::size_t size, std::string& error);
    void Close();
    bool IsOpen() const;

private:
    std::intptr_t handle = -1;
#if defined(_WIN32)
    bool startedWinsock = false;
#endif
};

} // namespace vrchat_osc

#endif
