// Unit tests for the dependency-free VRChat OSC encoder and tracker mapper.
// Run with: ctest --test-dir build --output-on-failure   (or ./build/osc_tests)

#include "VrchatOsc.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#endif

using namespace vrchat_osc;

namespace {

int gFailures = 0;
int gChecks = 0;
const char* gCurrentTest = "";

#define CHECK(condition)                                                                                           \
    do {                                                                                                           \
        ++gChecks;                                                                                                 \
        if (!(condition)) {                                                                                        \
            ++gFailures;                                                                                           \
            std::cerr << "FAIL [" << gCurrentTest << "] " << __FILE__ << ':' << __LINE__ << ": " #condition << '\n'; \
        }                                                                                                          \
    } while (0)

bool Near(float actual, float expected, float tolerance = 0.01f) {
    return std::fabs(actual - expected) <= tolerance;
}

bool Near(Vec3 actual, Vec3 expected, float tolerance = 0.001f) {
    return Near(actual.x, expected.x, tolerance) && Near(actual.y, expected.y, tolerance) && Near(actual.z, expected.z, tolerance);
}

bool NearAngle(float actual, float expected, float tolerance = 0.05f) {
    float difference = std::fmod(actual - expected + 540.0f, 360.0f) - 180.0f;
    return std::fabs(difference) <= tolerance;
}

// Euler angles are comparable through the rotation they describe; at gimbal
// lock roll and yaw are not unique, so compare reconstructed forward/up axes.
struct TestFrame {
    Vec3 right, up, forward;
};

// Unity Quaternion.Euler(x, y, z): R = Ry(y) * Rx(x) * Rz(z).
TestFrame FrameFromEuler(Euler e) {
    constexpr float k = 3.14159265358979323846f / 180.0f;
    const float cx = std::cos(e.x * k), sx = std::sin(e.x * k);
    const float cy = std::cos(e.y * k), sy = std::sin(e.y * k);
    const float cz = std::cos(e.z * k), sz = std::sin(e.z * k);
    // Columns are the world images of the local X, Y and Z axes.
    TestFrame f;
    f.right = {cy * cz + sy * sx * sz, cx * sz, -sy * cz + cy * sx * sz};
    f.up = {-cy * sz + sy * sx * cz, cx * cz, sy * sz + cy * sx * cz};
    f.forward = {sy * cx, -sx, cy * cx};
    return f;
}

bool MatchesFrame(Euler rotation, Vec3 right, Vec3 up, Vec3 forward, float tolerance = 0.01f) {
    const TestFrame f = FrameFromEuler(rotation);
    return Near(f.right, right, tolerance) && Near(f.up, up, tolerance) && Near(f.forward, forward, tolerance);
}

void SetJoint(OkSkeleton& skeleton, OkJointType type, float x, float y, float z,
              OkTrackingState state = OK_TRACKING_TRACKED, float confidence = 0.9f) {
    OkJoint& joint = skeleton.joints[static_cast<std::size_t>(type)];
    joint.x = x;
    joint.y = y;
    joint.z = z;
    joint.state = state;
    joint.confidence = confidence;
}

// A standing person facing the Kinect. OnlyKinect SDK coordinates: +X is the
// camera's right, +Y is up, +Z goes away from the camera. A person facing the
// camera is therefore facing -Z, their LEFT joints are at +X, and their toes
// are nearer the camera than their ankles.
OkSkeleton StandingFacingCamera() {
    OkSkeleton s{};
    s.personId = 1;
    s.trackedJoints = OK_JOINT_COUNT;
    s.facing = OK_FACING_TOWARD;

    SetJoint(s, OK_JOINT_SPINE_BASE, 0.00f, -0.40f, 2.00f);
    SetJoint(s, OK_JOINT_SPINE_MID, 0.00f, -0.15f, 2.00f);
    SetJoint(s, OK_JOINT_SPINE_SHOULDER, 0.00f, 0.15f, 2.00f);
    SetJoint(s, OK_JOINT_NECK, 0.00f, 0.30f, 2.00f);
    SetJoint(s, OK_JOINT_HEAD, 0.00f, 0.55f, 2.00f);

    SetJoint(s, OK_JOINT_SHOULDER_LEFT, 0.20f, 0.15f, 2.00f);
    SetJoint(s, OK_JOINT_ELBOW_LEFT, 0.20f, -0.30f, 2.00f);
    SetJoint(s, OK_JOINT_WRIST_LEFT, 0.20f, -0.60f, 2.00f);
    SetJoint(s, OK_JOINT_HAND_LEFT, 0.20f, -0.70f, 2.00f);

    SetJoint(s, OK_JOINT_SHOULDER_RIGHT, -0.20f, 0.15f, 2.00f);
    SetJoint(s, OK_JOINT_ELBOW_RIGHT, -0.20f, -0.30f, 2.00f);
    SetJoint(s, OK_JOINT_WRIST_RIGHT, -0.20f, -0.60f, 2.00f);
    SetJoint(s, OK_JOINT_HAND_RIGHT, -0.20f, -0.70f, 2.00f);

    SetJoint(s, OK_JOINT_HIP_LEFT, 0.10f, -0.40f, 2.00f);
    SetJoint(s, OK_JOINT_KNEE_LEFT, 0.10f, -0.90f, 2.00f);
    SetJoint(s, OK_JOINT_ANKLE_LEFT, 0.10f, -1.25f, 2.00f);
    SetJoint(s, OK_JOINT_FOOT_LEFT, 0.10f, -1.27f, 1.90f);

    SetJoint(s, OK_JOINT_HIP_RIGHT, -0.10f, -0.40f, 2.00f);
    SetJoint(s, OK_JOINT_KNEE_RIGHT, -0.10f, -0.90f, 2.00f);
    SetJoint(s, OK_JOINT_ANKLE_RIGHT, -0.10f, -1.25f, 2.00f);
    SetJoint(s, OK_JOINT_FOOT_RIGHT, -0.10f, -1.27f, 1.90f);
    return s;
}

const TrackerPose& PoseFor(const std::vector<TrackerPose>& poses, TrackerRole role) {
    static const TrackerPose missing;
    for (const TrackerPose& pose : poses) {
        if (pose.role == role) return pose;
    }
    return missing;
}

uint32_t Bit(TrackerRole role) { return 1u << static_cast<unsigned>(role); }

std::string AddressOf(const std::vector<uint8_t>& packet) {
    std::string address;
    for (uint8_t byte : packet) {
        if (byte == 0) break;
        address.push_back(static_cast<char>(byte));
    }
    return address;
}

float FloatAt(const std::vector<uint8_t>& packet, std::size_t offset) {
    const uint32_t bits = (static_cast<uint32_t>(packet[offset]) << 24) | (static_cast<uint32_t>(packet[offset + 1]) << 16) |
                          (static_cast<uint32_t>(packet[offset + 2]) << 8) | static_cast<uint32_t>(packet[offset + 3]);
    float value = 0.0f;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

void TestOscEncoding() {
    gCurrentTest = "OSC 1.0 encoding";
    const float args[] = {1.0f};
    const std::vector<uint8_t> packet = EncodeOscMessage("/test", args, 1);
    const std::vector<uint8_t> expected = {
        '/', 't', 'e', 's', 't', 0, 0, 0, // 5-char address padded to 8
        ',', 'f', 0, 0,                   // type tag string padded to 4
        0x3f, 0x80, 0x00, 0x00            // 1.0f big-endian
    };
    CHECK(packet == expected);

    const float three[] = {0.25f, -2.5f, 1.0f};
    const std::vector<uint8_t> ms = EncodeOscMessage("/a", three, 3);
    CHECK(ms.size() == 24); // 4-byte "/a\0\0" + 8-byte ",fff\0\0\0\0" + 12 data bytes
    for (int i = 0; i < 4; ++i) CHECK(ms[static_cast<std::size_t>(i)] == (i == 0 ? '/' : i == 1 ? 'a' : 0));
    CHECK(ms[4] == ',' && ms[5] == 'f' && ms[6] == 'f' && ms[7] == 'f');
    CHECK(ms[8] == 0 && ms[9] == 0 && ms[10] == 0 && ms[11] == 0); // type tag string is padded to 8
    CHECK(Near(FloatAt(ms, 12), 0.25f, 0.0f));
    CHECK(Near(FloatAt(ms, 16), -2.5f, 0.0f));
    CHECK(Near(FloatAt(ms, 20), 1.0f, 0.0f));

    const OscMessage message{"/tracking/trackers/head/position", {1.0f, 2.0f, 3.0f}};
    const std::vector<uint8_t> trackerPacket = EncodeOscMessage(message);
    CHECK(AddressOf(trackerPacket) == "/tracking/trackers/head/position");
    CHECK(trackerPacket.size() % 4 == 0);
    const std::size_t argsOffset = trackerPacket.size() - 12;
    CHECK(Near(FloatAt(trackerPacket, argsOffset), 1.0f, 0.0f));
    CHECK(Near(FloatAt(trackerPacket, argsOffset + 4), 2.0f, 0.0f));
    CHECK(Near(FloatAt(trackerPacket, argsOffset + 8), 3.0f, 0.0f));

    CHECK(EncodeOscMessage("", nullptr, 0).empty());
    CHECK(EncodeOscMessage("no-leading-slash", nullptr, 0).empty());
    CHECK(EncodeOscMessage("/x", nullptr, 1).empty());
    const std::vector<uint8_t> emptyArgs = EncodeOscMessage("/x", nullptr, 0);
    CHECK(emptyArgs.size() == 8); // "/x\0\0" + ",\0\0\0"
    CHECK(emptyArgs[4] == ',' && emptyArgs[5] == 0 && emptyArgs[6] == 0 && emptyArgs[7] == 0);
}

void TestAddresses() {
    gCurrentTest = "tracker addresses";
    CHECK(TrackerAddress(TrackerRole::Hip, false) == "/tracking/trackers/1/position");
    CHECK(TrackerAddress(TrackerRole::Hip, true) == "/tracking/trackers/1/rotation");
    CHECK(TrackerAddress(TrackerRole::LeftFoot, false) == "/tracking/trackers/2/position");
    CHECK(TrackerAddress(TrackerRole::RightFoot, false) == "/tracking/trackers/3/position");
    CHECK(TrackerAddress(TrackerRole::LeftKnee, false) == "/tracking/trackers/4/position");
    CHECK(TrackerAddress(TrackerRole::RightKnee, false) == "/tracking/trackers/5/position");
    CHECK(TrackerAddress(TrackerRole::Chest, false) == "/tracking/trackers/6/position");
    CHECK(TrackerAddress(TrackerRole::LeftElbow, false) == "/tracking/trackers/7/position");
    CHECK(TrackerAddress(TrackerRole::RightElbow, false) == "/tracking/trackers/8/position");
    CHECK(TrackerAddress(TrackerRole::Head, false) == "/tracking/trackers/head/position");
    CHECK(TrackerAddress(TrackerRole::Head, true) == "/tracking/trackers/head/rotation");
}

void TestNeutralStanding() {
    gCurrentTest = "neutral standing pose";
    const OkSkeleton skeleton = StandingFacingCamera();
    const std::vector<TrackerPose> poses = MapSkeleton(skeleton, MapperOptions{});
    CHECK(poses.size() == 9);
    const TrackerRole order[] = {TrackerRole::Hip, TrackerRole::LeftFoot, TrackerRole::RightFoot, TrackerRole::LeftKnee,
                                 TrackerRole::RightKnee, TrackerRole::Chest, TrackerRole::LeftElbow, TrackerRole::RightElbow, TrackerRole::Head};
    for (std::size_t i = 0; i < poses.size() && i < 9; ++i) {
        CHECK(poses[i].role == order[i]);
        CHECK(poses[i].valid);
    }

    // Default yaw 180: the user now faces +Z, their left is -X and their right is +X.
    CHECK(Near(PoseFor(poses, TrackerRole::Hip).position, {0.0f, -0.40f, -2.0f}));
    CHECK(Near(PoseFor(poses, TrackerRole::LeftFoot).position, {-0.10f, -1.27f, -1.9f}));
    CHECK(Near(PoseFor(poses, TrackerRole::RightFoot).position, {0.10f, -1.27f, -1.9f}));
    CHECK(Near(PoseFor(poses, TrackerRole::LeftKnee).position, {-0.10f, -0.90f, -2.0f}));
    CHECK(Near(PoseFor(poses, TrackerRole::RightKnee).position, {0.10f, -0.90f, -2.0f}));
    CHECK(Near(PoseFor(poses, TrackerRole::Chest).position, {0.0f, 0.045f, -2.0f}));
    CHECK(Near(PoseFor(poses, TrackerRole::LeftElbow).position, {-0.20f, -0.30f, -2.0f}));
    CHECK(Near(PoseFor(poses, TrackerRole::RightElbow).position, {0.20f, -0.30f, -2.0f}));
    CHECK(Near(PoseFor(poses, TrackerRole::Head).position, {0.0f, 0.55f, -2.0f}));

    // An upright person facing forward has identity orientation for every tracker.
    for (const TrackerPose& pose : poses) {
        CHECK(Near(pose.rotation.x, 0.0f, 0.2f));
        CHECK(NearAngle(pose.rotation.y, 0.0f, 0.2f));
        CHECK(NearAngle(pose.rotation.z, 0.0f, 0.2f));
    }
}

void TestYawAndScale() {
    gCurrentTest = "yaw and scale";
    const OkSkeleton skeleton = StandingFacingCamera();

    // With no yaw correction the Kinect frame is left as-is. A person facing
    // the camera is looking along -Z, which is yaw 180 in Unity and is what
    // VRChat's tracking space needs to be told (otherwise forward is flipped).
    MapperOptions raw;
    raw.yawDegrees = 0.0f;
    const std::vector<TrackerPose> rawPoses = MapSkeleton(skeleton, raw);
    const TrackerPose& rawHip = PoseFor(rawPoses, TrackerRole::Hip);
    CHECK(rawHip.valid);
    CHECK(Near(rawHip.position, {0.0f, -0.40f, 2.0f}));
    CHECK(MatchesFrame(rawHip.rotation, {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, -1.0f}));
    CHECK(NearAngle(rawHip.rotation.y, 180.0f));
    CHECK(MatchesFrame(PoseFor(rawPoses, TrackerRole::LeftFoot).rotation, {-1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, -1.0f}));

    MapperOptions quarter;
    quarter.yawDegrees = 90.0f;
    const std::vector<TrackerPose> quarterPoses = MapSkeleton(skeleton, quarter);
    const TrackerPose& quarterHip = PoseFor(quarterPoses, TrackerRole::Hip);
    CHECK(Near(quarterHip.position, {2.0f, -0.40f, 0.0f}));
    CHECK(NearAngle(quarterHip.rotation.y, -90.0f));

    MapperOptions doubled;
    doubled.scale = 2.0f;
    const std::vector<TrackerPose> scaled = MapSkeleton(skeleton, doubled);
    CHECK(Near(PoseFor(scaled, TrackerRole::Hip).position, {0.0f, -0.80f, -4.0f}));
    CHECK(Near(PoseFor(scaled, TrackerRole::Head).position, {0.0f, 1.10f, -4.0f}));
    CHECK(Near(PoseFor(scaled, TrackerRole::LeftFoot).position, {-0.20f, -2.54f, -3.8f}));
    CHECK(Near(PoseFor(scaled, TrackerRole::Hip).rotation.y, 0.0f, 0.2f));
}

void TestLimbOrientation() {
    gCurrentTest = "limb orientations";

    // T-pose: arms horizontal, pointing along the torso's right vector.
    OkSkeleton tPose = StandingFacingCamera();
    SetJoint(tPose, OK_JOINT_ELBOW_LEFT, 0.45f, 0.15f, 2.00f);
    SetJoint(tPose, OK_JOINT_WRIST_LEFT, 0.70f, 0.15f, 2.00f);
    SetJoint(tPose, OK_JOINT_ELBOW_RIGHT, -0.45f, 0.15f, 2.00f);
    SetJoint(tPose, OK_JOINT_WRIST_RIGHT, -0.70f, 0.15f, 2.00f);
    const std::vector<TrackerPose> arms = MapSkeleton(tPose, MapperOptions{});
    const TrackerPose& leftElbow = PoseFor(arms, TrackerRole::LeftElbow);
    const TrackerPose& rightElbow = PoseFor(arms, TrackerRole::RightElbow);
    CHECK(leftElbow.valid && rightElbow.valid);
    CHECK(Near(leftElbow.position, {-0.45f, 0.15f, -2.0f}));
    CHECK(Near(rightElbow.position, {0.45f, 0.15f, -2.0f}));
    // Left arm out to the avatar's left: local +Y points world +X and local +Z
    // stays forward -> -90 deg around Z. Right arm is the mirror -> +90 deg.
    CHECK(MatchesFrame(leftElbow.rotation, {0.0f, -1.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}));
    CHECK(MatchesFrame(rightElbow.rotation, {0.0f, 1.0f, 0.0f}, {-1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}));
    CHECK(Near(leftElbow.rotation.x, 0.0f));
    CHECK(Near(leftElbow.rotation.y, 0.0f));
    CHECK(NearAngle(leftElbow.rotation.z, -90.0f));
    CHECK(NearAngle(rightElbow.rotation.z, 90.0f));
    // The torso and legs do not move when the arms are raised.
    CHECK(Near(PoseFor(arms, TrackerRole::Hip).rotation.y, 0.0f, 0.2f));
    CHECK(Near(PoseFor(arms, TrackerRole::LeftKnee).rotation.x, 0.0f, 0.2f));

    // Sitting: thighs point forward (+Z), knees ahead of the hips. The local
    // +Y axis (knee -> hip) points backwards (-Z): pitch -90 around X.
    OkSkeleton sitting = StandingFacingCamera();
    SetJoint(sitting, OK_JOINT_HIP_LEFT, 0.10f, -0.40f, 2.00f);
    SetJoint(sitting, OK_JOINT_KNEE_LEFT, 0.10f, -0.40f, 1.55f);
    SetJoint(sitting, OK_JOINT_ANKLE_LEFT, 0.10f, -0.85f, 1.60f);
    SetJoint(sitting, OK_JOINT_HIP_RIGHT, -0.10f, -0.40f, 2.00f);
    SetJoint(sitting, OK_JOINT_KNEE_RIGHT, -0.10f, -0.40f, 1.55f);
    SetJoint(sitting, OK_JOINT_ANKLE_RIGHT, -0.10f, -0.85f, 1.60f);
    const std::vector<TrackerPose> seated = MapSkeleton(sitting, MapperOptions{});
    const TrackerPose& leftKneeSeated = PoseFor(seated, TrackerRole::LeftKnee);
    CHECK(leftKneeSeated.valid);
    CHECK(Near(leftKneeSeated.position, {-0.10f, -0.40f, -1.55f}));
    CHECK(MatchesFrame(leftKneeSeated.rotation, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, {0.0f, 1.0f, 0.0f}));
    CHECK(Near(leftKneeSeated.rotation.x, -90.0f));
    CHECK(Near(PoseFor(seated, TrackerRole::Hip).rotation.x, 0.0f, 0.2f));

    // Bending only the knee must not flip the thigh tracker: the thigh still
    // runs from the hip to the knee; only the ankle moved.
    OkSkeleton bentKnee = StandingFacingCamera();
    SetJoint(bentKnee, OK_JOINT_ANKLE_LEFT, 0.10f, -1.10f, 2.25f);
    SetJoint(bentKnee, OK_JOINT_FOOT_LEFT, 0.10f, -1.12f, 2.15f);
    const std::vector<TrackerPose> bentPoses = MapSkeleton(bentKnee, MapperOptions{});
    const TrackerPose& bentThigh = PoseFor(bentPoses, TrackerRole::LeftKnee);
    CHECK(bentThigh.valid);
    CHECK(Near(bentThigh.rotation.x, 0.0f, 0.2f));
    CHECK(NearAngle(bentThigh.rotation.y, 0.0f, 0.2f));
    CHECK(NearAngle(bentThigh.rotation.z, 0.0f, 0.2f));

    // Leaning the torso towards the camera by moving the upper spine forwards
    // in world space pitches the hip tracker forwards (positive X rotation).
    OkSkeleton leaning = StandingFacingCamera();
    SetJoint(leaning, OK_JOINT_SPINE_SHOULDER, 0.00f, 0.15f, 1.70f);
    const std::vector<TrackerPose> leaningPoses = MapSkeleton(leaning, MapperOptions{});
    const TrackerPose& leaningHip = PoseFor(leaningPoses, TrackerRole::Hip);
    CHECK(leaningHip.valid);
    CHECK(leaningHip.rotation.x > 20.0f && leaningHip.rotation.x < 40.0f);
    CHECK(NearAngle(leaningHip.rotation.y, 0.0f, 0.2f));
    const TestFrame leaningFrame = FrameFromEuler(leaningHip.rotation);
    CHECK(leaningFrame.up.z > 0.4f); // local up tilts forward (+Z)
}

void TestValidityAndSelection() {
    gCurrentTest = "validity and role selection";
    OkSkeleton skeleton = StandingFacingCamera();

    // An untracked foot is not emitted, but the rest of the body still is.
    skeleton.joints[OK_JOINT_FOOT_LEFT].state = OK_TRACKING_NOT_TRACKED;
    std::vector<TrackerPose> poses = MapSkeleton(skeleton, MapperOptions{});
    CHECK(!PoseFor(poses, TrackerRole::LeftFoot).valid);
    CHECK(PoseFor(poses, TrackerRole::RightFoot).valid);
    CHECK(PoseFor(poses, TrackerRole::Hip).valid);
    std::vector<OscMessage> messages = BuildMessages(skeleton, MapperOptions{});
    CHECK(messages.size() == 15); // 8 positions + 8 rotations + head position, minus both left-foot messages
    for (const OscMessage& message : messages) CHECK(message.address.find("/2/") == std::string::npos);

    // Inferred joints are usable; low-confidence or non-finite joints are not.
    skeleton = StandingFacingCamera();
    skeleton.joints[OK_JOINT_FOOT_LEFT].state = OK_TRACKING_INFERRED;
    skeleton.joints[OK_JOINT_FOOT_LEFT].confidence = 0.3f;
    std::vector<TrackerPose> inferredPoses = MapSkeleton(skeleton, MapperOptions{});
    CHECK(PoseFor(inferredPoses, TrackerRole::LeftFoot).valid);
    skeleton.joints[OK_JOINT_FOOT_LEFT].confidence = 0.2f;
    MapperOptions strict;
    strict.minConfidence = 0.25f;
    std::vector<TrackerPose> strictPoses = MapSkeleton(skeleton, strict);
    CHECK(!PoseFor(strictPoses, TrackerRole::LeftFoot).valid);
    skeleton.joints[OK_JOINT_FOOT_LEFT].confidence = 0.3f;
    strict.minConfidence = 0.3f;
    strictPoses = MapSkeleton(skeleton, strict);
    CHECK(PoseFor(strictPoses, TrackerRole::LeftFoot).valid); // threshold is inclusive

    skeleton = StandingFacingCamera();
    skeleton.joints[OK_JOINT_FOOT_RIGHT].x = std::nanf("");
    const std::vector<TrackerPose> nanPoses = MapSkeleton(skeleton, MapperOptions{});
    CHECK(!PoseFor(nanPoses, TrackerRole::RightFoot).valid);
    for (const std::vector<OscMessage>& built : {BuildMessages(skeleton, MapperOptions{})}) {
        for (const OscMessage& message : built) {
            for (float value : message.args) CHECK(std::isfinite(value));
        }
    }

    // A role mask emits only the requested entries, in tracker-slot order.
    skeleton = StandingFacingCamera();
    MapperOptions selected;
    selected.rolesMask = Bit(TrackerRole::Chest) | Bit(TrackerRole::Hip) | Bit(TrackerRole::Head);
    poses = MapSkeleton(skeleton, selected);
    CHECK(poses.size() == 3);
    CHECK(poses[0].role == TrackerRole::Hip && poses[1].role == TrackerRole::Chest && poses[2].role == TrackerRole::Head);
    messages = BuildMessages(skeleton, selected);
    CHECK(messages.size() == 5); // hip + chest (position & rotation) and head (position only)
    bool sawHeadRotation = false;
    for (const OscMessage& message : messages) {
        if (message.address == "/tracking/trackers/head/rotation") sawHeadRotation = true;
    }
    CHECK(!sawHeadRotation);

    MapperOptions headOnly;
    headOnly.rolesMask = Bit(TrackerRole::Head);
    messages = BuildMessages(skeleton, headOnly);
    CHECK(messages.size() == 1);
    CHECK(messages[0].address == "/tracking/trackers/head/position");
    CHECK(Near(messages[0].args[1], 0.55f));

    selected.rolesMask = 0;
    CHECK(MapSkeleton(skeleton, selected).empty());

    // Missing orientation helpers do not invalidate a primary joint: the foot
    // falls back to the torso's facing direction.
    skeleton = StandingFacingCamera();
    skeleton.joints[OK_JOINT_ANKLE_LEFT].state = OK_TRACKING_NOT_TRACKED;
    const std::vector<TrackerPose> fallbackPoses = MapSkeleton(skeleton, MapperOptions{});
    const TrackerPose& foot = PoseFor(fallbackPoses, TrackerRole::LeftFoot);
    CHECK(foot.valid);
    CHECK(NearAngle(foot.rotation.y, 0.0f, 0.2f));
}

void TestBuildMessages() {
    gCurrentTest = "BuildMessages";
    const OkSkeleton skeleton = StandingFacingCamera();
    const std::vector<OscMessage> messages = BuildMessages(skeleton, MapperOptions{});
    CHECK(messages.size() == 17);
    const std::vector<std::string> expected = {
        "/tracking/trackers/1/position", "/tracking/trackers/1/rotation",
        "/tracking/trackers/2/position", "/tracking/trackers/2/rotation",
        "/tracking/trackers/3/position", "/tracking/trackers/3/rotation",
        "/tracking/trackers/4/position", "/tracking/trackers/4/rotation",
        "/tracking/trackers/5/position", "/tracking/trackers/5/rotation",
        "/tracking/trackers/6/position", "/tracking/trackers/6/rotation",
        "/tracking/trackers/7/position", "/tracking/trackers/7/rotation",
        "/tracking/trackers/8/position", "/tracking/trackers/8/rotation",
        "/tracking/trackers/head/position"
    };
    for (std::size_t i = 0; i < messages.size() && i < expected.size(); ++i) CHECK(messages[i].address == expected[i]);
    CHECK(Near(messages[0].args[0], 0.0f) && Near(messages[0].args[1], -0.40f) && Near(messages[0].args[2], -2.0f));
    CHECK(Near(messages[2].args[0], -0.10f) && Near(messages[2].args[1], -1.27f) && Near(messages[2].args[2], -1.9f));
    CHECK(Near(messages[3].args[0], 0.0f) && Near(messages[3].args[1], 0.0f) && Near(messages[3].args[2], 0.0f));
    CHECK(Near(messages[16].args[1], 0.55f));

    for (const OscMessage& message : messages) {
        const std::vector<uint8_t> packet = EncodeOscMessage(message);
        CHECK(!packet.empty());
        CHECK(packet.size() % 4 == 0);
        CHECK(AddressOf(packet) == message.address);
        const std::size_t offset = packet.size() - 12;
        const std::size_t addressPadded = (message.address.size() + 4u) & ~static_cast<std::size_t>(3u);
        CHECK(packet[addressPadded] == ',' && packet[addressPadded + 1] == 'f' && packet[addressPadded + 2] == 'f' && packet[addressPadded + 3] == 'f');
        for (int a = 0; a < 3; ++a) CHECK(Near(FloatAt(packet, offset + static_cast<std::size_t>(a) * 4), message.args[a], 0.0f));
    }
}

void TestRoleParsing() {
    gCurrentTest = "role parsing";
    uint32_t mask = 0;
    std::string error;
    CHECK(ParseRoles("", mask, error));
    CHECK(mask == kAllTrackersMask);
    CHECK(ParseRoles("  ", mask, error));
    CHECK(mask == kAllTrackersMask);
    CHECK(ParseRoles(" Waist , LEFT_FOOT, arms, Chest ", mask, error));
    CHECK(error.empty());
    CHECK(mask == (Bit(TrackerRole::Hip) | Bit(TrackerRole::LeftFoot) | Bit(TrackerRole::LeftElbow) |
                   Bit(TrackerRole::RightElbow) | Bit(TrackerRole::Chest)));
    CHECK(ParseRoles("feet,knees,lower", mask, error));
    CHECK(mask == (Bit(TrackerRole::LeftFoot) | Bit(TrackerRole::RightFoot) | Bit(TrackerRole::LeftKnee) |
                   Bit(TrackerRole::RightKnee) | Bit(TrackerRole::Hip)));
    CHECK(ParseRoles("all,head", mask, error));
    CHECK(mask == kAllTrackersMask);
    CHECK(ParseRoles("hip,,head,", mask, error));
    CHECK(mask == (Bit(TrackerRole::Hip) | Bit(TrackerRole::Head)));
    CHECK(!ParseRoles("hip,not_a_tracker", mask, error));
    CHECK(mask == 0 && error.find("not_a_tracker") != std::string::npos);
    CHECK(ParseRoles(",,,,", mask, error)); // commas only count as an empty selection = all
    CHECK(mask == kAllTrackersMask);
    CHECK(DescribeRoles(kAllTrackersMask) == "hip,left_foot,right_foot,left_knee,right_knee,chest,left_elbow,right_elbow,head");
    CHECK(DescribeRoles(Bit(TrackerRole::Hip)) == "hip");
    CHECK(DescribeRoles(0) == "none");
}

void TestUdpRoundTrip() {
    gCurrentTest = "UDP loopback";
#if defined(_WIN32)
    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        CHECK(false);
        return;
    }
    SOCKET receiver = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (receiver == INVALID_SOCKET) {
        CHECK(false);
        WSACleanup();
        return;
    }
#else
    const int receiver = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (receiver < 0) {
        CHECK(false);
        return;
    }
#endif
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    CHECK(bind(receiver, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
#if defined(_WIN32)
    int length = sizeof(address);
#else
    socklen_t length = sizeof(address);
#endif
    CHECK(getsockname(receiver, reinterpret_cast<sockaddr*>(&address), &length) == 0);
    const uint16_t port = ntohs(address.sin_port);
    CHECK(port != 0);
#if defined(_WIN32)
    DWORD timeoutMs = 1500;
    setsockopt(receiver, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
#else
    timeval timeout{};
    timeout.tv_sec = 1;
    timeout.tv_usec = 500000;
    setsockopt(receiver, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
#endif

    const float args[] = {1.25f, -0.5f, 3.75f};
    const std::vector<uint8_t> packet = EncodeOscMessage("/tracking/trackers/6/position", args, 3);
    UdpSender sender;
    std::string error;
    CHECK(sender.Open("127.0.0.1", port, error));
    CHECK(error.empty() && sender.IsOpen());
    CHECK(sender.Send(packet.data(), packet.size(), error));
    CHECK(error.empty());
    std::vector<uint8_t> received(256, 0);
    const auto bytes = recvfrom(receiver, reinterpret_cast<char*>(received.data()), static_cast<int>(received.size()), 0, nullptr, nullptr);
    CHECK(bytes == static_cast<int>(packet.size()));
    if (bytes == static_cast<int>(packet.size())) {
        received.resize(packet.size());
        CHECK(received == packet);
    }
    CHECK(sender.Send(packet.data(), packet.size(), error)); // a connected UDP socket sends repeatedly
    const auto second = recvfrom(receiver, reinterpret_cast<char*>(received.data()), static_cast<int>(received.size()), 0, nullptr, nullptr);
    CHECK(second == static_cast<int>(packet.size()));
    sender.Close();
    CHECK(!sender.IsOpen());
    CHECK(!sender.Send(packet.data(), packet.size(), error));
    CHECK(!error.empty());
    CHECK(!sender.Open("", port, error));
    CHECK(!error.empty());
#if defined(_WIN32)
    closesocket(receiver);
    WSACleanup();
#else
    close(receiver);
#endif
}

} // namespace

int main() {
    TestOscEncoding();
    TestAddresses();
    TestNeutralStanding();
    TestYawAndScale();
    TestLimbOrientation();
    TestValidityAndSelection();
    TestBuildMessages();
    TestRoleParsing();
    TestUdpRoundTrip();
    if (gFailures != 0) {
        std::cerr << gFailures << " of " << gChecks << " checks FAILED\n";
        return 1;
    }
    std::cout << "osc_tests: all " << gChecks << " checks passed\n";
    return 0;
}
