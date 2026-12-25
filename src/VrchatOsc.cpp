#include "VrchatOsc.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
#include <sstream>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <netdb.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#endif

namespace vrchat_osc {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kRadToDeg = 180.0f / kPi;

Vec3 Add(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 Sub(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 Mul(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
float Dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 Cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float LengthSquared(Vec3 a) { return Dot(a, a); }
bool Finite(Vec3 a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

bool Normalize(Vec3 value, Vec3& out) {
    const float lengthSquared = LengthSquared(value);
    if (!(lengthSquared > 1e-12f) || !std::isfinite(lengthSquared)) return false;
    out = Mul(value, 1.0f / std::sqrt(lengthSquared));
    return Finite(out);
}

// An orthonormal body frame: the world directions of a tracker's local
// +X (right), +Y (up / along the limb) and +Z (forward / anterior) axes.
// For Unity's left-handed scene coordinates this is still a proper rotation:
// right x up = forward, so the ordinary rotation matrix formulas apply.
struct Frame {
    Vec3 x{1.0f, 0.0f, 0.0f};
    Vec3 y{0.0f, 1.0f, 0.0f};
    Vec3 z{0.0f, 0.0f, 1.0f};
};

// Build a frame whose local +Y follows 'up' and whose local +X stays as close
// as possible to 'rightHint'. When the limb lies along rightHint (a T-pose arm,
// for example), the roll comes from 'forwardHint' instead. This is the usual
// swing-twist description of a limb; it does not depend on Euler angles and
// therefore has no yaw wrap-around.
bool FrameFromUpAndRight(Vec3 upValue, Vec3 rightHint, Vec3 forwardHint, Frame& out) {
    Vec3 up;
    if (!Normalize(upValue, up)) return false;
    Vec3 right = Sub(rightHint, Mul(up, Dot(rightHint, up)));
    if (LengthSquared(right) > 1e-6f) {
        if (!Normalize(right, right)) return false;
    } else {
        Vec3 forward = Sub(forwardHint, Mul(up, Dot(forwardHint, up)));
        if (LengthSquared(forward) <= 1e-6f || !Normalize(forward, forward)) {
            // No usable secondary direction: choose any stable perpendicular.
            const Vec3 alternative = std::fabs(up.x) < 0.8f ? Vec3{1.0f, 0.0f, 0.0f} : Vec3{0.0f, 0.0f, 1.0f};
            forward = Sub(alternative, Mul(up, Dot(alternative, up)));
            if (!Normalize(forward, forward)) return false;
        }
        right = Cross(up, forward);
        if (!Normalize(right, right)) return false;
    }
    Vec3 forward = Cross(right, up);
    if (!Normalize(forward, forward)) return false;
    out.x = right;
    out.y = up;
    out.z = forward;
    return true;
}

// Build a frame with local +Z along forward and local +Y as close as possible
// to upHint. Falls back to a frame whose +Y is upHint and whose roll follows
// rightHint if the forward direction is parallel to up.
bool FrameFromForwardAndUp(Vec3 forwardValue, Vec3 upHint, Vec3 rightHint, Frame& out) {
    Vec3 forward;
    if (!Normalize(forwardValue, forward)) return false;
    Vec3 up = Sub(upHint, Mul(forward, Dot(upHint, forward)));
    if (LengthSquared(up) > 1e-6f) {
        if (!Normalize(up, up)) return false;
        Vec3 right = Cross(up, forward);
        if (Normalize(right, right)) {
            out.x = right;
            out.y = up;
            out.z = forward;
            return true;
        }
    }
    return FrameFromUpAndRight(upHint, rightHint, forward, out);
}

// VRChat / Unity rotation order: R = Ry(yaw) * Rx(pitch) * Rz(roll).
// The frame matrix has the local axes as its columns:
//   row 0 = [right.x, up.x, forward.x]
//   row 1 = [right.y, up.y, forward.y]
//   row 2 = [right.z, up.z, forward.z]
Euler EulerFromFrame(const Frame& f) {
    // -sin(pitch) is the (row 1, column 2) matrix element, i.e. forward.y.
    const float sinPitch = std::clamp(-f.z.y, -1.0f, 1.0f);
    Euler result;
    if (std::fabs(sinPitch) > 0.99999f) {
        // Gimbal lock: roll and yaw move together. Keep roll at zero.
        result.x = std::copysign(90.0f, sinPitch);
        result.y = std::atan2(-f.x.z, f.x.x) * kRadToDeg;
        result.z = 0.0f;
    } else {
        result.x = std::asin(sinPitch) * kRadToDeg;
        result.y = std::atan2(f.z.x, f.z.z) * kRadToDeg;
        result.z = std::atan2(f.x.y, f.y.y) * kRadToDeg;
    }
    return result;
}

const OkJoint& JointOf(const OkSkeleton& skeleton, OkJointType type) {
    return skeleton.joints[static_cast<std::size_t>(type)];
}

bool Usable(const OkJoint& joint, const MapperOptions& options) {
    if (joint.state != OK_TRACKING_TRACKED && joint.state != OK_TRACKING_INFERRED) return false;
    if (!std::isfinite(joint.confidence) || joint.confidence < options.minConfidence) return false;
    return std::isfinite(joint.x) && std::isfinite(joint.y) && std::isfinite(joint.z);
}

struct Mapper {
    const OkSkeleton& skeleton;
    const MapperOptions& options;
    float cosine;
    float sine;
    bool hasTorso = false;
    Frame torso;

    Mapper(const OkSkeleton& s, const MapperOptions& o) : skeleton(s), options(o) {
        const float yaw = std::isfinite(o.yawDegrees) ? o.yawDegrees * (kPi / 180.0f) : kPi;
        cosine = std::cos(yaw);
        sine = std::sin(yaw);
    }

    // OnlyKinect (and Unity) use +X right, +Y up, +Z forward, 1 unit = 1 m.
    // Turn the sender's horizontal frame around +Y, then apply the optional
    // scale. The translation is deliberately not rebased: VRChat shifts the
    // whole OSC space so head/position meets the avatar's head each frame.
    Vec3 World(OkJointType type) const {
        const OkJoint& joint = JointOf(skeleton, type);
        const float x = cosine * joint.x + sine * joint.z;
        const float z = -sine * joint.x + cosine * joint.z;
        const float scale = std::isfinite(options.scale) ? options.scale : 1.0f;
        return {x * scale, joint.y * scale, z * scale};
    }

    std::optional<Vec3> TryWorld(OkJointType type) const {
        if (!Usable(JointOf(skeleton, type), options)) return std::nullopt;
        return World(type);
    }

    void BuildTorso() {
        const auto base = TryWorld(OK_JOINT_SPINE_BASE);
        const auto shoulder = TryWorld(OK_JOINT_SPINE_SHOULDER);
        const auto middle = TryWorld(OK_JOINT_SPINE_MID);
        if (!base) return;
        Vec3 up{0.0f, 1.0f, 0.0f};
        if (shoulder) up = Sub(*shoulder, *base);
        else if (middle) up = Sub(*middle, *base);

        Vec3 rightHint{1.0f, 0.0f, 0.0f};
        const auto hipRight = TryWorld(OK_JOINT_HIP_RIGHT);
        const auto hipLeft = TryWorld(OK_JOINT_HIP_LEFT);
        if (hipRight && hipLeft) {
            rightHint = Sub(*hipRight, *hipLeft);
        } else {
            const auto shoulderRight = TryWorld(OK_JOINT_SHOULDER_RIGHT);
            const auto shoulderLeft = TryWorld(OK_JOINT_SHOULDER_LEFT);
            if (shoulderRight && shoulderLeft) rightHint = Sub(*shoulderRight, *shoulderLeft);
        }
        hasTorso = FrameFromUpAndRight(up, rightHint, {0.0f, 0.0f, 1.0f}, torso);
    }

    Vec3 TorsoRight() const { return hasTorso ? torso.x : Vec3{1.0f, 0.0f, 0.0f}; }
    Vec3 TorsoForward() const { return hasTorso ? torso.z : Vec3{0.0f, 0.0f, 1.0f}; }

    TrackerPose Make(TrackerRole role, Vec3 position, Euler rotation) {
        TrackerPose pose;
        pose.role = role;
        pose.position = position;
        pose.rotation = rotation;
        pose.valid = Finite(position) && std::isfinite(rotation.x) && std::isfinite(rotation.y) && std::isfinite(rotation.z);
        return pose;
    }

    // 1: pelvis. +Y follows the lower spine; roll / yaw follow the hip line.
    TrackerPose Hip() {
        TrackerPose pose;
        pose.role = TrackerRole::Hip;
        const auto base = TryWorld(OK_JOINT_SPINE_BASE);
        if (!base || !hasTorso) return pose;
        pose = Make(TrackerRole::Hip, *base, EulerFromFrame(torso));
        return pose;
    }

    // 2/3: feet. Kinect gives no toe rotation, so use the horizontal
    // ankle -> foot direction, which OnlyKinect places along the body facing.
    // This is a yaw-only orientation (no unreliable foot pitch/roll).
    TrackerPose Foot(TrackerRole role, OkJointType footJoint, OkJointType ankleJoint) {
        TrackerPose pose;
        pose.role = role;
        const auto foot = TryWorld(footJoint);
        if (!foot) return pose;
        Vec3 forward{0.0f, 0.0f, 1.0f};
        bool haveForward = false;
        if (const auto ankle = TryWorld(ankleJoint)) {
            Vec3 direction = Sub(*foot, *ankle);
            direction.y = 0.0f;
            haveForward = Normalize(direction, forward);
        }
        if (!haveForward) {
            forward = TorsoForward();
            forward.y = 0.0f;
            haveForward = Normalize(forward, forward);
        }
        if (!haveForward) forward = {0.0f, 0.0f, 1.0f};
        const Vec3 up{0.0f, 1.0f, 0.0f};
        Vec3 right = Cross(up, forward);
        if (!Normalize(right, right)) {
            right = TorsoRight();
            if (!Normalize(right, right)) right = {1.0f, 0.0f, 0.0f};
            forward = Cross(right, up);
            if (!Normalize(forward, forward)) return pose;
        }
        return Make(role, *foot, EulerFromFrame({right, up, forward}));
    }

    // 4/5: thighs (VRChat calls these knee / upper-leg trackers). +Y runs from
    // the knee towards the hip. The torso's right vector supplies the roll and
    // the thigh direction supplies pitch, so sitting / squatting works without
    // the shin direction flipping the thigh's facing.
    TrackerPose Knee(TrackerRole role, OkJointType hipJoint, OkJointType kneeJoint) {
        TrackerPose pose;
        pose.role = role;
        const auto knee = TryWorld(kneeJoint);
        if (!knee) return pose;
        Vec3 up{0.0f, 1.0f, 0.0f};
        if (const auto hip = TryWorld(hipJoint)) up = Sub(*hip, *knee);
        else if (hasTorso) up = torso.y;
        Frame frame;
        if (!FrameFromUpAndRight(up, TorsoRight(), TorsoForward(), frame)) return pose;
        return Make(role, *knee, EulerFromFrame(frame));
    }

    // 6: upper chest, between the mid-spine and shoulder-centre joints.
    // +Y follows the upper spine; shoulders supply yaw / roll.
    TrackerPose Chest() {
        TrackerPose pose;
        pose.role = TrackerRole::Chest;
        const auto middle = TryWorld(OK_JOINT_SPINE_MID);
        const auto upper = TryWorld(OK_JOINT_SPINE_SHOULDER);
        if (!middle || !upper) return pose;
        const Vec3 position = Add(*middle, Mul(Sub(*upper, *middle), 0.65f));
        const Vec3 up = Sub(*upper, *middle);
        Vec3 rightHint = TorsoRight();
        const auto shoulderRight = TryWorld(OK_JOINT_SHOULDER_RIGHT);
        const auto shoulderLeft = TryWorld(OK_JOINT_SHOULDER_LEFT);
        if (shoulderRight && shoulderLeft) rightHint = Sub(*shoulderRight, *shoulderLeft);
        Frame frame;
        if (!FrameFromUpAndRight(up, rightHint, TorsoForward(), frame)) return pose;
        return Make(TrackerRole::Chest, position, EulerFromFrame(frame));
    }

    // 7/8: upper arms (VRChat's elbow / upper-arm trackers). +Y runs from the
    // elbow towards the shoulder. When the elbow bends, the forearm direction
    // projected off the upper arm estimates the upper arm's twist; when the
    // arm is straight that projection vanishes and the torso supplies roll.
    TrackerPose Elbow(TrackerRole role, OkJointType shoulderJoint, OkJointType elbowJoint, OkJointType wristJoint) {
        TrackerPose pose;
        pose.role = role;
        const auto elbow = TryWorld(elbowJoint);
        if (!elbow) return pose;
        const auto shoulder = TryWorld(shoulderJoint);
        const Vec3 up = shoulder ? Sub(*shoulder, *elbow) : (hasTorso ? torso.y : Vec3{0.0f, 1.0f, 0.0f});
        Vec3 upUnit;
        if (!Normalize(up, upUnit)) return pose;

        Vec3 forwardHint = TorsoForward();
        bool haveForearm = false;
        if (const auto wrist = TryWorld(wristJoint)) {
            Vec3 forearm = Sub(*wrist, *elbow);
            forearm = Sub(forearm, Mul(upUnit, Dot(forearm, upUnit)));
            if (LengthSquared(forearm) > 1e-6f) {
                forwardHint = forearm;
                haveForearm = true;
            }
        }
        Frame frame;
        bool built = false;
        if (haveForearm) built = FrameFromForwardAndUp(forwardHint, upUnit, TorsoRight(), frame);
        if (!built) built = FrameFromUpAndRight(upUnit, TorsoRight(), TorsoForward(), frame);
        if (!built) return pose;
        return Make(role, *elbow, EulerFromFrame(frame));
    }

    TrackerPose Head() {
        TrackerPose pose;
        pose.role = TrackerRole::Head;
        const auto head = TryWorld(OK_JOINT_HEAD);
        if (!head) return pose;
        // Only position is emitted for the head. Keep the frame meaningful so
        // callers using MapSkeleton directly still get a finite orientation.
        Frame frame = hasTorso ? torso : Frame{};
        if (const auto neck = TryWorld(OK_JOINT_NECK)) {
            Frame headFrame;
            if (FrameFromUpAndRight(Sub(*head, *neck), TorsoRight(), TorsoForward(), headFrame)) frame = headFrame;
        }
        return Make(TrackerRole::Head, *head, EulerFromFrame(frame));
    }
};

void AppendOscString(std::vector<uint8_t>& out, const std::string& text) {
    out.insert(out.end(), text.begin(), text.end());
    const std::size_t padded = (text.size() + 4u) & ~static_cast<std::size_t>(3u);
    out.insert(out.end(), padded - text.size(), uint8_t{0});
}

std::string Lower(std::string text) {
    for (char& c : text) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return text;
}

} // namespace

const char* RoleName(TrackerRole role) {
    switch (role) {
    case TrackerRole::Hip: return "hip";
    case TrackerRole::LeftFoot: return "left_foot";
    case TrackerRole::RightFoot: return "right_foot";
    case TrackerRole::LeftKnee: return "left_knee";
    case TrackerRole::RightKnee: return "right_knee";
    case TrackerRole::Chest: return "chest";
    case TrackerRole::LeftElbow: return "left_elbow";
    case TrackerRole::RightElbow: return "right_elbow";
    case TrackerRole::Head: return "head";
    }
    return "?";
}

std::string TrackerAddress(TrackerRole role, bool rotation) {
    const std::string base = "/tracking/trackers/";
    const std::string slot = role == TrackerRole::Head ? std::string("head") : std::to_string(static_cast<int>(role));
    return base + slot + (rotation ? "/rotation" : "/position");
}

std::vector<TrackerPose> MapSkeleton(const OkSkeleton& skeleton, const MapperOptions& options) {
    Mapper mapper(skeleton, options);
    mapper.BuildTorso();
    std::vector<TrackerPose> poses;
    poses.reserve(9);
    auto selected = [&options](TrackerRole role) {
        return (options.rolesMask & (1u << static_cast<unsigned>(role))) != 0u;
    };
    if (selected(TrackerRole::Hip)) poses.push_back(mapper.Hip());
    if (selected(TrackerRole::LeftFoot)) poses.push_back(mapper.Foot(TrackerRole::LeftFoot, OK_JOINT_FOOT_LEFT, OK_JOINT_ANKLE_LEFT));
    if (selected(TrackerRole::RightFoot)) poses.push_back(mapper.Foot(TrackerRole::RightFoot, OK_JOINT_FOOT_RIGHT, OK_JOINT_ANKLE_RIGHT));
    if (selected(TrackerRole::LeftKnee)) poses.push_back(mapper.Knee(TrackerRole::LeftKnee, OK_JOINT_HIP_LEFT, OK_JOINT_KNEE_LEFT));
    if (selected(TrackerRole::RightKnee)) poses.push_back(mapper.Knee(TrackerRole::RightKnee, OK_JOINT_HIP_RIGHT, OK_JOINT_KNEE_RIGHT));
    if (selected(TrackerRole::Chest)) poses.push_back(mapper.Chest());
    if (selected(TrackerRole::LeftElbow)) poses.push_back(mapper.Elbow(TrackerRole::LeftElbow, OK_JOINT_SHOULDER_LEFT, OK_JOINT_ELBOW_LEFT, OK_JOINT_WRIST_LEFT));
    if (selected(TrackerRole::RightElbow)) poses.push_back(mapper.Elbow(TrackerRole::RightElbow, OK_JOINT_SHOULDER_RIGHT, OK_JOINT_ELBOW_RIGHT, OK_JOINT_WRIST_RIGHT));
    if (selected(TrackerRole::Head)) poses.push_back(mapper.Head());
    return poses;
}

bool ParseRoles(const std::string& text, uint32_t& mask, std::string& error) {
    mask = 0;
    error.clear();
    if (text.empty()) {
        mask = kAllTrackersMask;
        return true;
    }
    auto bit = [](TrackerRole role) { return 1u << static_cast<unsigned>(role); };
    auto trim = [](std::string value) {
        const auto notSpace = [](unsigned char c) { return !std::isspace(c); };
        value.erase(value.begin(), std::find_if(value.begin(), value.end(), notSpace));
        value.erase(std::find_if(value.rbegin(), value.rend(), notSpace).base(), value.end());
        return value;
    };
    std::stringstream stream(text);
    std::string token;
    bool any = false;
    while (std::getline(stream, token, ',')) {
        token = Lower(trim(token));
        if (token.empty()) continue;
        any = true;
        if (token == "all") mask |= kAllTrackersMask;
        else if (token == "hip" || token == "waist" || token == "pelvis") mask |= bit(TrackerRole::Hip);
        else if (token == "left_foot" || token == "leftfoot" || token == "lfoot" || token == "lf") mask |= bit(TrackerRole::LeftFoot);
        else if (token == "right_foot" || token == "rightfoot" || token == "rfoot" || token == "rf") mask |= bit(TrackerRole::RightFoot);
        else if (token == "left_knee" || token == "leftknee" || token == "lknee" || token == "lk" || token == "left_leg") mask |= bit(TrackerRole::LeftKnee);
        else if (token == "right_knee" || token == "rightknee" || token == "rknee" || token == "rk" || token == "right_leg") mask |= bit(TrackerRole::RightKnee);
        else if (token == "chest" || token == "upper_chest" || token == "upperchest") mask |= bit(TrackerRole::Chest);
        else if (token == "left_elbow" || token == "leftelbow" || token == "lelbow" || token == "le" || token == "left_arm") mask |= bit(TrackerRole::LeftElbow);
        else if (token == "right_elbow" || token == "rightelbow" || token == "relbow" || token == "re" || token == "right_arm") mask |= bit(TrackerRole::RightElbow);
        else if (token == "head") mask |= bit(TrackerRole::Head);
        else if (token == "feet") mask |= bit(TrackerRole::LeftFoot) | bit(TrackerRole::RightFoot);
        else if (token == "knees" || token == "legs") mask |= bit(TrackerRole::LeftKnee) | bit(TrackerRole::RightKnee);
        else if (token == "elbows" || token == "arms") mask |= bit(TrackerRole::LeftElbow) | bit(TrackerRole::RightElbow);
        else if (token == "lower") mask |= bit(TrackerRole::Hip) | bit(TrackerRole::LeftFoot) | bit(TrackerRole::RightFoot) | bit(TrackerRole::LeftKnee) | bit(TrackerRole::RightKnee);
        else if (token == "upper") mask |= bit(TrackerRole::Chest) | bit(TrackerRole::LeftElbow) | bit(TrackerRole::RightElbow);
        else {
            error = "unknown tracker role '" + token + "'";
            mask = 0;
            return false;
        }
    }
    if (!any) {
        mask = kAllTrackersMask;
        return true;
    }
    return mask != 0;
}

std::string DescribeRoles(uint32_t mask) {
    std::string result;
    const TrackerRole order[] = {TrackerRole::Hip, TrackerRole::LeftFoot, TrackerRole::RightFoot, TrackerRole::LeftKnee,
                                 TrackerRole::RightKnee, TrackerRole::Chest, TrackerRole::LeftElbow, TrackerRole::RightElbow, TrackerRole::Head};
    for (TrackerRole role : order) {
        if ((mask & (1u << static_cast<unsigned>(role))) == 0u) continue;
        if (!result.empty()) result += ",";
        result += RoleName(role);
    }
    return result.empty() ? "none" : result;
}

std::vector<uint8_t> EncodeOscMessage(const std::string& address, const float* args, std::size_t argCount) {
    std::vector<uint8_t> out;
    if (address.empty() || address[0] != '/' || (argCount != 0 && args == nullptr)) return out;
    std::string typeTags = ",";
    typeTags.append(argCount, 'f');
    out.reserve(((address.size() + 4u) & ~static_cast<std::size_t>(3u)) +
                ((typeTags.size() + 4u) & ~static_cast<std::size_t>(3u)) + argCount * 4u);
    AppendOscString(out, address);
    AppendOscString(out, typeTags);
    for (std::size_t i = 0; i < argCount; ++i) {
        uint32_t bits = 0;
        static_assert(sizeof(float) == sizeof(bits), "OnlyKinect OSC requires 32-bit floats");
        std::memcpy(&bits, &args[i], sizeof(bits));
        out.push_back(static_cast<uint8_t>((bits >> 24) & 0xFFu));
        out.push_back(static_cast<uint8_t>((bits >> 16) & 0xFFu));
        out.push_back(static_cast<uint8_t>((bits >> 8) & 0xFFu));
        out.push_back(static_cast<uint8_t>(bits & 0xFFu));
    }
    return out;
}

std::vector<OscMessage> BuildMessages(const OkSkeleton& skeleton, const MapperOptions& options) {
    std::vector<OscMessage> messages;
    for (const TrackerPose& pose : MapSkeleton(skeleton, options)) {
        if (!pose.valid) continue;
        OscMessage position;
        position.address = TrackerAddress(pose.role, false);
        position.args[0] = pose.position.x;
        position.args[1] = pose.position.y;
        position.args[2] = pose.position.z;
        messages.push_back(position);
        if (pose.role == TrackerRole::Head) continue; // alignment reference is position-only
        OscMessage rotation;
        rotation.address = TrackerAddress(pose.role, true);
        rotation.args[0] = pose.rotation.x;
        rotation.args[1] = pose.rotation.y;
        rotation.args[2] = pose.rotation.z;
        messages.push_back(rotation);
    }
    return messages;
}

UdpSender::~UdpSender() { Close(); }

bool UdpSender::IsOpen() const { return handle != -1; }

bool UdpSender::Open(const std::string& host, uint16_t port, std::string& error) {
    error.clear();
    Close();
    if (host.empty() || port == 0) {
        error = "target host and port are required";
        return false;
    }
#if defined(_WIN32)
    WSADATA wsaData;
    const int startup = WSAStartup(MAKEWORD(2, 2), &wsaData);
    if (startup != 0) {
        error = "WSAStartup failed: " + std::to_string(startup);
        return false;
    }
    startedWinsock = true;
    const auto invalid = [](std::intptr_t value) { return value == static_cast<std::intptr_t>(INVALID_SOCKET); };
#else
    const auto invalid = [](std::intptr_t value) { return value == -1; };
#endif
    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_DGRAM;
    hints.ai_protocol = IPPROTO_UDP;
    addrinfo* candidates = nullptr;
    const std::string service = std::to_string(port);
    const int resolved = getaddrinfo(host.c_str(), service.c_str(), &hints, &candidates);
    if (resolved != 0) {
#if defined(_WIN32)
        error = "cannot resolve " + host + ": " + gai_strerrorA(resolved);
#else
        error = "cannot resolve " + host + ": " + gai_strerror(resolved);
#endif
        Close();
        return false;
    }
    std::string lastError = "no usable address";
    for (addrinfo* candidate = candidates; candidate != nullptr; candidate = candidate->ai_next) {
#if defined(_WIN32)
        SOCKET socketHandle = socket(candidate->ai_family, candidate->ai_socktype, candidate->ai_protocol);
        if (socketHandle == INVALID_SOCKET) {
            lastError = "socket failed: " + std::to_string(WSAGetLastError());
            continue;
        }
        if (connect(socketHandle, candidate->ai_addr, static_cast<int>(candidate->ai_addrlen)) == SOCKET_ERROR) {
            lastError = "connect failed: " + std::to_string(WSAGetLastError());
            closesocket(socketHandle);
            continue;
        }
#else
        const int socketHandle = socket(candidate->ai_family, candidate->ai_socktype, candidate->ai_protocol);
        if (socketHandle < 0) {
            lastError = std::string("socket failed: ") + std::strerror(errno);
            continue;
        }
        if (connect(socketHandle, candidate->ai_addr, candidate->ai_addrlen) != 0) {
            lastError = std::string("connect failed: ") + std::strerror(errno);
            ::close(socketHandle);
            continue;
        }
#endif
        handle = static_cast<std::intptr_t>(socketHandle);
        break;
    }
    freeaddrinfo(candidates);
    if (invalid(handle)) {
        handle = -1;
        error = "could not open UDP target " + host + ":" + service + " (" + lastError + ")";
        Close();
        return false;
    }
    return true;
}

bool UdpSender::Send(const uint8_t* data, std::size_t size, std::string& error) {
    error.clear();
    if (!IsOpen()) {
        error = "UDP sender is not open";
        return false;
    }
    if (data == nullptr || size == 0) {
        error = "empty datagram";
        return false;
    }
#if defined(_WIN32)
    const int sent = send(static_cast<SOCKET>(handle), reinterpret_cast<const char*>(data), static_cast<int>(size), 0);
    if (sent == SOCKET_ERROR) {
        error = "send failed: " + std::to_string(WSAGetLastError());
        return false;
    }
#else
    const ssize_t sent = ::send(static_cast<int>(handle), data, size, 0);
    if (sent < 0) {
        error = std::string("send failed: ") + std::strerror(errno);
        return false;
    }
#endif
    if (static_cast<std::size_t>(sent) != size) {
        error = "partial UDP datagram";
        return false;
    }
    return true;
}

void UdpSender::Close() {
    if (IsOpen()) {
#if defined(_WIN32)
        closesocket(static_cast<SOCKET>(handle));
#else
        ::close(static_cast<int>(handle));
#endif
        handle = -1;
    }
#if defined(_WIN32)
    if (startedWinsock) {
        WSACleanup();
        startedWinsock = false;
    }
#endif
}

} // namespace vrchat_osc
