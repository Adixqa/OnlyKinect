#include "SkeletonPost.h"

#include <algorithm>
#include <cmath>

namespace ok {

namespace {
    inline uint32_t Bit(int joint) { return 1u << joint; }

    const uint32_t kHead = Bit(OK_JOINT_HEAD) | Bit(OK_JOINT_NECK);
    const uint32_t kTorso = Bit(OK_JOINT_SPINE_BASE) | Bit(OK_JOINT_SPINE_MID) | Bit(OK_JOINT_SPINE_SHOULDER) |
                            Bit(OK_JOINT_SHOULDER_LEFT) | Bit(OK_JOINT_SHOULDER_RIGHT) | Bit(OK_JOINT_HIP_LEFT) | Bit(OK_JOINT_HIP_RIGHT);
    const uint32_t kArmLeft = Bit(OK_JOINT_ELBOW_LEFT) | Bit(OK_JOINT_WRIST_LEFT);
    const uint32_t kArmRight = Bit(OK_JOINT_ELBOW_RIGHT) | Bit(OK_JOINT_WRIST_RIGHT);
    const uint32_t kHandLeft = Bit(OK_JOINT_HAND_LEFT) | Bit(OK_JOINT_HAND_TIP_LEFT) | Bit(OK_JOINT_THUMB_LEFT);
    const uint32_t kHandRight = Bit(OK_JOINT_HAND_RIGHT) | Bit(OK_JOINT_HAND_TIP_RIGHT) | Bit(OK_JOINT_THUMB_RIGHT);
    const uint32_t kLegLeft = Bit(OK_JOINT_KNEE_LEFT) | Bit(OK_JOINT_ANKLE_LEFT);
    const uint32_t kLegRight = Bit(OK_JOINT_KNEE_RIGHT) | Bit(OK_JOINT_ANKLE_RIGHT);
    const uint32_t kFootLeft = Bit(OK_JOINT_FOOT_LEFT);
    const uint32_t kFootRight = Bit(OK_JOINT_FOOT_RIGHT);

    struct PartMap { uint32_t part; uint32_t joints; };
    const PartMap kParts[] = {
        { OK_PART_HEAD, kHead }, { OK_PART_TORSO, kTorso }, { OK_PART_ARM_LEFT, kArmLeft }, { OK_PART_ARM_RIGHT, kArmRight },
        { OK_PART_HAND_LEFT, kHandLeft }, { OK_PART_HAND_RIGHT, kHandRight }, { OK_PART_LEG_LEFT, kLegLeft },
        { OK_PART_LEG_RIGHT, kLegRight }, { OK_PART_FOOT_LEFT, kFootLeft }, { OK_PART_FOOT_RIGHT, kFootRight },
    };

    inline OkVec3 Sub(const OkVec3& a, const OkVec3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
    inline OkVec3 Add(const OkVec3& a, const OkVec3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
    inline OkVec3 Mul(const OkVec3& a, float s) { return { a.x * s, a.y * s, a.z * s }; }
    inline float Dot(const OkVec3& a, const OkVec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
    inline OkVec3 Cross(const OkVec3& a, const OkVec3& b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
    inline float Len(const OkVec3& a) { return std::sqrt(Dot(a, a)); }
    inline bool Normalise(OkVec3& v) {
        const float l = Len(v);
        if (!(l > 1e-6f)) return false;
        v = Mul(v, 1.0f / l);
        return true;
    }
    inline OkVec3 Pos(const OkJoint& j) { return { j.x, j.y, j.z }; }
    inline void SetPos(OkJoint& j, const OkVec3& p) { j.x = p.x; j.y = p.y; j.z = p.z; }
    inline bool Present(const OkJoint& j) { return j.state != OK_TRACKING_NOT_TRACKED; }
    inline void ClearMotion(OkJoint& j) { j.velocity = { 0, 0, 0 }; j.acceleration = { 0, 0, 0 }; j.speed = 0.0f; }
    //same threshold as SkeletonEstimator::Settings::walkingSpeedMm (350 mm/s)
    const float kWalkingSpeed = 0.35f;
    //joint speed is always the length of the velocity that is handed out, after anchor and freeze
    void UpdateSpeeds(OkSkeleton& s) {
        for (OkJoint& j : s.joints) j.speed = Present(j) ? Len(j.velocity) : 0.0f;
    }

    struct Frame { OkVec3 origin{}, ex{}, ey{}, ez{}; };
    bool TorsoFrame(const OkSkeleton& s, Frame& f) {
        const OkJoint& base = s.joints[OK_JOINT_SPINE_BASE];
        const OkJoint& top = s.joints[OK_JOINT_SPINE_SHOULDER];
        const OkJoint& left = s.joints[OK_JOINT_SHOULDER_LEFT];
        const OkJoint& right = s.joints[OK_JOINT_SHOULDER_RIGHT];
        if (!Present(base) || !Present(top) || !Present(left) || !Present(right)) return false;
        f.origin = Pos(base);
        f.ex = Sub(Pos(left), Pos(right));
        OkVec3 up = Sub(Pos(top), Pos(base));
        if (!Normalise(f.ex) || !Normalise(up)) return false;
        f.ez = Cross(f.ex, up);
        if (!Normalise(f.ez)) return false;
        f.ey = Cross(f.ez, f.ex);
        return true;
    }
    inline OkVec3 ToLocal(const Frame& f, const OkVec3& p) {
        const OkVec3 d = Sub(p, f.origin);
        return { Dot(d, f.ex), Dot(d, f.ey), Dot(d, f.ez) };
    }
    inline OkVec3 FromLocal(const Frame& f, const OkVec3& l) {
        return Add(f.origin, Add(Mul(f.ex, l.x), Add(Mul(f.ey, l.y), Mul(f.ez, l.z))));
    }
}

uint32_t SkeletonPost::PartsToJoints(uint32_t parts) {
    uint32_t joints = 0;
    for (const PartMap& p : kParts) if (parts & p.part) joints |= p.joints;
    return joints;
}

uint32_t SkeletonPost::JointsToParts(uint32_t joints) {
    uint32_t parts = 0;
    for (const PartMap& p : kParts) if ((joints & p.joints) == p.joints) parts |= p.part;
    return parts;
}

SkeletonPost::Rules& SkeletonPost::RulesFor(int personId) {
    if (!hasOwn[personId]) { own[personId] = defaults; hasOwn[personId] = true; }
    return own[personId];
}

const SkeletonPost::Rules& SkeletonPost::RulesForRead(int personId) const {
    return hasOwn[personId] ? own[personId] : defaults;
}

void SkeletonPost::SetAnchor(int personId, uint32_t flags, bool explicitPosition, const OkVec3& position) {
    std::lock_guard<std::mutex> lock(mutex);
    auto set = [&](Rules& r, Runtime* rt) {
        r.anchorFlags = flags;
        r.anchorExplicit = explicitPosition;
        r.anchorPosition = position;
        if (rt) rt->anchorCaptured = false;
    };
    if (personId < 0) {
        set(defaults, nullptr);
        for (int i = 0; i < kMaxPeople; ++i) { if (hasOwn[i]) set(own[i], &runtime[i]); runtime[i].anchorCaptured = false; }
    } else if (personId < kMaxPeople) {
        set(RulesFor(personId), &runtime[personId]);
    }
}

void SkeletonPost::Freeze(int personId, uint32_t jointMask, uint32_t flags) {
    std::lock_guard<std::mutex> lock(mutex);
    auto apply = [&](Rules& r, Runtime* rt) {
        const uint32_t added = jointMask & ~r.frozenJoints;
        const bool flagsChanged = r.frozenJoints != 0 && flags != r.freezeFlags;
        r.frozenJoints |= jointMask;
        r.freezeFlags = flags;
        if (rt) {
            rt->capturedJoints &= ~added;
            if (flagsChanged) rt->capturedJoints = 0;
        }
    };
    if (personId < 0) {
        apply(defaults, nullptr);
        for (int i = 0; i < kMaxPeople; ++i) {
            if (hasOwn[i]) apply(own[i], &runtime[i]);
            runtime[i].capturedJoints &= ~jointMask;
        }
    } else if (personId < kMaxPeople) {
        apply(RulesFor(personId), &runtime[personId]);
    }
}

void SkeletonPost::Unfreeze(int personId, uint32_t jointMask) {
    std::lock_guard<std::mutex> lock(mutex);
    auto clear = [&](Rules& r, Runtime& rt) { r.frozenJoints &= ~jointMask; rt.capturedJoints &= ~jointMask; };
    if (personId < 0) {
        defaults.frozenJoints &= ~jointMask;
        for (int i = 0; i < kMaxPeople; ++i) { if (hasOwn[i]) clear(own[i], runtime[i]); runtime[i].capturedJoints &= ~jointMask; }
    } else if (personId < kMaxPeople) {
        clear(RulesFor(personId), runtime[personId]);
    }
}

uint32_t SkeletonPost::FrozenJoints(int personId) const {
    std::lock_guard<std::mutex> lock(mutex);
    if (personId < 0 || personId >= kMaxPeople) return defaults.frozenJoints;
    return RulesForRead(personId).frozenJoints;
}

void SkeletonPost::Clear() {
    std::lock_guard<std::mutex> lock(mutex);
    defaults = Rules();
    for (int i = 0; i < kMaxPeople; ++i) { own[i] = Rules(); hasOwn[i] = false; runtime[i] = Runtime(); }
}

void SkeletonPost::Apply(OkSkeleton& s, uint64_t frameNumber) {
    const int id = s.personId;
    if (id < 0 || id >= kMaxPeople) return;
    std::lock_guard<std::mutex> lock(mutex);
    const Rules& rules = RulesForRead(id);
    Runtime& rt = runtime[id];
    if (rt.seen && frameNumber > rt.lastFrame + 45) { rt.anchorCaptured = false; rt.capturedJoints = 0; }
    rt.seen = true;
    rt.lastFrame = frameNumber;
    const uint32_t flags = rules.anchorFlags;
    s.anchored = 0;
    if (flags != 0) {
        const OkJoint& baseJoint = s.joints[OK_JOINT_SPINE_BASE];
        if (Present(baseJoint)) {
            const OkVec3 root = Pos(baseJoint);
            const OkVec3 rootVelocity = baseJoint.velocity;
            const OkVec3 rootAcceleration = baseJoint.acceleration;
            if (!rt.anchorCaptured) {
                rt.anchorPosition = rules.anchorExplicit ? rules.anchorPosition : root;
                rt.anchorCaptured = true;
            }
            float cosA = 1.0f, sinA = 0.0f;
            if (flags & OK_ANCHOR_YAW) {
                const OkJoint& l = s.joints[OK_JOINT_SHOULDER_LEFT];
                const OkJoint& r = s.joints[OK_JOINT_SHOULDER_RIGHT];
                if (Present(l) && Present(r)) {
                    const float vx = l.x - r.x, vz = l.z - r.z;
                    const float length = std::sqrt(vx * vx + vz * vz);
                    if (length > 1e-4f) { cosA = vx / length; sinA = vz / length; }
                }
            }
            const OkVec3 target = {
                (flags & OK_ANCHOR_X) ? rt.anchorPosition.x : root.x,
                (flags & OK_ANCHOR_Y) ? rt.anchorPosition.y : root.y,
                (flags & OK_ANCHOR_Z) ? rt.anchorPosition.z : root.z };
            //motion of an anchored joint = motion relative to the spine base (turned like the position), plus whatever the
            //spine base still does on the axes that are NOT anchored. The turn rate of the yaw correction is not added.
            const OkVec3 rootKept = { (flags & OK_ANCHOR_X) ? 0.0f : 1.0f, (flags & OK_ANCHOR_Y) ? 0.0f : 1.0f, (flags & OK_ANCHOR_Z) ? 0.0f : 1.0f };
            auto rebase = [&](const OkVec3& value, const OkVec3& rootValue) {
                OkVec3 d = Sub(value, rootValue);
                if (flags & OK_ANCHOR_YAW) {
                    const float x = d.x * cosA + d.z * sinA;
                    const float z = -d.x * sinA + d.z * cosA;
                    d.x = x; d.z = z;
                }
                return Add(d, { rootValue.x * rootKept.x, rootValue.y * rootKept.y, rootValue.z * rootKept.z });
            };
            for (OkJoint& j : s.joints) {
                OkVec3 d = Sub(Pos(j), root);
                if (flags & OK_ANCHOR_YAW) {
                    const float x = d.x * cosA + d.z * sinA;
                    const float z = -d.x * sinA + d.z * cosA;
                    d.x = x; d.z = z;
                }
                SetPos(j, Add(target, d));
                if (Present(j)) {
                    j.velocity = rebase(j.velocity, rootVelocity);
                    j.acceleration = rebase(j.acceleration, rootAcceleration);
                } else {
                    ClearMotion(j);
                }
            }
            //the body itself: only what is not anchored is left of its velocity
            s.velocity = { s.velocity.x * rootKept.x, s.velocity.y * rootKept.y, s.velocity.z * rootKept.z };
            if (flags & (OK_ANCHOR_X | OK_ANCHOR_Z)) {
                s.speedMetersPerSecond = std::sqrt(s.velocity.x * s.velocity.x + s.velocity.z * s.velocity.z);
                if (s.speedMetersPerSecond <= kWalkingSpeed) s.walking = 0;
            }
            s.anchored = 1;
        }
    }
    for (OkJoint& j : s.joints) j.frozen = 0;
    const uint32_t frozen = rules.frozenJoints;
    if (frozen == 0) { rt.capturedJoints = 0; UpdateSpeeds(s); return; }

    Frame torso{};
    const bool torsoOk = TorsoFrame(s, torso);
    const bool follow = (rules.freezeFlags & OK_FREEZE_FOLLOW_TORSO) != 0 && torsoOk;
    //a frozen joint stands still; one that follows the torso moves with the spine base (turning of the torso is not added)
    const OkJoint& torsoBase = s.joints[OK_JOINT_SPINE_BASE];
    const OkVec3 followVelocity = (follow && Present(torsoBase)) ? torsoBase.velocity : OkVec3{ 0, 0, 0 };
    const OkVec3 followAcceleration = (follow && Present(torsoBase)) ? torsoBase.acceleration : OkVec3{ 0, 0, 0 };
    for (int j = 0; j < OK_JOINT_COUNT; ++j) {
        if (!(frozen & Bit(j)) || (rt.capturedJoints & Bit(j))) continue;
        if (!Present(s.joints[j])) continue;
        rt.snapshot[j] = s.joints[j];
        rt.localValid[j] = torsoOk;
        if (torsoOk) rt.local[j] = ToLocal(torso, Pos(s.joints[j]));
        rt.capturedJoints |= Bit(j);
        if (j == OK_JOINT_HAND_LEFT) rt.leftHand = s.leftHand;
        if (j == OK_JOINT_HAND_RIGHT) rt.rightHand = s.rightHand;
    }

    for (int j = 0; j < OK_JOINT_COUNT; ++j) {
        if (!(frozen & Bit(j)) || !(rt.capturedJoints & Bit(j))) continue;
        OkJoint& out = s.joints[j];
        const OkJoint& snap = rt.snapshot[j];
        if (follow && rt.localValid[j]) SetPos(out, FromLocal(torso, rt.local[j]));
        else SetPos(out, Pos(snap));
        out.confidence = snap.confidence;
        out.state = snap.state;
        out.frozen = 1;
        out.velocity = followVelocity;
        out.acceleration = followAcceleration;
    }
    if ((frozen & Bit(OK_JOINT_HAND_LEFT)) && (rt.capturedJoints & Bit(OK_JOINT_HAND_LEFT))) s.leftHand = rt.leftHand;
    if ((frozen & Bit(OK_JOINT_HAND_RIGHT)) && (rt.capturedJoints & Bit(OK_JOINT_HAND_RIGHT))) s.rightHand = rt.rightHand;
    UpdateSpeeds(s);
}

}
