#ifndef ONLYKINECT_SKELETONPOST_H
#define ONLYKINECT_SKELETONPOST_H

#include "OnlyKinect.h"

#include <cstdint>
#include <mutex>

namespace ok {
class SkeletonPost {
public:
    static constexpr int kMaxPeople = OK_MAX_PERSON_ID + 1;

    static uint32_t PartsToJoints(uint32_t parts);
    static uint32_t JointsToParts(uint32_t joints);
    void SetAnchor(int personId, uint32_t flags, bool explicitPosition, const OkVec3& position);
    void Freeze(int personId, uint32_t jointMask, uint32_t flags);
    void Unfreeze(int personId, uint32_t jointMask);
    uint32_t FrozenJoints(int personId) const;
    void Clear();
    void Apply(OkSkeleton& s, uint64_t frameNumber);

private:
    struct Rules {
        uint32_t anchorFlags = 0;
        bool anchorExplicit = false;
        OkVec3 anchorPosition = { 0, 0, 0 };
        uint32_t frozenJoints = 0;
        uint32_t freezeFlags = 0;
    };
    struct Runtime {
        bool anchorCaptured = false;
        OkVec3 anchorPosition = { 0, 0, 0 };
        uint32_t capturedJoints = 0;
        OkJoint snapshot[OK_JOINT_COUNT];
        OkVec3 local[OK_JOINT_COUNT];
        bool localValid[OK_JOINT_COUNT] = {};
        OkHand leftHand, rightHand;
        uint64_t lastFrame = 0;
        bool seen = false;
    };

    Rules& RulesFor(int personId);
    const Rules& RulesForRead(int personId) const;

    mutable std::mutex mutex;
    Rules defaults;
    Rules own[kMaxPeople];
    bool hasOwn[kMaxPeople] = {};
    Runtime runtime[kMaxPeople];
};

}

#endif
