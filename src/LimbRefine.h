#ifndef LIMBREFINE_H
#define LIMBREFINE_H


#include "LimbMemory.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace limbrefine {

using Vec = LimbMemory::Vec;

inline Vec Add(const Vec& a, const Vec& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
inline Vec Sub(const Vec& a, const Vec& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
inline Vec Mul(const Vec& a, float s) { return { a.x * s, a.y * s, a.z * s }; }
inline float Dot(const Vec& a, const Vec& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline float Len(const Vec& a) { return std::sqrt(Dot(a, a)); }

inline Vec Unit(const Vec& a, const Vec& fallback) {
    const float length = Len(a);
    return length > 1e-4f ? Mul(a, 1.0f / length) : fallback;
}

inline float SegmentDistance(const Vec& p, const Vec& a, const Vec& b, float& along) {
    const Vec ab = Sub(b, a);
    along = std::clamp(Dot(Sub(p, a), ab) / std::max(1.0f, Dot(ab, ab)), 0.0f, 1.0f);
    return Len(Sub(p, Add(a, Mul(ab, along))));
}

struct Shape {
    Vec root;
    float length1 = 0.0f;
    float length2 = 0.0f;
    float radius1 = 0.0f;
    float radius2 = 0.0f;
};

struct Pose {
    Vec root, middle, tip;
};

inline Pose PoseOf(const Shape& shape, const Vec& upper, const Vec& lower) {
    Pose pose;
    pose.root = shape.root;
    pose.middle = Add(shape.root, Mul(upper, shape.length1));
    pose.tip = Add(pose.middle, Mul(lower, shape.length2));
    return pose;
}

inline float LimbDistance(const Vec& p, const Shape& shape, const Pose& pose, int& segment, float& along) {
    float u1 = 0.0f, u2 = 0.0f;
    const float d1 = SegmentDistance(Add(p, { 0.0f, 0.0f, 0.6f * shape.radius1 }), pose.root, pose.middle, u1) - shape.radius1;
    const float d2 = SegmentDistance(Add(p, { 0.0f, 0.0f, 0.6f * shape.radius2 }), pose.middle, pose.tip, u2) - shape.radius2;
    segment = d2 < d1 ? 1 : 0;
    along = segment == 1 ? u2 : u1;
    return std::max(0.0f, std::min(d1, d2));
}

constexpr float CellMm = 40.0f;
constexpr int Columns = 26;
constexpr int Rows = 64;

inline int TorsoCell(const Vec& p, float neckHeight) {
    const int column = static_cast<int>(std::floor(p.x / CellMm)) + Columns / 2;
    const int row = static_cast<int>(std::floor((neckHeight - p.y) / CellMm)) + 8;
    if (column < 0 || column >= Columns || row < 0 || row >= Rows) return -1;
    return row * Columns + column;
}

enum class Kind : uint8_t { Head, Torso, Arm, Leg, None };

struct Point {
    Vec position;
    Kind kind = Kind::None;
    int side = 0;
    bool upper = true;
    int limb = -1;
    int segment = 0;
};

struct Body {
    float heightMm = 1700.0f;
    bool headKnown = false;
    Vec head;
    float shoulderHeight = 0.0f;
    float hipHeight = 0.0f;
    float shoulderHalfSpan = 0.0f;
    float hipHalfSpan = 0.0f;
    float upperArm = 0.0f, lowerArm = 0.0f, upperLeg = 0.0f, lowerLeg = 0.0f;
};

template <typename Occluded>
void Refine(LimbMemory& memory, std::vector<Point>& points, const Body& body, int frameNumber, Occluded occluded) {
    const float H = body.heightMm;
    if (frameNumber - memory.lastFrame > 15) memory = LimbMemory();
    memory.lastFrame = frameNumber;
    if (memory.torsoFront.empty()) {
        memory.torsoFront.assign(Columns * Rows, 0.0f);
        memory.torsoSeen.assign(Columns * Rows, 0);
    }

    float drop = 0.0f;
    if (body.headKnown) drop = std::clamp(body.head.y - 0.935f * H, -0.35f * H, 0.03f * H);
    const float neckHeight = 0.87f * H + drop;

    Shape shapes[4];
    for (int i = 0; i < 4; ++i) {
        const bool arm = i < 2;
        const float sign = (i % 2) == 0 ? -1.0f : 1.0f;
        Shape& s = shapes[i];
        s.root = arm ? Vec{ sign * body.shoulderHalfSpan, body.shoulderHeight + drop, 40.0f }
                     : Vec{ sign * body.hipHalfSpan, body.hipHeight + drop, 40.0f };
        s.length1 = arm ? body.upperArm : body.upperLeg;
        s.length2 = arm ? body.lowerArm : body.lowerLeg;
        s.radius1 = (arm ? 0.027f : 0.042f) * H;
        s.radius2 = (arm ? 0.022f : 0.032f) * H;
    }

    Pose poses[4];
    Vec upper[4], lower[4];
    float speed[4] = { 0, 0, 0, 0 };
    for (int i = 0; i < 4; ++i) {
        const LimbMemory::Limb& limb = memory.limbs[i];
        if (!limb.valid) continue;
        upper[i] = Unit(Add(limb.upper, limb.upperRate), limb.upper);
        lower[i] = Unit(Add(limb.lower, limb.lowerRate), limb.lower);
        poses[i] = PoseOf(shapes[i], upper[i], lower[i]);
        speed[i] = std::min(200.0f, Len(limb.upperRate) * (shapes[i].length1 + shapes[i].length2) +
                                    Len(limb.lowerRate) * shapes[i].length2);
    }

    auto torsoCost = [&](const Point& p) {
        const float halfWidth = 0.125f * H;
        const bool insideHeight = p.position.y > body.hipHeight + drop - 0.04f * H && p.position.y < neckHeight + 0.01f * H;
        if (!insideHeight || std::fabs(p.position.x) > halfWidth) return 200.0f;
        const int cell = TorsoCell(p.position, neckHeight);
        if (cell >= 0 && memory.torsoSeen[cell] >= 3) return std::fabs(p.position.z - memory.torsoFront[cell]);
        const float outside = std::max(0.0f, std::fabs(p.position.x) - 0.095f * H);
        return std::max(0.0f, std::fabs(p.position.z) - 60.0f) + outside + 25.0f;
    };

    int counts[4][2];
    auto assign = [&]() {
        for (int i = 0; i < 4; ++i) counts[i][0] = counts[i][1] = 0;
        for (Point& p : points) {
            p.limb = -1;
            if (p.kind == Kind::None) continue;
            float best = 1e9f;
            int bestLimb = -1, bestSegment = 0;
            float bestPlain = 1e9f;
            for (int i = 0; i < 4; ++i) {
                if (!memory.limbs[i].valid) continue;
                int segment = 0;
                float along = 0.0f;
                const float d = LimbDistance(p.position, shapes[i], poses[i], segment, along);
                const float gate = 70.0f + 0.8f * speed[i];
                if (d > gate) continue;
                const bool otherKind = (i < 2 && p.kind == Kind::Leg) || (i >= 2 && p.kind == Kind::Arm);
                const float score = d - 0.1f * std::min(speed[i], 100.0f) + (otherKind ? 8.0f : 0.0f);
                if (score < best) { best = score; bestPlain = d; bestLimb = i; bestSegment = segment; }
            }
            if (bestLimb < 0) continue;
            if (p.kind == Kind::Torso) {
                const float trunk = torsoCost(p);
                if (trunk <= bestPlain + 18.0f) continue;
            } else if (p.kind == Kind::Head) {
                if (!body.headKnown) continue;
                if (p.position.z > body.head.z - 0.09f * 1000.0f || bestPlain > 40.0f) continue;
            }
            p.limb = bestLimb;
            p.segment = bestSegment;
            ++counts[bestLimb][bestSegment];
        }
    };

    for (int iteration = 0; iteration < 3; ++iteration) {
        assign();
        for (int i = 0; i < 4; ++i) {
            if (!memory.limbs[i].valid) continue;
            const Shape& s = shapes[i];
            for (int segment = 0; segment < 2; ++segment) {
                if (counts[i][segment] < 6) continue;
                const Vec from = segment == 0 ? poses[i].root : poses[i].middle;
                const float radius = segment == 0 ? s.radius1 : s.radius2;
                const float length = segment == 0 ? s.length1 : s.length2;
                Vec sum;
                for (const Point& p : points) {
                    if (p.limb != i || p.segment != segment) continue;
                    const Vec axisPoint = Add(p.position, { 0.0f, 0.0f, 0.6f * radius });
                    const Vec offset = Sub(axisPoint, from);
                    const float u = std::clamp(Len(offset) / length, 0.0f, 1.0f);
                    sum = Add(sum, Mul(offset, u));
                }
                Vec& direction = segment == 0 ? upper[i] : lower[i];
                direction = Unit(Add(Mul(direction, 0.25f), Mul(Unit(sum, direction), 0.75f)), direction);
                poses[i] = PoseOf(s, upper[i], lower[i]);
            }
        }
    }
    assign();

    for (int pair = 0; pair < 2; ++pair) {
        const int l = pair * 2, r = l + 1;
        const bool mirrored = memory.limbs[l].valid && memory.limbs[r].valid &&
                              poses[l].middle.x > 0.06f * H && poses[r].middle.x < -0.06f * H;
        memory.mirroredFrames[pair] = mirrored ? memory.mirroredFrames[pair] + 1 : 0;
        if (memory.mirroredFrames[pair] <= 10) continue;
        std::swap(memory.limbs[l], memory.limbs[r]);
        std::swap(upper[l], upper[r]);
        std::swap(lower[l], lower[r]);
        std::swap(poses[l], poses[r]);
        std::swap(counts[l][0], counts[r][0]);
        std::swap(counts[l][1], counts[r][1]);
        for (Point& p : points) if (p.limb == l || p.limb == r) p.limb = l + r - p.limb;
        memory.mirroredFrames[pair] = 0;
    }

    for (int i = 0; i < 4; ++i) {
        LimbMemory::Limb& limb = memory.limbs[i];
        if (!limb.valid) continue;
        const bool seen = counts[i][0] + counts[i][1] >= 8;
        if (seen) {
            limb.upperRate = Add(Mul(limb.upperRate, 0.4f), Mul(Sub(upper[i], limb.upper), 0.6f));
            limb.lowerRate = Add(Mul(limb.lowerRate, 0.4f), Mul(Sub(lower[i], limb.lower), 0.6f));
            limb.unexplainedFrames = 0;
            limb.hiddenFrames = 0;
        } else {
            limb.upperRate = Mul(limb.upperRate, 0.8f);
            limb.lowerRate = Mul(limb.lowerRate, 0.8f);
            int covered = 0, total = 0;
            for (int segment = 0; segment < 2; ++segment) {
                const Vec a = segment == 0 ? poses[i].root : poses[i].middle;
                const Vec b = segment == 0 ? poses[i].middle : poses[i].tip;
                const float radius = segment == 0 ? shapes[i].radius1 : shapes[i].radius2;
                for (int k = 1; k <= 4; ++k) {
                    Vec sample = Add(a, Mul(Sub(b, a), 0.25f * k));
                    sample.z -= radius;
                    ++total;
                    if (occluded(sample, 35.0f)) ++covered;
                }
            }
            if (covered * 2 >= total) ++limb.hiddenFrames;
            else ++limb.unexplainedFrames;
            if (limb.unexplainedFrames > 8 || limb.hiddenFrames > 90) limb.valid = false;
        }
        limb.upper = upper[i];
        limb.lower = lower[i];
    }

    for (int i = 0; i < 4; ++i) {
        LimbMemory::Limb& limb = memory.limbs[i];
        if (limb.valid) continue;
        const Kind kind = i < 2 ? Kind::Arm : Kind::Leg;
        const int side = i % 2;
        const Shape& s = shapes[i];
        Vec sum[2];
        int n[2] = { 0, 0 };
        int clear = 0;
        for (const Point& p : points) {
            if (p.kind != kind || p.side != side || p.limb >= 0) continue;
            const int segment = p.upper ? 0 : 1;
            sum[segment] = Add(sum[segment], p.position);
            ++n[segment];
            if (kind == Kind::Leg || std::fabs(p.position.x) > 0.135f * H) ++clear;
        }
        const int total = n[0] + n[1];
        if (total < 25 || n[0] < 6 || clear * 2 < total) continue;
        const Vec back = { 0.0f, 0.0f, 0.6f * s.radius1 };
        const Vec mean0 = Add(Mul(sum[0], 1.0f / n[0]), back);
        limb = LimbMemory::Limb();
        limb.valid = true;
        limb.upper = Unit(Sub(mean0, s.root), { 0.0f, -1.0f, 0.0f });
        const Vec middle = Add(s.root, Mul(limb.upper, s.length1));
        limb.lower = n[1] >= 6 ? Unit(Sub(Add(Mul(sum[1], 1.0f / n[1]), back), middle), limb.upper) : limb.upper;
    }

    for (const Point& p : points) {
        if (p.kind != Kind::Torso || p.limb >= 0 || std::fabs(p.position.z) > 220.0f) continue;
        const int cell = TorsoCell(p.position, neckHeight);
        if (cell < 0) continue;
        bool nearArm = false;
        for (int i = 0; i < 2 && !nearArm; ++i) {
            if (!memory.limbs[i].valid) continue;
            int segment = 0;
            float along = 0.0f;
            nearArm = LimbDistance(p.position, shapes[i], poses[i], segment, along) < 50.0f &&
                      !(segment == 0 && along < 0.25f);
        }
        const bool armsKnown = memory.limbs[0].valid && memory.limbs[1].valid;
        if (nearArm || (!armsKnown && std::fabs(p.position.x) > 0.075f * H)) continue;
        float& front = memory.torsoFront[cell];
        unsigned char& seen = memory.torsoSeen[cell];
        front = seen == 0 ? p.position.z : front + 0.1f * (p.position.z - front);
        if (seen < 250) ++seen;
    }
}

}

#endif
