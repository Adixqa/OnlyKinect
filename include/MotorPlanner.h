#ifndef MOTORPLANNER_H
#define MOTORPLANNER_H

#include <algorithm>
#include <cmath>

namespace MotorPlanner {
    enum class Priority { Floor, Head };

    inline float ImageShiftWanted(float topMargin, float bottomMargin, bool floorKnown, Priority priority = Priority::Floor) {
        const float wantTop = 0.08f;
        const float wantBottom = floorKnown ? 0.14f : 0.30f;

        float shift = 0.0f;
        if (priority == Priority::Head) {
            if (topMargin < wantTop) {
                shift = wantTop - topMargin;
            } else if (bottomMargin < wantBottom) {
                shift = -(std::min)(wantBottom - bottomMargin, topMargin - wantTop);
            }
        } else {
            if (topMargin < wantTop * 0.5f) {
                shift = wantTop - topMargin;
            } else if (bottomMargin < wantBottom) {
                shift = -(std::min)(wantBottom - bottomMargin, (std::max)(0.0f, topMargin - wantTop));
            } else if (topMargin < wantTop) {
                shift = (std::min)(wantTop - topMargin, bottomMargin - wantBottom);
            }
        }

        if (std::fabs(shift) < 0.03f) return 0.0f;
        return shift;
    }

    inline double TiltChangeDegrees(float imageShift) {
        return std::clamp(static_cast<double>(imageShift) * 18.0, -2.5, 2.5);
    }

    constexpr double floorSearchLowestAngle = -15.0;
    constexpr double floorSearchStepDegrees = 2.0;
}

#endif