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

    constexpr double searchAngles[] = { 0.0, -8.0, -15.0, 8.0, 15.0 };

    inline double IdleAngleDegrees(float cameraHeightMm) {
        const double degrees = std::atan2(900.0 - cameraHeightMm, 2500.0) * 180.0 / 3.14159265358979323846;
        return std::clamp(degrees, -20.0, 20.0);
    }
}

#endif