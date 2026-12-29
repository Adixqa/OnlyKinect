#ifndef LIMBMEMORY_H
#define LIMBMEMORY_H

#include <array>
#include <vector>

struct LimbMemory {
    struct Vec {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    struct Limb {
        bool valid = false;
        Vec upper;
        Vec lower;
        Vec upperRate;
        Vec lowerRate;
        int unexplainedFrames = 0;
        int hiddenFrames = 0;
    };

    std::array<Limb, 4> limbs;

    std::vector<float> torsoFront;
    std::vector<unsigned char> torsoSeen;

    int lastFrame = -1000;
    int mirroredFrames[2] = { 0, 0 };
};

#endif
