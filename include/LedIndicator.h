#ifndef LEDINDICATOR_H
#define LEDINDICATOR_H

#include <chrono>

class LedIndicator {
    public:
        enum class Hardware { Off, Green, Red, Yellow, BlinkGreen, BlinkRedYellow };
        enum class Pattern { Idle, Ok, LightBad, QualityDropped, FloorNotFound, FloorSearching, DepthInvalid, MotorStuck };

        struct Status {
            bool inUse = false;
            bool motorStuck = false;
            bool depthMostlyInvalid = false;
            bool floorSearching = false;
            bool floorMissing = false;
            bool qualityDropped = false;
            bool colourLightBad = false;
        };

        static Pattern Choose(const Status& status);
        static Hardware Show(Pattern pattern, std::chrono::steady_clock::time_point now);
        static const char* Name(Pattern pattern);

        bool Next(const Status& status, std::chrono::steady_clock::time_point now, Hardware& out, int minGapMs = 120);
        void Forget() { haveSent = false; }

        class Debounce {
            public:
                bool Update(bool raw, std::chrono::steady_clock::time_point now, int onMs, int offMs);
            private:
                bool state = false;
                bool pending = false;
                std::chrono::steady_clock::time_point since{};
        };

    private:
        bool haveSent = false;
        Hardware lastSent = Hardware::Off;
        std::chrono::steady_clock::time_point lastSentTime{};
};

#endif
