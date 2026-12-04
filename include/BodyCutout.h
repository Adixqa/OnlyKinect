#ifndef BODYCUTOUT_H
#define BODYCUTOUT_H

#include "HumanoidDetector.h"
#include "KinectFrames.h"
#include "Photo.h"

#include <cstdint>
#include <memory>
#include <vector>

class BodyCutout {
    public:
        enum Flags {
            Crop = 1,
            KeepAlpha = 2
        };

        struct Selection {
            enum class Kind { Whole, Everybody, Listed };
            Kind kind = Kind::Whole;
            uint64_t ids = 0;

            static Selection Whole() { return Selection(); }
            static Selection Everybody() { Selection s; s.kind = Kind::Everybody; return s; }
            static Selection People(const int* personIds, int count);
        };

        struct Region {
            int x = 0, y = 0, width = 0, height = 0;
            bool masked = false;
            Selection selection;
        };

        BodyCutout(std::shared_ptr<const DepthFrame> frame, std::shared_ptr<const HumanoidDetector::BodySegmentation> segmentation);

        int GetWidth() const { return frame ? frame->width : 0; }
        int GetHeight() const { return frame ? frame->height : 0; }
        bool HasColor() const;
        bool HasSegmentation() const;

        int CountPixels(int personId) const;
        bool FindRegion(const Selection& selection, int flags, Region& region) const;

        std::vector<uint16_t> Depth(const Selection& selection, int flags, Region& region) const;
        std::vector<uint8_t> BodyIndex() const;
        std::vector<uint8_t> Color(const Selection& selection, int flags, int channels, Region& region) const;

        std::vector<uint8_t> TakePhoto(PhotoFormat format, const Selection& selection, int flags, Region& region) const;

    private:
        std::shared_ptr<const DepthFrame> frame;
        std::shared_ptr<const HumanoidDetector::BodySegmentation> segmentation;

        bool Keeps(const Region& region, size_t pixelIndex) const;
};

#endif
