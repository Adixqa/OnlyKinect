#include "BodyCutout.h"

#include <algorithm>

BodyCutout::Selection BodyCutout::Selection::People(const int* personIds, int count) {
    Selection s;
    s.kind = Kind::Listed;
    for (int i = 0; personIds != nullptr && i < count; ++i) {
        if (personIds[i] >= 0 && personIds[i] <= 63) s.ids |= 1ull << personIds[i];
    }
    return s;
}

BodyCutout::BodyCutout(std::shared_ptr<const DepthFrame> frameIn, std::shared_ptr<const HumanoidDetector::BodySegmentation> segmentationIn)
    : frame(std::move(frameIn)), segmentation(std::move(segmentationIn)) {
}

bool BodyCutout::HasColor() const {
    return frame && frame->color && frame->color->size() >= static_cast<size_t>(frame->width) * frame->height * 3;
}

bool BodyCutout::HasSegmentation() const {
    return frame && segmentation && segmentation->width == frame->width && segmentation->height == frame->height &&
           segmentation->owner.size() >= static_cast<size_t>(frame->width) * frame->height;
}

int BodyCutout::CountPixels(int personId) const {
    if (!HasSegmentation() || personId < 0 || personId > 63) return 0;
    const uint8_t code = static_cast<uint8_t>(personId + 1);
    return static_cast<int>(std::count(segmentation->owner.begin(), segmentation->owner.end(), code));
}

bool BodyCutout::Keeps(const Region& region, size_t pixelIndex) const {
    if (!region.masked) return true;
    const uint8_t owner = segmentation->owner[pixelIndex];
    if (owner == 0) return false;
    if (region.selection.kind == Selection::Kind::Everybody) return true;
    const int id = owner - 1;
    return id <= 63 && ((region.selection.ids >> id) & 1ull) != 0;
}

bool BodyCutout::FindRegion(const Selection& selection, int flags, Region& region) const {
    region = Region();
    region.selection = selection;
    if (!frame || frame->width <= 0 || frame->height <= 0) return false;
    const int W = frame->width, H = frame->height;
    region.width = W;
    region.height = H;
    if (selection.kind == Selection::Kind::Whole) return true;
    if (!HasSegmentation()) return false;
    region.masked = true;
    if (!(flags & Crop)) return true;

    int minX = W, minY = H, maxX = -1, maxY = -1;
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            if (!Keeps(region, static_cast<size_t>(y) * W + x)) continue;
            minX = std::min(minX, x); maxX = std::max(maxX, x);
            minY = std::min(minY, y); maxY = std::max(maxY, y);
        }
    }
    if (maxX < 0) { region.width = 0; region.height = 0; return true; }
    const int margin = 6;
    region.x = std::max(0, minX - margin);
    region.y = std::max(0, minY - margin);
    region.width = std::min(W - 1, maxX + margin) - region.x + 1;
    region.height = std::min(H - 1, maxY + margin) - region.y + 1;
    return true;
}

std::vector<uint16_t> BodyCutout::Depth(const Selection& selection, int flags, Region& region) const {
    std::vector<uint16_t> pixels;
    if (!FindRegion(selection, flags, region)) return pixels;
    const int W = frame->width;
    pixels.assign(static_cast<size_t>(region.width) * region.height, 0);
    for (int y = 0; y < region.height; ++y) {
        for (int x = 0; x < region.width; ++x) {
            const size_t source = static_cast<size_t>(region.y + y) * W + (region.x + x);
            const float d = frame->data[source];
            if (d > 0.0f && Keeps(region, source)) pixels[static_cast<size_t>(y) * region.width + x] = static_cast<uint16_t>(std::min(d, 65535.0f));
        }
    }
    return pixels;
}

std::vector<uint8_t> BodyCutout::BodyIndex() const {
    std::vector<uint8_t> pixels;
    if (!HasSegmentation()) return pixels;
    const size_t n = static_cast<size_t>(frame->width) * frame->height;
    pixels.resize(n);
    for (size_t i = 0; i < n; ++i) {
        const uint8_t owner = segmentation->owner[i];
        pixels[i] = owner == 0 ? 255 : static_cast<uint8_t>(owner - 1);
    }
    return pixels;
}

std::vector<uint8_t> BodyCutout::Color(const Selection& selection, int flags, int channels, Region& region) const {
    std::vector<uint8_t> pixels;
    if (channels != 3 && channels != 4) return pixels;
    if (!FindRegion(selection, flags, region) || !HasColor()) return pixels;
    const int W = frame->width;
    const std::vector<uint8_t>& color = *frame->color;
    pixels.assign(static_cast<size_t>(region.width) * region.height * channels, 0);
    for (int y = 0; y < region.height; ++y) {
        for (int x = 0; x < region.width; ++x) {
            const size_t source = static_cast<size_t>(region.y + y) * W + (region.x + x);
            uint8_t* out = &pixels[(static_cast<size_t>(y) * region.width + x) * channels];
            const bool keep = Keeps(region, source);
            if (keep) { out[0] = color[source * 3]; out[1] = color[source * 3 + 1]; out[2] = color[source * 3 + 2]; }
            if (channels == 4) out[3] = (keep || (flags & KeepAlpha) || !region.masked) ? 255 : 0;
        }
    }
    return pixels;
}

std::vector<uint8_t> BodyCutout::TakePhoto(PhotoFormat format, const Selection& selection, int flags, Region& region) const {
    const bool masked = selection.kind != Selection::Kind::Whole;
    const int channels = (format == PhotoFormat::RawRgba || (format == PhotoFormat::Png && masked)) ? 4 : 3;
    const std::vector<uint8_t> pixels = Color(selection, flags, channels, region);
    if (pixels.empty() || region.width <= 0 || region.height <= 0) return std::vector<uint8_t>();
    return Photo::Encode(format, pixels.data(), region.width, region.height, channels);
}
