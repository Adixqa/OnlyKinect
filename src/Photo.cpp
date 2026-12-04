#include "Photo.h"

#include <algorithm>
#include <array>

namespace {
    const std::array<uint32_t, 256>& CrcTable() {
        static const std::array<uint32_t, 256> table = [] {
            std::array<uint32_t, 256> t{};
            for (uint32_t n = 0; n < 256; ++n) {
                uint32_t c = n;
                for (int k = 0; k < 8; ++k) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
                t[n] = c;
            }
            return t;
        }();
        return table;
    }

    uint32_t Crc32(const uint8_t* data, size_t size, uint32_t crc = 0xFFFFFFFFu) {
        const auto& table = CrcTable();
        for (size_t i = 0; i < size; ++i) crc = table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
        return crc;
    }

    void PutBE32(std::vector<uint8_t>& out, uint32_t v) {
        out.push_back(static_cast<uint8_t>(v >> 24)); out.push_back(static_cast<uint8_t>(v >> 16));
        out.push_back(static_cast<uint8_t>(v >> 8)); out.push_back(static_cast<uint8_t>(v));
    }
    void PutLE16(std::vector<uint8_t>& out, uint32_t v) { out.push_back(static_cast<uint8_t>(v)); out.push_back(static_cast<uint8_t>(v >> 8)); }
    void PutLE32(std::vector<uint8_t>& out, uint32_t v) { PutLE16(out, v & 0xFFFF); PutLE16(out, v >> 16); }

    void PutChunk(std::vector<uint8_t>& out, const char type[4], const std::vector<uint8_t>& data) {
        PutBE32(out, static_cast<uint32_t>(data.size()));
        const size_t start = out.size();
        out.insert(out.end(), type, type + 4);
        out.insert(out.end(), data.begin(), data.end());
        const uint32_t crc = Crc32(out.data() + start, out.size() - start) ^ 0xFFFFFFFFu;
        PutBE32(out, crc);
    }
}

std::vector<uint8_t> Photo::EncodePng(const uint8_t* pixels, int width, int height, int channels) {
    std::vector<uint8_t> out;
    if (pixels == nullptr || width <= 0 || height <= 0 || (channels != 3 && channels != 4)) return out;
    const size_t rowBytes = static_cast<size_t>(width) * channels;
    std::vector<uint8_t> raw;
    raw.reserve((rowBytes + 1) * height);
    for (int y = 0; y < height; ++y) {
        raw.push_back(0);
        raw.insert(raw.end(), pixels + rowBytes * y, pixels + rowBytes * (y + 1));
    }
    std::vector<uint8_t> z;
    z.reserve(raw.size() + raw.size() / 65535 * 5 + 16);
    z.push_back(0x78); z.push_back(0x01);
    size_t offset = 0;
    do {
        const size_t block = std::min<size_t>(65535, raw.size() - offset);
        const bool last = offset + block >= raw.size();
        z.push_back(last ? 1 : 0);
        PutLE16(z, static_cast<uint32_t>(block));
        PutLE16(z, static_cast<uint32_t>(~block & 0xFFFF));
        z.insert(z.end(), raw.begin() + static_cast<long>(offset), raw.begin() + static_cast<long>(offset + block));
        offset += block;
    } while (offset < raw.size());
    uint32_t a = 1, b = 0;
    for (uint8_t v : raw) { a = (a + v) % 65521u; b = (b + a) % 65521u; }
    PutBE32(z, (b << 16) | a);

    static const uint8_t signature[8] = { 0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A };
    out.insert(out.end(), signature, signature + 8);
    std::vector<uint8_t> header;
    PutBE32(header, static_cast<uint32_t>(width));
    PutBE32(header, static_cast<uint32_t>(height));
    header.push_back(8);
    header.push_back(channels == 4 ? 6 : 2);
    header.push_back(0); header.push_back(0); header.push_back(0);
    PutChunk(out, "IHDR", header);
    PutChunk(out, "IDAT", z);
    PutChunk(out, "IEND", std::vector<uint8_t>());
    return out;
}

std::vector<uint8_t> Photo::EncodeBmp(const uint8_t* pixels, int width, int height, int channels) {
    std::vector<uint8_t> out;
    if (pixels == nullptr || width <= 0 || height <= 0 || (channels != 3 && channels != 4)) return out;
    const size_t rowBytes = (static_cast<size_t>(width) * 3 + 3) & ~static_cast<size_t>(3);
    const size_t imageBytes = rowBytes * height;
    out.reserve(54 + imageBytes);
    out.push_back('B'); out.push_back('M');
    PutLE32(out, static_cast<uint32_t>(54 + imageBytes));
    PutLE32(out, 0);
    PutLE32(out, 54);
    PutLE32(out, 40);
    PutLE32(out, static_cast<uint32_t>(width));
    PutLE32(out, static_cast<uint32_t>(height));
    PutLE16(out, 1);
    PutLE16(out, 24);
    PutLE32(out, 0);
    PutLE32(out, static_cast<uint32_t>(imageBytes));
    PutLE32(out, 2835); PutLE32(out, 2835);
    PutLE32(out, 0); PutLE32(out, 0);
    for (int y = height - 1; y >= 0; --y) {
        size_t written = 0;
        for (int x = 0; x < width; ++x) {
            const uint8_t* p = pixels + (static_cast<size_t>(y) * width + x) * channels;
            out.push_back(p[2]); out.push_back(p[1]); out.push_back(p[0]);
            written += 3;
        }
        while (written < rowBytes) { out.push_back(0); ++written; }
    }
    return out;
}

std::vector<uint8_t> Photo::Encode(PhotoFormat format, const uint8_t* pixels, int width, int height, int channels) {
    std::vector<uint8_t> none;
    if (pixels == nullptr || width <= 0 || height <= 0 || (channels != 3 && channels != 4)) return none;
    auto convert = [&](int wanted) {
        std::vector<uint8_t> out(static_cast<size_t>(width) * height * wanted);
        for (size_t i = 0, n = static_cast<size_t>(width) * height; i < n; ++i) {
            for (int c = 0; c < 3; ++c) out[i * wanted + c] = pixels[i * channels + c];
            if (wanted == 4) out[i * 4 + 3] = channels == 4 ? pixels[i * 4 + 3] : 255;
        }
        return out;
    };
    switch (format) {
        case PhotoFormat::Png: return EncodePng(pixels, width, height, channels);
        case PhotoFormat::Bmp: return EncodeBmp(pixels, width, height, channels);
        case PhotoFormat::RawRgb: return channels == 3 ? std::vector<uint8_t>(pixels, pixels + static_cast<size_t>(width) * height * 3) : convert(3);
        case PhotoFormat::RawRgba: return channels == 4 ? std::vector<uint8_t>(pixels, pixels + static_cast<size_t>(width) * height * 4) : convert(4);
    }
    return none;
}
