#ifndef ONLYKINECT_PHOTO_H
#define ONLYKINECT_PHOTO_H

#include <cstdint>
#include <vector>

enum class PhotoFormat {
    Png = 0,        
    Bmp = 1,        
    RawRgb = 2,     
    RawRgba = 3     
};

class Photo {
    public:
        static std::vector<uint8_t> Encode(PhotoFormat format, const uint8_t* pixels, int width, int height, int channels);

        static std::vector<uint8_t> EncodePng(const uint8_t* pixels, int width, int height, int channels);
        static std::vector<uint8_t> EncodeBmp(const uint8_t* pixels, int width, int height, int channels);
};

#endif