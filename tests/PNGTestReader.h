#if !defined(PNG_TEST_READER_H)
#    define PNG_TEST_READER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "ImageDecoder.h"

#    include <cstddef>
#    include <cstdint>
#    include <cstring>
#    include <vector>

//Reading back the PNG images the converter wrote.
namespace GoldSrcConverterTest
{
constexpr std::uint8_t s_PNGSignature[]       = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
constexpr std::size_t  s_PNGColorTypeOffset   = 25;
constexpr std::uint8_t s_PNGColorTypeGray     = 0;
constexpr std::uint8_t s_PNGColorTypeRGB      = 2;
constexpr std::uint8_t s_PNGColorTypeRGBAlpha = 6;
constexpr int          s_PNGGrayChannels      = 1;
constexpr int          s_PNGRGBChannels       = 3;
constexpr int          s_PNGRGBAChannels      = 4;
constexpr std::size_t  s_DecodedImageChannels = 4;

//A decoded PNG image: the channels its file stores, 0 when it is no PNG file of 8-bit gray, RGB or RGBA texels, and its
//texels with the channels asked for.
struct TestPNG
{
    int                       width{};
    int                       height{};
    int                       storedChannels{};
    std::vector<std::uint8_t> texels;
};

inline int ReadPNGChannels(const std::uint8_t* pFile, std::size_t bytes)
{
    if (bytes <= s_PNGColorTypeOffset || std::memcmp(pFile, s_PNGSignature, sizeof(s_PNGSignature)))
        return 0;

    switch (pFile[s_PNGColorTypeOffset])
    {
        case s_PNGColorTypeGray: return s_PNGGrayChannels;
        case s_PNGColorTypeRGB: return s_PNGRGBChannels;
        case s_PNGColorTypeRGBAlpha: return s_PNGRGBAChannels;
        default: return 0;
    }
}

//Decodes a PNG file, keeping the first channels channels of its RGBA texels.
inline TestPNG DecodeTestPNG(const std::uint8_t* pFile, std::size_t bytes, std::size_t channels = s_DecodedImageChannels)
{
    TestPNG png;

    GoldSrcAssetConverter::DecodedImage image;
    const auto                          storedChannels = ReadPNGChannels(pFile, bytes);

    if (!storedChannels || !GoldSrcAssetConverter::DecodeImage(pFile, bytes, image))
        return png;

    png.width          = static_cast<int>(image.width);
    png.height         = static_cast<int>(image.height);
    png.storedChannels = storedChannels;

    for (std::size_t i = 0; i < image.texels.size(); i += s_DecodedImageChannels)
        png.texels.insert(png.texels.end(), image.texels.begin() + i, image.texels.begin() + i + channels);

    return png;
}
} // namespace GoldSrcConverterTest

#endif
