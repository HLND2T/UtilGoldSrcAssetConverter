#if !defined(IMAGE_DECODER_H)
#    define IMAGE_DECODER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include <cstddef>
#    include <cstdint>
#    include <vector>

namespace GoldSrcAssetConverter
{
//An image decoded to RGBA8: width * height texels, 4 bytes each, rows top to bottom.
struct DecodedImage
{
    std::uint32_t             width{};
    std::uint32_t             height{};
    std::vector<std::uint8_t> texels;
};

//Decodes a TGA, PNG, BMP or JPEG file, whatever its name says, as stb_image reads it. Returns false for another format,
//a damaged or truncated file, or a size beyond GoldSrcRender::MaxTextureDimension; throws std::bad_alloc when the
//texels cannot be allocated.
bool DecodeImage(const std::uint8_t* pFile, std::size_t bytes, DecodedImage& image);
} // namespace GoldSrcAssetConverter

#endif
