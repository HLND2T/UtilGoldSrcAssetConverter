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

//Decodes a TGA, PNG, BMP, JPEG or DDS file, whatever its name says, as FreeImage reads it with the flags of GoldSrc's
//texture loader. A DDS file gives its largest mip level; its values above 1, as BC6H holds, become 1. Returns false for
//another format, a file FreeImage does not read, a truncated TGA or DDS file, a size beyond GoldSrcRender::MaxTextureDimension, or when FreeImage
//cannot allocate the texels, which it does not tell from a damaged file; throws std::bad_alloc when image cannot hold
//them.
bool DecodeImage(const std::uint8_t* pFile, std::size_t bytes, DecodedImage& image);
} // namespace GoldSrcAssetConverter

#endif
