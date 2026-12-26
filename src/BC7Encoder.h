#if !defined(BC7_ENCODER_H)
#    define BC7_ENCODER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "CompressedDDS.h"
#    include "ImageDecoder.h"

#    include <cstdint>
#    include <vector>

namespace GoldSrcAssetConverter
{
//How EncodeBC7DDS encodes an image: how its values are read, whether it gets mip levels, and whether it is drawn alpha
//tested, which its mip levels keep the holes for (see MakeSmallerMipLevels).
struct BC7EncodeOptions
{
    TextureEncoding encoding{TextureEncoding::SRGB};
    bool            bMipmapped{};
    bool            bMasked{};
};

//Whether an image is encoded: its size is a multiple of the blocks', which graphics APIs ask for, and it is large
//enough for the memory saved to be worth a file.
bool IsBC7EncodedSize(std::uint32_t width, std::uint32_t height);

//Encodes image, whose size IsBC7EncodedSize allows, as a DDS file of BC7 blocks. The file is the same on every platform.
//Safe to call from several threads, on which the caller may convert several models: one image takes one thread.
std::vector<std::uint8_t> EncodeBC7DDS(const DecodedImage& image, const BC7EncodeOptions& options);
} // namespace GoldSrcAssetConverter

#endif
