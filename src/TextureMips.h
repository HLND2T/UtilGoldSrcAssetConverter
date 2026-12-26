#if !defined(TEXTURE_MIPS_H)
#    define TEXTURE_MIPS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "CompressedDDS.h"
#    include "ImageDecoder.h"

#    include <vector>

namespace GoldSrcAssetConverter
{
//The alpha from which a texel of a masked texture passes the alpha test (glTF's alphaCutoff of 0.5).
constexpr std::uint8_t MaskedAlphaMin = 128;

//Makes the mip levels of image below its own, each half the size of the one before, rounded down, to 1 by 1: every
//texel is the average of the area it covers, of linear values for the colors of an sRGB image. The alpha of a masked
//image is scaled level by level so that as large a part of the level passes the alpha test as of the image: averaging
//alone thins out or closes its holes with distance. The levels are the same on every platform.
std::vector<DecodedImage> MakeSmallerMipLevels(const DecodedImage& image, TextureEncoding encoding, bool bMasked);
} // namespace GoldSrcAssetConverter

#endif
