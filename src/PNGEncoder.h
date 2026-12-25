#if !defined(PNG_ENCODER_H)
#    define PNG_ENCODER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include <cstdint>
#    include <vector>

namespace GoldSrcAssetConverter
{
//Encodes width * height texels of channels 8-bit channels (1: gray, 3: RGB, 4: RGBA), rows top to bottom, as a PNG
//file. RGBA texels that are all opaque are written as RGB. The output is deterministic. Returns false when FreeImage
//fails; throws std::bad_alloc when png cannot hold the file.
bool EncodePNG(const std::uint8_t* pPixels, std::uint32_t width, std::uint32_t height, std::uint32_t channels, std::vector<std::uint8_t>& png);
} // namespace GoldSrcAssetConverter

#endif
