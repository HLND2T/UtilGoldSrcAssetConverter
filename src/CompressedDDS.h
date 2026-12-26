#if !defined(COMPRESSED_DDS_H)
#    define COMPRESSED_DDS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include <cstddef>
#    include <cstdint>
#    include <vector>

namespace GoldSrcAssetConverter
{
//How a texture's values are read: colors through the sRGB transfer function, data as they are.
enum class TextureEncoding
{
    SRGB,
    Linear
};

//Whether a DDS file holds one 2D image, the only ones GoldSrc loads: not a cube map, a volume or an array.
bool IsSingleImageDDS(const std::uint8_t* pFile, std::size_t bytes);

//Makes dds a copy of a DDS file that a texture of encoding samples as it samples the PNG image DecodeImage gives: the
//same blocks and mip levels, under a header naming the sRGB or the linear format. GoldSrc reads every file as it
//stores its values, so the format the file names does not tell its use. Returns false, leaving dds alone, for a file
//that has no such copy:
//- a file that is not one 2D image of BC1, BC2, BC3, BC5 or BC7 blocks. BC4 decodes to gray but samples as red, and
//  BC6H holds floats, which no sRGB format does;
//- a BC5 file sampled as sRGB, which has no such format;
//- a size that is not a multiple of the blocks', which graphics APIs reject;
//- a file that ends before the last mip level its header names.
bool MakeCompressedDDS(const std::uint8_t* pFile, std::size_t bytes, TextureEncoding encoding, std::vector<std::uint8_t>& dds);

//Makes a DDS file of the BC7 blocks of mipCount levels of an image of width by height texels, largest first, under a
//header naming the sRGB or the linear format.
std::vector<std::uint8_t> MakeBC7DDS(std::uint32_t width, std::uint32_t height, std::uint32_t mipCount, TextureEncoding encoding, const std::vector<std::uint8_t>& blocks);
} // namespace GoldSrcAssetConverter

#endif
