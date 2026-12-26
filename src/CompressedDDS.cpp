#include "CompressedDDS.h"

#include "GoldSrcRenderAssetUtil.h"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <utility>

namespace GoldSrcAssetConverter
{
//DDS files: the "DDS " magic and the 124-byte DDS_HEADER, then DDS_HEADER_DXT10 when the pixel format's FourCC is
//"DX10", then the mip levels. Offsets are from the start of the file.
constexpr char          s_Magic[]                = {'D', 'D', 'S', ' '};
constexpr std::uint32_t s_HeaderSize             = 124;
constexpr std::size_t   s_HeaderSizeOffset       = 4;
constexpr std::size_t   s_FlagsOffset            = 8;
constexpr std::size_t   s_HeightOffset           = 12;
constexpr std::size_t   s_WidthOffset            = 16;
constexpr std::size_t   s_LinearSizeOffset       = 20;
constexpr std::size_t   s_MipCountOffset         = 28;
constexpr std::size_t   s_PixelFormatSizeOffset  = 76;
constexpr std::size_t   s_PixelFormatFlagsOffset = 80;
constexpr std::size_t   s_FourCCOffset           = 84;
constexpr std::size_t   s_CapsOffset             = 108;
constexpr std::size_t   s_Caps2Offset            = 112;
constexpr std::size_t   s_HeaderEnd              = 128;
constexpr std::size_t   s_FormatOffset           = 128;
constexpr std::size_t   s_DimensionOffset        = 132;
constexpr std::size_t   s_MiscFlagOffset         = 136;
constexpr std::size_t   s_ArraySizeOffset        = 140;
constexpr std::size_t   s_ExtendedHeaderEnd      = 148;
constexpr std::uint32_t s_PixelFormatSize        = 32;
constexpr std::uint32_t s_PixelFormatFourCC      = 0x4;
constexpr std::uint32_t s_CompressedFlags        = 0x81007; //Caps, height, width, pixel format and linear size.
constexpr std::uint32_t s_MipCountFlag           = 0x20000;
constexpr std::uint32_t s_CapsTexture            = 0x1000;
constexpr std::uint32_t s_CapsMipmaps            = 0x400008; //Complex and mipmap.
constexpr std::uint32_t s_Caps2CubeMap           = 0x200;
constexpr std::uint32_t s_Caps2Volume            = 0x200000;
constexpr std::uint32_t s_DimensionTexture2D     = 3;
constexpr std::uint32_t s_MiscTextureCube        = 0x4;
constexpr std::uint32_t s_SingleImage            = 1;
constexpr std::uint32_t s_NoFormat               = 0;
constexpr char          s_ExtendedHeaderFourCC[] = {'D', 'X', '1', '0'};
constexpr std::size_t   s_FourCCBytes            = 4;
constexpr std::uint32_t s_BlockSize              = 4;
constexpr unsigned      s_BitsPerByte            = 8;

//A block format: its linear and sRGB DXGI formats, s_NoFormat for one it does not have, the FourCC of files without
//extended header and the bytes of a block.
struct BlockFormat
{
    std::uint32_t linearFormat;
    std::uint32_t sRGBFormat;
    char          fourCC[s_FourCCBytes];
    std::size_t   blockBytes;
};

constexpr BlockFormat s_BlockFormats[] = {
    {71, 72, {'D', 'X', 'T', '1'}, 8},          //BC1
    {74, 75, {'D', 'X', 'T', '3'}, 16},         //BC2
    {77, 78, {'D', 'X', 'T', '5'}, 16},         //BC3
    {83, s_NoFormat, {'A', 'T', 'I', '2'}, 16}, //BC5
    {83, s_NoFormat, {'B', 'C', '5', 'U'}, 16}, //BC5
    {98, 99, {}, 16},                           //BC7
};

//The last of them.
constexpr const BlockFormat& s_BC7Format = s_BlockFormats[std::size(s_BlockFormats) - 1];

static std::uint32_t ReadUInt32(const std::uint8_t* pBytes)
{
    std::uint32_t value{};

    for (std::size_t i = 0; i < sizeof(value); ++i)
        value |= static_cast<std::uint32_t>(pBytes[i]) << (i * s_BitsPerByte);

    return value;
}

static void WriteUInt32(std::uint32_t value, std::uint8_t* pBytes)
{
    for (std::size_t i = 0; i < sizeof(value); ++i)
        pBytes[i] = static_cast<std::uint8_t>(value >> (i * s_BitsPerByte));
}

static bool HasDDSHeader(const std::uint8_t* pFile, std::size_t bytes)
{
    return bytes >= s_HeaderEnd && std::memcmp(pFile, s_Magic, sizeof(s_Magic)) == 0 && ReadUInt32(pFile + s_HeaderSizeOffset) == s_HeaderSize;
}

static bool HasExtendedHeader(const std::uint8_t* pFile)
{
    return std::memcmp(pFile + s_FourCCOffset, s_ExtendedHeaderFourCC, s_FourCCBytes) == 0;
}

bool IsSingleImageDDS(const std::uint8_t* pFile, std::size_t bytes)
{
    if (!pFile || !HasDDSHeader(pFile, bytes) || (ReadUInt32(pFile + s_Caps2Offset) & (s_Caps2CubeMap | s_Caps2Volume)))
        return false;

    if (!HasExtendedHeader(pFile))
        return true;

    if (bytes < s_ExtendedHeaderEnd)
        return false;

    const bool bTexture2D = ReadUInt32(pFile + s_DimensionOffset) == s_DimensionTexture2D && !(ReadUInt32(pFile + s_MiscFlagOffset) & s_MiscTextureCube);

    return bTexture2D && ReadUInt32(pFile + s_ArraySizeOffset) == s_SingleImage;
}

//The block format of a file holding one image (see IsSingleImageDDS), null when it has none of s_BlockFormats.
static const BlockFormat* FindBlockFormat(const std::uint8_t* pFile)
{
    if (!(ReadUInt32(pFile + s_PixelFormatFlagsOffset) & s_PixelFormatFourCC))
        return nullptr;

    const bool bExtended = HasExtendedHeader(pFile);

    const auto IsFileFormat = [&](const BlockFormat& format) {
        if (!bExtended)
            return std::memcmp(pFile + s_FourCCOffset, format.fourCC, s_FourCCBytes) == 0;

        const auto fileFormat = ReadUInt32(pFile + s_FormatOffset);

        return fileFormat != s_NoFormat && (fileFormat == format.linearFormat || fileFormat == format.sRGBFormat);
    };

    const auto* pFormat = std::find_if(std::begin(s_BlockFormats), std::end(s_BlockFormats), IsFileFormat);

    return pFormat != std::end(s_BlockFormats) ? pFormat : nullptr;
}

//The bytes of mipCount levels of width by height texels, or 0 for more levels than the size has.
static std::size_t GetMipLevelBytes(std::uint32_t width, std::uint32_t height, std::uint32_t mipCount, std::size_t blockBytes)
{
    std::size_t bytes{};

    for (std::uint32_t level = 0; level < mipCount; ++level)
    {
        const std::size_t columns = (width + s_BlockSize - 1) / s_BlockSize;
        const std::size_t rows    = (height + s_BlockSize - 1) / s_BlockSize;
        bytes += columns * rows * blockBytes;

        const bool bSmallest = width == 1 && height == 1;

        if (bSmallest && level + 1 < mipCount)
            return 0;

        width  = std::max(width / 2, 1u);
        height = std::max(height / 2, 1u);
    }

    return bytes;
}

bool MakeCompressedDDS(const std::uint8_t* pFile, std::size_t bytes, TextureEncoding encoding, std::vector<std::uint8_t>& dds)
{
    if (!IsSingleImageDDS(pFile, bytes))
        return false;

    const auto* pFormat = FindBlockFormat(pFile);

    if (!pFormat)
        return false;

    const auto format = encoding == TextureEncoding::SRGB ? pFormat->sRGBFormat : pFormat->linearFormat;

    if (format == s_NoFormat)
        return false;

    const auto width  = ReadUInt32(pFile + s_WidthOffset);
    const auto height = ReadUInt32(pFile + s_HeightOffset);

    const bool bSizeInRange = width && height && width <= GoldSrcRender::MaxTextureDimension && height <= GoldSrcRender::MaxTextureDimension;

    if (!bSizeInRange || width % s_BlockSize || height % s_BlockSize)
        return false;

    //A file without mip levels may give their count as 0.
    const auto mipCount   = std::max(ReadUInt32(pFile + s_MipCountOffset), 1u);
    const auto levelBytes = GetMipLevelBytes(width, height, mipCount, pFormat->blockBytes);
    const bool bExtended  = HasExtendedHeader(pFile);
    const auto headerEnd  = bExtended ? s_ExtendedHeaderEnd : s_HeaderEnd;

    if (!levelBytes || bytes - headerEnd < levelBytes)
        return false;

    //Only the extended header can name an sRGB format. One the file has keeps its other fields, such as the alpha mode.
    std::vector<std::uint8_t> file(s_ExtendedHeaderEnd);
    std::copy_n(pFile, headerEnd, file.begin());
    std::copy_n(s_ExtendedHeaderFourCC, s_FourCCBytes, file.begin() + s_FourCCOffset);
    WriteUInt32(format, file.data() + s_FormatOffset);
    WriteUInt32(s_DimensionTexture2D, file.data() + s_DimensionOffset);
    WriteUInt32(s_SingleImage, file.data() + s_ArraySizeOffset);
    file.insert(file.end(), pFile + headerEnd, pFile + headerEnd + levelBytes);

    dds = std::move(file);

    return true;
}

std::vector<std::uint8_t> MakeBC7DDS(std::uint32_t width, std::uint32_t height, std::uint32_t mipCount, TextureEncoding encoding, const std::vector<std::uint8_t>& blocks)
{
    const bool bMipmapped = mipCount > 1;
    const auto linearSize = static_cast<std::uint32_t>(GetMipLevelBytes(width, height, s_SingleImage, s_BC7Format.blockBytes));

    std::vector<std::uint8_t> file;
    file.reserve(s_ExtendedHeaderEnd + blocks.size());
    file.resize(s_ExtendedHeaderEnd);

    std::copy_n(s_Magic, sizeof(s_Magic), file.begin());
    WriteUInt32(s_HeaderSize, file.data() + s_HeaderSizeOffset);
    WriteUInt32(bMipmapped ? s_CompressedFlags | s_MipCountFlag : s_CompressedFlags, file.data() + s_FlagsOffset);
    WriteUInt32(height, file.data() + s_HeightOffset);
    WriteUInt32(width, file.data() + s_WidthOffset);
    WriteUInt32(linearSize, file.data() + s_LinearSizeOffset);
    WriteUInt32(mipCount, file.data() + s_MipCountOffset);
    WriteUInt32(s_PixelFormatSize, file.data() + s_PixelFormatSizeOffset);
    WriteUInt32(s_PixelFormatFourCC, file.data() + s_PixelFormatFlagsOffset);
    std::copy_n(s_ExtendedHeaderFourCC, s_FourCCBytes, file.begin() + s_FourCCOffset);
    WriteUInt32(bMipmapped ? s_CapsTexture | s_CapsMipmaps : s_CapsTexture, file.data() + s_CapsOffset);
    WriteUInt32(encoding == TextureEncoding::SRGB ? s_BC7Format.sRGBFormat : s_BC7Format.linearFormat, file.data() + s_FormatOffset);
    WriteUInt32(s_DimensionTexture2D, file.data() + s_DimensionOffset);
    WriteUInt32(s_SingleImage, file.data() + s_ArraySizeOffset);
    file.insert(file.end(), blocks.begin(), blocks.end());

    return file;
}
} // namespace GoldSrcAssetConverter
