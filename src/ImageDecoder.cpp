#include "ImageDecoder.h"

#include "GoldSrcRenderAssetUtil.h"

#include <cstring>
#include <limits>
#include <memory>
#include <new>

//stb_image (DiligentTools/ThirdParty/stb) with internal linkage, so that it cannot clash with another copy linked into
//the same module, reading only the formats the converter decodes: TGA, PNG, BMP and JPEG.
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_TGA
#define STBI_ONLY_PNG
#define STBI_ONLY_BMP
#define STBI_ONLY_JPEG
#define STBI_NO_STDIO
#include "stb_image.h"

namespace GoldSrcAssetConverter
{
//The signatures by which stb_image tells PNG, BMP and JPEG files; it reads a file with none as TGA, the last format it
//tries, which has no signature.
constexpr std::uint8_t s_PNGSignature[]  = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
constexpr std::uint8_t s_BMPSignature[]  = {'B', 'M'};
constexpr std::uint8_t s_JPEGSignature[] = {0xFF, 0xD8};

//The TGA header: its size, and the offsets of its fields that place and size the texels of an uncompressed true color
//or grayscale image, the image types such images have, and the bits in a byte.
constexpr std::size_t  s_TGAHeaderBytes            = 18;
constexpr std::size_t  s_TGAIDLengthOffset         = 0;
constexpr std::size_t  s_TGAColorMapTypeOffset     = 1;
constexpr std::size_t  s_TGAImageTypeOffset        = 2;
constexpr std::size_t  s_TGAWidthOffset            = 12;
constexpr std::size_t  s_TGAHeightOffset           = 14;
constexpr std::size_t  s_TGABitsPerPixelOffset     = 16;
constexpr std::uint8_t s_TGATrueColorType          = 2;
constexpr std::uint8_t s_TGAGrayscaleType          = 3;
constexpr unsigned     s_BitsPerByte               = 8;
constexpr unsigned     s_LittleEndianHighByteShift = 8;

//The reason stb_image gives for a failed allocation.
constexpr char s_OutOfMemoryReason[] = "outofmem";

template <std::size_t Length>
static bool HasSignature(const std::uint8_t* pFile, std::size_t bytes, const std::uint8_t (&signature)[Length])
{
    return bytes >= Length && std::memcmp(pFile, signature, Length) == 0;
}

static std::size_t ReadLittleEndian16(const std::uint8_t* pBytes)
{
    return std::size_t(pBytes[0]) | (std::size_t(pBytes[1]) << s_LittleEndianHighByteShift);
}

//Whether a file stb_image reads as an uncompressed true color or grayscale TGA image ends before its last texel. stb
//reads those texels row by row without checking that the rows are there, which would leave the missing texels
//uninitialized; it checks the other kinds of TGA image, or reads zeros past their end.
static bool IsTruncatedTGA(const std::uint8_t* pFile, std::size_t bytes)
{
    if (HasSignature(pFile, bytes, s_PNGSignature) || HasSignature(pFile, bytes, s_BMPSignature) || HasSignature(pFile, bytes, s_JPEGSignature))
        return false;

    if (bytes < s_TGAHeaderBytes)
        return true;

    const auto imageType = pFile[s_TGAImageTypeOffset];

    if (pFile[s_TGAColorMapTypeOffset] || (imageType != s_TGATrueColorType && imageType != s_TGAGrayscaleType))
        return false;

    const auto pixelBytes = (std::size_t(pFile[s_TGABitsPerPixelOffset]) + s_BitsPerByte - 1) / s_BitsPerByte;
    const auto texels     = ReadLittleEndian16(pFile + s_TGAWidthOffset) * ReadLittleEndian16(pFile + s_TGAHeightOffset);

    const auto texelsStart = s_TGAHeaderBytes + pFile[s_TGAIDLengthOffset];

    return bytes < texelsStart || bytes - texelsStart < texels * pixelBytes;
}

bool DecodeImage(const std::uint8_t* pFile, std::size_t bytes, DecodedImage& image)
{
    if (!pFile || !bytes || bytes > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        return false;

    if (IsTruncatedTGA(pFile, bytes))
        return false;

    const auto length = static_cast<int>(bytes);

    int width{};
    int height{};
    int channels{};

    //The size is checked before the texels are allocated.
    if (!stbi_info_from_memory(pFile, length, &width, &height, &channels) || width <= 0 || height <= 0)
        return false;

    if (static_cast<std::uint32_t>(width) > GoldSrcRender::MaxTextureDimension || static_cast<std::uint32_t>(height) > GoldSrcRender::MaxTextureDimension)
        return false;

    const auto pTexels = std::unique_ptr<stbi_uc, decltype(&stbi_image_free)>(stbi_load_from_memory(pFile, length, &width, &height, &channels, GoldSrcRender::RGBABytes), &stbi_image_free);

    if (!pTexels)
    {
        const auto* szReason = stbi_failure_reason();

        if (szReason && std::strcmp(szReason, s_OutOfMemoryReason) == 0)
            throw std::bad_alloc();

        return false;
    }

    image.width  = static_cast<std::uint32_t>(width);
    image.height = static_cast<std::uint32_t>(height);
    image.texels.assign(pTexels.get(), pTexels.get() + static_cast<std::size_t>(image.width) * image.height * GoldSrcRender::RGBABytes);

    return true;
}
} // namespace GoldSrcAssetConverter
