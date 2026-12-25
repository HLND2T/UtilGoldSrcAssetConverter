#include "ImageDecoder.h"

#include "FreeImageMemory.h"

#include "GoldSrcRenderAssetUtil.h"

#include <algorithm>
#include <cstring>
#include <limits>
#include <utility>

namespace GoldSrcAssetConverter
{
//The signatures of the formats that have one. A file with none is read as TGA, which has no signature.
constexpr std::uint8_t s_PNGSignature[]  = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
constexpr std::uint8_t s_BMPSignature[]  = {'B', 'M'};
constexpr std::uint8_t s_JPEGSignature[] = {0xFF, 0xD8};
constexpr std::uint8_t s_DDSSignature[]  = {'D', 'D', 'S', ' '};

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

//The largest value of an 8-bit channel, and what rounds a positive value to the nearest integer when it is cut.
constexpr float s_MaxChannelValue = 255;
constexpr float s_RoundingOffset  = 0.5f;

template <std::size_t Length>
static bool HasSignature(const std::uint8_t* pFile, std::size_t bytes, const std::uint8_t (&signature)[Length])
{
    return bytes >= Length && std::memcmp(pFile, signature, Length) == 0;
}

static std::size_t ReadLittleEndian16(const std::uint8_t* pBytes)
{
    return std::size_t(pBytes[0]) | (std::size_t(pBytes[1]) << s_LittleEndianHighByteShift);
}

static FREE_IMAGE_FORMAT GetImageFormat(const std::uint8_t* pFile, std::size_t bytes)
{
    if (HasSignature(pFile, bytes, s_PNGSignature))
        return FIF_PNG;

    if (HasSignature(pFile, bytes, s_BMPSignature))
        return FIF_BMP;

    if (HasSignature(pFile, bytes, s_JPEGSignature))
        return FIF_JPEG;

    if (HasSignature(pFile, bytes, s_DDSSignature))
        return FIF_DDS;

    return FIF_TARGA;
}

//Whether an uncompressed true color or grayscale TGA image ends before its last texel. FreeImage reads the rows without
//checking that they are there, which would leave the missing texels black.
static bool IsTruncatedTGA(const std::uint8_t* pFile, std::size_t bytes)
{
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

static std::uint8_t ToChannel(float value)
{
    //NaN becomes 0.
    const auto clamped = value > 0 ? std::min(value, 1.0f) : 0.0f;

    return static_cast<std::uint8_t>(clamped * s_MaxChannelValue + s_RoundingOffset);
}

//Copies a scanline of three floats a pixel to a row of RGBA8 texels.
static void CopyFloatScanline(const FIRGBF* pScanline, std::uint32_t width, std::uint8_t* pTexel)
{
    for (std::uint32_t x = 0; x < width; ++x)
    {
        pTexel[0] = ToChannel(pScanline[x].red);
        pTexel[1] = ToChannel(pScanline[x].green);
        pTexel[2] = ToChannel(pScanline[x].blue);
        pTexel[3] = std::numeric_limits<std::uint8_t>::max();
        pTexel += GoldSrcRender::RGBABytes;
    }
}

//Copies a 32-bit scanline, whose color channels have FreeImage's order, to a row of RGBA8 texels.
static void CopyScanline(const BYTE* pScanline, std::uint32_t width, std::uint8_t* pTexel)
{
    for (std::uint32_t x = 0; x < width; ++x)
    {
        pTexel[0] = pScanline[FI_RGBA_RED];
        pTexel[1] = pScanline[FI_RGBA_GREEN];
        pTexel[2] = pScanline[FI_RGBA_BLUE];
        pTexel[3] = pScanline[FI_RGBA_ALPHA];
        pScanline += GoldSrcRender::RGBABytes;
        pTexel += GoldSrcRender::RGBABytes;
    }
}

//The bitmap in a format DecodeImage copies: floats as they are, others with 32 bits a pixel. Null when it has none.
static FreeImageBitmapPtr ConvertBitmap(FreeImageBitmapPtr pBitmap)
{
    const auto type = FreeImage_GetImageType(pBitmap.get());

    if (type == FIT_RGBF)
        return pBitmap;

    //16-bit grayscale has no direct conversion to 32 bits a pixel.
    if (type == FIT_UINT16)
        pBitmap.reset(FreeImage_ConvertTo8Bits(pBitmap.get()));

    return FreeImageBitmapPtr(FreeImage_ConvertTo32Bits(pBitmap.get()));
}

static bool IsTextureSize(FIBITMAP* pBitmap)
{
    const auto width  = FreeImage_GetWidth(pBitmap);
    const auto height = FreeImage_GetHeight(pBitmap);

    return width && height && width <= GoldSrcRender::MaxTextureDimension && height <= GoldSrcRender::MaxTextureDimension;
}

bool DecodeImage(const std::uint8_t* pFile, std::size_t bytes, DecodedImage& image)
{
    if (!pFile || !bytes || bytes > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        return false;

    const auto format = GetImageFormat(pFile, bytes);

    if (format == FIF_TARGA && IsTruncatedTGA(pFile, bytes))
        return false;

    //FreeImage only reads from a memory stream opened on a buffer.
    const FreeImageMemoryPtr pMemory(FreeImage_OpenMemory(const_cast<BYTE*>(pFile), static_cast<DWORD>(bytes)));

    if (!pMemory || !FreeImage_ValidateFromMemory(format, pMemory.get()))
        return false;

    //The size is checked before the texels are allocated.
    FreeImage_SeekMemory(pMemory.get(), 0, SEEK_SET);
    const FreeImageBitmapPtr pHeader(FreeImage_LoadFromMemory(format, pMemory.get(), FIF_LOAD_NOPIXELS));

    if (!pHeader || !IsTextureSize(pHeader.get()))
        return false;

    FreeImage_SeekMemory(pMemory.get(), 0, SEEK_SET);
    FreeImageBitmapPtr pLoaded(FreeImage_LoadFromMemory(format, pMemory.get()));

    if (!pLoaded || !IsTextureSize(pLoaded.get()))
        return false;

    const auto pBitmap = ConvertBitmap(std::move(pLoaded));

    if (!pBitmap)
        return false;

    const bool bFloat = FreeImage_GetImageType(pBitmap.get()) == FIT_RGBF;

    image.width  = FreeImage_GetWidth(pBitmap.get());
    image.height = FreeImage_GetHeight(pBitmap.get());
    image.texels.resize(static_cast<std::size_t>(image.width) * image.height * GoldSrcRender::RGBABytes);

    //FreeImage stores rows bottom to top.
    for (std::uint32_t y = 0; y < image.height; ++y)
    {
        const auto* pScanline = FreeImage_GetScanLine(pBitmap.get(), static_cast<int>(image.height - 1 - y));
        auto*       pRow      = image.texels.data() + static_cast<std::size_t>(y) * image.width * GoldSrcRender::RGBABytes;

        if (bFloat)
            CopyFloatScanline(reinterpret_cast<const FIRGBF*>(pScanline), image.width, pRow);
        else
            CopyScanline(pScanline, image.width, pRow);
    }

    return true;
}
} // namespace GoldSrcAssetConverter
