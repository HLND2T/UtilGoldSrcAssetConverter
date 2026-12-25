#include "PNGEncoder.h"

#include "FreeImageMemory.h"

#include <algorithm>
#include <cstddef>

namespace GoldSrcAssetConverter
{
constexpr std::uint32_t s_GrayChannels = 1;
constexpr std::uint32_t s_RGBChannels  = 3;
constexpr std::uint32_t s_RGBAChannels = 4;
constexpr int           s_BitsPerByte  = 8;

//Copies a row of width pixels of channels bytes, gray, RGB or RGBA, to a FreeImage scanline, which has its own order
//of the color channels.
static void CopyRowToScanline(const std::uint8_t* pRow, std::uint32_t width, std::uint32_t channels, BYTE* pScanline)
{
    if (channels == s_GrayChannels)
    {
        std::copy_n(pRow, width, pScanline);
        return;
    }

    for (std::uint32_t x = 0; x < width; ++x)
    {
        pScanline[FI_RGBA_RED]   = pRow[0];
        pScanline[FI_RGBA_GREEN] = pRow[1];
        pScanline[FI_RGBA_BLUE]  = pRow[2];

        if (channels == s_RGBAChannels)
            pScanline[FI_RGBA_ALPHA] = pRow[3];

        pRow += channels;
        pScanline += channels;
    }
}

bool EncodePNG(const std::uint8_t* pPixels, std::uint32_t width, std::uint32_t height, std::uint32_t channels, std::vector<std::uint8_t>& png)
{
    png.clear();

    if (channels != s_GrayChannels && channels != s_RGBChannels && channels != s_RGBAChannels)
        return false;

    const FreeImageBitmapPtr pBitmap(FreeImage_Allocate(static_cast<int>(width), static_cast<int>(height), static_cast<int>(channels) * s_BitsPerByte, FI_RGBA_RED_MASK, FI_RGBA_GREEN_MASK, FI_RGBA_BLUE_MASK));
    const FreeImageMemoryPtr pMemory(FreeImage_OpenMemory());

    if (!pBitmap || !pMemory)
        return false;

    //FreeImage stores rows bottom to top.
    for (std::uint32_t y = 0; y < height; ++y)
        CopyRowToScanline(pPixels + static_cast<std::size_t>(y) * width * channels, width, channels, FreeImage_GetScanLine(pBitmap.get(), static_cast<int>(height - 1 - y)));

    if (!FreeImage_SaveToMemory(FIF_PNG, pBitmap.get(), pMemory.get(), PNG_DEFAULT))
        return false;

    BYTE* pFile{};
    DWORD bytes{};

    if (!FreeImage_AcquireMemory(pMemory.get(), &pFile, &bytes))
        return false;

    png.assign(pFile, pFile + bytes);

    return true;
}
} // namespace GoldSrcAssetConverter
