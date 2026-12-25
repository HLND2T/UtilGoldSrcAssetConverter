#include "PNGEncoder.h"

#include "FreeImageMemory.h"

#include <algorithm>
#include <cstddef>
#include <new>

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

//The file FreeImage writes. Its PNG writer ignores failed writes, so they are recorded here.
struct PNGOutput
{
    std::vector<std::uint8_t>& bytes;
    std::size_t                position{};
    bool                       bOutOfMemory{};
};

static unsigned DLL_CALLCONV WriteOutput(void* pBuffer, unsigned size, unsigned count, fi_handle handle)
{
    auto&       output = *static_cast<PNGOutput*>(handle);
    const auto  bytes  = static_cast<std::size_t>(size) * count;
    const auto* pBytes = static_cast<const std::uint8_t*>(pBuffer);

    try
    {
        if (output.bytes.size() < output.position + bytes)
            output.bytes.resize(output.position + bytes);
    }
    catch (const std::bad_alloc&)
    {
        output.bOutOfMemory = true;
        return 0;
    }

    std::copy_n(pBytes, bytes, output.bytes.begin() + static_cast<std::ptrdiff_t>(output.position));
    output.position += bytes;

    return count;
}

//PNG files are written from start to end: FreeImage only asks for the position.
static int DLL_CALLCONV SeekOutput(fi_handle, long, int)
{
    return -1;
}

static long DLL_CALLCONV TellOutput(fi_handle handle)
{
    return static_cast<long>(static_cast<const PNGOutput*>(handle)->position);
}

bool EncodePNG(const std::uint8_t* pPixels, std::uint32_t width, std::uint32_t height, std::uint32_t channels, std::vector<std::uint8_t>& png)
{
    png.clear();

    if (channels != s_GrayChannels && channels != s_RGBChannels && channels != s_RGBAChannels)
        return false;

    const FreeImageBitmapPtr pBitmap(FreeImage_Allocate(static_cast<int>(width), static_cast<int>(height), static_cast<int>(channels) * s_BitsPerByte, FI_RGBA_RED_MASK, FI_RGBA_GREEN_MASK, FI_RGBA_BLUE_MASK));

    if (!pBitmap)
        return false;

    //FreeImage stores rows bottom to top.
    for (std::uint32_t y = 0; y < height; ++y)
        CopyRowToScanline(pPixels + static_cast<std::size_t>(y) * width * channels, width, channels, FreeImage_GetScanLine(pBitmap.get(), static_cast<int>(height - 1 - y)));

    PNGOutput   output{png};
    FreeImageIO io{};
    io.write_proc = WriteOutput;
    io.seek_proc  = SeekOutput;
    io.tell_proc  = TellOutput;

    const bool bSaved = FreeImage_SaveToHandle(FIF_PNG, pBitmap.get(), &io, &output, PNG_DEFAULT);

    if (output.bOutOfMemory)
        throw std::bad_alloc();

    return bSaved;
}
} // namespace GoldSrcAssetConverter
