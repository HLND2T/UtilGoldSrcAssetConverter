#include "BC7Encoder.h"

#include "GoldSrcRenderAssetUtil.h"
#include "TextureMips.h"

#include "bc7enc.h"

#include <algorithm>
#include <cstddef>

namespace GoldSrcAssetConverter
{
//The least texels of an encoded image, 256 by 256: with its mip levels it takes 341 KB as RGBA8 and 85 KB as BC7.
constexpr std::uint64_t s_MinEncodedTexels = 256 * 256;

constexpr std::uint32_t s_BlockSize   = 4;
constexpr std::size_t   s_BlockTexels = s_BlockSize * s_BlockSize;

//bc7enc's effort: its partitions of two-color blocks tried, all of them, and its level of endpoint refinement. Higher
//levels gain about 1 dB of 55 or more for up to four times the time (see docs/MDLConversion.md, "Encoded images").
constexpr std::uint32_t s_MaxPartitions = BC7ENC_MAX_PARTITIONS;
constexpr std::uint32_t s_UberLevel     = 0;

bool IsBC7EncodedSize(std::uint32_t width, std::uint32_t height)
{
    const bool bWholeBlocks = width % s_BlockSize == 0 && height % s_BlockSize == 0;

    return bWholeBlocks && static_cast<std::uint64_t>(width) * height >= s_MinEncodedTexels;
}

//Fills texels with the block of image at column and row, in blocks. A block past the edge of a small mip level repeats
//its last texels.
static void ReadBlock(const DecodedImage& image, std::uint32_t column, std::uint32_t row, std::uint8_t (&texels)[s_BlockTexels * GoldSrcRender::RGBABytes])
{
    auto* pTexel = texels;

    for (std::uint32_t y = 0; y < s_BlockSize; ++y)
    {
        const std::size_t sourceY = std::min(row * s_BlockSize + y, image.height - 1);

        for (std::uint32_t x = 0; x < s_BlockSize; ++x)
        {
            const std::size_t sourceX = std::min(column * s_BlockSize + x, image.width - 1);
            const auto*       pSource = image.texels.data() + (sourceY * image.width + sourceX) * GoldSrcRender::RGBABytes;

            pTexel = std::copy_n(pSource, GoldSrcRender::RGBABytes, pTexel);
        }
    }
}

//Appends the blocks of image to blocks.
static void AppendBlocks(const DecodedImage& image, const bc7enc_compress_block_params& parameters, std::vector<std::uint8_t>& blocks)
{
    const auto columns = (image.width + s_BlockSize - 1) / s_BlockSize;
    const auto rows    = (image.height + s_BlockSize - 1) / s_BlockSize;

    auto offset = blocks.size();
    blocks.resize(offset + static_cast<std::size_t>(columns) * rows * BC7ENC_BLOCK_SIZE);

    for (std::uint32_t row = 0; row < rows; ++row)
    {
        for (std::uint32_t column = 0; column < columns; ++column)
        {
            std::uint8_t texels[s_BlockTexels * GoldSrcRender::RGBABytes];
            ReadBlock(image, column, row, texels);
            bc7enc_compress_block(blocks.data() + offset, texels, &parameters);
            offset += BC7ENC_BLOCK_SIZE;
        }
    }
}

//The parameters of colors, whose error is measured as it is seen, or of data, all of whose channels count alike.
static bc7enc_compress_block_params MakeParameters(TextureEncoding encoding)
{
    bc7enc_compress_block_params parameters;
    bc7enc_compress_block_params_init(&parameters);
    parameters.m_max_partitions = s_MaxPartitions;
    parameters.m_uber_level     = s_UberLevel;

    if (encoding == TextureEncoding::Linear)
        bc7enc_compress_block_params_init_linear_weights(&parameters);

    return parameters;
}

//Fills bc7enc's tables, which it does without a lock of its own.
static bool InitializeTables()
{
    bc7enc_compress_block_init();

    return true;
}

std::vector<std::uint8_t> EncodeBC7DDS(const DecodedImage& image, const BC7EncodeOptions& options)
{
    //A local static is initialized once, however many threads get here.
    [[maybe_unused]] static const bool s_bTablesReady = InitializeTables();

    const auto parameters = MakeParameters(options.encoding);

    std::vector<std::uint8_t> blocks;
    std::uint32_t             mipCount = 1;
    AppendBlocks(image, parameters, blocks);

    if (options.bMipmapped)
    {
        for (const auto& level : MakeSmallerMipLevels(image, options.encoding, options.bMasked))
        {
            AppendBlocks(level, parameters, blocks);
            ++mipCount;
        }
    }

    return MakeBC7DDS(image.width, image.height, mipCount, options.encoding, blocks);
}
} // namespace GoldSrcAssetConverter
