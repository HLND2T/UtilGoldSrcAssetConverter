#include "TextureMips.h"

#include "ConversionCommon.h"
#include "GoldSrcRenderAssetUtil.h"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <limits>
#include <utility>

namespace GoldSrcAssetConverter
{
constexpr std::size_t   s_AlphaChannel   = 3;
constexpr std::size_t   s_ChannelValues  = 256;
constexpr std::uint32_t s_MaxChannel     = 255;
constexpr std::uint32_t s_MaxWideChannel = std::numeric_limits<std::uint16_t>::max();
constexpr std::uint32_t s_WideScale      = s_MaxWideChannel / s_MaxChannel;

//The 16-bit value averaged for each 8-bit one of a channel.
using WideValues = std::array<std::uint16_t, s_ChannelValues>;

//A mip level before it is rounded to 8 bits, so that the levels below it do not add up rounding errors.
struct WideImage
{
    std::uint32_t              width{};
    std::uint32_t              height{};
    std::vector<std::uint16_t> texels;
};

//The source texels one texel of a smaller level covers along an axis: the first, and the part of each it covers.
//Halving an odd size covers three of them.
constexpr std::size_t s_MaxCoveredTexels = 3;

struct CoveredTexels
{
    std::uint32_t                                 first{};
    std::uint32_t                                 count{};
    std::array<std::uint32_t, s_MaxCoveredTexels> weights{};
};

static WideValues MakeDataValues()
{
    WideValues values{};

    for (std::size_t i = 0; i < values.size(); ++i)
        values[i] = static_cast<std::uint16_t>(i * s_WideScale);

    return values;
}

static WideValues MakeSRGBValues()
{
    WideValues values{};

    for (std::size_t i = 0; i < values.size(); ++i)
        values[i] = static_cast<std::uint16_t>(std::lround(SRGBToLinear(static_cast<double>(i) / s_MaxChannel) * s_MaxWideChannel));

    return values;
}

static std::uint8_t FindNearestValue(const WideValues& values, std::uint16_t value)
{
    const auto above = std::lower_bound(values.begin(), values.end(), value);

    if (above == values.begin())
        return 0;

    const auto below        = above - 1;
    const bool bBelowCloser = value - *below < *above - value;

    return static_cast<std::uint8_t>((bBelowCloser ? below : above) - values.begin());
}

//The source texels each texel of an axis of smallerSize texels covers of one of size texels, in units of 1 / smallerSize
//of a source texel: the weights of a texel add up to size.
static std::vector<CoveredTexels> FindCoveredTexels(std::uint32_t size, std::uint32_t smallerSize)
{
    std::vector<CoveredTexels> covered(smallerSize);

    for (std::uint32_t i = 0; i < smallerSize; ++i)
    {
        const auto begin = i * size;
        const auto end   = begin + size;
        auto&      texel = covered[i];
        texel.first      = begin / smallerSize;

        for (auto source = texel.first; source * smallerSize < end; ++source)
        {
            const auto coveredBegin      = std::max(begin, source * smallerSize);
            const auto coveredEnd        = std::min(end, (source + 1) * smallerSize);
            texel.weights[texel.count++] = coveredEnd - coveredBegin;
        }
    }

    return covered;
}

//The next smaller level of width by height texels, whose channels ReadChannel(index) gives as 16-bit values.
template <typename Reader>
static WideImage MakeHalfSize(std::uint32_t width, std::uint32_t height, const Reader& ReadChannel)
{
    WideImage smaller;
    smaller.width  = std::max(width / 2, 1u);
    smaller.height = std::max(height / 2, 1u);
    smaller.texels.reserve(static_cast<std::size_t>(smaller.width) * smaller.height * GoldSrcRender::RGBABytes);

    const auto columns     = FindCoveredTexels(width, smaller.width);
    const auto rows        = FindCoveredTexels(height, smaller.height);
    const auto totalWeight = static_cast<std::uint64_t>(width) * height;

    for (const auto& row : rows)
    {
        for (const auto& column : columns)
        {
            std::array<std::uint64_t, GoldSrcRender::RGBABytes> sums{};

            for (std::uint32_t y = 0; y < row.count; ++y)
            {
                const auto rowStart = (static_cast<std::size_t>(row.first + y) * width + column.first) * GoldSrcRender::RGBABytes;

                for (std::uint32_t x = 0; x < column.count; ++x)
                {
                    const auto weight = static_cast<std::uint64_t>(row.weights[y]) * column.weights[x];

                    for (std::size_t channel = 0; channel < sums.size(); ++channel)
                        sums[channel] += weight * ReadChannel(rowStart + x * GoldSrcRender::RGBABytes + channel);
                }
            }

            for (const auto sum : sums)
                smaller.texels.push_back(static_cast<std::uint16_t>((sum + totalWeight / 2) / totalWeight));
        }
    }

    return smaller;
}

//The least 16-bit alpha that rounds to one passing the alpha test.
constexpr std::uint32_t s_WideAlphaMin = MaskedAlphaMin * s_WideScale - s_WideScale / 2;

//How many texels of image pass the alpha test.
static std::uint64_t CountPassingTexels(const DecodedImage& image)
{
    std::uint64_t passing{};

    for (std::size_t i = s_AlphaChannel; i < image.texels.size(); i += GoldSrcRender::RGBABytes)
        passing += image.texels[i] >= MaskedAlphaMin;

    return passing;
}

//How many texels of level have each alpha.
static std::vector<std::uint64_t> CountAlphas(const WideImage& level)
{
    std::vector<std::uint64_t> counts(s_MaxWideChannel + 1);

    for (std::size_t i = s_AlphaChannel; i < level.texels.size(); i += GoldSrcRender::RGBABytes)
        ++counts[level.texels[i]];

    return counts;
}

//The alpha from which the texels of level must pass the alpha test for their part to come closest to passing / total:
//s_WideAlphaMin when nothing comes closer, else the middle of the alphas that do, away from those of the texels, which
//compression changes a little. One past the largest alpha passes no texel.
static std::uint32_t FindAlphaThreshold(const WideImage& level, std::uint64_t passing, std::uint64_t total)
{
    const auto counts      = CountAlphas(level);
    const auto levelTexels = static_cast<std::uint64_t>(level.width) * level.height;

    std::uint64_t levelPassing{};
    auto          leastError = std::numeric_limits<std::uint64_t>::max();
    std::uint32_t lowest{};
    std::uint32_t highest{};

    for (auto threshold = s_MaxWideChannel + 1; threshold > 0; --threshold)
    {
        if (threshold <= s_MaxWideChannel)
            levelPassing += counts[threshold];

        const auto actual = levelPassing * total;
        const auto wanted = passing * levelTexels;
        const auto error  = std::max(actual, wanted) - std::min(actual, wanted);

        if (error < leastError)
        {
            leastError = error;
            highest    = threshold;
        }

        if (error == leastError)
            lowest = threshold;
    }

    const bool bUnscaled = lowest <= s_WideAlphaMin && s_WideAlphaMin <= highest;

    return bUnscaled ? s_WideAlphaMin : (lowest + highest) / 2;
}

//Fills the alpha of level from that of wide, scaled so that threshold becomes MaskedAlphaMin; what is below stays below,
//as the scale rounds down.
static void ScaleAlpha(const WideImage& wide, std::uint32_t threshold, DecodedImage& level)
{
    for (std::size_t i = s_AlphaChannel; i < level.texels.size(); i += GoldSrcRender::RGBABytes)
        level.texels[i] = static_cast<std::uint8_t>(std::min(wide.texels[i] * MaskedAlphaMin / threshold, s_MaxChannel));
}

std::vector<DecodedImage> MakeSmallerMipLevels(const DecodedImage& image, TextureEncoding encoding, bool bMasked)
{
    static const auto s_DataValues = MakeDataValues();
    static const auto s_SRGBValues = MakeSRGBValues();

    const auto& colorValues = encoding == TextureEncoding::SRGB ? s_SRGBValues : s_DataValues;

    const auto GetValues = [&](std::size_t index) -> const WideValues& {
        return index % GoldSrcRender::RGBABytes == s_AlphaChannel ? s_DataValues : colorValues;
    };

    const auto RoundLevel = [&](const WideImage& wide) {
        DecodedImage level;
        level.width  = wide.width;
        level.height = wide.height;
        level.texels.resize(wide.texels.size());

        for (std::size_t i = 0; i < wide.texels.size(); ++i)
            level.texels[i] = FindNearestValue(GetValues(i), wide.texels[i]);

        return level;
    };

    const auto passing = CountPassingTexels(image);
    const auto total   = static_cast<std::uint64_t>(image.width) * image.height;

    std::vector<DecodedImage> levels;
    WideImage                 wide;

    while (levels.empty() ? image.width > 1 || image.height > 1 : wide.width > 1 || wide.height > 1)
    {
        if (levels.empty())
            wide = MakeHalfSize(image.width, image.height, [&](std::size_t index) { return GetValues(index)[image.texels[index]]; });
        else
            wide = MakeHalfSize(wide.width, wide.height, [&](std::size_t index) { return wide.texels[index]; });

        auto level = RoundLevel(wide);

        if (bMasked)
        {
            const auto threshold = FindAlphaThreshold(wide, passing, total);

            if (threshold != s_WideAlphaMin)
                ScaleAlpha(wide, threshold, level);
        }

        levels.push_back(std::move(level));
    }

    return levels;
}
} // namespace GoldSrcAssetConverter
