#include "StudioChrome.h"

#include "ConversionCommon.h"
#include "GoldSrcRenderAssetUtil.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <tuple>
#include <vector>

namespace GoldSrcAssetConverter
{
constexpr std::size_t  s_ColorChannels = 3;
constexpr std::size_t  s_AlphaChannel  = s_ColorChannels;
constexpr std::uint8_t s_OpaqueAlpha   = 255;

//A painted highlight fades to white: its texels have less than this share of the median saturation of the image.
constexpr double s_HighlightSaturation = 0.9;

constexpr double s_MedianRank = 0.5;

//The rank of the color among the texels without highlights, from the darkest to the brightest. The darker ones show the
//painted surroundings rather than the metal.
constexpr double s_ColorRank = 0.9;

//What the name of a glove's texture contains, in lower case (see IsNamedAfterGlove).
constexpr char s_GloveWord[] = "glove";

//An opaque texel by its index, with the value and saturation of its color as HSV has them.
struct ChromeTexel
{
    std::uint8_t value{};
    double       saturation{};
    std::size_t  index{};
};

static std::vector<ChromeTexel> CollectOpaqueTexels(const DecodedImage& image)
{
    std::vector<ChromeTexel> texels;

    for (std::size_t offset = 0; offset < image.texels.size(); offset += GoldSrcRender::RGBABytes)
    {
        const auto* pColor = image.texels.data() + offset;

        if (pColor[s_AlphaChannel] != s_OpaqueAlpha)
            continue;

        const auto [pLowest, pHighest] = std::minmax_element(pColor, pColor + s_ColorChannels);

        ChromeTexel texel;
        texel.value      = *pHighest;
        texel.saturation = *pHighest ? static_cast<double>(*pHighest - *pLowest) / *pHighest : 0;
        texel.index      = offset / GoldSrcRender::RGBABytes;
        texels.push_back(texel);
    }

    return texels;
}

//The element of texels, which is not empty, at rank, from 0 for the first to 1 for the last, in the order of IsBefore.
template <typename Compare>
static const ChromeTexel& SelectRank(std::vector<ChromeTexel>& texels, double rank, Compare IsBefore)
{
    const auto position = texels.begin() + std::lround(rank * static_cast<double>(texels.size() - 1));
    std::nth_element(texels.begin(), position, texels.end(), IsBefore);

    return *position;
}

std::optional<std::size_t> FindChromeColorTexel(const DecodedImage& image)
{
    auto texels = CollectOpaqueTexels(image);

    if (texels.empty())
        return std::nullopt;

    const auto IsLessSaturated = [](const ChromeTexel& a, const ChromeTexel& b) {
        return a.saturation < b.saturation;
    };

    const double leastSaturation = SelectRank(texels, s_MedianRank, IsLessSaturated).saturation * s_HighlightSaturation;

    //At least the more saturated half stays. An image in gray has no color to tell its highlights by, and keeps all.
    const auto IsHighlight = [leastSaturation](const ChromeTexel& texel) {
        return texel.saturation < leastSaturation;
    };

    texels.erase(std::remove_if(texels.begin(), texels.end(), IsHighlight), texels.end());

    //The index tells texels of one value apart, so that the choice does not depend on the order nth_element leaves.
    const auto IsDarker = [](const ChromeTexel& a, const ChromeTexel& b) {
        return std::tie(a.value, a.index) < std::tie(b.value, b.index);
    };

    return SelectRank(texels, s_ColorRank, IsDarker).index;
}

bool IsNamedAfterGlove(std::string_view textureName)
{
    return ToLowerASCII(textureName).find(s_GloveWord) != std::string::npos;
}
} // namespace GoldSrcAssetConverter
