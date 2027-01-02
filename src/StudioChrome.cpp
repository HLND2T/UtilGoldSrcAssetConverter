#include "StudioChrome.h"

#include "ConversionCommon.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace GoldSrcAssetConverter
{
//A painted highlight fades to white: its texels have less than this share, 9 / 10, of the median saturation of the texels.
constexpr std::uint32_t s_HighlightSaturationNumerator   = 9;
constexpr std::uint32_t s_HighlightSaturationDenominator = 10;

constexpr double s_MedianRank = 0.5;

//The rank of the color among the texels without highlights, from the darkest to the brightest. The darker ones show the
//painted surroundings rather than the metal.
constexpr double s_ColorRank = 0.9;

//What the name of a glove's texture contains, in lower case (see IsNamedAfterGlove).
constexpr char s_GloveWord[] = "glove";

//A palette entry by its index, with its highest channel, the distance to its lowest one, and the number of texels that use it.
//Its saturation, as HSV has it, is chroma / value, and 0 for black, whose value counts as 1.
struct ChromeEntry
{
    std::uint32_t value{};
    std::uint32_t chroma{};
    std::size_t   texels{};
    std::uint8_t  index{};
};

//The entries of image's palette in selection that its texels use.
static std::vector<ChromeEntry> CollectUsedEntries(const GoldSrcRender::MDLTextureImage& image, const PaletteSelection& selection)
{
    std::array<std::size_t, GoldSrcRender::MDLPaletteColors> texels{};

    for (const auto index : image.indices)
        ++texels[index];

    std::vector<ChromeEntry> entries;

    for (std::size_t i = 0; i < texels.size(); ++i)
    {
        if (!texels[i] || !selection[i])
            continue;

        const auto* pColor             = image.palette.data() + i * GoldSrcRender::MDLPaletteColorBytes;
        const auto [pLowest, pHighest] = std::minmax_element(pColor, pColor + GoldSrcRender::MDLPaletteColorBytes);

        ChromeEntry entry;
        entry.value  = std::max<std::uint32_t>(*pHighest, 1);
        entry.chroma = *pHighest - *pLowest;
        entry.texels = texels[i];
        entry.index  = static_cast<std::uint8_t>(i);
        entries.push_back(entry);
    }

    return entries;
}

//The entry of the texel at rank, from 0 for the first to 1 for the last, of the texels of entries, which is not empty, in the
//order of IsBefore. Entries that are equal in it keep the order of the palette.
template <typename Compare>
static ChromeEntry SelectRank(std::vector<ChromeEntry> entries, double rank, Compare IsBefore)
{
    std::stable_sort(entries.begin(), entries.end(), IsBefore);

    std::size_t texels = 0;

    for (const auto& entry : entries)
        texels += entry.texels;

    auto position = static_cast<std::size_t>(std::llround(rank * static_cast<double>(texels - 1)));
    auto selected = entries.begin();

    while (position >= selected->texels)
    {
        position -= selected->texels;
        ++selected;
    }

    return *selected;
}

std::optional<std::size_t> FindChromeColorTexel(const GoldSrcRender::MDLTextureImage& image, const PaletteSelection& selection)
{
    auto entries = CollectUsedEntries(image, selection);

    if (entries.empty())
        return std::nullopt;

    //Saturations are compared as products of integers, which are exact.
    const auto IsLessSaturated = [](const ChromeEntry& a, const ChromeEntry& b) {
        return a.chroma * b.value < b.chroma * a.value;
    };

    const auto median = SelectRank(entries, s_MedianRank, IsLessSaturated);

    //At least the more saturated half stays. An image in gray has no color to tell its highlights by, and keeps all.
    const auto IsHighlight = [&median](const ChromeEntry& entry) {
        return s_HighlightSaturationDenominator * entry.chroma * median.value < s_HighlightSaturationNumerator * median.chroma * entry.value;
    };

    entries.erase(std::remove_if(entries.begin(), entries.end(), IsHighlight), entries.end());

    const auto IsDarker = [](const ChromeEntry& a, const ChromeEntry& b) {
        return a.value < b.value;
    };

    const auto color = SelectRank(entries, s_ColorRank, IsDarker);
    const auto texel = std::find(image.indices.begin(), image.indices.end(), color.index);

    return static_cast<std::size_t>(texel - image.indices.begin());
}

bool IsNamedAfterGlove(std::string_view textureName)
{
    return ToLowerASCII(textureName).find(s_GloveWord) != std::string::npos;
}
} // namespace GoldSrcAssetConverter
