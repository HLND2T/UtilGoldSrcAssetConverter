#include "GlassTextures.h"

#include "ConversionCommon.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iterator>

namespace GoldSrcAssetConverter
{
//The glass texture list key holding the names.
constexpr char s_GlassTexturesKey[] = "textures";

//What the name of a glass texture contains, in lower case (see IsNamedAfterGlass).
constexpr char s_GlassWord[] = "glass";

//What the name of the texture of a lens contains, in this case (see IsNamedAfterGlass).
constexpr std::string_view s_LensWords[] = {"Lens", "_lens"};

//Faces of a closed piece of glass that a ray crosses: it enters through one and leaves through another.
constexpr double s_GlassFacesCrossed = 2;

//Characters of the glass textures key: 16 of the 64 hexadecimal digits of a SHA-256 digest, which tell lists apart
//well enough.
constexpr std::size_t s_GlassTexturesKeyLength = 16;

//What separates the length of a name from the name in the text the glass textures key digests.
constexpr char s_GlassTexturesKeySeparator = ':';

const char* GetBuiltInGlassTextures()
{
    return
#include "BuiltInGlassTextures.inc"
        ;
}

static std::string ToLowerASCII(std::string_view text)
{
    std::string lower(text);

    for (auto& character : lower)
        character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));

    return lower;
}

bool ParseGlassTextureList(std::string_view text, std::set<std::string>& names, std::string& error)
{
    names.clear();

    const auto list = nlohmann::json::parse(text, nullptr, false);

    if (list.is_discarded() || !list.is_object())
    {
        error = "the glass texture list is not a JSON object";
        return false;
    }

    const auto found = list.find(s_GlassTexturesKey);

    if (found == list.end() || !found->is_array())
    {
        error = "the glass texture list has no \"textures\" array";
        return false;
    }

    for (const auto& name : *found)
    {
        const bool bString  = name.is_string();
        const auto nameText = bString ? std::string_view(name.get_ref<const std::string&>()) : std::string_view();
        const bool bName    = bString && !nameText.empty() && nameText.size() <= GlassTextureNameLength;

        if (!bName)
        {
            error = "a glass texture name is not a string of 1 to " + std::to_string(GlassTextureNameLength) + " bytes";
            return false;
        }

        names.insert(ToLowerASCII(nameText));
    }

    return true;
}

bool IsGlassTextureName(const std::set<std::string>& names, std::string_view textureName)
{
    return names.count(ToLowerASCII(textureName)) != 0;
}

bool IsNamedAfterGlass(std::string_view textureName)
{
    const auto IsInName = [&](std::string_view word) {
        return textureName.find(word) != std::string_view::npos;
    };

    const bool bGlass = ToLowerASCII(textureName).find(s_GlassWord) != std::string::npos;
    const bool bLens  = std::any_of(std::begin(s_LensWords), std::end(s_LensWords), IsInName);

    return bGlass || bLens;
}

std::string MakeGlassTexturesKey(const std::set<std::string>& names)
{
    //Each name follows its length, so that no other list of names, whatever bytes they hold, joins the same.
    std::string joined;

    for (const auto& name : names)
        joined += std::to_string(name.size()) + s_GlassTexturesKeySeparator + name;

    return HashBytes(joined.data(), joined.size()).substr(0, s_GlassTexturesKeyLength);
}

std::string MakeGlassKey(bool bExportGlass, const std::set<std::string>& names)
{
    return bExportGlass ? MakeGlassTexturesKey(names) : NoGlassKey;
}

std::array<double, RGBChannels> MakeGlassTransmittance(const std::array<double, RGBChannels>* pAverage, std::uint32_t amount)
{
    std::array<double, RGBChannels> transmittance{1.0, 1.0, 1.0};

    if (pAverage)
    {
        const double blend = static_cast<double>(std::min(amount, MaxRenderAmount)) / MaxRenderAmount;

        for (std::size_t channel = 0; channel < transmittance.size(); ++channel)
            transmittance[channel] = 1.0 - blend + blend * (*pAverage)[channel];
    }

    return transmittance;
}

std::array<double, RGBChannels> MakeGlassTint(const std::array<double, RGBChannels>* pAverage, std::uint32_t amount)
{
    auto tint = MakeGlassTransmittance(pAverage, amount);

    for (auto& channel : tint)
        channel = std::pow(channel, 1.0 / s_GlassFacesCrossed);

    return tint;
}
} // namespace GoldSrcAssetConverter
