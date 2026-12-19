#include "BSPGlass.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>

namespace GoldSrcAssetConverter
{
//GoldSrc's render modes of the translucent entities whose glass faces the converter exports as glass (const.h).
constexpr int s_RenderTransTexture = 2;
constexpr int s_RenderTransAdd     = 5;

//The glass texture list key holding the names.
constexpr char s_GlassTexturesKey[] = "textures";

//Faces of a closed glass brush that a ray crosses: it enters through one and leaves through another.
constexpr double s_GlassFacesCrossed = 2;

//Characters of the glass textures key: those of a SHA-256 digest, half of which tell lists apart well enough.
constexpr std::size_t s_GlassTexturesKeyLength = 16;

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
        const bool bName = name.is_string() && !name.get_ref<const std::string&>().empty() && name.get_ref<const std::string&>().size() <= GlassTextureNameLength;

        if (!bName)
        {
            error = "a glass texture name is not a string of 1 to " + std::to_string(GlassTextureNameLength) + " bytes";
            return false;
        }

        names.insert(ToLowerASCII(name.get_ref<const std::string&>()));
    }

    return true;
}

bool IsGlassTextureName(const std::set<std::string>& names, const std::string& miptexName)
{
    return names.count(ToLowerASCII(miptexName)) != 0;
}

std::string MakeGlassTexturesKey(const std::set<std::string>& names)
{
    std::string joined;

    for (const auto& name : names)
        joined += name + '\n';

    return HashBytes(joined.data(), joined.size()).substr(0, s_GlassTexturesKeyLength);
}

//The glass amount of an entity: its renderamt, up to MaxRenderAmount, when it draws its model translucent; 0 otherwise.
static std::uint32_t GetEntityGlassAmount(const BSPEntity& entity)
{
    const auto* pMode   = entity.FindValue("rendermode");
    const auto* pAmount = entity.FindValue("renderamt");

    const int  mode         = pMode ? std::atoi(pMode->c_str()) : 0;
    const bool bTranslucent = mode == s_RenderTransTexture || mode == s_RenderTransAdd;
    const auto amount       = pAmount ? std::atof(pAmount->c_str()) : 0.0;

    if (!bTranslucent || !(amount > 0))
        return 0;

    //A fraction of a unit still draws the entity, which the engine rounds when it converts the amount for blending.
    return static_cast<std::uint32_t>(std::clamp(std::ceil(amount), 1.0, static_cast<double>(MaxRenderAmount)));
}

std::vector<std::uint32_t> FindBSPGlassModels(const BSPConversionSource& source)
{
    std::vector<std::uint32_t> amounts(source.world.submodels.size());
    std::vector<bool>          opaqueModels(amounts.size());

    for (std::size_t i = 0; i < source.entities.size(); ++i)
    {
        const auto& info    = source.entityInfos[i];
        const bool  bInline = info.modelKind == BSPEntityModelKind::Inline && info.modelIndex > 0 && info.modelIndex < amounts.size();

        if (!bInline)
            continue;

        const auto amount = GetEntityGlassAmount(source.entities[i]);

        if (amount)
            amounts[info.modelIndex] = std::max(amounts[info.modelIndex], amount);
        else
            opaqueModels[info.modelIndex] = true;
    }

    for (std::size_t model = 0; model < amounts.size(); ++model)
    {
        if (opaqueModels[model])
            amounts[model] = 0;
    }

    return amounts;
}

std::array<double, 3> MakeGlassTint(const std::array<double, 3>* pAverage, std::uint32_t amount)
{
    std::array<double, 3> tint{1.0, 1.0, 1.0};

    if (pAverage)
    {
        const double blend = static_cast<double>(std::min(amount, MaxRenderAmount)) / MaxRenderAmount;

        for (std::size_t channel = 0; channel < tint.size(); ++channel)
            tint[channel] = std::pow(1.0 - blend + blend * (*pAverage)[channel], 1.0 / s_GlassFacesCrossed);
    }

    return tint;
}
} // namespace GoldSrcAssetConverter
