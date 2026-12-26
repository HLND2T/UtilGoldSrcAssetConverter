#include "BSPSurfaceMaterials.h"

#include "ConversionCommon.h"
#include "GlassTextures.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <limits>

namespace GoldSrcAssetConverter
{
//The keys of a surface material list.
constexpr char s_SurfacesKey[] = "surfaces";
constexpr char s_ModelKey[]    = "model";
constexpr char s_TextureKey[]  = "texture";
constexpr char s_MaterialKey[] = "material";

//The names of the materials a list gives.
constexpr char s_MirrorName[] = "mirror";
constexpr char s_WaterName[]  = "water";

//The cache key part of a conversion without surface materials.
constexpr char s_NoSurfaceMaterialsKey[] = "0";

//Characters of the cache key part of a list: 16 of the 64 hexadecimal digits of a SHA-256 digest, as the glass texture
//list's.
constexpr std::size_t s_SurfaceMaterialsKeyLength = 16;

//How the name of a texture HLRAD made for a face begins, and the digits of the original texinfo that follow.
constexpr std::string_view s_EmbeddedLightmapPrefix = "__rad";
constexpr std::size_t      s_TexInfoDigits          = 5;
constexpr std::uint32_t    s_DecimalBase            = 10;

//Reads an entry of a list; false when a field is missing or not valid.
static bool ParseSurface(const nlohmann::json& surface, BSPSurfaceMaterialTarget& target, BSPSurfaceMaterial& material)
{
    if (!surface.is_object())
        return false;

    const auto model   = surface.find(s_ModelKey);
    const auto texture = surface.find(s_TextureKey);
    const auto name    = surface.find(s_MaterialKey);

    const bool bFields = model != surface.end() && model->is_number_unsigned() && texture != surface.end() && texture->is_string() && name != surface.end() && name->is_string();

    if (!bFields)
        return false;

    const auto  modelIndex   = model->get<std::uint64_t>();
    const auto& textureName  = texture->get_ref<const std::string&>();
    const auto& materialName = name->get_ref<const std::string&>();

    const bool bModel   = modelIndex <= std::numeric_limits<std::uint32_t>::max();
    const bool bTexture = !textureName.empty() && textureName.size() <= GlassTextureNameLength && textureName.find('\0') == std::string::npos;

    if (materialName == s_MirrorName)
        material = BSPSurfaceMaterial::Mirror;
    else if (materialName == s_WaterName)
        material = BSPSurfaceMaterial::Water;
    else
        return false;

    target = {static_cast<std::uint32_t>(modelIndex), ToLowerASCII(textureName)};

    return bModel && bTexture;
}

bool ParseBSPSurfaceMaterials(std::string_view text, BSPSurfaceMaterials& materials, std::string& error)
{
    materials.clear();

    const auto list = nlohmann::json::parse(text, nullptr, false);

    if (list.is_discarded() || !list.is_object())
    {
        error = "the surface material list is not a JSON object";
        return false;
    }

    const auto surfaces = list.find(s_SurfacesKey);

    if (surfaces == list.end() || !surfaces->is_array())
    {
        error = "the surface material list has no \"surfaces\" array";
        return false;
    }

    for (std::size_t i = 0; i < surfaces->size(); ++i)
    {
        const auto label = "entry " + std::to_string(i) + " of the surface material list";

        BSPSurfaceMaterialTarget target;
        BSPSurfaceMaterial       material{};

        if (!ParseSurface((*surfaces)[i], target, material))
        {
            error = label + " needs a \"model\" index, a \"texture\" name of 1 to " + std::to_string(GlassTextureNameLength) + " bytes and a \"material\", \"mirror\" or \"water\"";
            return false;
        }

        if (!materials.emplace(std::move(target), material).second)
        {
            error = label + " names a texture of a model a second time";
            return false;
        }
    }

    return true;
}

std::uint32_t FindOriginalTexInfo(const BSPConversionSource& source, std::uint32_t miptex)
{
    const auto& miptexes = source.reader.GetMiptexes();

    if (miptex >= miptexes.size() || !miptexes[miptex].bPresent)
        return BSPNoTexInfo;

    const std::string_view name = miptexes[miptex].name;

    if (name.size() < s_EmbeddedLightmapPrefix.size() + s_TexInfoDigits || name.substr(0, s_EmbeddedLightmapPrefix.size()) != s_EmbeddedLightmapPrefix)
        return BSPNoTexInfo;

    std::uint32_t texInfo = 0;

    for (const char digit : name.substr(s_EmbeddedLightmapPrefix.size(), s_TexInfoDigits))
    {
        if (digit < '0' || digit > '9')
            return BSPNoTexInfo;

        texInfo = texInfo * s_DecimalBase + static_cast<std::uint32_t>(digit - '0');
    }

    if (texInfo >= source.reader.GetRecordCount(GoldSrcRender::BSPTexInfoLump, BSPTexInfoBytes))
        return BSPNoTexInfo;

    const auto original  = static_cast<std::uint32_t>(source.reader.ReadTexInfo(texInfo).miptex);
    const bool bOriginal = original != miptex && original < miptexes.size() && miptexes[original].bPresent;

    return bOriginal ? texInfo : BSPNoTexInfo;
}

std::uint32_t FindOriginalMiptex(const BSPConversionSource& source, std::uint32_t miptex)
{
    const auto texInfo = FindOriginalTexInfo(source, miptex);

    return texInfo == BSPNoTexInfo ? miptex : static_cast<std::uint32_t>(source.reader.ReadTexInfo(texInfo).miptex);
}

void UseOriginalMiptex(const BSPConversionSource& source, BSPMaterialKey& key)
{
    const auto original = FindOriginalMiptex(source, key.miptex);

    if (original == key.miptex)
        return;

    const auto slot = std::find(source.bindingSlots.begin(), source.bindingSlots.end(), original);

    key.miptex  = original;
    key.binding = slot == source.bindingSlots.end() ? MissingBinding : static_cast<std::uint32_t>(slot - source.bindingSlots.begin());
}

BSPSurfaceMaterial FindBSPSurfaceMaterial(const BSPConversionSource& source, std::uint32_t model, std::uint32_t miptex)
{
    if (source.surfaceMaterials.empty())
        return BSPSurfaceMaterial::None;

    const auto& miptexes = source.reader.GetMiptexes();
    const auto  original = FindOriginalMiptex(source, miptex);

    if (original >= miptexes.size() || !miptexes[original].bPresent)
        return BSPSurfaceMaterial::None;

    const auto found = source.surfaceMaterials.find({model, ToLowerASCII(miptexes[original].name)});

    return found == source.surfaceMaterials.end() ? BSPSurfaceMaterial::None : found->second;
}

//Whether a drawn face of model has the texture of the lowercased name texture.
static bool HasDrawnTexture(const BSPConversionSource& source, std::uint32_t model, const std::string& texture)
{
    const auto& world    = source.world;
    const auto& miptexes = source.reader.GetMiptexes();

    if (model >= world.submodels.size() || miptexes.empty())
        return false;

    const auto& submodel = world.submodels[model];

    for (std::uint32_t i = 0; i < submodel.faceCount; ++i)
    {
        if (world.faces[submodel.firstFaceEntry + i].surface == BSPNoSurface)
            continue;

        const auto face     = source.reader.ReadFace(submodel.firstFace + i);
        const auto original = FindOriginalMiptex(source, static_cast<std::uint32_t>(source.reader.ReadTexInfo(face.texInfo).miptex));

        if (original < miptexes.size() && miptexes[original].bPresent && ToLowerASCII(miptexes[original].name) == texture)
            return true;
    }

    return false;
}

bool CheckBSPSurfaceMaterials(const BSPConversionSource& source, std::string& error)
{
    for (const auto& [target, material] : source.surfaceMaterials)
    {
        const auto& [model, texture] = target;

        if (!HasDrawnTexture(source, model, texture))
        {
            bool bLatin1{};
            error = "the surface material list names texture \"" + MakeJSONString(texture, bLatin1) + "\" of model " + std::to_string(model) + ", which draws no face with it";
            return false;
        }
    }

    return true;
}

std::string MakeBSPSurfaceMaterialsKey(const BSPSurfaceMaterials& materials)
{
    if (materials.empty())
        return s_NoSurfaceMaterialsKey;

    //Each name follows its length, so that no other list, whatever bytes its names hold, joins the same.
    std::string joined;

    for (const auto& [target, material] : materials)
        joined += std::to_string(target.first) + ':' + std::to_string(static_cast<std::uint32_t>(material)) + ':' + std::to_string(target.second.size()) + ':' + target.second;

    return HashBytes(joined.data(), joined.size()).substr(0, s_SurfaceMaterialsKeyLength);
}
} // namespace GoldSrcAssetConverter
