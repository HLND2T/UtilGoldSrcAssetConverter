#include "BSPContentsLiquids.h"

#include "BSPConverterInternal.h"
#include "BSPPointHull.h"
#include "BSPWaterBodies.h"
#include "BSPWaterVolume.h"
#include "Vector3d.h"

#include <map>
#include <vector>

namespace GoldSrcAssetConverter
{
//The color of lava, chosen from the liquids on lava contents of 424 Sven Co-op maps (HLND2T/HLND2T-DiligentGraphics#3108):
//lava and molten metal have hues of 8 to 41 degrees and values of 0.58 and more; blood has hue 0, and the dark red and
//brown liquids values up to 0.33.
constexpr double s_MinLavaHue        = 5.0;
constexpr double s_MaxLavaHue        = 45.0;
constexpr double s_MinLavaSaturation = 0.7;
constexpr double s_MinLavaValue      = 0.45;

//The degrees of hue between red and yellow, over which green rises from the smallest component to the largest.
constexpr double s_RedToYellowHue = 60.0;

//How far from a face, in GoldSrc units, the contents of its sides are read.
constexpr double s_FaceSideDistance = 0.125;

bool IsLavaColor(const std::array<double, 3>& color)
{
    const auto [red, green, blue] = color;

    //Hues from red to yellow alone have this order.
    if (red <= 0 || red < green || green < blue)
        return false;

    const double range      = red - blue;
    const double saturation = range / red;

    if (red < s_MinLavaValue || saturation < s_MinLavaSaturation)
        return false;

    const double hue = s_RedToYellowHue * (green - blue) / range;

    return hue >= s_MinLavaHue && hue <= s_MaxLavaHue;
}

//The liquid of each brush model with water entities: the contents all of them have, or none (BSPContentsNotLiquid) when
//they differ, as the entities showing a model share its mesh.
static std::map<std::uint32_t, std::int32_t> FindModelLiquids(const BSPConversionSource& source)
{
    std::map<std::uint32_t, std::int32_t> liquids;

    for (const auto& brush : FindBrushWaterEntities(source.entities, source.entityInfos))
    {
        const auto [found, bFirst] = liquids.emplace(brush.model, brush.contents);

        if (!bFirst && found->second != brush.contents)
            found->second = BSPContentsNotLiquid;
    }

    return liquids;
}

//The liquid the world has on either side of the middle of face: lava before slime, and none (BSPContentsNotLiquid) for
//any other. The compile tools mirror most liquid faces, so the liquid lies before one and behind the other.
static std::int32_t FindWorldLiquid(const CBSPFileReader& reader, const BSPPointHull& hull, const BSPRawFace& face)
{
    std::vector<Vector3> polygon;
    reader.ReadFacePolygon(face, polygon);

    if (polygon.empty())
        return BSPContentsNotLiquid;

    Vector3d center;

    for (const auto& vertex : polygon)
        center = center + Vector3d{vertex.x, vertex.y, vertex.z};

    center = center * (1.0 / static_cast<double>(polygon.size()));

    const auto normal = reader.ReadFaceNormal(face);
    const auto offset = MakeUnitVector({normal.x, normal.y, normal.z}) * s_FaceSideDistance;

    auto liquid = BSPContentsNotLiquid;

    for (const auto& point : {center + offset, center - offset})
    {
        std::int32_t contents = 0;

        if (!GetPointHullContents(hull, BSPWorldModel, point, contents))
            continue;

        if (contents == BSPContentsLava)
            return BSPContentsLava;

        if (contents == BSPContentsSlime)
            liquid = BSPContentsSlime;
    }

    return liquid;
}

//What a miptex whose name tells no liquid is on slime and on lava contents: the latter takes its color, which is read
//once, as many faces share a miptex.
class CMiptexLiquids
{
public:
    CMiptexLiquids(const BSPConversionSource& source, CBSPTextureConverter& textures) :
        m_Source(source), m_Textures(textures)
    {
    }

    BSPContentsLiquid Find(std::uint32_t slot, std::int32_t contents)
    {
        const auto& miptexes = m_Source.reader.GetMiptexes();

        if (slot >= miptexes.size() || !miptexes[slot].bPresent || !IsWaterLiquid(GetLiquidType(miptexes[slot].name)))
            return BSPContentsLiquid::None;

        if (contents == BSPContentsSlime)
            return BSPContentsLiquid::Slime;

        return contents == BSPContentsLava && HasLavaColor(slot) ? BSPContentsLiquid::Lava : BSPContentsLiquid::None;
    }

private:
    bool HasLavaColor(std::uint32_t slot)
    {
        const auto found = m_LavaColored.find(slot);

        if (found != m_LavaColored.end())
            return found->second;

        const auto color        = m_Textures.FindMiptexAverageColor(slot);
        const bool bLavaColored = color && IsLavaColor(*color);
        m_LavaColored.emplace(slot, bLavaColored);

        return bLavaColored;
    }

    const BSPConversionSource&    m_Source;
    CBSPTextureConverter&         m_Textures;
    std::map<std::uint32_t, bool> m_LavaColored;
};

BSPContentsLiquids FindBSPContentsLiquids(const BSPConversionSource& source, CBSPTextureConverter& textures)
{
    const auto& world  = source.world;
    const auto& reader = source.reader;

    BSPContentsLiquids liquids;
    BSPPointHull       hull;
    CMiptexLiquids     miptexLiquids(source, textures);

    const bool bWorldHull   = ReadPointHullFromBSP(reader, hull);
    const auto modelLiquids = FindModelLiquids(source);

    for (std::uint32_t model = 0; model < world.submodels.size(); ++model)
    {
        const bool bWorld       = model == BSPWorldModel;
        const auto modelLiquid  = modelLiquids.find(model);
        const bool bMayHoldFace = bWorld ? bWorldHull : modelLiquid != modelLiquids.end();

        if (!bMayHoldFace)
            continue;

        const auto& submodel = world.submodels[model];

        for (std::uint32_t i = 0; i < submodel.faceCount; ++i)
        {
            if (world.faces[submodel.firstFaceEntry + i].waterSurface == BSPNoSurface)
                continue;

            const auto face     = submodel.firstFace + i;
            const auto data     = reader.ReadFace(face);
            const auto contents = bWorld ? FindWorldLiquid(reader, hull, data) : modelLiquid->second;
            const auto liquid   = miptexLiquids.Find(GetFaceMiptex(reader, data), contents);

            if (liquid != BSPContentsLiquid::None)
                liquids.emplace(std::make_pair(model, face), liquid);
        }
    }

    return liquids;
}
} // namespace GoldSrcAssetConverter
