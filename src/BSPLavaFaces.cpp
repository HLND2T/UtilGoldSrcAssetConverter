#include "BSPLavaFaces.h"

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

//The brush models whose water entities all have a lava skin. The entities showing a model share its mesh, so one of
//another liquid keeps it from being lava.
static std::set<std::uint32_t> FindLavaModels(const BSPConversionSource& source)
{
    std::set<std::uint32_t> lavaModels;
    std::set<std::uint32_t> otherModels;

    for (const auto& brush : FindBrushWaterEntities(source.entities, source.entityInfos))
    {
        auto& models = brush.contents == BSPContentsLava ? lavaModels : otherModels;
        models.insert(brush.model);
    }

    for (const auto model : otherModels)
        lavaModels.erase(model);

    return lavaModels;
}

//Whether the world has lava on either side of the middle of face. The compile tools mirror most liquid faces, so the
//lava lies before one and behind the other.
static bool TouchesWorldLava(const CBSPFileReader& reader, const BSPPointHull& hull, const BSPRawFace& face)
{
    std::vector<Vector3> polygon;
    reader.ReadFacePolygon(face, polygon);

    if (polygon.empty())
        return false;

    Vector3d center;

    for (const auto& vertex : polygon)
        center = center + Vector3d{vertex.x, vertex.y, vertex.z};

    center = center * (1.0 / static_cast<double>(polygon.size()));

    const auto normal = reader.ReadFaceNormal(face);
    const auto offset = MakeUnitVector({normal.x, normal.y, normal.z}) * s_FaceSideDistance;

    for (const auto& point : {center + offset, center - offset})
    {
        std::int32_t contents = 0;

        if (GetPointHullContents(hull, BSPWorldModel, point, contents) && contents == BSPContentsLava)
            return true;
    }

    return false;
}

//Whether the miptex of slot has the color of lava and a name that tells no liquid.
static bool IsLavaColoredMiptex(const BSPConversionSource& source, std::uint32_t slot, CBSPTextureConverter& textures)
{
    const auto& miptexes = source.reader.GetMiptexes();

    if (slot >= miptexes.size() || !miptexes[slot].bPresent || !IsWaterLiquid(GetLiquidType(miptexes[slot].name)))
        return false;

    const auto color = textures.FindMiptexAverageColor(slot);

    return color && IsLavaColor(*color);
}

BSPModelFaces FindBSPLavaFaces(const BSPConversionSource& source, CBSPTextureConverter& textures)
{
    const auto& world  = source.world;
    const auto& reader = source.reader;

    BSPModelFaces faces;
    BSPPointHull  hull;

    //Whether each miptex the liquids on lava show has the color of lava: many faces share one, whose texels are averaged
    //once.
    std::map<std::uint32_t, bool> lavaColored;

    const bool bWorldHull = ReadPointHullFromBSP(reader, hull);
    const auto lavaModels = FindLavaModels(source);

    for (std::uint32_t model = 0; model < world.submodels.size(); ++model)
    {
        const bool bWorld       = model == BSPWorldModel;
        const bool bMayHoldLava = bWorld ? bWorldHull : lavaModels.count(model) != 0;

        if (!bMayHoldLava)
            continue;

        const auto& submodel = world.submodels[model];

        for (std::uint32_t i = 0; i < submodel.faceCount; ++i)
        {
            if (world.faces[submodel.firstFaceEntry + i].waterSurface == BSPNoSurface)
                continue;

            const auto face = submodel.firstFace + i;
            const auto data = reader.ReadFace(face);

            if (bWorld && !TouchesWorldLava(reader, hull, data))
                continue;

            const auto slot  = GetFaceMiptex(reader, data);
            auto       found = lavaColored.find(slot);

            if (found == lavaColored.end())
                found = lavaColored.emplace(slot, IsLavaColoredMiptex(source, slot, textures)).first;

            if (found->second)
                faces.emplace(model, face);
        }
    }

    return faces;
}
} // namespace GoldSrcAssetConverter
