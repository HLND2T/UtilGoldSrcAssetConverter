#include "BSPWaterBodies.h"

#include "BSPWaterGeometry.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <utility>

namespace GoldSrcAssetConverter
{
//The skin contents of an entity, as EntvarsKeyvalue reads the FIELD_INTEGER "skin" key and PM_LinkContents returns it:
//the leading integer prefix of the value (atoi). 0 when the entity has no skin key, the value has no digits, or it is
//outside the int range (not a liquid contents either way).
static std::int32_t ReadSkinContents(const BSPEntity& entity)
{
    const auto* pSkin = entity.FindValue("skin");

    if (!pSkin)
        return 0;

    char*      pEnd  = nullptr;
    const auto value = std::strtol(pSkin->c_str(), &pEnd, 10);

    const auto minInt = static_cast<double>(std::numeric_limits<std::int32_t>::min());
    const auto maxInt = static_cast<double>(std::numeric_limits<std::int32_t>::max());

    if (pEnd == pSkin->c_str() || value < minInt || value > maxInt)
        return 0;

    return static_cast<std::int32_t>(value);
}

std::vector<BSPBrushWaterEntity> FindBrushWaterEntities(const std::vector<BSPEntity>& entities, const std::vector<BSPEntityInfo>& infos)
{
    std::vector<BSPBrushWaterEntity> water;

    for (std::size_t i = 0; i < entities.size() && i < infos.size(); ++i)
    {
        const auto contents = ReadSkinContents(entities[i]);

        //A liquid skin on an inline model is the signal for water, as CBaseDoor::Spawn makes func_water SOLID_NOT for a
        //nonzero skin. The converter cannot run the game DLL's spawn, so it accepts every inline model with a liquid
        //skin; a class that stays solid at runtime despite one would be misread as water.
        if (!IsLiquidContents(contents) || infos[i].modelKind != BSPEntityModelKind::Inline)
            continue;

        water.push_back({static_cast<std::uint32_t>(i), infos[i].modelIndex, contents});
    }

    return water;
}

std::vector<Vector3d> MakePortalPolygon(const BSPPointHull& hull, std::uint32_t planeIndex, const std::vector<BSPCellHalfSpace>& clip, const Vector3d& mins, const Vector3d& maxs)
{
    const auto& raw = hull.planes[planeIndex];

    const Vector3d normal{raw.normal.x, raw.normal.y, raw.normal.z};
    const double   length = Length(normal);

    if (!(length > 0) || !std::isfinite(length))
        return {};

    const Vector3d n = normal * (1.0 / length);
    const double   d = static_cast<double>(raw.dist) / length;

    std::vector<Vector3d> polygon = MakePlaneSquare(n, d, (mins + maxs) * 0.5, mins, maxs);
    ClipPolygonByBox(polygon, mins, maxs);

    for (const auto& halfSpace : clip)
    {
        const auto& clipPlane = hull.planes[halfSpace.plane];
        ClipPolygonByHalfSpace(polygon, {clipPlane.normal.x, clipPlane.normal.y, clipPlane.normal.z}, static_cast<double>(clipPlane.dist), halfSpace.bFront);

        if (polygon.size() < 3)
            return {};
    }

    return polygon;
}

//Whether two cells share a boundary of positive area: their paths part on opposite sides of one plane, and the portal
//that plane cuts from the two cells has area.
static bool AreCellsAdjacent(const BSPModelWater& water, const BSPPointHull& hull, std::uint32_t a, std::uint32_t b)
{
    const auto& pathA = water.cells[a].halfSpaces;
    const auto& pathB = water.cells[b].halfSpaces;

    std::size_t common = 0;

    while (common < pathA.size() && common < pathB.size() && pathA[common].plane == pathB[common].plane && pathA[common].bFront == pathB[common].bFront)
        ++common;

    //One path is a prefix of the other, or they part without a shared plane: not a face between two leaves.
    if (common == pathA.size() || common == pathB.size() || pathA[common].plane != pathB[common].plane)
        return false;

    //The clip is the common prefix and both cells' remaining half-spaces, which bound the portal around the shared plane.
    std::vector<BSPCellHalfSpace> clip;
    clip.reserve(pathA.size() + pathB.size() - 2);

    for (std::size_t i = 0; i < common; ++i)
        clip.push_back(pathA[i]);

    for (std::size_t i = common + 1; i < pathA.size(); ++i)
        clip.push_back(pathA[i]);

    for (std::size_t i = common + 1; i < pathB.size(); ++i)
        clip.push_back(pathB[i]);

    return HasPolygonArea(MakePortalPolygon(hull, pathA[common].plane, clip, water.mins, water.maxs), water.mins, water.maxs);
}

//The representative of a cell's group (path halving).
static std::uint32_t FindCellRoot(std::vector<std::uint32_t>& parent, std::uint32_t cell)
{
    while (parent[cell] != cell)
    {
        parent[cell] = parent[parent[cell]];
        cell         = parent[cell];
    }

    return cell;
}

std::vector<BSPWaterBody> FindWaterBodies(const BSPModelWater& water, const BSPPointHull& hull)
{
    std::vector<BSPWaterBody> bodies;

    const auto count = water.cells.size();

    if (!count || count > BSPMaxWaterCells)
        return bodies;

    std::vector<std::uint32_t> parent(count);

    for (std::uint32_t i = 0; i < count; ++i)
        parent[i] = i;

    for (std::uint32_t i = 0; i < count; ++i)
    {
        for (std::uint32_t j = 0; j < i; ++j)
        {
            if (NormalizeLiquidContents(water.cells[i].contents) != NormalizeLiquidContents(water.cells[j].contents) || !AreCellsAdjacent(water, hull, i, j))
                continue;

            const auto rootI = FindCellRoot(parent, i);
            const auto rootJ = FindCellRoot(parent, j);

            if (rootI != rootJ)
                parent[rootI] = rootJ;
        }
    }

    std::vector<BSPWaterBody> byRoot(count);

    for (std::uint32_t i = 0; i < count; ++i)
    {
        auto& body = byRoot[FindCellRoot(parent, i)];

        if (body.cells.empty())
            body.contents = NormalizeLiquidContents(water.cells[i].contents);

        body.cells.push_back(i);
    }

    bodies.reserve(count);

    for (auto& body : byRoot)
    {
        if (!body.cells.empty())
            bodies.push_back(std::move(body));
    }

    std::sort(bodies.begin(), bodies.end(), [](const BSPWaterBody& a, const BSPWaterBody& b) { return a.cells.front() < b.cells.front(); });

    for (std::uint32_t id = 0; id < bodies.size(); ++id)
        bodies[id].id = id;

    return bodies;
}
} // namespace GoldSrcAssetConverter
