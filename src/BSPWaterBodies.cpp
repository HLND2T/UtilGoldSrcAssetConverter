#include "BSPWaterBodies.h"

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

//The coordinate of the plane normal at or above which the basis is chosen from the Y axis instead of the X axis, so the
//cross product never degenerates.
constexpr double s_BasisAxisThreshold = 0.9;

//The portal area below which a shared boundary is treated as having no area, as a fraction of the box's diagonal
//squared: scale aware, so the clipping's double-precision noise cannot merge cells that only touch at a vertex or edge.
constexpr double s_WaterPortalAreaEpsilon = 1e-12;

//Keeps the points of the convex polygon on the kept side of the half-space (dot(normal, point) - dist >= 0 for bFront,
//< 0 for the back), clipping it in place; the polygon may become empty.
static void ClipPolygonByHalfSpace(std::vector<Vector3d>& polygon, const Vector3d& normal, double dist, bool bFront)
{
    if (polygon.empty())
        return;

    std::vector<Vector3d> clipped;
    clipped.reserve(polygon.size() + 1);

    for (std::size_t i = 0; i < polygon.size(); ++i)
    {
        const auto& current = polygon[i];
        const auto& next    = polygon[(i + 1) % polygon.size()];

        const double dCurrent = Dot(normal, current) - dist;
        const double dNext    = Dot(normal, next) - dist;
        const bool   bCurrent = bFront ? dCurrent >= 0 : dCurrent < 0;
        const bool   bNext    = bFront ? dNext >= 0 : dNext < 0;

        if (bCurrent)
            clipped.push_back(current);

        if (bCurrent != bNext)
            clipped.push_back(current + (next - current) * (dCurrent / (dCurrent - dNext)));
    }

    polygon = std::move(clipped);
}

//The area of the planar polygon, whose vertices lie on the plane of the unit normal n.
static double PolygonArea(const std::vector<Vector3d>& polygon, const Vector3d& n)
{
    if (polygon.size() < 3)
        return 0;

    //A fan from the first vertex keeps the cross products small, so their sum does not cancel for polygons far from the
    //origin.
    const auto& first = polygon.front();
    Vector3d    sum{};

    for (std::size_t i = 1; i + 1 < polygon.size(); ++i)
        sum = sum + Cross(polygon[i] - first, polygon[i + 1] - first);

    return std::fabs(Dot(n, sum)) * 0.5;
}

//The area of the portal between two cells that part on planeIndex: the plane clipped by the box and every half-space
//that bounds the two cells around it. 0 when the portal is empty or has no area.
static double PortalArea(const BSPPointHull& hull, std::uint32_t planeIndex, const std::vector<BSPCellHalfSpace>& clip, const Vector3d& mins, const Vector3d& maxs)
{
    const auto& raw = hull.planes[planeIndex];

    const Vector3d normal{raw.normal.x, raw.normal.y, raw.normal.z};
    const double   length = Length(normal);

    if (!(length > 0) || !std::isfinite(length))
        return 0;

    const Vector3d n = normal * (1.0 / length);
    const double   d = static_cast<double>(raw.dist) / length;

    //The box's center projected onto the plane, and an orthonormal basis in it. The square below is centered on that
    //projection: every box point is within half the box diagonal of the center, and projecting onto the plane does not
    //increase that distance, so a square of the full diagonal contains the plane's box cross-section.
    const Vector3d center = (mins + maxs) * 0.5;
    const Vector3d origin = center + n * (d - Dot(n, center));

    Vector3d u       = std::fabs(n.x) < s_BasisAxisThreshold ? Cross(n, {1, 0, 0}) : Cross(n, {0, 1, 0});
    u                = u * (1.0 / Length(u));
    const Vector3d v = Cross(n, u);

    const double radius = Length(maxs - mins);

    std::vector<Vector3d> polygon = {
        origin + u * radius + v * radius,
        origin + u * radius - v * radius,
        origin - u * radius - v * radius,
        origin - u * radius + v * radius,
    };

    ClipPolygonByHalfSpace(polygon, {1, 0, 0}, mins.x, true);
    ClipPolygonByHalfSpace(polygon, {-1, 0, 0}, -maxs.x, true);
    ClipPolygonByHalfSpace(polygon, {0, 1, 0}, mins.y, true);
    ClipPolygonByHalfSpace(polygon, {0, -1, 0}, -maxs.y, true);
    ClipPolygonByHalfSpace(polygon, {0, 0, 1}, mins.z, true);
    ClipPolygonByHalfSpace(polygon, {0, 0, -1}, -maxs.z, true);

    for (const auto& halfSpace : clip)
    {
        const auto& clipPlane = hull.planes[halfSpace.plane];
        ClipPolygonByHalfSpace(polygon, {clipPlane.normal.x, clipPlane.normal.y, clipPlane.normal.z}, static_cast<double>(clipPlane.dist), halfSpace.bFront);

        if (polygon.size() < 3)
            return 0;
    }

    return PolygonArea(polygon, n);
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

    const double area     = PortalArea(hull, pathA[common].plane, clip, water.mins, water.maxs);
    const double diagonal = Length(water.maxs - water.mins);

    return area > s_WaterPortalAreaEpsilon * diagonal * diagonal;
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
            if (water.cells[i].contents != water.cells[j].contents || !AreCellsAdjacent(water, hull, i, j))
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
            body.contents = water.cells[i].contents;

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
