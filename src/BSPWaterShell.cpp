#include "BSPWaterShell.h"

#include "BSPWaterGeometry.h"

#include <limits>
#include <utility>

namespace GoldSrcAssetConverter
{
//Splits the polygon by the subtree rooted at child, appending one fragment per leaf the polygon reaches: the polygon
//clipped to the leaf, with the leaf's index. The polygon lies on a plane, and the subtree's planes keep it there.
static void SplitPolygonBySubtree(std::vector<Vector3d> polygon, std::int32_t child, const BSPPointHull& hull, std::vector<std::pair<std::vector<Vector3d>, std::uint32_t>>& fragments)
{
    if (polygon.size() < 3)
        return;

    if (child < 0)
    {
        fragments.push_back({std::move(polygon), static_cast<std::uint32_t>(GetBSPChildLeaf(child))});
        return;
    }

    const auto& node  = hull.nodes[static_cast<std::size_t>(child)];
    const auto& plane = hull.planes[node.plane];

    auto front = polygon;
    ClipPolygonByHalfSpace(front, {plane.normal.x, plane.normal.y, plane.normal.z}, static_cast<double>(plane.dist), true);

    if (front.size() >= 3)
        SplitPolygonBySubtree(std::move(front), node.children[BSPFrontChild], hull, fragments);

    auto back = polygon;
    ClipPolygonByHalfSpace(back, {plane.normal.x, plane.normal.y, plane.normal.z}, static_cast<double>(plane.dist), false);

    if (back.size() >= 3)
        SplitPolygonBySubtree(std::move(back), node.children[BSPBackChild], hull, fragments);
}

//The kind of a boundary face against the given leaf contents.
static BSPWaterFaceKind ClassifyFace(std::int32_t contents)
{
    if (contents == BSPContentsEmpty)
        return BSPWaterFaceKind::Air;

    if (contents == BSPContentsSky)
        return BSPWaterFaceKind::Sky;

    return BSPWaterFaceKind::Solid;
}

//The value of MapLeafWaterCells for a leaf that is not one of the water's cells.
constexpr std::uint32_t s_NoWaterCell = std::numeric_limits<std::uint32_t>::max();

//The index into water.cells of each leaf of the hull, or s_NoWaterCell for a leaf that is not one of the water's cells.
static std::vector<std::uint32_t> MapLeafWaterCells(const BSPModelWater& water, const BSPPointHull& hull)
{
    std::vector<std::uint32_t> leafCells(hull.leafContents.size(), s_NoWaterCell);

    for (std::uint32_t i = 0; i < water.cells.size(); ++i)
        leafCells[water.cells[i].leaf] = i;

    return leafCells;
}

BSPWaterBodyShell FindWaterBodyShell(const BSPWaterBody& body, const BSPModelWater& water, const BSPPointHull& hull)
{
    BSPWaterBodyShell shell;

    const auto leafCells = MapLeafWaterCells(water, hull);

    for (const auto cellIndex : body.cells)
    {
        const auto& cell = water.cells[cellIndex];

        //The cell's path, walked again to find each node and its sibling subtree. ancestors holds the half-spaces the
        //walk has taken above the current node.
        std::int32_t                  node = hull.headNodes[water.model];
        std::vector<BSPCellHalfSpace> ancestors;

        for (std::size_t i = 0; i < cell.halfSpaces.size(); ++i)
        {
            const auto& bspNode   = hull.nodes[static_cast<std::size_t>(node)];
            const auto& halfSpace = cell.halfSpaces[i];

            //The cell's face on bspNode.plane: every other half-space of the cell clips the portal.
            std::vector<BSPCellHalfSpace> clip = ancestors;

            for (std::size_t j = i + 1; j < cell.halfSpaces.size(); ++j)
                clip.push_back(cell.halfSpaces[j]);

            std::vector<Vector3d> face = MakePortalPolygon(hull, bspNode.plane, clip, water.mins, water.maxs);

            if (HasPolygonArea(face, water.mins, water.maxs))
            {
                //The sibling subtree splits the face into fragments, each in one leaf on the other side.
                const auto sibling = bspNode.children[halfSpace.bFront ? BSPBackChild : BSPFrontChild];

                std::vector<std::pair<std::vector<Vector3d>, std::uint32_t>> fragments;
                SplitPolygonBySubtree(std::move(face), sibling, hull, fragments);

                for (auto& fragment : fragments)
                {
                    //Where the face's edge lies on a plane of the subtree, the clipping's noise can cut a sliver without
                    //area into the leaf beyond that plane; it borders nothing, so it neither makes a face nor mixes
                    //liquids.
                    if (!HasPolygonArea(fragment.first, water.mins, water.maxs))
                        continue;

                    const auto otherCell = leafCells[fragment.second];

                    //A fragment in a cell of the water is inside the body: a cell of its liquid that shares a boundary
                    //of area with it is part of it. Another liquid is unsupported and must degrade. The cells decide,
                    //not the leaf's contents: a brush's cells are all its skin's liquid, whatever contents its leaves
                    //were compiled with.
                    if (otherCell != s_NoWaterCell)
                    {
                        if (NormalizeLiquidContents(water.cells[otherCell].contents) != body.contents)
                            shell.bMixedLiquid = true;

                        continue;
                    }

                    shell.faces.push_back({ClassifyFace(hull.leafContents[fragment.second]), std::move(fragment.first)});
                }
            }

            node = bspNode.children[halfSpace.bFront ? BSPFrontChild : BSPBackChild];
            ancestors.push_back(halfSpace);
        }
    }

    return shell;
}
} // namespace GoldSrcAssetConverter
