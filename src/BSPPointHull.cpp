#include "BSPPointHull.h"

#include <cmath>
#include <utility>

namespace GoldSrcAssetConverter
{
//How far the cycle check has walked a node: not yet, under way below it, or all of its subtree.
enum class HullNodeWalk : std::uint8_t
{
    New,
    Open,
    Done
};

void DecodePointHullRecords(const BSPPointHullLump& planes, const BSPPointHullLump& nodes, const BSPPointHullLump& leaves, BSPPointHull& hull)
{
    hull.planes.resize(planes.count);
    hull.nodes.resize(nodes.count);
    hull.leafContents.resize(leaves.count);

    for (std::size_t i = 0; i < planes.count; ++i)
        hull.planes[i] = DecodeBSPPlane(planes.pData + i * BSPPlaneBytes);

    for (std::size_t i = 0; i < nodes.count; ++i)
        hull.nodes[i] = DecodeBSPNode(nodes.pData + i * BSPNodeBytes);

    for (std::size_t i = 0; i < leaves.count; ++i)
        hull.leafContents[i] = DecodeBSPLeafContents(leaves.pData + i * BSPLeafBytes);
}

bool ArePointHullRecordsValid(const BSPPointHull& hull)
{
    for (const auto& plane : hull.planes)
    {
        if (!std::isfinite(plane.normal.x) || !std::isfinite(plane.normal.y) || !std::isfinite(plane.normal.z) || !std::isfinite(plane.dist))
            return false;
    }

    for (const auto& node : hull.nodes)
    {
        if (node.plane >= hull.planes.size())
            return false;

        for (const auto child : node.children)
        {
            const bool bNode = child >= 0 && static_cast<std::size_t>(child) < hull.nodes.size();
            const bool bLeaf = child < 0 && static_cast<std::size_t>(GetBSPChildLeaf(child)) < hull.leafContents.size();

            if (!bNode && !bLeaf)
                return false;
        }
    }

    return true;
}

//Whether root is a leaf, or a node whose subtree holds no cycle: no node is below itself. walks keeps what earlier
//roots walked, so a subtree two roots share is walked once.
static bool IsAcyclicTree(const BSPPointHull& hull, std::int32_t root, std::vector<HullNodeWalk>& walks)
{
    if (root < 0 || walks[root] == HullNodeWalk::Done)
        return true;

    //Each node walked with the next of its children to walk.
    std::vector<std::pair<std::int32_t, std::size_t>> path{{root, 0}};
    walks[root] = HullNodeWalk::Open;

    while (!path.empty())
    {
        const auto node = path.back().first;

        if (path.back().second == BSPNodeChildren)
        {
            walks[node] = HullNodeWalk::Done;
            path.pop_back();
            continue;
        }

        const auto child = hull.nodes[node].children[path.back().second++];

        if (child < 0 || walks[child] == HullNodeWalk::Done)
            continue;

        if (walks[child] == HullNodeWalk::Open)
            return false;

        walks[child] = HullNodeWalk::Open;
        path.push_back({child, 0});
    }

    return true;
}

bool KeepUsablePointHullRoots(BSPPointHull& hull)
{
    std::vector<HullNodeWalk> walks(hull.nodes.size(), HullNodeWalk::New);
    bool                      bAllUsable = true;

    for (auto& headNode : hull.headNodes)
    {
        const bool bNode = headNode >= 0 && static_cast<std::size_t>(headNode) < hull.nodes.size();

        if (headNode == BSPUnknownHeadNode || (bNode && IsAcyclicTree(hull, headNode, walks)))
            continue;

        headNode   = BSPUnknownHeadNode;
        bAllUsable = false;
    }

    return bAllUsable;
}

bool ReadPointHullFromBSP(const CBSPFileReader& reader, BSPPointHull& hull)
{
    hull = {};

    const BSPPointHullLump planes{reader.GetLumpData(GoldSrcRender::BSPPlaneLump), reader.GetRecordCount(GoldSrcRender::BSPPlaneLump, BSPPlaneBytes)};
    const BSPPointHullLump nodes{reader.GetLumpData(GoldSrcRender::BSPNodeLump), reader.GetRecordCount(GoldSrcRender::BSPNodeLump, BSPNodeBytes)};
    const BSPPointHullLump leaves{reader.GetLumpData(GoldSrcRender::BSPLeafLump), reader.GetRecordCount(GoldSrcRender::BSPLeafLump, BSPLeafBytes)};
    const auto             modelCount = reader.GetRecordCount(GoldSrcRender::BSPModelLump, GoldSrcRender::BSPModelBytes);

    DecodePointHullRecords(planes, nodes, leaves, hull);

    if (!ArePointHullRecordsValid(hull))
    {
        hull = {};
        return false;
    }

    for (std::uint32_t model = 0; model < modelCount; ++model)
        hull.headNodes.push_back(reader.ReadModel(model).headNodes[BSPPointHullIndex]);

    //ValidateBSPAsset checks the world's tree; a submodel's tree that cannot be used leaves its model unchecked.
    KeepUsablePointHullRoots(hull);

    return true;
}

//A product of floats, as GoldSrc computes it. GoldSrc classifies a float point against float planes; each operation
//here is carried out in double and rounded to float: the double result of a product or a sum of floats rounds to the
//float result, so the classification is the engine's whatever precision the compiler keeps intermediate floats in.
static float MultiplyFloats(float a, float b)
{
    return static_cast<float>(static_cast<double>(a) * b);
}

//A sum of floats, as GoldSrc computes it.
static float AddFloats(float a, float b)
{
    return static_cast<float>(static_cast<double>(a) + b);
}

//The point's distance in front of the plane, as GoldSrc computes it: the point's coordinate on the axis of an axial
//plane, its dot product with the normal of another, less the plane's distance.
static float GetPlaneDistance(const BSPRawPlane& plane, const Vector3& point)
{
    const float coordinates[] = {point.x, point.y, point.z};

    if (plane.type >= 0 && plane.type < BSPAxialPlaneTypes)
        return AddFloats(coordinates[plane.type], -plane.dist);

    const auto dot = AddFloats(AddFloats(MultiplyFloats(plane.normal.x, point.x), MultiplyFloats(plane.normal.y, point.y)), MultiplyFloats(plane.normal.z, point.z));

    return AddFloats(dot, -plane.dist);
}

bool GetPointHullContents(const BSPPointHull& hull, std::uint32_t model, const Vector3d& point, std::int32_t& contents)
{
    if (model >= hull.headNodes.size() || hull.headNodes[model] < 0)
        return false;

    const Vector3 floatPoint{static_cast<float>(point.x), static_cast<float>(point.y), static_cast<float>(point.z)};

    auto child = hull.headNodes[model];

    //A tree visits each node once on the way down; more steps would mean a cycle, which the readers exclude.
    for (std::size_t step = 0; step <= hull.nodes.size(); ++step)
    {
        if (child < 0)
        {
            contents = hull.leafContents[static_cast<std::size_t>(GetBSPChildLeaf(child))];
            return true;
        }

        const auto& node  = hull.nodes[static_cast<std::size_t>(child)];
        const bool  bBack = GetPlaneDistance(hull.planes[node.plane], floatPoint) < 0;

        child = node.children[bBack ? BSPBackChild : BSPFrontChild];
    }

    return false;
}
} // namespace GoldSrcAssetConverter
