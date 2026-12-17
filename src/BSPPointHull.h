#if !defined(BSP_POINT_HULL_H)
#    define BSP_POINT_HULL_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPFileReader.h"
#    include "Vector3d.h"

#    include <cstddef>
#    include <cstdint>
#    include <vector>

//Hull 0 of a BSP, the tree GoldSrc traces points through (the engine's SV_HullPointContents on a model's first hull).
//It is the shared point-contents view of the BSP that both the shadow proxy's hull check and the water volume generator
//read: planes, nodes and the contents of leaves, and each model's root (BSPUnknownHeadNode for a model whose tree is
//not known or cannot be used).
namespace GoldSrcAssetConverter
{
//GoldSrc's CONTENTS_SOLID, the contents of the leaf all solid space shares.
constexpr std::int32_t BSPContentsSolid = -2;

//The root of a model whose tree is not known or cannot be used.
constexpr std::int32_t BSPUnknownHeadNode = -1;

//Hull 0, the first of the model's BSPMaxHulls hulls.
constexpr std::size_t BSPPointHullIndex = 0;

//The hull 0 tree of every model, as the BSP stores it: its planes, its nodes, the contents of its leaves and each
//model's root.
struct BSPPointHull
{
    std::vector<BSPRawPlane>  planes;
    std::vector<BSPRawNode>   nodes;
    std::vector<std::int32_t> leafContents;
    std::vector<std::int32_t> headNodes;
};

//The raw records of one hull 0 lump.
struct BSPPointHullLump
{
    const std::uint8_t* pData{};
    std::size_t         count{};
};

//Decodes the records of the three lumps into the hull's tables.
void DecodePointHullRecords(const BSPPointHullLump& planes, const BSPPointHullLump& nodes, const BSPPointHullLump& leaves, BSPPointHull& hull);

//Whether every plane is finite and every node names a plane and children the hull has.
bool ArePointHullRecordsValid(const BSPPointHull& hull);

//Replaces each root that is not a node of the hull or whose tree has a cycle by BSPUnknownHeadNode. The hull's records
//must be valid. False when it replaced one.
bool KeepUsablePointHullRoots(BSPPointHull& hull);

//The hull 0 of a BSP file the converter has validated: planes, nodes, leaf contents and each model's hull 0 root. False
//and an empty hull when the planes or nodes cannot be used at all; a model whose tree cannot be used has
//BSPUnknownHeadNode.
bool ReadPointHullFromBSP(const CBSPFileReader& reader, BSPPointHull& hull);

//The contents of the point in the hull 0 tree of model, in the model's coordinates, as GoldSrc's SV_HullPointContents
//finds them, in float: a point behind a node's plane goes to its back child, any other to its front child. False when
//the hull has no tree for the model. The records and the roots must already be usable: read the hull with
//ReadPointHullFromBSP, or accept it from ArePointHullRecordsValid and KeepUsablePointHullRoots, before querying it.
bool GetPointHullContents(const BSPPointHull& hull, std::uint32_t model, const Vector3d& point, std::int32_t& contents);
} // namespace GoldSrcAssetConverter

#endif
