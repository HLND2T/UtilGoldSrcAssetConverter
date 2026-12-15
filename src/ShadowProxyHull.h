#if !defined(SHADOW_PROXY_HULL_H)
#    define SHADOW_PROXY_HULL_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPFileReader.h"
#    include "ShadowProxyTriangleTree.h"
#    include "TinyGLTF.h"

#    include <cstdint>
#    include <string>
#    include <vector>

//Hull 0 of a BSP, the tree GoldSrc traces points through (the engine's SV_HullPointContents on a model's first hull),
//which the shadow proxy's report checks the solids against: a sample of a solid should be in solid space. It is read
//from the planes, nodes and leaves as the BSP stores them, either from the spatial data a world model embeds
//(docs/GoldSrcBSPExtrasSchema.md, "spatialData") or from the BSP file itself.
namespace GoldSrcAssetConverter
{
//GoldSrc's CONTENTS_SOLID, the contents of the leaf all solid space shares.
constexpr std::int32_t BSPContentsSolid = -2;

//The root of a model whose tree is not known or cannot be used.
constexpr std::int32_t ShadowProxyUnknownHeadNode = -1;

//Where the hull came from.
enum class ShadowProxyHullSource : std::uint32_t
{
    None,
    WorldModel,
    BSP
};

//The hull 0 tree of every model the source has, as the BSP stores it: its planes, its nodes, the contents of its leaves
//and each model's root (ShadowProxyUnknownHeadNode for a model whose root is not known: visibility data knows the
//world's only).
struct ShadowProxyHull
{
    ShadowProxyHullSource     source{ShadowProxyHullSource::None};
    std::vector<BSPRawPlane>  planes;
    std::vector<BSPRawNode>   nodes;
    std::vector<std::int32_t> leafContents;
    std::vector<std::int32_t> headNodes;
};

//The report's name of a hull source: "none", "worldModel" or "bsp".
const char* GetShadowProxyHullSourceName(ShadowProxyHullSource source);

//The hull of the spatial data the world model embeds: its collision data, else its visibility data. The source is
//None when neither can be used. problem says why data the world model has cannot be used, also when the hull comes
//from the other data; it is empty when all the data it has is used or it has none.
void ReadShadowProxyHullFromWorldModel(const tinygltf::Model& world, ShadowProxyHull& hull, std::string& problem);

//The hull of a BSP file the converter has validated. A model whose tree cannot be used has no root; the source is None
//when the planes or nodes cannot be used at all.
void ReadShadowProxyHullFromBSP(const CBSPFileReader& reader, ShadowProxyHull& hull);

//The contents of the point in the hull 0 tree of model, in the model's coordinates, as GoldSrc's SV_HullPointContents
//finds them, in float: a point behind a node's plane goes to its back child, any other to its front child. False when
//the hull has no tree for the model.
bool GetShadowProxyHullContents(const ShadowProxyHull& hull, std::uint32_t model, const Vector3d& point, std::int32_t& contents);
} // namespace GoldSrcAssetConverter

#endif
