#if !defined(SHADOW_PROXY_HULL_H)
#    define SHADOW_PROXY_HULL_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "ShadowProxyTriangleTree.h"
#    include "TinyGLTF.h"

#    include <array>
#    include <cstdint>
#    include <string>
#    include <vector>

//Hull 0 of a BSP, the tree GoldSrc traces points through (the engine's SV_HullPointContents on a model's first hull),
//which the shadow proxy's report checks the solids against: a sample of a solid should be in solid space. It is read
//from the planes, nodes and leaves as the BSP stores them, either from the spatial data a world model embeds
//(docs/GoldSrcBSPExtrasSchema.md, "spatialData") or from the BSP file itself.
namespace GoldSrcAssetConverter
{
class CBSPFileReader;

//GoldSrc's CONTENTS_SOLID, the contents of the leaf all solid space shares.
constexpr std::int32_t BSPContentsSolid = -2;

//Where the hull came from, as the report names it.
enum class ShadowProxyHullSource : std::uint32_t
{
    None,
    WorldModel,
    BSP
};

struct ShadowProxyHullPlane
{
    Vector3d normal;
    double   dist{};
};

//A node's children are nodes when not negative; a negative child c is leaf -1 - c.
struct ShadowProxyHullNode
{
    std::uint32_t               plane{};
    std::array<std::int32_t, 2> children{};
};

//The hull 0 tree of every model the source has: headNodes holds each model's root, -1 for a model whose root is not
//known (a world model with visibility data only knows the world's).
struct ShadowProxyHull
{
    ShadowProxyHullSource             source{ShadowProxyHullSource::None};
    std::vector<ShadowProxyHullPlane> planes;
    std::vector<ShadowProxyHullNode>  nodes;
    std::vector<std::int32_t>         leafContents;
    std::vector<std::int32_t>         headNodes;
};

//The hull of the spatial data the world model embeds: its collision data, else its visibility data, which has the
//world's tree only. An empty hull (source None) without either; false with the reason for data that is not valid.
bool ReadShadowProxyHull(const tinygltf::Model& world, ShadowProxyHull& hull, std::string& error);

//The hull of a BSP file the converter has validated.
void ReadShadowProxyHull(const CBSPFileReader& reader, ShadowProxyHull& hull);

//The contents of the point in the hull 0 tree of model, in the model's coordinates, as GoldSrc finds them: a point on
//a node's plane goes to its back. False when the hull has no tree for the model.
bool GetShadowProxyHullContents(const ShadowProxyHull& hull, std::uint32_t model, const Vector3d& point, std::int32_t& contents);
} // namespace GoldSrcAssetConverter

#endif
