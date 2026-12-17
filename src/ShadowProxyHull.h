#if !defined(SHADOW_PROXY_HULL_H)
#    define SHADOW_PROXY_HULL_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPPointHull.h"
#    include "TinyGLTF.h"

#    include <cstdint>
#    include <string>
#    include <vector>

//Hull 0 of a BSP, the tree GoldSrc traces points through (the engine's SV_HullPointContents on a model's first hull),
//which the shadow proxy's report checks the solids against: a sample of a solid should be in solid space. The shared
//point hull (BSPPointHull) is read either from the spatial data a world model embeds
//(docs/GoldSrcBSPExtrasSchema.md, "spatialData") or from the BSP file itself; the source records which.
namespace GoldSrcAssetConverter
{
//Where the hull came from.
enum class ShadowProxyHullSource : std::uint32_t
{
    None,
    WorldModel,
    BSP
};

//The hull 0 tree of every model the source has, and where it came from.
struct ShadowProxyHull : BSPPointHull
{
    ShadowProxyHullSource source{ShadowProxyHullSource::None};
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
} // namespace GoldSrcAssetConverter

#endif
