#if !defined(BSP_SURFACE_MATERIALS_H)
#    define BSP_SURFACE_MATERIALS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPConverterInternal.h"

#    include <cstdint>
#    include <string>
#    include <string_view>

//Surface materials (docs/BSPConversion.md, "Surface materials"): the faces of a map that a list of the request gives a
//material GoldSrc has no counterpart of, a mirror or water, by their model and the name of their texture.
namespace GoldSrcAssetConverter
{
//Reads the surface material list text, an object whose "surfaces" array holds objects of a "model" (a BSP model index),
//a "texture" (a miptex name of 1 to 15 bytes, whatever its case) and a "material" ("mirror" or "water"), into materials;
//other keys are ignored. Fails with a message when the text is not such a list or names a texture of a model twice.
bool ParseBSPSurfaceMaterials(std::string_view text, BSPSurfaceMaterials& materials, std::string& error);

//Whether every entry of the source's surface material list matches a drawn face; false with a message naming the first
//one that does not.
bool CheckBSPSurfaceMaterials(const BSPConversionSource& source, std::string& error);

//The material the source's list gives the drawn faces of model with the texture miptex (a raw miptex index,
//NoMiptexIndex without texture lump). A texture the light compiler made for a face (FindOriginalTexInfo) goes by the
//name of the original.
BSPSurfaceMaterial FindBSPSurfaceMaterial(const BSPConversionSource& source, std::uint32_t model, std::uint32_t miptex);

//The cache key part of a surface material list: a digest of its entries, the same whatever their order or case, or "0"
//without entries.
std::string MakeBSPSurfaceMaterialsKey(const BSPSurfaceMaterials& materials);

//The texinfo a face had before the light compiler gave it the texture miptex: ZHLT's HLRAD, for zhlt_embedlightmap,
//draws the light of a face into a copy of its texture named "__rad", the five digits of the original texinfo and
//characters of its own. BSPNoTexInfo for every other texture, and when the texinfo or its texture does not exist.
std::uint32_t FindOriginalTexInfo(const BSPConversionSource& source, std::uint32_t miptex);

//The miptex of FindOriginalTexInfo's texinfo, or miptex itself without one.
std::uint32_t FindOriginalMiptex(const BSPConversionSource& source, std::uint32_t miptex);

//Makes key name the original of its texture (FindOriginalMiptex), for a material that does not show the texture.
void UseOriginalMiptex(const BSPConversionSource& source, BSPMaterialKey& key);
} // namespace GoldSrcAssetConverter

#endif
