#if !defined(BSP_GLASS_H)
#    define BSP_GLASS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPConverterInternal.h"

#    include <array>
#    include <cstdint>
#    include <set>
#    include <string>
#    include <string_view>
#    include <vector>

//Glass (docs/BSPConversion.md, "Glass"): the faces of translucent brush entities whose texture is on the glass texture
//list become thin glass.
namespace GoldSrcAssetConverter
{
//The glass texture list built into the converter, the JSON text of data/GlassTextures.json.
const char* GetBuiltInGlassTextures();

//Reads the glass texture list text, an object whose "textures" array holds the miptex names that are glass, into names,
//lowercased; other keys are ignored. Fails with a message when the text is not JSON, when "textures" is missing or not
//an array, or when a name is not a string of 1 to GlassTextureNameLength bytes.
bool ParseGlassTextureList(std::string_view text, std::set<std::string>& names, std::string& error);

//Bytes of a glass texture name: those of a miptex name, without its terminator.
constexpr std::size_t GlassTextureNameLength = 15;

//Whether the miptex name is one of names (ParseGlassTextureList's), whatever the case of its ASCII letters.
bool IsGlassTextureName(const std::set<std::string>& names, const std::string& miptexName);

//The cache key part of the glass texture names (ParseGlassTextureList's): a digest of the sorted names, which the same
//list gives whatever its order, case or duplicates.
std::string MakeGlassTexturesKey(const std::set<std::string>& names);

//The renderamt at and above which GoldSrc draws a translucent entity at full strength.
constexpr std::uint32_t MaxRenderAmount = 255;

//The glass amount of every model of the source, by model index: for a brush model every entity of which draws it
//translucent, kRenderTransTexture or kRenderTransAdd with a renderamt above 0, the largest renderamt of those entities,
//up to MaxRenderAmount; 0 for the world, for a model no entity shows and for a model some entity draws otherwise. Render
//keys are read as the game DLL reads them: rendermode as an integer, renderamt as a number.
std::vector<std::uint32_t> FindBSPGlassModels(const BSPConversionSource& source);

//The base color factor of a glass material (RGB, linear) whose faces show a texture of the average linear color
//*pAverage (CBSPTextureConverter::GetMiptexLinearAverage) at amount (a FindBSPGlassModels amount): transmission tints
//light by it at each face, so that light crossing a closed glass brush, through two of its faces, takes white blended
//toward the average by amount / MaxRenderAmount, as GoldSrc blends a kRenderTransTexture entity over what lies behind
//it. Without texture (null), the glass is clear.
std::array<double, 3> MakeGlassTint(const std::array<double, 3>* pAverage, std::uint32_t amount);
} // namespace GoldSrcAssetConverter

#endif
