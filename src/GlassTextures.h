#if !defined(GLASS_TEXTURES_H)
#    define GLASS_TEXTURES_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "ConversionCommon.h"

#    include <array>
#    include <cstddef>
#    include <cstdint>
#    include <set>
#    include <string>
#    include <string_view>

//What the BSP and studio model conversions share of glass (docs/BSPConversion.md and docs/MDLConversion.md, "Glass"):
//the glass texture list, which names the textures that are glass, and the material glass takes.
namespace GoldSrcAssetConverter
{
//The glass texture list built into the converter, the JSON text of data/GlassTextures.json.
const char* GetBuiltInGlassTextures();

//Bytes of a glass texture name: those of a miptex name, without its terminator.
constexpr std::size_t GlassTextureNameLength = 15;

//The renderamt at and above which GoldSrc draws a translucent entity at full strength.
constexpr std::uint32_t MaxRenderAmount = 255;

//Reads the glass texture list text, an object whose "textures" array holds the texture names that are glass, into names,
//lowercased; other keys are ignored. Fails with a message when the text is not JSON, when "textures" is missing or not
//an array, or when a name is not a string of 1 to GlassTextureNameLength bytes.
bool ParseGlassTextureList(std::string_view text, std::set<std::string>& names, std::string& error);

//Whether the texture name is one of names (ParseGlassTextureList's), whatever the case of its ASCII letters.
bool IsGlassTextureName(const std::set<std::string>& names, std::string_view textureName);

//Whether the texture name says that it is glass or a lens: it contains "glass", whatever the case of its ASCII letters,
//or "Lens" or "_lens", as written, so that other words which happen to hold the letters do not count.
bool IsNamedAfterGlass(std::string_view textureName);

//The cache key part of the glass texture names (ParseGlassTextureList's): a digest of the sorted names, which the same
//list gives whatever its order, case or duplicates.
std::string MakeGlassTexturesKey(const std::set<std::string>& names);

//The cache key part of a conversion that exports no glass, which no glass texture list's key (MakeGlassTexturesKey) is.
constexpr char NoGlassKey[] = "0";

//The cache key part of the glass a conversion exports: the key of the glass texture names (MakeGlassTexturesKey) when
//bExportGlass is set, else NoGlassKey.
std::string MakeGlassKey(bool bExportGlass, const std::set<std::string>& names);

//What a glass material's name adds to its texture's.
constexpr char GlassMaterialSuffix[] = "_glass";

//The extensions of a glass material: thin glass lets light through (KHR_materials_transmission), bent by its index of
//refraction (KHR_materials_ior).
constexpr char TransmissionExtension[] = "KHR_materials_transmission";
constexpr char IorExtension[]          = "KHR_materials_ior";

//Glass: clear soda-lime glass, smooth enough for RTXPT's delta transmission, which it takes below a roughness of 0.04.
constexpr float GlassTransmission = 1.0f;
constexpr float GlassIOR          = 1.5f;
constexpr float GlassRoughness    = 0.0f;

//The alpha of the base color of a material that only transmission makes see-through.
constexpr double OpaqueBaseColorAlpha = 1.0;

//The base color factor of a glass material (RGB, linear) whose faces show a texture of the average linear color
//*pAverage (AverageLinearColor) at amount, up to MaxRenderAmount: transmission tints light by it at each face, so that
//light crossing a closed piece of glass, through two of its faces, takes white blended toward the average by amount /
//MaxRenderAmount, as GoldSrc blends a kRenderTransTexture entity over what lies behind it. Without texture (null), the
//glass is clear.
std::array<double, RGBChannels> MakeGlassTint(const std::array<double, RGBChannels>* pAverage, std::uint32_t amount);

//The tint light takes through both faces of a closed piece of glass, the square of MakeGlassTint's: the base color factor
//of a glass volume (KHR_materials_volume), whose square root RTXPT and Cycles take at each face.
std::array<double, RGBChannels> MakeGlassTransmittance(const std::array<double, RGBChannels>* pAverage, std::uint32_t amount);
} // namespace GoldSrcAssetConverter

#endif
