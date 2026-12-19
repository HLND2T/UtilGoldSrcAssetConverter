#if !defined(BSP_GLASS_H)
#    define BSP_GLASS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPConverterInternal.h"
#    include "BSPPointHull.h"
#    include "Vector3d.h"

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

//Bytes of a glass texture name: those of a miptex name, without its terminator.
constexpr std::size_t GlassTextureNameLength = 15;

//The renderamt at and above which GoldSrc draws a translucent entity at full strength.
constexpr std::uint32_t MaxRenderAmount = 255;

//Reads the glass texture list text, an object whose "textures" array holds the miptex names that are glass, into names,
//lowercased; other keys are ignored. Fails with a message when the text is not JSON, when "textures" is missing or not
//an array, or when a name is not a string of 1 to GlassTextureNameLength bytes.
bool ParseGlassTextureList(std::string_view text, std::set<std::string>& names, std::string& error);

//Whether the miptex name is one of names (ParseGlassTextureList's), whatever the case of its ASCII letters.
bool IsGlassTextureName(const std::set<std::string>& names, const std::string& miptexName);

//The cache key part of the glass texture names (ParseGlassTextureList's): a digest of the sorted names, which the same
//list gives whatever its order, case or duplicates.
std::string MakeGlassTexturesKey(const std::set<std::string>& names);

//Whether miptex (a raw miptex index, NoMiptexIndex without texture lump) is a present texture on the source's glass
//texture list, and not a masked one (BSPMaskedTexturePrefix), whose holes alpha testing cuts out.
bool IsBSPGlassMiptex(const BSPConversionSource& source, std::uint32_t miptex);

//Units outside a glass face at which IsGlassFaceBuried probes the world's hull 0.
constexpr double GlassProbeDistance = 1.0;

//Units toward a glass face's centroid by which IsGlassFaceBuried first moves each corner it probes, so that a probe falls
//in front of the face rather than on the planes of the walls around it.
constexpr double GlassProbeInset = 1.0;

//Whether a glass face, whose corners are polygon and whose outward normal is normal in its model's coordinates, lies
//against solid world wherever its entities place it, at each of origins: its centroid and its corners moved toward it
//by GlassProbeInset (no further than the centroid), GlassProbeDistance along normal, are all CONTENTS_SOLID in the world
//model's hull 0. Such a face shares its plane with the world's face it lies on, as the back of a pane of glass with the
//poster behind it, which a ray through the glass then meets at the same distance as the face. hull must be usable (see
//GetPointHullContents); false without origins, without corners or when the world model has no tree.
bool IsGlassFaceBuried(const BSPPointHull& hull, const std::vector<Vector3>& polygon, const Vector3& normal, const std::vector<Vector3d>& origins);

//Units by which a buried glass face (IsGlassFaceBuried) is moved off the solid, against its outward normal: far more
//than the offset a ray tracer starts its next ray by, so that a ray leaving the glass there still meets the world's
//face behind it, and too little to see.
constexpr double GlassSolidGap = 0.125;

//Units within which a vertex touches a buried glass face (GetGlassSolidShift): from its plane, and outside its edges.
//Far below the size of a face, and far above the rounding of float coordinates over a map's extent.
constexpr double GlassTouchTolerance = 0.01;

//The cosine at and above which the outward normals of two buried glass faces are the same (GetGlassSolidShift), as
//those of the pieces of a face the compiler split.
constexpr double GlassSameNormalCosine = 0.9999;

//The displacement of a vertex of a glass face at position, in its model's coordinates, off the buried glass faces of the
//model (buriedFaces): GlassSolidGap against the sum of the outward normals of those it touches (on the plane and within
//the edges, GlassTouchTolerance), each normal once however many faces have it. Every face sharing the vertex moves it
//alike, so that the faces of the brush still meet: a corner of a pane recessed into a wall moves off the wall's planes
//on all sides, and a corner of the free front only off the side walls. Zero for a vertex that touches none.
Vector3d GetGlassSolidShift(const std::vector<BSPBuriedGlassFace>& buriedFaces, const Vector3& position);

//The glass of every model of the source, by model index. Its amount: for a brush model every entity of which draws it
//translucent, kRenderTransTexture or kRenderTransAdd with a renderamt above 0, the largest renderamt of those entities,
//up to MaxRenderAmount; 0 for the world, for a model no entity shows and for a model some entity draws otherwise. Render
//keys are read as the game DLL reads them: rendermode as an integer, renderamt as a number. Of a glass model, the glass
//faces (drawn faces of a glass texture) that lie against solid world (IsGlassFaceBuried) at the origins of all its
//entities are buried, unless one of them is drawn rotated (IsEntityDrawnRotated by renderFlags, MakeEntityRenderFlags').
//A model with buried faces is a GlassMovedOffSolid Info diagnostic; a hull 0 that cannot be read is a GlassMovedOffSolid
//warning, and buries nothing.
std::vector<BSPGlassModel> FindBSPGlassModels(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags, CConversionDiagnostics& diagnostics);

//The base color factor of a glass material (RGB, linear) whose faces show a texture of the average linear color
//*pAverage (CBSPTextureConverter::GetMiptexLinearAverage) at amount (a FindBSPGlassModels amount): transmission tints
//light by it at each face, so that light crossing a closed glass brush, through two of its faces, takes white blended
//toward the average by amount / MaxRenderAmount, as GoldSrc blends a kRenderTransTexture entity over what lies behind
//it. Without texture (null), the glass is clear.
std::array<double, 3> MakeGlassTint(const std::array<double, 3>* pAverage, std::uint32_t amount);
} // namespace GoldSrcAssetConverter

#endif
