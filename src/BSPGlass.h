#if !defined(BSP_GLASS_H)
#    define BSP_GLASS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPConverterInternal.h"
#    include "BSPPointHull.h"
#    include "GlassTextures.h"
#    include "Vector3d.h"

#    include <cstdint>
#    include <vector>

//Glass (docs/BSPConversion.md, "Glass"): the faces of translucent brush entities whose texture is on the glass texture
//list (GlassTextures.h) become thin glass.
namespace GoldSrcAssetConverter
{
//Whether the drawn faces of model with the texture miptex (a raw miptex index, NoMiptexIndex without texture lump) are
//glass where the model is (FindBSPGlassModels): a present texture on the source's glass texture list, which is not a
//masked one (BSPMaskedTexturePrefix), whose holes alpha testing cuts out, and which the surface material list gives no
//material of its own (FindBSPSurfaceMaterial). A texture the light compiler made for a face counts as its original
//(FindOriginalMiptex).
bool IsBSPGlassMiptex(const BSPConversionSource& source, std::uint32_t model, std::uint32_t miptex);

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
//entities are buried, unless one of them is drawn rotated (IsEntityDrawnRotated).
//A model with buried faces is a GlassMovedOffSolid Info diagnostic; a hull 0 that cannot be read is a GlassMovedOffSolid
//warning, and buries nothing.
std::vector<BSPGlassModel> FindBSPGlassModels(const BSPConversionSource& source, CConversionDiagnostics& diagnostics);
} // namespace GoldSrcAssetConverter

#endif
