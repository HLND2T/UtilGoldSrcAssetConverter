#if !defined(BSP_GLASS_VOLUME_H)
#    define BSP_GLASS_VOLUME_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPConverterInternal.h"

#    include <vector>

//Glass volumes (docs/BSPConversion.md, "Glass"): the closed pieces of glass that take KHR_materials_volume, a medium a
//path tracer refracts light into and out of, instead of thin glass.
namespace GoldSrcAssetConverter
{
//Units within which a vertex lies on an edge of another triangle (CloseGlassPrimitive), and beyond which it lies apart
//from the edge's ends.
constexpr double GlassEdgeTolerance = 0.01;

//The step, in units, a glass volume's thickness is rounded to, so that panes as thick as each other share a material
//wherever they stand.
constexpr double GlassThicknessStep = 1.0 / 64;

//Units by which the boxes of the pieces of one primitive, and of the glass two entities show, must be apart to be volumes:
//where two pieces meet, a ray crosses both their faces at one distance and may miss one, and with it that it left or
//entered the glass.
constexpr double GlassVolumeSeparation = 0.125;

//Splits the triangles of primitive at the vertices of its other triangles that lie on their edges, as the compile tools
//leave them where they split a face or join faces of different sizes. The faces keep their planes; their records follow
//the triangles, and the new vertices interpolate the texture coordinates along the edge.
//Returns whether the primitive is then closed: every edge is shared by exactly two triangles that run along it in
//opposite directions, every triangle has an area, and its corners are counterclockwise about its normal
//(AlignPrimitiveWinding). A primitive that is not closed is left as it was.
bool CloseGlassPrimitive(BSPPrimitive& primitive);

//The thickness of the glass a closed primitive (CloseGlassPrimitive) bounds, rounded to GlassThicknessStep: the least
//width of its pieces, triangles joined by edges, along the normals of their faces. 0 when a piece has no width, or when
//its faces do not face out of it.
float MeasureGlassThickness(const BSPPrimitive& primitive);

//Whether the boxes of two pieces of a closed primitive are less than GlassVolumeSeparation apart, as those of pieces
//that touch, cross or hold each other are.
bool AreGlassPiecesMeeting(const BSPPrimitive& primitive);

//Makes volumes of the glass primitives of the models (glass is FindBSPGlassModels') that are closed by themselves, by
//faces of one material, whose pieces stand apart (GlassVolumeSeparation) from each other and from the glass every other
//entity shows: each moves to the variant of its material with its thickness (BSPMaterialKey::glassThickness). Glass that
//stays thin is unchanged, and a GlassVolumeDegraded Info diagnostic with the reason. Does nothing when the options
//export no glass volumes.
void AddBSPGlassVolumes(const BSPConversionSource& source, const std::vector<BSPGlassModel>& glass, CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models, CConversionDiagnostics& diagnostics);

//Moves the glass primitives of every model whose BSPGeometryKind::Surface holds other surfaces too to
//BSPGeometryKind::Glass, in their order: Cycles turns shadows off per object, and glass shadows no light. A model of glass
//alone keeps it in Surface. Runs after AddBSPGlassVolumes, which looks for glass in Surface.
void SeparateMixedGlass(const CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models);
} // namespace GoldSrcAssetConverter

#endif
