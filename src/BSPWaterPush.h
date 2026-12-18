#if !defined(BSP_WATER_PUSH_H)
#    define BSP_WATER_PUSH_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPPointHull.h"
#    include "BSPWaterBodies.h"
#    include "BSPWaterMesh.h"
#    include "BSPWaterPlacement.h"
#    include "BSPWaterShell.h"
#    include "BSPWaterSurface.h"
#    include "BSPWaterVolume.h"

#    include <vector>

//Pushes the solid faces of each water body's closed mesh into the solid behind them, and its faces against other water
//into that water: a ray that reaches the body through its surface must not meet its shell where the shell lies on a
//visible wall or floor, or it would leave the water there and refract or reflect off the wall; and a ray from one body
//into another must enter the other before it leaves the first, or it would leave the water between them.
namespace GoldSrcAssetConverter
{
//How far PushWaterBodyMeshes first tries to push a body's solid faces into the solid, in GoldSrc units.
constexpr double BSPWaterPushDistance = 1.0;

//The least distance PushWaterBodyMeshes halves the first down to.
constexpr double BSPWaterMinPushDistance = 1.0 / 8.0;

//Pushes the Solid triangles of each closed mesh into the solid behind them and its Liquid triangles into the other
//liquid beyond them; the top (Air) and Sky triangles stay where they are. For d from BSPWaterPushDistance, halved down
//to BSPWaterMinPushDistance:
//1. Vertices: a vertex of pushed (Solid and Liquid) triangles only moves; a vertex where they and other triangles meet
//   keeps its place for the others and gets a copy for each run of pushed triangles around it, which moves, unless the
//   run is pinned: where it ends at a Sky triangle, or one in the plane of the pushed triangle there (a ceiling flush
//   with the top), the vertex stays for the run too. A strip there would lie in the sky, or could not continue the
//   plane of the triangle that stays, and would stand against what lies beyond it. A moved vertex is offset by d along
//   the normal of each plane of its pushed triangles (the shell faces' outward normals), exactly where at most three
//   independent planes meet (straight back from a wall, to the mitre of a convex corner), else as near as least
//   squares put it; the directions those leave free keep it, as near as least squares put it, in the plane of each
//   strip from it.
//2. Strips: each edge between a pushed triangle and an Air triangle gets a strip from the edge to the moved edge, of
//   the pushed triangle's kind and source: two triangles, or the one with area where a pinned vertex stays, or none
//   where both do. A strip continues the Air triangle's plane into what hides the pushed triangle. When the mesh with
//   such strips fails a check (the ground level with the water surface, or falling away from it), the strips of the
//   whole body leave the Air triangles' planes at 45 degrees instead, away from their normals (down from the top), and
//   bSlopedWaterline is set; a body without strips tries only the first.
//3. Checks: each moved triangle keeps its facing and has area (HasPolygonArea), as does each strip triangle. The convex
//   hull of each moved triangle and its moved vertices offset twice as far, and the weld distance further, so the
//   shells on either side of a wall twice d thick stay apart, is hidden, but for its face through the triangle, the
//   shell's own. So is the hull of each strip from a Solid triangle and its moved edge offset by d along the strip's
//   outward normal, the solid beyond the strip. A strip from a Liquid triangle goes down as a hull's face does, but its
//   pieces in the world's solid are not hidden there: each piece in the other water lies in it up to its surface, and
//   what lies beyond it, the air over that surface or the water under it, meets only the other water's faces that face
//   its way; the hull of each piece in the solid and the piece offset along the strip's outward normal as far as beyond
//   a Solid strip there (d at the moved edge, narrowing to nothing at the edge that stays) is hidden, so a level strip
//   reaching past thin water onto level ground fails as a Solid one's, and a sloped one passes. Every edge pairs with
//   one running back, the volume is positive, and no two triangles cross (DoTrianglesCross) where one of them moved or
//   is a strip, even when they share a vertex.
//   Hidden: each of a hull's faces goes down the world's tree, offset by the placement's origin into the world's
//   coordinates; a piece on a node's plane goes to the side the hull's inside is, and a piece without area may be
//   anywhere. A piece in a leaf ClassifyPlacedContents finds Solid is hidden. So is a piece in the world's liquid when
//   the body is a brush entity's, or when the body is the world's and leafBodies gives the leaf to other bodies only:
//   where solid brushes meet only along an edge, the water diagonally across it may be another body's, which a vertex
//   moving out from both of the edge's faces reaches at any distance. And so is a piece in the world's air that, taken down the trees of brushWater's other
//   entities as PlaceWaterBodyShells places an air face, lies in their water: a Liquid triangle's hull lies in the
//   water beyond it, and a Solid triangle's may reach that water where a vertex moves out from both. The leaves of that
//   water are the mesh's hidingWater: water both sides of the shell there, it must be a volume with the body, in its
//   liquid (RelateWaterBodies). A piece not hidden no wider (IsPolygonWiderThan) than the body's weld distance,
//   BSPWaterWeldTolerances of GetWaterTolerance of its vertices' largest coordinate, with every vertex within that of
//   the plane of the shell face the hull starts from, may be the rounding of the map's faces: the top's vertices, from
//   the turbulent faces, stray that far from the shell's planes. The faces, not the hull, go down: a leaf that is not
//   solid within a hull without reaching its faces would be a sealed void in the solid, which the compile tools fill.
//   The brush entities' water is taken to enclose no air within a hull either: their brushes, built to hold water, do
//   not hollow out a pocket that small.
//Local retry: for a mesh without Liquid triangles whose last uniform attempt failed because a wall triangle
//turned over, collapsed or reached its own water, try the least d again. Limit each offset to an eighth of the
//shortest edge in its run. For each hull reaching air or the body's own water, mark its nearest moving vertex.
//Apply the marks together before retrying, at most three rounds per waterline slope. Keep the pins when changing
//slope. If this fixes all corners of a triangle in place, push its center instead and check the whole clearance
//pyramid. The three replacement triangles must pass the facing, closure and crossing checks. No strip is exempt.
//The first d and strips that pass replace the mesh, with pushDistance d. When none passes and the mesh has Liquid and
//Solid triangles, the tries run again with the Liquid triangles kept, as Sky ones are: they stay on the boundary for
//the water beyond to move over them, and pin the Solid runs that end at them, so no Solid triangle's hull reaches past
//their plane. When none passes then either, or the world has no tree, the mesh stays as welded and its result is
//Exposed; a mesh of Liquid and Air triangles whose Liquid ones cannot move stays as welded, Closed. Meshes that are not
//Closed, and those without Solid or Liquid triangles, are kept as they are. A pushed triangle whose vertices are all
//pinned stays on its shell face, though the body is pushed. bLiquidStays, which stays set when WeldWaterBodyMeshes set
//it for a Liquid part the top covers, tells whether a Liquid triangle stays on the boundary (RelateWaterBodies).
//The work counts, for each closed body, a pass over its triangles' corners pairing their edges, and for each round of
//tries (with the Liquid triangles pushed, then kept) two (walking each vertex's fan, counting the strips); for each
//try, one for each constraint on a moved vertex, a pass over the corners of the mesh with its strips, building each
//convex hull, its points for each three of them, and taking its faces, and each strip from a Liquid triangle, down the
//trees as PlaceWaterBodyShells counts it, then a pass over the corners pairing the edges, one for each triangle
//measuring the volume and its bounds, and one for each pair of triangles whose bounds the crossing test compares. The
//local retry also counts the pin mask, incident edges, rejected triangle corners and center splits. The
//held vertices are the vertices and triangles' corners of the mesh being tried, held before it is built, and the hull
//faces' pieces on their way down and in the world's air. shells, surfaces and turbulentFaces must be those
//WeldWaterBodyMeshes took, meshes its result, placement the placement of their model, leafBodies the bodies of each
//leaf of its water (MapWaterLeavesToBodies; only the world's are used), and brushWater the placements of the map's
//brush entity water, which may include placement's own entity.
BSPWaterMeshes PushWaterBodyMeshes(const BSPWaterMeshes& meshes, const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBodySurface>& surfaces, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPPointHull& hull, const BSPWaterPlacement& placement, const BSPWaterLeafBodies& leafBodies, const std::vector<BSPWaterPlacement>& brushWater, const BSPWaterBudget& budget = {});
} // namespace GoldSrcAssetConverter

#endif
