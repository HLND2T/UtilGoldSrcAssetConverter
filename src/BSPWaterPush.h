#if !defined(BSP_WATER_PUSH_H)
#    define BSP_WATER_PUSH_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPPointHull.h"
#    include "BSPWaterMesh.h"
#    include "BSPWaterPlacement.h"
#    include "BSPWaterShell.h"
#    include "BSPWaterSurface.h"
#    include "BSPWaterVolume.h"

#    include <vector>

//Pushes the solid faces of each water body's closed mesh into the solid behind them: a ray that reaches the body
//through its surface must not meet its shell where the shell lies on a visible wall or floor, or it would leave the
//water there and refract or reflect off the wall.
namespace GoldSrcAssetConverter
{
//How far PushWaterBodyMeshes first tries to push a body's solid faces into the solid, in GoldSrc units.
constexpr double BSPWaterPushDistance = 1.0;

//The least distance PushWaterBodyMeshes halves the first down to.
constexpr double BSPWaterMinPushDistance = 1.0 / 8.0;

//Pushes the Solid triangles of each closed mesh into the solid behind them; the top (Air), Sky and Liquid triangles
//stay where they are. For d from BSPWaterPushDistance, halved down to BSPWaterMinPushDistance:
//1. Vertices: a vertex of Solid triangles only moves; a vertex where Solid and other triangles meet keeps its place for
//   the others and gets a copy for each run of Solid triangles around it, which moves, unless the run is pinned: where
//   it ends at a triangle that is not Air, or one in the plane of the Solid triangle there (a ceiling flush with the
//   top), the vertex stays for the run too. A strip there would lie in another liquid, which the world's tree does not
//   tell from air, or in the sky, or could not continue the plane of the triangle that stays, and would stand against
//   what lies beyond it. A moved vertex is offset by d along the normal of each plane of its Solid triangles (the
//   shell faces' outward normals), exactly where at most three independent planes meet (straight back from a wall, to
//   the mitre of a convex corner), else as near as least squares put it; the directions those leave free keep it, as
//   near as least squares put it, in the plane of each strip from it.
//2. Strips: each edge between a Solid triangle and an Air triangle gets a strip from the edge to the moved edge,
//   Solid triangles of the same source: two, or the one with area where a pinned vertex stays, or none where both do.
//   A strip continues the Air triangle's plane into the solid. When the mesh with such strips fails a check (the
//   ground level with the water surface, or falling away from it), the strips of the whole body leave the Air
//   triangles' planes at 45 degrees into the solid instead, away from their normals (down from the top), and
//   bSlopedWaterline is set; a body without strips tries only the first.
//3. Checks: each moved triangle keeps its facing and has area (HasPolygonArea), as does each strip triangle. The
//   convex hull of each moved Solid triangle and its moved vertices offset twice as far, and the weld distance
//   further, so the shells on either side of a wall twice d thick stay apart, lies in solid leaves of the world's
//   hull 0, but for its face through the triangle, the shell's own. So does the hull of each strip and its moved edge
//   offset by d along the strip's outward normal, the solid beyond the strip. Every edge pairs with one running back,
//   the volume is positive, and no two triangles cross (DoTrianglesCross) where one of them moved or is a strip, even
//   when they share a vertex.
//   A hull's faces go down the tree, offset by the placement's origin into the world's coordinates; a piece on a
//   node's plane goes to the side the hull's inside is, and a piece without area may be anywhere. A piece outside the
//   solid no wider (IsPolygonWiderThan) than the body's weld distance, BSPWaterWeldTolerances of GetWaterTolerance of
//   its vertices' largest coordinate, with every vertex within that of the plane of the shell face the hull starts
//   from, may be the rounding of the map's faces: the top's vertices, from the turbulent faces, stray that far from the
//   shell's planes. Solid is what ClassifyPlacedContents finds Solid. The faces, not the hull, go down: a leaf that is
//   not solid within a hull without reaching its faces would be a sealed void in the solid, which the compile tools
//   fill.
//The first d and strips that pass replace the mesh, with pushDistance d; when none passes, or the world has no tree,
//the mesh stays as welded and its result is Exposed. Meshes that are not Closed, and Solid triangles of none, are kept
//as they are. A Solid triangle whose vertices are all pinned stays on its shell face, though the body is pushed.
//The work counts, for each closed body, three passes over its triangles' corners (pairing their edges, walking each
//vertex's fan, counting the strips); for each try, one for each constraint on a moved vertex, a pass over the corners
//of the mesh with its strips, building each convex hull, its points for each three of them, and taking its faces down
//the tree as PlaceWaterBodyShells counts it, then a pass over the corners pairing the edges, one for each triangle
//measuring the volume and its bounds, and one for each pair of triangles whose bounds the crossing test compares. The
//held vertices are the vertices and triangles' corners of the mesh being tried, held before it is built, and the hull
//faces' pieces on their way down. shells, surfaces and turbulentFaces must be those WeldWaterBodyMeshes took, meshes
//its result, and placement the placement of their model.
BSPWaterMeshes PushWaterBodyMeshes(const BSPWaterMeshes& meshes, const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBodySurface>& surfaces, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPPointHull& hull, const BSPWaterPlacement& placement, const BSPWaterBudget& budget = {});
} // namespace GoldSrcAssetConverter

#endif
