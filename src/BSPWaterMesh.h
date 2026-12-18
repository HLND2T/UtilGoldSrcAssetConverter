#if !defined(BSP_WATER_MESH_H)
#    define BSP_WATER_MESH_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPWaterGeometry.h"
#    include "BSPWaterShell.h"
#    include "BSPWaterSurface.h"
#    include "BSPWaterVolume.h"
#    include "Vector3d.h"

#    include <array>
#    include <cstddef>
#    include <cstdint>
#    include <optional>
#    include <vector>

//The closed triangle mesh of each water body's volume: its top, the turbulent faces it takes facing out, and the faces
//of its shell that the top does not cover, welded where they meet.
namespace GoldSrcAssetConverter
{
//How many tolerances apart along an axis two vertices of one point may be, as WeldWaterBodyMeshes welds them.
constexpr double BSPWaterWeldTolerances = 4;

//A triangle of a body's mesh, wound counterclockwise seen from outside the body. kind is Air for the top: source is
//then the index of the turbulent face into the BSP's faces, or, for an invisible body, which has no turbulent faces,
//the index of its air face into the shell's faces. For the shell's other faces, kind is theirs and source their index
//into the shell's faces.
struct BSPWaterMeshTriangle
{
    std::array<std::uint32_t, BSPTriangleCorners> vertices{};
    BSPWaterFaceKind                              kind{};
    std::uint32_t                                 source{};
};

//Whether a body's mesh is closed, or why it is not.
enum class BSPWaterMeshResult : std::uint32_t
{
    Closed,
    Unmatched,       //the body's surface does not match, or it borders another liquid: it is not welded
    Untriangulated,  //a face's polygon cannot be cut into triangles with area
    OpenEdge,        //an edge has a triangle on one side only
    NonManifoldEdge, //an edge's triangles do not pair up: more run along it one way than back, or, where more than two
                     //share it, they do not alternate around it, two leave it the same way, or they pair but its ends
                     //join its sides
    InwardFacing,    //the triangles enclose a volume that is not positive: they face into the body
    Exposed          //PushWaterBodyMeshes cannot push its solid faces into the solid at any distance it tries
};

enum class BSPWaterPushReason
{
    MissingWorldHull,
    InvalidOffset,
    DegenerateTriangle,
    FlippedTriangle,
    EmptyHull,
    Air,
    Sky,
    OwnWater,
    UnownedWater,
    InvalidStrip,
    OpenMesh,
    NonPositiveVolume,
    Crossing
};

//The first example per rejection reason and check (triangle or strip), counted across attempts. Corners
//are the original triangle's in world coordinates, or the generated strip's when it has no original.
//For a rejected leaf, point is inside the offending test polygon, which can extend past the pushed mesh.
struct BSPWaterPushFailure
{
    BSPWaterPushReason                       reason{};
    std::size_t                              attempts{1};
    double                                   distance{};
    bool                                     bSloped{};
    bool                                     bPushLiquid{};
    bool                                     bStrip{};
    std::optional<std::size_t>               triangle{};
    std::optional<std::size_t>               otherTriangle{};
    std::uint32_t                            source{};
    std::optional<std::uint32_t>             plane{};
    std::array<Vector3d, BSPTriangleCorners> corners{};
    std::optional<std::uint32_t>             leaf{};
    std::int32_t                             contents{};
    Vector3d                                 point{};
};

//The mesh of one body, its triangles indexing its vertices. A mesh that is not closed keeps what was built, for
//diagnostics; an unmatched body's is empty. pushDistance is how far PushWaterBodyMeshes pushed its solid faces into
//the solid, 0 before or when it could not; bSlopedWaterline is whether their strips along the waterline slope down
//into the solid instead of continuing the water surface; hidingWater is the leaves of the other models' water that
//hides what it pushed, by entity then leaf, unique; bLiquidStays is whether a part of a Liquid face stays where it was
//welded, on the boundary with the water beyond it: one the top covers, which WeldWaterBodyMeshes notes, or a Liquid
//triangle of a mesh PushWaterBodyMeshes pushed or left exposed.
struct BSPWaterBodyMesh
{
    BSPWaterMeshResult                result{};
    std::vector<Vector3d>             vertices{};
    std::vector<BSPWaterMeshTriangle> triangles{};
    double                            pushDistance{};
    bool                              bSlopedWaterline{};
    std::vector<BSPWaterNeighbor>     hidingWater{};
    bool                              bLiquidStays{};
    std::vector<BSPWaterPushFailure>  failures{};
};

//The meshes of a model's bodies, and what welding them took: the work, and the most vertices held at once, as
//BSPWaterBudget counts them. bWithinBudget is false, and bodies empty, when welding takes more of either than the
//budget allows.
struct BSPWaterMeshes
{
    bool                          bWithinBudget{};
    std::vector<BSPWaterBodyMesh> bodies{}; //bodies[i] for shells[i]
    std::uint64_t                 work{};
    std::size_t                   peakHeldVertices{};
};

//Welds the mesh of each body whose surface matches (neither flag of BSPWaterBodySurface, nor bMixedLiquid). The body's
//tolerance is GetWaterTolerance of the largest coordinate of its faces, and its vertices weld within the weld distance,
//BSPWaterWeldTolerances of it along each axis: the compile tools round each coordinate on its own, and compute a vertex
//from planes they merged with ones near them, which a shallow angle between two planes moves along their line by
//several times the distance between the planes merged.
//1. Faces: the top is the turbulent faces the body takes facing out, as their vertices are, or, for an invisible body,
//   its air faces; a body that takes turbulent faces drops its air faces, which the matching found them to cover. The
//   other faces of the shell are cut where a face of the top on their plane, facing their way, covers them (its edges
//   moved outward by half the tolerance): a brush entity's turbulent face reaches over the side a wall buries. When
//   they cover a part of a Liquid face wider (IsPolygonWiderThan) than the weld distance, bLiquidStays is set: that
//   part, in the top, is not pushed.
//2. Welding: each vertex, the top's first, takes the place of the nearest vertex welded before within the weld
//   distance, if any, so the top's vertices stay where they are unless two of them are that close. Corners that weld
//   together are merged, and a face left with fewer than three is dropped.
//3. T-junctions: a vertex within the weld distance along each axis of a point of an edge, and farther than it from the
//   edge's ends, is inserted into it, the top's edges too: where the shell changes kind along the waterline, and where
//   the compile tools left turbulent faces meeting at a T-junction. A vertex near a sharp corner lies near both its
//   edges, and goes into each: the spike out to the corner and back is removed, and the faces on either side meet
//   along the vertex without the corner.
//4. Triangulation: each face, wound counterclockwise seen from outside, is cut into triangles along its corners, which
//   keeps the corners on its edges as corners of triangles: of the cuts, the one whose thinnest triangle is widest by
//   IsPolygonWiderThan's measure, which must be wider than HasPolygonArea's. Each pair of triangles on the same three
//   vertices wound opposite ways cancels: faces that welded onto each other enclose nothing there. The vertices no
//   triangle uses are then dropped: a spike's corner, or a vertex only a dropped face or a cancelled triangle had.
//5. Closure: every edge has as many triangles running along it each way, and each pairs with one running back: the one
//   across it, or, where more than two share it, the next one around it on the body's inside, which must alternate in
//   direction around it, no two leaving it the same way: a part of the body thinner than the weld distance welds flat,
//   and its sides enclose nothing. The triangles enclose a positive volume. Each fan of triangles around a vertex,
//   joined across their paired edges, then gets a vertex of its own: where the body touches itself along an edge or at
//   a vertex, each side has its own copies there, and the mesh is a closed manifold, unless the edge's ends join its
//   sides around them, which leaves it shared.
//The work counts measuring each face's coordinates, a vertex each; making the planes of a covering face's edges, once
//for each face, n * n for n corners; cutting a face by a covering face's edge, two clips and the measure of the part
//beyond, each its vertex count; measuring the part of a Liquid face a covering face covers, its vertex count, until one
//is wide enough; welding a vertex, one and one for each vertex compared; finding the vertices along an edge, one and
//one for each vertex compared; removing a face's spikes, its corners; cutting a face of n corners into triangles, each
//three of its corners weighed, n(n - 1)(n - 2) / 6; cancelling opposed triangles, one for each triangle; dropping the
//unused vertices, one for each vertex and each triangle's corner; and checking a triangle's closure, three passes over
//its corners (pairing its edges, its volume and splitting its corners' fans), one for each triangle around an edge more
//than two share, and, when there is one, another pass over the corners, checking that splitting the fans split the
//edges. The held vertices are the planes of the covering faces' edges while the faces are collected, the faces
//collected until welded, the welded vertices, the faces' corners until triangulated, the triangles' corners and the
//vertices the fans split off. shells, surfaces and turbulentFaces must be those MatchWaterSurfaces took and gave.
BSPWaterMeshes WeldWaterBodyMeshes(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPWaterBodySurface>& surfaces, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPWaterBudget& budget = {});
} // namespace GoldSrcAssetConverter

#endif
