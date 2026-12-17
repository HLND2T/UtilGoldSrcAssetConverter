//Tests of welding the water bodies' meshes: the top a body takes, the faces of its shell the top does not cover, and
//the closed triangle mesh they weld into, or why they do not close.
#include "BSPWaterGeometry.h"
#include "BSPWaterMesh.h"
#include "BSPWaterShell.h"
#include "BSPWaterSurface.h"
#include "BSPWaterVolume.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <utility>
#include <vector>

using namespace GoldSrcAssetConverter;

static void Require(bool bCondition, const char* pMessage)
{
    if (!bCondition)
    {
        std::cerr << "FAILED: " << pMessage << '\n';
        std::exit(EXIT_FAILURE);
    }
}

//The box: s_HalfWidth to each side of the origin along X and Y, s_Depth deep under z = 0.
constexpr double s_HalfWidth = 16.0;
constexpr double s_Depth     = 16.0;

//The box's BSP planes, one per side.
constexpr std::uint32_t s_TopPlane    = 0;
constexpr std::uint32_t s_BottomPlane = 1;
constexpr std::uint32_t s_EastPlane   = 2;
constexpr std::uint32_t s_WestPlane   = 3;
constexpr std::uint32_t s_NorthPlane  = 4;
constexpr std::uint32_t s_SouthPlane  = 5;

//The turbulent faces' indices into the BSP's faces.
constexpr std::uint32_t s_FirstFace  = 10;
constexpr std::uint32_t s_SecondFace = 11;
constexpr std::uint32_t s_ThirdFace  = 12;

//The box's faces and corners, and the triangles of a quad.
constexpr std::size_t s_BoxFaces          = 6;
constexpr std::size_t s_BoxCorners        = 8;
constexpr std::size_t s_QuadTriangles     = 2;
constexpr std::size_t s_BoxTriangles      = s_BoxFaces * s_QuadTriangles;
constexpr std::size_t s_QuadCorners       = 4;
constexpr std::size_t s_PentagonTriangles = 3;

//The corners a line across the top adds where it meets the top's edges.
constexpr std::size_t s_SplitCorners = 2;

//The index of the top's air face in the box's shell: the first.
constexpr std::uint32_t s_TopAirFace = 0;

//The distance along an axis within which the box's vertices weld: its coordinates are small enough for its tolerance
//to be the rounding.
constexpr double s_WeldDistance = BSPWaterWeldTolerances * BSPWaterVertexRounding;

//A rectangle: center plus or minus the half extents u and v, wound counterclockwise seen along u x v.
static std::vector<Vector3d> MakeRectangle(const Vector3d& center, const Vector3d& u, const Vector3d& v)
{
    return {center - u - v, center + u - v, center + u + v, center - u + v};
}

//The rectangle [minX, maxX] x [minY, maxY] at height z, counterclockwise seen from above.
static std::vector<Vector3d> MakeLevelRectangle(double minX, double maxX, double minY, double maxY, double z)
{
    return {{minX, minY, z}, {maxX, minY, z}, {maxX, maxY, z}, {minX, maxY, z}};
}

//A face of the box's shell.
static BSPWaterBoundaryFace MakeFace(BSPWaterFaceKind kind, std::uint32_t plane, const Vector3d& outward, std::vector<Vector3d> vertices)
{
    return {kind, plane, outward, std::move(vertices)};
}

//The box's top, over [minX, maxX] x [minY, maxY].
static std::vector<Vector3d> MakeTop(double minX, double maxX, double minY, double maxY)
{
    return MakeLevelRectangle(minX, maxX, minY, maxY, 0);
}

//The box's shell: its top an air face, its other sides solid. The sides are wound clockwise seen from outside, as no
//rule fixes the winding of a shell's faces.
static BSPWaterBodyShell MakeBoxShell()
{
    const double   halfDepth = s_Depth / 2.0;
    const Vector3d x{s_HalfWidth, 0, 0};
    const Vector3d y{0, s_HalfWidth, 0};
    const Vector3d z{0, 0, halfDepth};

    BSPWaterBodyShell shell;
    shell.faces = {
        MakeFace(BSPWaterFaceKind::Air, s_TopPlane, {0, 0, 1}, MakeTop(-s_HalfWidth, s_HalfWidth, -s_HalfWidth, s_HalfWidth)),
        MakeFace(BSPWaterFaceKind::Solid, s_BottomPlane, {0, 0, -1}, MakeLevelRectangle(-s_HalfWidth, s_HalfWidth, -s_HalfWidth, s_HalfWidth, -s_Depth)),
        MakeFace(BSPWaterFaceKind::Solid, s_EastPlane, {1, 0, 0}, MakeRectangle({s_HalfWidth, 0, -halfDepth}, z, y)),
        MakeFace(BSPWaterFaceKind::Solid, s_WestPlane, {-1, 0, 0}, MakeRectangle({-s_HalfWidth, 0, -halfDepth}, y, z)),
        MakeFace(BSPWaterFaceKind::Solid, s_NorthPlane, {0, 1, 0}, MakeRectangle({0, s_HalfWidth, -halfDepth}, x, z)),
        MakeFace(BSPWaterFaceKind::Solid, s_SouthPlane, {0, -1, 0}, MakeRectangle({0, -s_HalfWidth, -halfDepth}, z, x)),
    };

    return shell;
}

//The index of the shell's face on the plane, which must have one.
static std::size_t FindFaceOnPlane(const BSPWaterBodyShell& shell, std::uint32_t plane)
{
    for (std::size_t i = 0; i < shell.faces.size(); ++i)
    {
        if (shell.faces[i].plane == plane)
            return i;
    }

    Require(false, "the shell has a face on the plane");

    return 0;
}

//A turbulent face on the top's plane facing up, over [minX, maxX] x [minY, maxY].
static BSPTurbulentFace MakeTopFace(std::uint32_t face, double minX, double maxX, double minY, double maxY)
{
    return {face, s_TopPlane, {0, 0, 1}, MakeTop(minX, maxX, minY, maxY)};
}

//The turbulent face over the whole top.
static BSPTurbulentFace MakeWholeTopFace()
{
    return MakeTopFace(s_FirstFace, -s_HalfWidth, s_HalfWidth, -s_HalfWidth, s_HalfWidth);
}

//A matched surface that takes the faces facing out.
static BSPWaterBodySurface MakeSurface(const std::vector<BSPTurbulentFace>& faces)
{
    BSPWaterBodySurface surface;

    for (const auto& face : faces)
    {
        const BSPWaterSurfaceFace taken{face.face, true};
        surface.faces.push_back(taken);
    }

    return surface;
}

//Welds the one body's mesh within the budget.
static BSPWaterMeshes WeldWithin(const BSPWaterBodyShell& shell, const BSPWaterBodySurface& surface, const std::vector<BSPTurbulentFace>& faces, const BSPWaterBudget& budget)
{
    return WeldWaterBodyMeshes({shell}, {surface}, faces, budget);
}

//Welds the one body's mesh of the shell and the turbulent faces it takes, within the default budget.
static BSPWaterBodyMesh Weld(const BSPWaterBodyShell& shell, const BSPWaterBodySurface& surface, const std::vector<BSPTurbulentFace>& faces)
{
    auto meshes = WeldWithin(shell, surface, faces, {});
    Require(meshes.bWithinBudget && meshes.bodies.size() == 1, "the default budget welds the body");

    return std::move(meshes.bodies.front());
}

//Welds the box's shell with the turbulent faces, all taken.
static BSPWaterBodyMesh WeldBox(const BSPWaterBodyShell& shell, const std::vector<BSPTurbulentFace>& faces)
{
    return Weld(shell, MakeSurface(faces), faces);
}

//How many of the mesh's triangles are of the kind.
static std::size_t CountKind(const BSPWaterBodyMesh& mesh, BSPWaterFaceKind kind)
{
    std::size_t count = 0;

    for (const auto& triangle : mesh.triangles)
        count += triangle.kind == kind;

    return count;
}

//How many of the mesh's triangles are of the top and from the source.
static std::size_t CountTopSource(const BSPWaterBodyMesh& mesh, std::uint32_t source)
{
    std::size_t count = 0;

    for (const auto& triangle : mesh.triangles)
        count += triangle.kind == BSPWaterFaceKind::Air && triangle.source == source;

    return count;
}

//The area of the mesh's triangles of the kind that face along normal.
static double GetFacingArea(const BSPWaterBodyMesh& mesh, BSPWaterFaceKind kind, const Vector3d& normal)
{
    double area = 0;

    for (const auto& triangle : mesh.triangles)
    {
        const std::vector<Vector3d> corners{mesh.vertices[triangle.vertices[0]], mesh.vertices[triangle.vertices[1]], mesh.vertices[triangle.vertices[2]]};
        const double                along = Dot(PolygonWinding(corners), normal) * 0.5;

        if (triangle.kind == kind && along > 0)
            area += along;
    }

    return area;
}

//Whether the vertex is one of the polygon's, exactly.
static bool IsPolygonVertex(const Vector3d& vertex, const std::vector<Vector3d>& polygon)
{
    for (const auto& corner : polygon)
    {
        if (corner.x == vertex.x && corner.y == vertex.y && corner.z == vertex.z)
            return true;
    }

    return false;
}

//Whether every corner of the mesh's top triangles from the source is one of the polygon's vertices, exactly.
static bool AreTopCornersFrom(const BSPWaterBodyMesh& mesh, std::uint32_t source, const std::vector<Vector3d>& polygon)
{
    for (const auto& triangle : mesh.triangles)
    {
        if (triangle.kind != BSPWaterFaceKind::Air || triangle.source != source)
            continue;

        for (const auto vertex : triangle.vertices)
        {
            if (!IsPolygonVertex(mesh.vertices[vertex], polygon))
                return false;
        }
    }

    return true;
}

//How far a sum of areas may be from the expected one: the clipping rounds.
constexpr double s_AreaTolerance = BSPWaterLengthEpsilon;

static bool IsArea(double area, double expected)
{
    return area > expected - s_AreaTolerance && area < expected + s_AreaTolerance;
}

//The box with a turbulent face over its top: eight vertices, two triangles a side, the top's from the face.
static void TestBox()
{
    const auto top  = MakeWholeTopFace();
    const auto mesh = WeldBox(MakeBoxShell(), {top});

    Require(mesh.result == BSPWaterMeshResult::Closed, "the box's mesh closes");
    Require(mesh.vertices.size() == s_BoxCorners && mesh.triangles.size() == s_BoxTriangles, "the box has eight vertices and two triangles a side");
    Require(CountTopSource(mesh, s_FirstFace) == s_QuadTriangles && CountKind(mesh, BSPWaterFaceKind::Air) == s_QuadTriangles, "the top's triangles are the turbulent face's");
    Require(AreTopCornersFrom(mesh, s_FirstFace, top.vertices), "the top's vertices stay where the turbulent face has them");
}

//Where the east side changes kind halfway along the waterline, the vertex there is inserted into the top's edge and the
//bottom's: each becomes a pentagon of three triangles.
static void TestKindBoundary()
{
    const double   halfDepth = s_Depth / 2.0;
    const double   quarter   = s_HalfWidth / 2.0;
    const Vector3d y{0, quarter, 0};
    const Vector3d z{0, 0, halfDepth};

    auto       shell  = MakeBoxShell();
    const auto east   = FindFaceOnPlane(shell, s_EastPlane);
    shell.faces[east] = MakeFace(BSPWaterFaceKind::Solid, s_EastPlane, {1, 0, 0}, MakeRectangle({s_HalfWidth, -quarter, -halfDepth}, y, z));
    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Liquid, s_EastPlane, {1, 0, 0}, MakeRectangle({s_HalfWidth, quarter, -halfDepth}, y, z)));

    const auto mesh = WeldBox(shell, {MakeWholeTopFace()});
    Require(mesh.result == BSPWaterMeshResult::Closed, "the box whose side changes kind closes");
    Require(CountTopSource(mesh, s_FirstFace) == s_PentagonTriangles, "the vertex where the side changes kind is inserted into the top's edge");
    Require(mesh.triangles.size() == s_BoxTriangles + s_PentagonTriangles - s_QuadTriangles + s_PentagonTriangles - s_QuadTriangles + s_QuadTriangles, "the top and the bottom are pentagons, the side two quads");
}

//The vertex where the east side changes kind, off the top's edge along X and Z each by less than the weld distance,
//though farther than it across them, is inserted into the edge all the same.
static void TestDiagonalTJunction()
{
    constexpr double s_OffsetShare = 0.75;

    const double   offset = s_WeldDistance * s_OffsetShare;
    const Vector3d split{s_HalfWidth + offset, 0, offset};
    const Vector3d bottomSplit{s_HalfWidth, 0, -s_Depth};

    auto       shell  = MakeBoxShell();
    const auto east   = FindFaceOnPlane(shell, s_EastPlane);
    shell.faces[east] = MakeFace(BSPWaterFaceKind::Solid, s_EastPlane, {1, 0, 0}, {{s_HalfWidth, -s_HalfWidth, -s_Depth}, bottomSplit, split, {s_HalfWidth, -s_HalfWidth, 0}});
    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Liquid, s_EastPlane, {1, 0, 0}, {bottomSplit, {s_HalfWidth, s_HalfWidth, -s_Depth}, {s_HalfWidth, s_HalfWidth, 0}, split}));

    const auto mesh = WeldBox(shell, {MakeWholeTopFace()});
    Require(Length(Vector3d{offset, 0, offset}) > s_WeldDistance, "the vertex is farther off the edge than the weld distance across the axes");
    Require(mesh.result == BSPWaterMeshResult::Closed && CountTopSource(mesh, s_FirstFace) == s_PentagonTriangles, "the vertex off the top's edge along two axes is inserted into it");
}

//Turbulent faces that meet at a T-junction: one over the west half, two over the east half's quarters. The vertex
//where the quarters meet is inserted into the west face's edge.
static void TestTopTJunction()
{
    const auto west  = MakeTopFace(s_FirstFace, -s_HalfWidth, 0, -s_HalfWidth, s_HalfWidth);
    const auto south = MakeTopFace(s_SecondFace, 0, s_HalfWidth, -s_HalfWidth, 0);
    const auto north = MakeTopFace(s_ThirdFace, 0, s_HalfWidth, 0, s_HalfWidth);
    const auto mesh  = WeldBox(MakeBoxShell(), {west, south, north});

    Require(mesh.result == BSPWaterMeshResult::Closed, "turbulent faces meeting at a T-junction close");
    Require(CountTopSource(mesh, s_FirstFace) == s_PentagonTriangles, "the T-junction's vertex is inserted into the west face's edge");
    Require(CountTopSource(mesh, s_SecondFace) == s_QuadTriangles && CountTopSource(mesh, s_ThirdFace) == s_QuadTriangles, "the quarters stay quads");
}

//Turbulent faces that meet at a T-junction on an oblique edge: the south face's edge from the top's south-west corner
//to the middle of its east side, and two faces north of it meeting at a vertex off that edge by less than the weld
//distance along each axis, though the point of the edge nearest it across the axes is farther than that along one.
//The vertex is inserted into the south face's edge.
static void TestObliqueTJunction()
{
    constexpr double s_OffsetShare = 0.875;

    const double   offset = s_WeldDistance * s_OffsetShare;
    const Vector3d southWest{-s_HalfWidth, -s_HalfWidth, 0};
    const Vector3d eastMiddle{s_HalfWidth, 0, 0};
    const Vector3d split = (southWest + eastMiddle) * 0.5 + Vector3d{offset, -offset, 0};

    const BSPTurbulentFace south{s_FirstFace, s_TopPlane, {0, 0, 1}, {southWest, {s_HalfWidth, -s_HalfWidth, 0}, eastMiddle}};
    const BSPTurbulentFace west{s_SecondFace, s_TopPlane, {0, 0, 1}, {southWest, split, {-s_HalfWidth, s_HalfWidth, 0}}};
    const BSPTurbulentFace north{s_ThirdFace, s_TopPlane, {0, 0, 1}, {split, eastMiddle, {s_HalfWidth, s_HalfWidth, 0}, {-s_HalfWidth, s_HalfWidth, 0}}};

    const auto   edge       = eastMiddle - southWest;
    const auto   projected  = southWest + edge * (Dot(split - southWest, edge) / Dot(edge, edge));
    const double projection = std::max({std::fabs(split.x - projected.x), std::fabs(split.y - projected.y), std::fabs(split.z - projected.z)});
    Require(projection > s_WeldDistance, "the point of the edge nearest the vertex across the axes is farther than the weld distance along one");

    const auto mesh = WeldBox(MakeBoxShell(), {south, west, north});
    Require(mesh.result == BSPWaterMeshResult::Closed, "turbulent faces meeting at a T-junction on an oblique edge close");
    Require(CountTopSource(mesh, s_FirstFace) == s_QuadTriangles, "the T-junction's vertex is inserted into the south face's oblique edge");
}

//A turbulent face whose corners are off the shell's along both axes, each within the weld distance though farther than
//it across them, welds the shell to them; one farther off than the weld distance leaves the mesh open.
static void TestRoundedTop()
{
    constexpr double s_OffsetShare = 0.75;

    const double rounding = s_WeldDistance * s_OffsetShare;
    const double extent   = s_HalfWidth - rounding;
    const auto   rounded  = MakeTopFace(s_FirstFace, -extent, extent, -extent, extent);
    const auto   mesh     = WeldBox(MakeBoxShell(), {rounded});

    Require(Length(Vector3d{rounding, rounding, 0}) > s_WeldDistance, "the corners are farther off than the weld distance across the axes");
    Require(mesh.result == BSPWaterMeshResult::Closed, "a top off within the weld distance along each axis closes");
    Require(mesh.vertices.size() == s_BoxCorners && AreTopCornersFrom(mesh, s_FirstFace, rounded.vertices), "the shell welds to the top's vertices");

    const double far    = s_HalfWidth - s_WeldDistance * 2.0;
    const auto   shrunk = MakeTopFace(s_FirstFace, -far, far, -far, far);
    Require(WeldBox(MakeBoxShell(), {shrunk}).result == BSPWaterMeshResult::OpenEdge, "a top farther off than the weld distance leaves the mesh open");
}

//Turbulent faces whose shared corners the compile tools rounded apart within the tolerance weld together: the second
//face's corners move onto the first's.
static void TestNearTopVertices()
{
    const double offset = BSPWaterVertexRounding / 4.0;
    const auto   west   = MakeTopFace(s_FirstFace, -s_HalfWidth, 0, -s_HalfWidth, s_HalfWidth);
    const auto   east   = MakeTopFace(s_SecondFace, offset, s_HalfWidth, -s_HalfWidth, s_HalfWidth);
    const auto   mesh   = WeldBox(MakeBoxShell(), {west, east});

    Require(mesh.result == BSPWaterMeshResult::Closed, "turbulent faces rounded apart within the tolerance close");
    Require(mesh.vertices.size() == s_BoxCorners + s_SplitCorners, "the shared corners weld into the west face's");
    Require(!AreTopCornersFrom(mesh, s_SecondFace, east.vertices), "the east face's shared corners move onto the west face's");
}

//A brush's top partly buried in a wall: its buried part a solid face, which the turbulent face over the whole top
//covers, so no solid triangle faces up; a turbulent face over part of the buried part leaves the rest solid.
static void TestBuriedTop()
{
    auto shell                = MakeBoxShell();
    shell.faces[s_TopAirFace] = MakeFace(BSPWaterFaceKind::Air, s_TopPlane, {0, 0, 1}, MakeTop(-s_HalfWidth, 0, -s_HalfWidth, s_HalfWidth));
    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Solid, s_TopPlane, {0, 0, 1}, MakeTop(0, s_HalfWidth, -s_HalfWidth, s_HalfWidth)));

    const Vector3d up{0, 0, 1};
    const double   width = 2.0 * s_HalfWidth;

    const auto whole = WeldBox(shell, {MakeWholeTopFace()});
    Require(whole.result == BSPWaterMeshResult::Closed && IsArea(GetFacingArea(whole, BSPWaterFaceKind::Solid, up), 0), "the turbulent face covers the buried top");
    Require(!whole.bLiquidStays, "a covered solid face leaves no liquid part staying");

    const double reach   = s_HalfWidth / 2.0;
    const auto   partial = WeldBox(shell, {MakeTopFace(s_FirstFace, -s_HalfWidth, reach, -s_HalfWidth, s_HalfWidth)});
    Require(partial.result == BSPWaterMeshResult::Closed, "a turbulent face over part of the buried top closes");
    Require(IsArea(GetFacingArea(partial, BSPWaterFaceKind::Solid, up), (s_HalfWidth - reach) * width), "the buried top it does not cover stays solid");
}

//The east half of the top a Liquid face, where the box meets water above it: a turbulent face over the whole top
//covers it, which leaves that part in the top, unpushed, and the mesh's Liquid part staying. One over the west half
//alone, meeting the Liquid face along its edge, covers no more than a sliver of it, which stays Liquid.
static void TestCoveredLiquid()
{
    auto shell                = MakeBoxShell();
    shell.faces[s_TopAirFace] = MakeFace(BSPWaterFaceKind::Air, s_TopPlane, {0, 0, 1}, MakeTop(-s_HalfWidth, 0, -s_HalfWidth, s_HalfWidth));
    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Liquid, s_TopPlane, {0, 0, 1}, MakeTop(0, s_HalfWidth, -s_HalfWidth, s_HalfWidth)));

    const auto whole = WeldBox(shell, {MakeWholeTopFace()});
    Require(whole.result == BSPWaterMeshResult::Closed && CountKind(whole, BSPWaterFaceKind::Liquid) == 0 && whole.bLiquidStays, "a turbulent face over a liquid face leaves that part staying");

    const auto beside = WeldBox(shell, {MakeTopFace(s_FirstFace, -s_HalfWidth, 0, -s_HalfWidth, s_HalfWidth)});
    Require(beside.result == BSPWaterMeshResult::Closed && CountKind(beside, BSPWaterFaceKind::Liquid) > 0 && !beside.bLiquidStays, "a turbulent face beside a liquid face leaves it liquid, not staying");

    Require(!WeldBox(MakeBoxShell(), {MakeWholeTopFace()}).bLiquidStays, "a body without liquid faces has no liquid part staying");

    //Welded after the body with the covered Liquid face, one without any has none staying.
    const std::vector<BSPTurbulentFace> faces{MakeWholeTopFace()};
    const auto                          surface = MakeSurface(faces);
    const auto                          meshes  = WeldWaterBodyMeshes({shell, MakeBoxShell()}, {surface, surface}, faces);
    Require(meshes.bWithinBudget && meshes.bodies.front().bLiquidStays && !meshes.bodies.back().bLiquidStays, "each body's covered liquid is its own");
}

//A sliver of the top from the west side reaches its sharp corner past the vertex where the faces on either side of it
//meet, by more than the weld distance, though the vertex lies within it of both the sliver's long edges. The vertex
//goes into each, the spike out to the corner and back is removed, and the sliver is the triangle left: whether its
//corners start from its base, which puts the spike inside its ring, or from the sharp corner, which puts it across
//where the ring closes.
static void TestSpike()
{
    constexpr double s_SliverHalfBase = 0.5;

    const double   reach = s_WeldDistance * 2.0;
    const Vector3d up{0, 0, 1};
    const Vector3d baseSouth{-s_HalfWidth, -s_SliverHalfBase, 0};
    const Vector3d baseNorth{-s_HalfWidth, s_SliverHalfBase, 0};
    const Vector3d sharp{reach, 0, 0};

    const BSPTurbulentFace north{s_SecondFace, s_TopPlane, up, {baseNorth, {0, 0, 0}, {s_HalfWidth, 0, 0}, {s_HalfWidth, s_HalfWidth, 0}, {-s_HalfWidth, s_HalfWidth, 0}}};
    const BSPTurbulentFace south{s_ThirdFace, s_TopPlane, up, {{-s_HalfWidth, -s_HalfWidth, 0}, {s_HalfWidth, -s_HalfWidth, 0}, {s_HalfWidth, 0, 0}, {0, 0, 0}, baseSouth}};

    for (const auto& corners : {std::vector<Vector3d>{baseSouth, sharp, baseNorth}, std::vector<Vector3d>{sharp, baseNorth, baseSouth}})
    {
        const BSPTurbulentFace sliver{s_FirstFace, s_TopPlane, up, corners};

        const auto mesh = WeldBox(MakeBoxShell(), {sliver, north, south});
        Require(mesh.result == BSPWaterMeshResult::Closed, "a sliver whose corner reaches past where its neighbors meet closes");
        Require(CountTopSource(mesh, s_FirstFace) == 1, "the sliver is the triangle its spike leaves");
    }
}

//A turbulent face over the top whose ring goes back to its first corner and out to a vertex past it before it closes:
//the spike where the ring closes is removed, and the top is the square left, without the vertex past it.
static void TestClosingSpike()
{
    const Vector3d southWest{-s_HalfWidth, -s_HalfWidth, 0};
    const Vector3d beyond = southWest - Vector3d{s_WeldDistance * 2.0, 0, 0};

    const BSPTurbulentFace top{s_FirstFace, s_TopPlane, {0, 0, 1}, {southWest, {s_HalfWidth, -s_HalfWidth, 0}, {s_HalfWidth, s_HalfWidth, 0}, {-s_HalfWidth, s_HalfWidth, 0}, southWest, beyond}};

    const auto mesh = WeldBox(MakeBoxShell(), {top});
    Require(mesh.result == BSPWaterMeshResult::Closed && CountTopSource(mesh, s_FirstFace) == s_QuadTriangles, "the spike where the top's ring closes is removed");
    Require(mesh.vertices.size() == s_BoxCorners, "the vertex past the spike's corner, which no triangle uses, is dropped");
}

//A sliver on the bottom whose corners are farther apart than the weld distance, though it is too thin for any cut to
//give it a triangle with area, is not triangulated.
static void TestUntriangulatedSliver()
{
    const double   reach  = s_HalfWidth / 2.0;
    const double   height = BSPWaterLengthEpsilon;
    const Vector3d down{0, 0, -1};

    auto shell = MakeBoxShell();
    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Solid, s_BottomPlane, down, {{-reach, 0, -s_Depth}, {0, height, -s_Depth}, {reach, 0, -s_Depth}}));

    Require(WeldBox(shell, {MakeWholeTopFace()}).result == BSPWaterMeshResult::Untriangulated, "a sliver too thin for a triangle with area is not triangulated");
}

//An invisible body's top is its air faces.
static void TestInvisibleBody()
{
    BSPWaterBodySurface invisible;
    invisible.bInvisible = true;

    const auto mesh = Weld(MakeBoxShell(), invisible, {});
    Require(mesh.result == BSPWaterMeshResult::Closed && CountTopSource(mesh, s_TopAirFace) == s_QuadTriangles, "an invisible body's top is its air face");
}

//A body that does not match, or borders another liquid, is not welded.
static void TestUnmatchedBody()
{
    const std::vector<BSPTurbulentFace> faces{MakeWholeTopFace()};

    auto uncovered       = MakeSurface(faces);
    uncovered.bUncovered = true;

    auto overhanging         = MakeSurface(faces);
    overhanging.bOverhanging = true;

    auto mixed         = MakeBoxShell();
    mixed.bMixedLiquid = true;

    for (const auto& mesh : {Weld(MakeBoxShell(), uncovered, faces), Weld(MakeBoxShell(), overhanging, faces), Weld(mixed, MakeSurface(faces), faces)})
        Require(mesh.result == BSPWaterMeshResult::Unmatched && mesh.vertices.empty() && mesh.triangles.empty(), "a body that does not match is not welded");
}

//A shell without its bottom is open.
static void TestOpenShell()
{
    auto shell = MakeBoxShell();
    shell.faces.erase(shell.faces.begin() + static_cast<std::ptrdiff_t>(FindFaceOnPlane(shell, s_BottomPlane)));

    Require(WeldBox(shell, {MakeWholeTopFace()}).result == BSPWaterMeshResult::OpenEdge, "a shell without its bottom is open");
}

//The faces of a box [minX, maxX] x [minY, maxY] x [minZ, maxZ], all of the kind, on planes numbered from firstPlane.
static std::vector<BSPWaterBoundaryFace> MakeBoxFaces(const Vector3d& mins, const Vector3d& maxs, BSPWaterFaceKind kind, std::uint32_t firstPlane)
{
    const auto center = (mins + maxs) * 0.5;
    const auto half   = (maxs - mins) * 0.5;

    const Vector3d x{half.x, 0, 0};
    const Vector3d y{0, half.y, 0};
    const Vector3d z{0, 0, half.z};

    std::uint32_t plane = firstPlane;

    return {
        MakeFace(kind, plane++, {0, 0, 1}, MakeRectangle(center + z, x, y)),
        MakeFace(kind, plane++, {0, 0, -1}, MakeRectangle(center - z, y, x)),
        MakeFace(kind, plane++, {1, 0, 0}, MakeRectangle(center + x, y, z)),
        MakeFace(kind, plane++, {-1, 0, 0}, MakeRectangle(center - x, z, y)),
        MakeFace(kind, plane++, {0, 1, 0}, MakeRectangle(center + y, z, x)),
        MakeFace(kind, plane++, {0, -1, 0}, MakeRectangle(center - y, x, z)),
    };
}

//The invisible body of two boxes' faces, all air: the first below the origin to the west and south, the second as
//given, its faces facing in when bInward.
static BSPWaterBodyMesh WeldTwoBoxes(const Vector3d& secondMins, const Vector3d& secondMaxs, bool bInward)
{
    BSPWaterBodyShell shell;
    shell.faces = MakeBoxFaces({-s_HalfWidth, -s_HalfWidth, -s_Depth}, {0, 0, 0}, BSPWaterFaceKind::Air, 0);

    auto second = MakeBoxFaces(secondMins, secondMaxs, BSPWaterFaceKind::Air, static_cast<std::uint32_t>(s_BoxFaces));

    for (auto& face : second)
        face.outward = bInward ? face.outward * -1.0 : face.outward;

    shell.faces.insert(shell.faces.end(), second.begin(), second.end());

    BSPWaterBodySurface invisible;
    invisible.bInvisible = true;

    return Weld(shell, invisible, {});
}

//Whether the triangles on the west and south of the plane x + y = 0 share no vertex with those on its east and north:
//two boxes that touch there each keep their own.
static bool AreBoxesApart(const BSPWaterBodyMesh& mesh)
{
    std::vector<bool> first(mesh.vertices.size());
    std::vector<bool> second(mesh.vertices.size());

    for (const auto& triangle : mesh.triangles)
    {
        Vector3d sum{};

        for (const auto vertex : triangle.vertices)
            sum = sum + mesh.vertices[vertex];

        auto& side = sum.x + sum.y < 0 ? first : second;

        for (const auto vertex : triangle.vertices)
            side[vertex] = true;
    }

    for (std::size_t i = 0; i < mesh.vertices.size(); ++i)
    {
        if (first[i] && second[i])
            return false;
    }

    return true;
}

//Two boxes that share only an edge have four triangles along it, which pair each box's with its own; two that share
//only a corner have two fans around it. Each box gets its own vertices there, and the mesh closes.
static void TestTouchingBoxes()
{
    const auto edge = WeldTwoBoxes({0, 0, -s_Depth}, {s_HalfWidth, s_HalfWidth, 0}, false);
    Require(edge.result == BSPWaterMeshResult::Closed, "boxes sharing an edge close");
    Require(edge.vertices.size() == 2 * s_BoxCorners && AreBoxesApart(edge), "boxes sharing an edge each keep their own vertices along it");

    const auto corner = WeldTwoBoxes({0, 0, 0}, {s_HalfWidth, s_HalfWidth, s_Depth}, false);
    Require(corner.result == BSPWaterMeshResult::Closed, "boxes sharing a corner close");
    Require(corner.vertices.size() == 2 * s_BoxCorners && AreBoxesApart(corner), "boxes sharing a corner each keep their own vertex there");
}

//An air face on the axis-aligned rectangle from mins to maxs, flat along the axis outward points along.
static BSPWaterBoundaryFace MakeFlatFace(std::uint32_t plane, const Vector3d& outward, const Vector3d& mins, const Vector3d& maxs)
{
    const auto center = (mins + maxs) * 0.5;
    const auto half   = (maxs - mins) * 0.5;

    const Vector3d x{half.x, 0, 0};
    const Vector3d y{0, half.y, 0};
    const Vector3d z{0, 0, half.z};

    if (outward.x != 0)
        return MakeFace(BSPWaterFaceKind::Air, plane, outward, MakeRectangle(center, y, z));

    if (outward.y != 0)
        return MakeFace(BSPWaterFaceKind::Air, plane, outward, MakeRectangle(center, x, z));

    return MakeFace(BSPWaterFaceKind::Air, plane, outward, MakeRectangle(center, x, y));
}

//The faces of a slab over [-c, c] x [-c, c] from z = bottom to z = top, c the box's half width, without the face on
//the side toward the cells (down when bUpper): only the quarters of it that no cell covers, west and north of the
//center, and east and south.
static void AddSlabFaces(double bottom, double top, bool bUpper, std::uint32_t& plane, std::vector<BSPWaterBoundaryFace>& faces)
{
    const double c      = s_HalfWidth;
    const double inner  = bUpper ? bottom : top;
    const double outer  = bUpper ? top : bottom;
    const double toward = bUpper ? -1.0 : 1.0;

    faces.push_back(MakeFlatFace(plane++, {0, 0, -toward}, {-c, -c, outer}, {c, c, outer}));
    faces.push_back(MakeFlatFace(plane++, {1, 0, 0}, {c, -c, bottom}, {c, c, top}));
    faces.push_back(MakeFlatFace(plane++, {-1, 0, 0}, {-c, -c, bottom}, {-c, c, top}));
    faces.push_back(MakeFlatFace(plane++, {0, 1, 0}, {-c, c, bottom}, {c, c, top}));
    faces.push_back(MakeFlatFace(plane++, {0, -1, 0}, {-c, -c, bottom}, {c, -c, top}));
    faces.push_back(MakeFlatFace(plane++, {0, 0, toward}, {-c, 0, inner}, {0, c, inner}));
    faces.push_back(MakeFlatFace(plane++, {0, 0, toward}, {0, -c, inner}, {c, 0, inner}));
}

//A body whose two cells, east and north of the center and west and south of it, touch along the vertical edge at the
//center, between slabs below and above that join them: around each end of the edge, its sides are one fan, and the
//edge cannot be split.
static void TestJoinedTouchingEdge()
{
    const double c      = s_HalfWidth;
    const double bottom = -2.0 * c;
    const double low    = -c;
    const double high   = 0;
    const double top    = c;

    BSPWaterBodyShell shell;
    std::uint32_t     plane = 0;

    AddSlabFaces(bottom, low, false, plane, shell.faces);
    AddSlabFaces(high, top, true, plane, shell.faces);

    shell.faces.push_back(MakeFlatFace(plane++, {1, 0, 0}, {c, 0, low}, {c, c, high}));
    shell.faces.push_back(MakeFlatFace(plane++, {0, 1, 0}, {0, c, low}, {c, c, high}));
    shell.faces.push_back(MakeFlatFace(plane++, {-1, 0, 0}, {0, 0, low}, {0, c, high}));
    shell.faces.push_back(MakeFlatFace(plane++, {0, -1, 0}, {0, 0, low}, {c, 0, high}));

    shell.faces.push_back(MakeFlatFace(plane++, {-1, 0, 0}, {-c, -c, low}, {-c, 0, high}));
    shell.faces.push_back(MakeFlatFace(plane++, {0, -1, 0}, {-c, -c, low}, {0, -c, high}));
    shell.faces.push_back(MakeFlatFace(plane++, {1, 0, 0}, {0, -c, low}, {0, 0, high}));
    shell.faces.push_back(MakeFlatFace(plane++, {0, 1, 0}, {-c, 0, low}, {0, 0, high}));

    BSPWaterBodySurface invisible;
    invisible.bInvisible = true;

    Require(Weld(shell, invisible, {}).result == BSPWaterMeshResult::NonManifoldEdge, "an edge whose ends join its sides stays shared");
}

//Triangles around an edge that do not alternate between running along it and back, and an edge more triangles run
//along one way than back, do not pair up.
static void TestCrossingEdges()
{
    const auto crossing = WeldTwoBoxes({0, 0, -s_Depth}, {s_HalfWidth, s_HalfWidth, 0}, true);
    Require(crossing.result == BSPWaterMeshResult::NonManifoldEdge, "a box facing out and one facing in cross around the edge they share");

    auto shell = MakeBoxShell();
    shell.faces.push_back(shell.faces[FindFaceOnPlane(shell, s_BottomPlane)]);

    BSPWaterBodySurface invisible;
    invisible.bInvisible = true;

    Require(Weld(shell, invisible, {}).result == BSPWaterMeshResult::NonManifoldEdge, "a bottom twice runs its edges one way twice");

    auto       flipped            = MakeBoxShell();
    const auto bottom             = FindFaceOnPlane(flipped, s_BottomPlane);
    flipped.faces[bottom].outward = flipped.faces[bottom].outward * -1.0;

    Require(Weld(flipped, invisible, {}).result == BSPWaterMeshResult::NonManifoldEdge, "a bottom facing in runs its edges the way the sides do");
}

//The work of welding two boxes that share an edge, as an invisible body:
//- measuring the twelve faces, once as the top and once as the shell, a vertex each;
//- welding their corners: each box's eight new, the second's two on the edge not, and each corner after its first
//  with one vertex to compare;
//- for each edge, one and the vertices with its coordinate along the axis across which it is shortest: four on an
//  outer plane, six on a plane through the shared edge, where both boxes have vertices;
//- for each quad, removing its spikes, its corners, and each three of its corners weighed;
//- cancelling opposed triangles, each triangle, and dropping unused vertices, each vertex and each triangle's corner;
//- checking the triangles' closure, the four triangles around the shared edge, and checking the edges once more.
static void TestTouchingWork()
{
    constexpr std::uint64_t s_ClosurePasses   = 3;
    constexpr std::uint64_t s_TwoBoxFaces     = 2 * s_BoxFaces;
    constexpr std::uint64_t s_SharedCorners   = 2;
    constexpr std::uint64_t s_FaceUses        = 3;
    constexpr std::uint64_t s_OuterVertices   = 4;
    constexpr std::uint64_t s_SharedVertices  = 6;
    constexpr std::uint64_t s_EdgeFins        = 4;
    constexpr std::uint64_t s_CornerTriples   = 4;
    constexpr std::uint64_t s_TwoBoxTriangles = 2 * s_BoxTriangles;

    const std::uint64_t corners     = s_QuadCorners;
    const std::uint64_t measureWork = 2 * s_TwoBoxFaces * corners;

    //A corner's first use is new, its others compare one; the second box's shared corners compare one each time.
    const std::uint64_t firstBox  = s_BoxCorners + s_BoxCorners * (s_FaceUses - 1) * 2;
    const std::uint64_t secondNew = s_BoxCorners - s_SharedCorners;
    const std::uint64_t secondBox = secondNew + secondNew * (s_FaceUses - 1) * 2 + s_SharedCorners * s_FaceUses * 2;
    const std::uint64_t weldWork  = firstBox + secondBox;

    //Each box's top and bottom have two edges on outer planes and two on planes through the shared edge. Every edge of
    //its sides across X is searched along X, on the side's plane, one side outer and one through the shared edge. The
    //edges along X of its sides across Y are searched along Y, on the side's plane, one side through the shared edge
    //and one outer, and those along Z along X, one on an outer plane and one through the shared edge.
    const std::uint64_t topBottom = 2 * (2 * s_OuterVertices + 2 * s_SharedVertices);
    const std::uint64_t xSides    = corners * s_OuterVertices + corners * s_SharedVertices;
    const std::uint64_t ySides    = 2 * s_SharedVertices + 2 * s_OuterVertices + 2 * (s_OuterVertices + s_SharedVertices);
    const std::uint64_t edgeWork  = s_TwoBoxFaces * corners + 2 * (topBottom + xSides + ySides);

    const std::uint64_t triangleWork = s_TwoBoxFaces * (corners + s_CornerTriples);
    const std::uint64_t dropWork     = s_TwoBoxTriangles + 2 * s_BoxCorners - s_SharedCorners + BSPTriangleCorners * s_TwoBoxTriangles;
    const std::uint64_t closureWork  = s_ClosurePasses * BSPTriangleCorners * s_TwoBoxTriangles + s_EdgeFins + BSPTriangleCorners * s_TwoBoxTriangles;

    BSPWaterBodyShell shell;
    shell.faces       = MakeBoxFaces({-s_HalfWidth, -s_HalfWidth, -s_Depth}, {0, 0, 0}, BSPWaterFaceKind::Air, 0);
    const auto second = MakeBoxFaces({0, 0, -s_Depth}, {s_HalfWidth, s_HalfWidth, 0}, BSPWaterFaceKind::Air, static_cast<std::uint32_t>(s_BoxFaces));
    shell.faces.insert(shell.faces.end(), second.begin(), second.end());

    BSPWaterBodySurface invisible;
    invisible.bInvisible = true;

    const auto meshes = WeldWithin(shell, invisible, {}, {});
    Require(meshes.bWithinBudget && meshes.bodies.front().result == BSPWaterMeshResult::Closed, "the boxes sharing an edge close");

    const std::uint64_t closedWork = measureWork + weldWork + edgeWork + triangleWork + dropWork + closureWork;
    Require(meshes.work == closedWork, "welding boxes sharing an edge spends the work counted, pairing the triangles around it among it");

    //Without the first box's top, its first face, the mesh is open. Gone are measuring the top twice, its corners'
    //first uses, each now first used by a face that compared one, its edges, its quad, and its triangles' cancelling,
    //corners and closure; checking the edges once more is not done. The triangles around the shared edge still count,
    //wherever the open edges come in the order of the edges.
    shell.faces.erase(shell.faces.begin());

    const std::uint64_t topEdges   = corners + 2 * s_OuterVertices + 2 * s_SharedVertices;
    const std::uint64_t topQuad    = corners + s_CornerTriples;
    const std::uint64_t topClosure = s_QuadTriangles + (s_ClosurePasses + 1) * BSPTriangleCorners * s_QuadTriangles;
    const std::uint64_t edgesAgain = BSPTriangleCorners * s_TwoBoxTriangles;
    const std::uint64_t withoutTop = 2 * corners + corners * 2 + topEdges + topQuad + topClosure + edgesAgain;
    const auto          openMeshes = WeldWithin(shell, invisible, {}, {});
    Require(openMeshes.bWithinBudget && openMeshes.bodies.front().result == BSPWaterMeshResult::OpenEdge, "the boxes without the first's top are open");
    Require(openMeshes.work == closedWork - withoutTop, "an open mesh counts the triangles around every edge more than two share");
}

//How thick a fin off the box is, as a share of the weld distance: its sides weld onto each other.
constexpr double s_FinShare = 0.5;

//The faces of the box over [-s_HalfWidth, s_HalfWidth] x [-s_HalfWidth, 0], s_Depth deep under z = 0, all air, but
//for where a fin from x = 0 east to x = fin meets its north side, on planes numbered from plane on.
static void AddFinnedBoxFaces(double fin, std::uint32_t& plane, std::vector<BSPWaterBoundaryFace>& faces)
{
    const double c = s_HalfWidth;

    faces.push_back(MakeFlatFace(plane++, {0, 0, 1}, {-c, -c, 0}, {c, 0, 0}));
    faces.push_back(MakeFlatFace(plane++, {0, 0, -1}, {-c, -c, -s_Depth}, {c, 0, -s_Depth}));
    faces.push_back(MakeFlatFace(plane++, {1, 0, 0}, {c, -c, -s_Depth}, {c, 0, 0}));
    faces.push_back(MakeFlatFace(plane++, {-1, 0, 0}, {-c, -c, -s_Depth}, {-c, 0, 0}));
    faces.push_back(MakeFlatFace(plane++, {0, -1, 0}, {-c, -c, -s_Depth}, {c, -c, 0}));
    faces.push_back(MakeFlatFace(plane, {0, 1, 0}, {-c, 0, -s_Depth}, {0, 0, 0}));
    faces.push_back(MakeFlatFace(plane++, {0, 1, 0}, {fin, 0, -s_Depth}, {c, 0, 0}));
}

//Welds the invisible body of the shell.
static BSPWaterBodyMesh WeldInvisible(const BSPWaterBodyShell& shell)
{
    BSPWaterBodySurface invisible;
    invisible.bInvisible = true;

    return Weld(shell, invisible, {});
}

//A box with a square fin off its north side thinner than the weld distance: the fin's sides weld onto each other, and
//wound opposite ways are cut along different diagonals, so no two of their triangles share their corners. They leave
//the edge where the fin meets the box the same way: their order around it is chance, and they enclose nothing. In
//either order the edge does not pair.
static void TestCoincidentFins()
{
    const double c   = s_HalfWidth;
    const double fin = s_WeldDistance * s_FinShare;

    for (const bool bEastFirst : {false, true})
    {
        BSPWaterBodyShell shell;
        std::uint32_t     plane = 0;
        AddFinnedBoxFaces(fin, plane, shell.faces);

        const auto west = MakeFlatFace(plane++, {-1, 0, 0}, {0, 0, -s_Depth}, {0, c, 0});
        const auto east = MakeFlatFace(plane++, {1, 0, 0}, {fin, 0, -s_Depth}, {fin, c, 0});
        shell.faces.push_back(bEastFirst ? east : west);
        shell.faces.push_back(bEastFirst ? west : east);

        shell.faces.push_back(MakeFlatFace(plane++, {0, 1, 0}, {0, c, -s_Depth}, {fin, c, 0}));
        shell.faces.push_back(MakeFlatFace(plane++, {0, 0, 1}, {0, 0, 0}, {fin, c, 0}));
        shell.faces.push_back(MakeFlatFace(plane++, {0, 0, -1}, {0, 0, -s_Depth}, {fin, c, -s_Depth}));

        Require(WeldInvisible(shell).result == BSPWaterMeshResult::NonManifoldEdge, "a fin welded flat leaves its edge on the box the same way twice, and does not pair");
    }
}

//A box with a wedge off its north side thinner than the weld distance, its sides triangles: they weld onto each other
//into one triangle wound both ways, which cancels, and the box closes without the wedge.
static void TestCancelledWedge()
{
    const double c   = s_HalfWidth;
    const double fin = s_WeldDistance * s_FinShare;

    BSPWaterBodyShell shell;
    std::uint32_t     plane = 0;
    AddFinnedBoxFaces(fin, plane, shell.faces);

    const Vector3d slope{0, s_Depth, -c};

    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Air, plane++, {-1, 0, 0}, {{0, 0, 0}, {0, 0, -s_Depth}, {0, c, 0}}));
    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Air, plane++, {1, 0, 0}, {{fin, 0, 0}, {fin, 0, -s_Depth}, {fin, c, 0}}));
    shell.faces.push_back(MakeFlatFace(plane++, {0, 0, 1}, {0, 0, 0}, {fin, c, 0}));
    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Air, plane++, slope * (1.0 / Length(slope)), {{0, 0, -s_Depth}, {fin, 0, -s_Depth}, {fin, c, 0}, {0, c, 0}}));

    const auto mesh = WeldInvisible(shell);
    Require(mesh.result == BSPWaterMeshResult::Closed, "a wedge welded flat cancels, and the box closes");

    for (const auto& vertex : mesh.vertices)
        Require(vertex.y <= 0, "no vertex of the cancelled wedge is left");
}

//A shell whose faces all have their outward normals reversed encloses a negative volume.
static void TestInwardShell()
{
    auto shell = MakeBoxShell();

    for (auto& face : shell.faces)
        face.outward = face.outward * -1.0;

    BSPWaterBodySurface invisible;
    invisible.bInvisible = true;

    Require(Weld(shell, invisible, {}).result == BSPWaterMeshResult::InwardFacing, "a shell facing in is rejected");
}

//A sliver of the east side narrower than the tolerance welds into a line and is dropped; the rest closes the box.
static void TestCollapsedSliver()
{
    const double   sliver    = BSPWaterVertexRounding / 4.0;
    const double   halfDepth = s_Depth / 2.0;
    const double   mainHalf  = s_HalfWidth - sliver / 2.0;
    const Vector3d z{0, 0, halfDepth};

    auto       shell  = MakeBoxShell();
    const auto east   = FindFaceOnPlane(shell, s_EastPlane);
    shell.faces[east] = MakeFace(BSPWaterFaceKind::Solid, s_EastPlane, {1, 0, 0}, MakeRectangle({s_HalfWidth, -sliver / 2.0, -halfDepth}, {0, mainHalf, 0}, z));
    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Solid, s_EastPlane, {1, 0, 0}, MakeRectangle({s_HalfWidth, s_HalfWidth - sliver / 2.0, -halfDepth}, {0, sliver / 2.0, 0}, z)));

    const auto mesh = WeldBox(shell, {MakeWholeTopFace()});
    Require(mesh.result == BSPWaterMeshResult::Closed && mesh.triangles.size() == s_BoxTriangles, "a sliver narrower than the tolerance is dropped");
}

//The work of welding the box with a turbulent face over its top:
//- measuring the top's and the shell's faces, a vertex each;
//- welding the top's and the bottom's corners, new, then the sides', each with one vertex to compare;
//- for each edge, the four vertices of the side across which it is shortest;
//- for each quad, removing its spikes, its corners, and each three of its corners weighed;
//- cancelling opposed triangles, each triangle, and dropping unused vertices, each vertex and each triangle's corner;
//- checking the triangles' closure.
static std::uint64_t GetBoxWork()
{
    constexpr std::uint64_t s_ClosurePasses = 3;
    constexpr std::uint64_t s_CornerOrders  = 6;

    const std::uint64_t corners      = s_QuadCorners;
    const std::uint64_t sides        = s_BoxFaces - 2;
    const std::uint64_t measureWork  = corners + s_BoxFaces * corners;
    const std::uint64_t weldWork     = 2 * corners + sides * corners * 2;
    const std::uint64_t edgeWork     = s_BoxFaces * corners * (1 + corners);
    const std::uint64_t triples      = corners * (corners - 1) * (corners - 2) / s_CornerOrders;
    const std::uint64_t triangleWork = s_BoxFaces * (corners + triples);
    const std::uint64_t dropWork     = s_BoxTriangles + s_BoxCorners + BSPTriangleCorners * s_BoxTriangles;
    const std::uint64_t closureWork  = s_ClosurePasses * BSPTriangleCorners * s_BoxTriangles;

    return measureWork + weldWork + edgeWork + triangleWork + dropWork + closureWork;
}

//The box whose top is buried in a wall over its east half, as two solid quarters that the turbulent face over the
//whole top covers: the face's edge planes are made once, and cut each quarter away. The faces left are the box's.
static void TestCoveredQuartersWork()
{
    constexpr std::uint64_t s_CoveredQuarters = 2;
    constexpr std::uint64_t s_ClipsPerEdge    = 2;

    auto shell                = MakeBoxShell();
    shell.faces[s_TopAirFace] = MakeFace(BSPWaterFaceKind::Air, s_TopPlane, {0, 0, 1}, MakeTop(-s_HalfWidth, 0, -s_HalfWidth, s_HalfWidth));
    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Solid, s_TopPlane, {0, 0, 1}, MakeTop(0, s_HalfWidth, -s_HalfWidth, 0)));
    shell.faces.push_back(MakeFace(BSPWaterFaceKind::Solid, s_TopPlane, {0, 0, 1}, MakeTop(0, s_HalfWidth, 0, s_HalfWidth)));

    const auto top    = MakeWholeTopFace();
    const auto meshes = WeldWithin(shell, MakeSurface({top}), {top}, {});

    //Measuring the two quarters, a vertex each; the top's edge planes, each tested against its corners; and for each
    //quarter, each of the top's edges clipping it twice, a corner each time, with nothing beyond.
    const std::uint64_t corners      = s_QuadCorners;
    const std::uint64_t measureWork  = s_CoveredQuarters * corners;
    const std::uint64_t edgePlanes   = corners * corners;
    const std::uint64_t coveringWork = s_CoveredQuarters * corners * s_ClipsPerEdge * corners;

    const auto box = WeldWithin(MakeBoxShell(), MakeSurface({top}), {top}, {});
    Require(meshes.bWithinBudget && meshes.bodies.front().result == BSPWaterMeshResult::Closed, "the box whose top's east half is buried closes");
    Require(meshes.work == GetBoxWork() + measureWork + edgePlanes + coveringWork, "the top's edge planes are made once for both quarters, and counted");
    Require(meshes.peakHeldVertices == box.peakHeldVertices, "the top's edge planes are let go before welding");
}

//The work and the held vertices are exact, and the budget's boundaries exact to the unit: welding the box holds its
//vertices, its faces' corners and its triangles' corners at once.
static void TestMeshBudget()
{
    const auto shell = MakeBoxShell();
    const auto top   = MakeWholeTopFace();

    const auto        exact = WeldWithin(shell, MakeSurface({top}), {top}, {});
    const std::size_t peak  = s_BoxCorners + s_BoxFaces * s_QuadCorners + s_BoxTriangles * BSPTriangleCorners;
    Require(exact.bWithinBudget && exact.work == GetBoxWork() && exact.peakHeldVertices == peak, "welding the box spends the work and holds the vertices counted");

    BSPWaterBudget budget;
    budget.maxWork = GetBoxWork();
    Require(WeldWithin(shell, MakeSurface({top}), {top}, budget).bWithinBudget, "a work budget of exactly the work welds the box");

    budget.maxWork      = GetBoxWork() - 1;
    const auto overWork = WeldWithin(shell, MakeSurface({top}), {top}, budget);
    Require(!overWork.bWithinBudget && overWork.bodies.empty(), "a unit less work than needed welds nothing");

    budget                 = {};
    budget.maxHeldVertices = peak;
    Require(WeldWithin(shell, MakeSurface({top}), {top}, budget).bWithinBudget, "a held vertex budget of exactly the peak welds the box");

    budget.maxHeldVertices = peak - 1;
    const auto overHeld    = WeldWithin(shell, MakeSurface({top}), {top}, budget);
    Require(!overHeld.bWithinBudget && overHeld.bodies.empty(), "a vertex less than the peak welds nothing");
}

int main()
{
    TestBox();
    TestKindBoundary();
    TestDiagonalTJunction();
    TestTopTJunction();
    TestObliqueTJunction();
    TestRoundedTop();
    TestNearTopVertices();
    TestBuriedTop();
    TestCoveredLiquid();
    TestSpike();
    TestClosingSpike();
    TestUntriangulatedSliver();
    TestInvisibleBody();
    TestUnmatchedBody();
    TestOpenShell();
    TestTouchingBoxes();
    TestJoinedTouchingEdge();
    TestCrossingEdges();
    TestTouchingWork();
    TestCoincidentFins();
    TestCancelledWedge();
    TestInwardShell();
    TestCollapsedSliver();
    TestCoveredQuartersWork();
    TestMeshBudget();

    std::cout << "UtilGoldSrcAssetConverter water mesh tests passed\n";

    return EXIT_SUCCESS;
}
