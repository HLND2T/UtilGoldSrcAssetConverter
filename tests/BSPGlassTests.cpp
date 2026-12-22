//Tests of the glass faces that lie against solid world (HLND2T/HLND2T-DiligentGraphics#2514) and of glass volumes
//(HLND2T/HLND2T-DiligentGraphics#2624).
#include "BSPGlass.h"
#include "BSPGlassVolume.h"
#include "BSPWaterVolume.h"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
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

//The fixture world, as de_piranesi's poster windows: a wall at and beyond y = s_WallY, solid where x >= s_SplitX, empty
//elsewhere, so that a face at the wall is against solid only where it lies beyond the split. Model 1 has no tree.
constexpr float         s_WallY         = 328.0f;
constexpr float         s_SplitX        = 1200.0f;
constexpr std::int32_t  s_WallPlane     = 0;
constexpr std::int32_t  s_SplitPlane    = 1;
constexpr std::int32_t  s_SplitNode     = 1;
constexpr std::int32_t  s_EmptyLeaf     = 0;
constexpr std::int32_t  s_SolidLeaf     = 1;
constexpr std::int32_t  s_WorldTree     = 0;
constexpr std::uint32_t s_TreelessModel = 1;

//The pane: x from s_PaneLeft to s_PaneRight, z from s_PaneBottom to s_PaneTop, its front at s_PaneFrontY.
constexpr float s_PaneLeft    = 1152.0f;
constexpr float s_PaneRight   = 1248.0f;
constexpr float s_PaneBottom  = 208.0f;
constexpr float s_PaneTop     = 304.0f;
constexpr float s_PaneFrontY  = 324.0f;
constexpr float s_EntityShift = 10.0f;

static BSPPointHull MakeWallHull()
{
    const BSPPointHull hull = {
        {{{0, 1, 0}, s_WallY, 1}, {{1, 0, 0}, s_SplitX, 0}},
        {{s_WallPlane, {s_SplitNode, GetBSPLeafChild(s_EmptyLeaf)}}, {s_SplitPlane, {GetBSPLeafChild(s_SolidLeaf), GetBSPLeafChild(s_EmptyLeaf)}}},
        {BSPContentsEmpty, BSPContentsSolid},
        {s_WorldTree, BSPUnknownHeadNode},
    };

    return hull;
}

//A face of the pane parallel to the wall, at y, from x left to right.
static std::vector<Vector3> MakePaneFace(float y, float left, float right)
{
    return {{left, y, s_PaneBottom}, {right, y, s_PaneBottom}, {right, y, s_PaneTop}, {left, y, s_PaneTop}};
}

//The back of a pane against the wall is buried, wherever all its entities place it so; its front is not. A face only
//partly against solid is not: its corners are probed as well as its centroid, moved in so that they do not fall on the
//planes of the walls around it.
static void TestBuriedFaces()
{
    const auto                  hull = MakeWallHull();
    const Vector3               back{0, 1, 0};
    const Vector3               front{0, -1, 0};
    const std::vector<Vector3d> atOrigin{{}};

    Require(IsGlassFaceBuried(hull, MakePaneFace(s_WallY, s_SplitX, s_PaneRight), back, atOrigin), "the back of a pane against the wall is buried");
    Require(!IsGlassFaceBuried(hull, MakePaneFace(s_PaneFrontY, s_SplitX, s_PaneRight), front, atOrigin), "the front of the pane is not");
    Require(!IsGlassFaceBuried(hull, MakePaneFace(s_WallY, s_PaneLeft, s_PaneRight), back, atOrigin), "a face partly against solid is not buried");

    const std::vector<Vector3d> pulledBack{{0, -s_EntityShift, 0}};
    const std::vector<Vector3d> both{{}, {0, -s_EntityShift, 0}};
    Require(!IsGlassFaceBuried(hull, MakePaneFace(s_WallY, s_SplitX, s_PaneRight), back, pulledBack), "the face of an entity placed away from the wall is not buried");
    Require(!IsGlassFaceBuried(hull, MakePaneFace(s_WallY, s_SplitX, s_PaneRight), back, both), "a face is buried only where every entity places it against solid");

    Require(!IsGlassFaceBuried(hull, MakePaneFace(s_WallY, s_SplitX, s_PaneRight), back, {}), "a face of no entity is not buried");
    Require(!IsGlassFaceBuried(hull, {}, back, atOrigin), "a face without corners is not buried");

    BSPPointHull treeless = hull;
    treeless.headNodes    = {BSPUnknownHeadNode, BSPUnknownHeadNode};
    Require(!IsGlassFaceBuried(treeless, MakePaneFace(s_WallY, s_SplitX, s_PaneRight), back, atOrigin), "without the world's tree nothing is buried");
    Require(BSPUnknownHeadNode == hull.headNodes[s_TreelessModel], "the fixture's other model has no tree");
}

//A face of the pane facing +x, at x, from y front to back.
static std::vector<Vector3> MakePaneSide(float x, float front, float back)
{
    return {{x, front, s_PaneBottom}, {x, back, s_PaneBottom}, {x, back, s_PaneTop}, {x, front, s_PaneTop}};
}

static BSPBuriedGlassFace MakeBuriedFace(const Vector3& normal, std::vector<Vector3> polygon)
{
    BSPBuriedGlassFace buried;
    buried.normal  = normal;
    buried.polygon = std::move(polygon);

    return buried;
}

static bool IsShift(const Vector3d& shift, const Vector3d& expected)
{
    constexpr double s_ShiftTolerance = 1e-9;

    return Length(shift - expected) <= s_ShiftTolerance;
}

//A vertex moves off every buried face it touches, each normal once, so that the faces sharing it still meet: the back
//corner of a pane against the wall and a side wall moves off both, the front corner off the side only, a corner that
//touches no buried face stays.
static void TestSolidShift()
{
    const float    paneMiddle = (s_SplitX + s_PaneRight) / 2;
    const Vector3  back{0, 1, 0};
    const Vector3  side{1, 0, 0};
    const Vector3d offBack{0, -GlassSolidGap, 0};
    const Vector3d offSide{-GlassSolidGap, 0, 0};
    const Vector3d none{};

    //The back, split in two pieces as a compiler splits a face, and the right side are buried.
    const std::vector<BSPBuriedGlassFace> buried = {
        MakeBuriedFace(back, MakePaneFace(s_WallY, s_SplitX, paneMiddle)),
        MakeBuriedFace(back, MakePaneFace(s_WallY, paneMiddle, s_PaneRight)),
        MakeBuriedFace(side, MakePaneSide(s_PaneRight, s_PaneFrontY, s_WallY)),
    };

    Require(IsShift(GetGlassSolidShift(buried, {s_PaneRight, s_WallY, s_PaneTop}), offBack + offSide), "a back corner against the side wall moves off both");
    Require(IsShift(GetGlassSolidShift(buried, {s_PaneRight, s_PaneFrontY, s_PaneTop}), offSide), "a front corner moves off the side wall only");
    Require(IsShift(GetGlassSolidShift(buried, {paneMiddle, s_WallY, s_PaneTop}), offBack), "a vertex shared by the pieces of a face moves off it once");
    Require(IsShift(GetGlassSolidShift(buried, {s_SplitX, s_PaneFrontY, s_PaneBottom}), none), "a vertex touching no buried face stays");

    const float beyondTolerance = static_cast<float>(GlassTouchTolerance * 2);
    Require(IsShift(GetGlassSolidShift(buried, {paneMiddle, s_WallY - beyondTolerance, s_PaneTop}), none), "a vertex off the plane of the buried faces stays");
    Require(IsShift(GetGlassSolidShift(buried, {paneMiddle, s_WallY, s_PaneTop + beyondTolerance}), none), "a vertex on the plane outside the faces' edges stays");
    Require(IsShift(GetGlassSolidShift({}, {s_PaneRight, s_WallY, s_PaneTop}), none), "nothing moves without buried faces");
}

//The glass boxes of the volume tests: their corner at the origin and the one opposite, as thick as a pane in y.
constexpr float         s_BoxWidth     = 96.0f;
constexpr float         s_BoxThickness = 4.0f;
constexpr float         s_BoxHeight    = 64.0f;
constexpr std::uint32_t s_BoxFaces     = 6;
constexpr std::uint32_t s_BoxTriangles = 12;
constexpr std::uint32_t s_GlassAmount  = 64;

//Each face's texture coordinates start this far from those of the face before it.
constexpr float s_FaceTexcoordStep = 1024.0f;

//The texture coordinates of a vertex of the face numbered face, and those of its lightmap.
static Vector2 GetFaceTexcoord(std::uint32_t face, const Vector3& position)
{
    return {position.x + face * s_FaceTexcoordStep, position.z};
}

static Vector2 GetFaceLightmapTexcoord(std::uint32_t face, const Vector3& position)
{
    return {position.z, position.x - face * s_FaceTexcoordStep};
}

//Appends a convex face to primitive as the converter does: vertices of its own, a fan and a record.
static void AddFace(BSPPrimitive& primitive, const Vector3& normal, const std::vector<Vector3>& polygon)
{
    const auto first = static_cast<std::uint32_t>(primitive.positions.size());

    BSPFaceRecord record;
    record.face       = static_cast<std::uint32_t>(primitive.faces.size());
    record.firstIndex = static_cast<std::uint32_t>(primitive.indices.size());

    for (const auto& corner : polygon)
    {
        primitive.positions.push_back(corner);
        primitive.normals.push_back(normal);
        primitive.texcoords.push_back(GetFaceTexcoord(record.face, corner));
        primitive.lightmapTexcoords.push_back(GetFaceLightmapTexcoord(record.face, corner));
    }

    for (std::uint32_t corner = 1; corner + 1 < polygon.size(); ++corner)
        primitive.indices.insert(primitive.indices.end(), {first, first + corner, first + corner + 1});

    record.indexCount = static_cast<std::uint32_t>(primitive.indices.size()) - record.firstIndex;
    primitive.faces.push_back(record);
}

//A box of glass from left on along x; its front, at y = 0, is a face each side of splitX when splitX lies in it, which
//leaves a T junction with the box's top and bottom.
static void AddBox(BSPPrimitive& primitive, float left, float splitX)
{
    const float right = left + s_BoxWidth;
    const float back  = s_BoxThickness;
    const float top   = s_BoxHeight;

    if (splitX > left && splitX < right)
    {
        AddFace(primitive, {0, -1, 0}, {{left, 0, 0}, {splitX, 0, 0}, {splitX, 0, top}, {left, 0, top}});
        AddFace(primitive, {0, -1, 0}, {{splitX, 0, 0}, {right, 0, 0}, {right, 0, top}, {splitX, 0, top}});
    }
    else
    {
        AddFace(primitive, {0, -1, 0}, {{left, 0, 0}, {right, 0, 0}, {right, 0, top}, {left, 0, top}});
    }

    AddFace(primitive, {0, 1, 0}, {{right, back, 0}, {left, back, 0}, {left, back, top}, {right, back, top}});
    AddFace(primitive, {-1, 0, 0}, {{left, back, 0}, {left, 0, 0}, {left, 0, top}, {left, back, top}});
    AddFace(primitive, {1, 0, 0}, {{right, 0, 0}, {right, back, 0}, {right, back, top}, {right, 0, top}});
    AddFace(primitive, {0, 0, 1}, {{left, 0, top}, {right, 0, top}, {right, back, top}, {left, back, top}});
    AddFace(primitive, {0, 0, -1}, {{left, back, 0}, {right, back, 0}, {right, 0, 0}, {left, 0, 0}});
}

static BSPPrimitive MakeBox()
{
    BSPPrimitive box;
    AddBox(box, 0, 0);

    return box;
}

//The box without its last face.
static BSPPrimitive MakeOpenBox()
{
    auto box = MakeBox();
    box.indices.resize(box.faces.back().firstIndex);
    box.faces.pop_back();

    return box;
}

static bool HasThickness(const BSPPrimitive& primitive, float expected)
{
    constexpr float s_ThicknessTolerance = 1e-5f;

    return std::fabs(MeasureGlassThickness(primitive) - expected) <= s_ThicknessTolerance;
}

//Only glass whose every edge two triangles share in opposite directions is closed, once its T junctions are split.
static void TestClosedGlass()
{
    constexpr float s_SplitX      = 32.0f;
    constexpr float s_SecondLeft  = 200.0f;
    constexpr float s_WallSplitX  = 40.0f;
    const auto      IsClosedGlass = [](BSPPrimitive primitive) {
        return CloseGlassPrimitive(primitive);
    };

    auto       box    = MakeBox();
    const auto before = box;
    Require(CloseGlassPrimitive(box) && box.indices == before.indices && box.positions.size() == before.positions.size(), "a box is closed as it is");
    Require(HasThickness(box, s_BoxThickness), "a box is as thick as its least width");

    BSPPrimitive split;
    AddBox(split, 0, s_SplitX);
    Require(CloseGlassPrimitive(split), "a box with a split front is closed");
    Require(HasThickness(split, s_BoxThickness), "the splits keep its thickness");

    //The top and the bottom each take a vertex on one edge, which makes one more triangle of theirs.
    constexpr std::uint32_t s_FrontPieceTriangles = 2;
    constexpr std::uint32_t s_JunctionTriangles   = 2;
    constexpr std::uint32_t s_Corners             = 3;
    Require(split.indices.size() == s_Corners * (s_BoxTriangles + s_FrontPieceTriangles + s_JunctionTriangles), "each T junction splits one triangle");
    Require(split.faces.size() == s_BoxFaces + 1 && split.texcoords.size() == split.positions.size() && split.normals.size() == split.positions.size(), "the faces keep their records and attributes");

    std::uint32_t nextIndex = 0;

    for (const auto& record : split.faces)
    {
        Require(record.firstIndex == nextIndex, "the records follow the triangles");
        nextIndex += record.indexCount;

        for (auto i = record.firstIndex; i < nextIndex; ++i)
        {
            const auto& position = split.positions[split.indices[i]];
            const auto& texcoord = split.texcoords[split.indices[i]];
            const auto& lightmap = split.lightmapTexcoords[split.indices[i]];
            const auto  expected = GetFaceTexcoord(record.face, position);
            const auto  baked    = GetFaceLightmapTexcoord(record.face, position);
            Require(texcoord.x == expected.x && texcoord.y == expected.y, "the new vertices interpolate their face's texture coordinates");
            Require(lightmap.x == baked.x && lightmap.y == baked.y, "the new vertices interpolate their face's lightmap coordinates");
        }
    }

    Require(nextIndex == split.indices.size(), "the records cover the triangles");

    BSPPrimitive two;
    AddBox(two, 0, s_WallSplitX);
    AddBox(two, s_SecondLeft, 0);
    Require(CloseGlassPrimitive(two) && HasThickness(two, s_BoxThickness), "two boxes apart are closed");

    auto       open     = MakeOpenBox();
    const auto openCopy = open;
    Require(!CloseGlassPrimitive(open) && open.indices == openCopy.indices && open.positions.size() == openCopy.positions.size(), "a box without a face is open and left as it was");

    BSPPrimitive sheet;
    AddFace(sheet, {0, -1, 0}, {{0, 0, 0}, {s_BoxWidth, 0, 0}, {s_BoxWidth, 0, s_BoxHeight}});
    Require(!IsClosedGlass(sheet), "a sheet is open");

    BSPPrimitive doubled;
    AddBox(doubled, 0, 0);
    AddBox(doubled, 0, 0);
    Require(!IsClosedGlass(doubled), "an edge of four triangles closes nothing");
    Require(!IsClosedGlass({}), "nothing is no closed glass");
}

static void ReverseNormals(BSPPrimitive& primitive, std::size_t first, std::size_t count)
{
    for (auto i = first; i < first + count; ++i)
        primitive.normals[i] = {-primitive.normals[i].x, -primitive.normals[i].y, -primitive.normals[i].z};
}

//Glass is closed by the triangles that are exported: their corners follow the normals of their faces, and none is flat.
static void TestGlassTriangles()
{
    constexpr std::size_t s_FaceVertices = 4;

    auto turned = MakeBox();
    std::swap(turned.indices[1], turned.indices[2]);
    Require(CloseGlassPrimitive(turned) && turned.indices == MakeBox().indices, "a triangle turned against its normal is turned back");

    auto mixed = MakeBox();
    ReverseNormals(mixed, 0, s_FaceVertices);
    Require(!CloseGlassPrimitive(mixed), "a box with one face that looks into it is not closed");

    //The front's split lies within the tolerance of the top's front edge, but on or beyond the diagonal of the top, which
    //makes a flat or a turned part of the top's thin corner.
    constexpr float s_NearCorner = 0.1875f;
    constexpr float s_OnDiagonal = s_NearCorner * s_BoxThickness / s_BoxWidth;
    constexpr float s_Beyond     = 0.009f;
    static_assert(s_Beyond > s_OnDiagonal && s_Beyond < GlassEdgeTolerance);

    for (const auto depth : {s_OnDiagonal, s_Beyond})
    {
        BSPPrimitive thinCorner;
        AddBox(thinCorner, 0, s_NearCorner);

        for (auto& position : thinCorner.positions)
        {
            if (position.x == s_NearCorner)
                position.y = depth;
        }

        Require(!CloseGlassPrimitive(thinCorner), "a split that leaves a flat or turned triangle closes nothing");
    }

    //Splitting the edge of the first two at the third's corner, and their parts at its other end, gives them back.
    const Vector3 a{0, 0, 0};
    const Vector3 b{2, 0.003f, 0};
    const Vector3 c{3, 0, 0};
    const Vector3 d{1, 0, 0};
    BSPPrimitive  circular;
    AddFace(circular, {0, 0, -1}, {a, b, c});
    AddFace(circular, {0, 0, 1}, {c, b, a});
    AddFace(circular, {0, 0, -1}, {a, b, d});
    Require(!CloseGlassPrimitive(circular), "glass whose splits go in circles is not closed");
}

//The pieces of a primitive, joined by edges, each count, and those that meet are told.
static void TestGlassPieces()
{
    constexpr float s_ThinScale = 0.5f;
    constexpr float s_Apart     = 1.0f;

    //A second box, half as thick, at the far corner of the first.
    BSPPrimitive second;
    AddBox(second, s_BoxWidth, 0);

    for (auto& position : second.positions)
        position = {position.x, position.y * s_ThinScale + s_BoxThickness, position.z + s_BoxHeight};

    const auto Join = [](BSPPrimitive joined, const BSPPrimitive& other, float offsetX) {
        const auto firstVertex = static_cast<std::uint32_t>(joined.positions.size());

        for (auto record : other.faces)
        {
            record.firstIndex += static_cast<std::uint32_t>(joined.indices.size());
            joined.faces.push_back(record);
        }

        for (const auto index : other.indices)
            joined.indices.push_back(firstVertex + index);

        for (const auto& position : other.positions)
            joined.positions.push_back({position.x + offsetX, position.y, position.z});

        joined.normals.insert(joined.normals.end(), other.normals.begin(), other.normals.end());
        joined.texcoords.insert(joined.texcoords.end(), other.texcoords.begin(), other.texcoords.end());
        joined.lightmapTexcoords.insert(joined.lightmapTexcoords.end(), other.lightmapTexcoords.begin(), other.lightmapTexcoords.end());

        return joined;
    };

    auto touching = Join(MakeBox(), second, 0);
    Require(CloseGlassPrimitive(touching) && HasThickness(touching, s_BoxThickness * s_ThinScale), "boxes that share a corner are pieces of their own");
    Require(AreGlassPiecesMeeting(touching), "boxes that share a corner meet");

    auto apart = Join(MakeBox(), second, s_Apart);
    Require(CloseGlassPrimitive(apart) && !AreGlassPiecesMeeting(apart), "boxes apart do not meet");

    ReverseNormals(second, 0, second.normals.size());
    auto inward = Join(MakeBox(), second, s_Apart);
    Require(CloseGlassPrimitive(inward) && MeasureGlassThickness(inward) == 0, "every piece has to face outwards");
}

//Glass without inside is no volume: a flat box, and one whose faces look into it.
static void TestGlassThickness()
{
    constexpr float s_NormalLength = 2.0f;

    auto inward = MakeBox();
    ReverseNormals(inward, 0, inward.normals.size());
    Require(CloseGlassPrimitive(inward) && MeasureGlassThickness(inward) == 0, "glass whose faces look into it has no thickness");

    auto longNormals = MakeBox();

    for (auto& normal : longNormals.normals)
        normal = {normal.x * s_NormalLength, normal.y * s_NormalLength, normal.z * s_NormalLength};

    Require(HasThickness(longNormals, s_BoxThickness), "the length of the normals does not matter");

    auto flat = MakeBox();

    for (auto& position : flat.positions)
        position.y = 0;

    Require(MeasureGlassThickness(flat) == 0, "flat glass has no thickness");
    Require(MeasureGlassThickness({}) == 0, "nothing has no thickness");
}

class CGlassDiagnosticSink : public IDiagnosticSink
{
public:
    void OnDiagnostic(const DiagnosticView& diagnostic) noexcept override
    {
        if (diagnostic.code == DiagnosticCode::GlassVolumeDegraded)
            ++m_Degraded;
    }

    std::uint32_t m_Degraded{};
};

//What AddBSPGlassVolumes makes of the glass of models 1 on: each one's primitive and the thickness of its material, and
//how many it reports as staying thin.
struct GlassVolumeRun
{
    std::vector<BSPPrimitive> primitives;
    std::vector<float>        thicknesses;
    std::uint32_t             degraded{};
};

//Runs AddBSPGlassVolumes on a model of each primitive, shown by an entity at its origin; angles turn the first entity.
static GlassVolumeRun RunGlassVolumes(const std::vector<BSPPrimitive>& primitives, const std::vector<Vector3>& origins, const Vector3& angles, bool bExport)
{
    BSPConversionRequestView request;
    request.options.bExportGlassVolumes = bExport;

    BSPConversionSource source;
    source.pRequest = &request;

    BSPMaterialKey thin;
    thin.glassAmount = s_GlassAmount;

    CBSPMaterialRegistry          materials;
    std::vector<BSPModelGeometry> models(primitives.size() + 1);
    std::vector<BSPGlassModel>    glass(models.size());

    for (std::uint32_t model = 1; model < models.size(); ++model)
    {
        auto primitive     = primitives[model - 1];
        primitive.material = materials.Register(thin);

        models[model].model = model;
        models[model].primitives[static_cast<std::uint32_t>(BSPGeometryKind::Surface)].push_back(primitive);
        glass[model].amount = s_GlassAmount;

        BSPEntityInfo info;
        info.classname  = "func_rotating";
        info.modelKind  = BSPEntityModelKind::Inline;
        info.modelIndex = model;
        info.origin     = origins[model - 1];

        if (model == 1)
            info.angles = angles;

        source.entityInfos.push_back(info);
    }

    CGlassDiagnosticSink   sink;
    CConversionDiagnostics diagnostics(&sink);
    AddBSPGlassVolumes(source, glass, materials, models, diagnostics);

    GlassVolumeRun run;
    run.degraded = sink.m_Degraded;

    for (std::uint32_t model = 1; model < models.size(); ++model)
    {
        const auto& primitive = models[model].primitives[static_cast<std::uint32_t>(BSPGeometryKind::Surface)].front();
        run.primitives.push_back(primitive);
        run.thicknesses.push_back(materials.GetKeys()[primitive.material].glassThickness);
    }

    return run;
}

//Closed glass that stands apart becomes a volume; open glass, and glass that meets another entity's, stays thin and is
//reported.
static void TestGlassVolumes()
{
    constexpr float          s_Apart = 1.0f;
    const Vector3            upright{};
    const Vector3            turned{0, 90, 0};
    const Vector3            origin{};
    const Vector3            touching{s_BoxWidth, 0, 0};
    const Vector3            apart{s_BoxWidth + s_Apart, 0, 0};
    const auto               box = MakeBox();
    const std::vector<float> bothVolumes{s_BoxThickness, s_BoxThickness};
    const std::vector<float> bothThin{0, 0};

    const auto separate = RunGlassVolumes({box, box}, {origin, apart}, upright, true);
    Require(separate.thicknesses == bothVolumes && separate.degraded == 0, "closed panes apart are volumes");

    const auto meeting = RunGlassVolumes({box, box}, {origin, touching}, upright, true);
    Require(meeting.thicknesses == bothThin && meeting.degraded == 2, "panes that touch stay thin");

    const auto swinging = RunGlassVolumes({box, box}, {origin, apart}, turned, true);
    Require(swinging.thicknesses == bothThin, "a turned pane takes the room of every turn");

    const auto open = RunGlassVolumes({MakeOpenBox(), box}, {origin, apart}, upright, true);
    Require(open.thicknesses == std::vector<float>{0, s_BoxThickness} && open.degraded == 1, "an open pane stays thin and is reported");

    BSPPrimitive inward;
    AddBox(inward, 0, s_BoxWidth / 2);
    ReverseNormals(inward, 0, inward.normals.size());
    const auto  degraded = RunGlassVolumes({inward}, {origin}, upright, true);
    const auto& kept     = degraded.primitives.front();
    Require(degraded.thicknesses == std::vector<float>{0} && degraded.degraded == 1, "a closed pane that faces inwards stays thin");
    Require(kept.indices == inward.indices && kept.positions.size() == inward.positions.size(), "glass that stays thin keeps its triangles");

    BSPPrimitive beside;
    AddBox(beside, 0, 0);
    AddBox(beside, s_BoxWidth + static_cast<float>(GlassVolumeSeparation) / 2, 0);
    const auto crowded = RunGlassVolumes({beside}, {origin}, upright, true);
    Require(crowded.thicknesses == std::vector<float>{0} && crowded.degraded == 1, "panes of one model that meet stay thin");

    const auto off = RunGlassVolumes({box, box}, {origin, apart}, upright, false);
    Require(off.thicknesses == bothThin && off.degraded == 0, "without the option all glass stays thin");
}

int main()
{
    TestBuriedFaces();
    TestSolidShift();
    TestClosedGlass();
    TestGlassTriangles();
    TestGlassPieces();
    TestGlassThickness();
    TestGlassVolumes();

    std::cout << "UtilGoldSrcAssetConverter glass tests passed\n";

    return EXIT_SUCCESS;
}
