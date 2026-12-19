//Tests of the glass faces (HLND2T/HLND2T-DiligentGraphics#2514) that lie against solid world, such as the back of a pane
//of glass in front of a poster, which the converter moves off the solid.
#include "BSPGlass.h"
#include "BSPWaterVolume.h"

#include <cstdlib>
#include <iostream>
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

int main()
{
    TestBuriedFaces();

    std::cout << "UtilGoldSrcAssetConverter glass tests passed\n";

    return EXIT_SUCCESS;
}
