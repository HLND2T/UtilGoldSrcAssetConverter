#if !defined(BSP_WATER_TREE_SPLITTER_H)
#    define BSP_WATER_TREE_SPLITTER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPPointHull.h"
#    include "BSPWaterBudgetMeter.h"
#    include "BSPWaterGeometry.h"
#    include "BSPWaterPlacement.h"
#    include "Vector3d.h"

#    include <cstdint>
#    include <functional>
#    include <vector>

//Takes polygons down the hull 0 tree of a model the map places, into a piece per leaf they reach: placing a water
//body's air faces in the map, and checking where a pushed shell's hulls lie, both ask what the placed models put
//around a polygon.
namespace GoldSrcAssetConverter
{
//The model index of the world, which the map places at the origin without bounds.
constexpr std::uint32_t BSPWorldModel = 0;

//Whether the hull has a tree for the model.
bool HasModelTree(const BSPPointHull& hull, std::uint32_t model);

//The polygon moved by offset.
std::vector<Vector3d> OffsetPolygon(std::vector<Vector3d> polygon, const Vector3d& offset);

//Axis-aligned bounds.
struct BSPWaterBounds
{
    Vector3d mins{};
    Vector3d maxs{};
};

//The bounds of the polygon moved by offset. The polygon must not be empty.
BSPWaterBounds GetOffsetPolygonBounds(const std::vector<Vector3d>& polygon, const Vector3d& offset);

//Whether two bounds overlap or come within BSPWaterLengthEpsilon of each other on every axis.
bool AreBoundsNear(const BSPWaterBounds& a, const BSPWaterBounds& b);

//The contents a placed model puts in a leaf of its tree: the leaf's own for the world; for a brush entity, its skin's
//liquid when the leaf is not empty, whatever its compiled contents, as PM_LinkContents finds them.
std::int32_t GetPlacedLeafContents(const BSPPointHull& hull, const BSPWaterPlacement& placement, std::uint32_t leaf);

//What a visitor asks of a split, and how a split ended: go on (or it reached every leaf), stop (a visitor stopped
//it), or the budget ran out.
enum class BSPWaterSplitStep : std::uint8_t
{
    Continue,
    Stop,
    OutOfBudget,
};

//Takes polygons down the trees of placed models within a budget the caller's meter keeps.
class CWaterTreeSplitter
{
public:
    //Visits a piece that reached the leaf, in the model's coordinates.
    using LeafVisitor = std::function<BSPWaterSplitStep(std::vector<Vector3d> polygon, std::uint32_t leaf)>;

    //Visits a piece beyond a brush entity's bounds, in its model's coordinates.
    using BeyondVisitor = std::function<BSPWaterSplitStep(std::vector<Vector3d> polygon)>;

    //A splitter of polygons by hull's trees, planes the hull's planes as MakeWaterPlane takes them, spending from
    //meter.
    CWaterTreeSplitter(const BSPPointHull& hull, const std::vector<BSPWaterPlane>& planes, CWaterBudgetMeter& meter);

    //Takes the polygon, in the coordinates of placement's model, down the model's tree, a brush entity's clipped to
    //its bounds first, as the engine looks for an entity's water only within them, and visits in turn each piece
    //beyond the bounds and each piece that reaches a leaf. A piece that lies on a side of the bounds (IsPolygonOnPlane)
    //is within them when toward points into them, and one that lies on a node's plane goes to the side toward points
    //to. Pieces with too few vertices for area are dropped. Stops when a visitor stops; the pieces still on their way
    //down are then let go. The work counts, for each side of the bounds and each node a piece reaches, its vertices
    //testing it and twice them clipping it; the visitors spend their own. The held vertices are the pieces on their
    //way down. The model must have a tree in the hull.
    BSPWaterSplitStep SplitByModel(std::vector<Vector3d> polygon, const Vector3d& toward, const BSPWaterPlacement& placement, const LeafVisitor& visitLeaf, const BeyondVisitor& visitBeyond);

private:
    //A piece on its way down: the polygon, and the child it enters, a node when not negative, else a leaf.
    struct BSPWaterSplitPiece
    {
        std::vector<Vector3d> polygon{};
        std::int32_t          child{};
    };

    //Clips the polygon to a brush entity's bounds and visits each part beyond them. Continue when the polygon is left
    //within them.
    BSPWaterSplitStep ClipToBounds(std::vector<Vector3d>& polygon, const Vector3d& toward, const BSPWaterPlacement& placement, const BeyondVisitor& visitBeyond);

    //Holds a piece and pushes it on the stack, or drops it when it has too few vertices for area. False when the
    //budget runs out.
    bool PushPiece(std::vector<BSPWaterSplitPiece>& stack, BSPWaterSplitPiece piece);

    //Lets go of the pieces left on the stack.
    void ReleaseStack(std::vector<BSPWaterSplitPiece>& stack);

    const BSPPointHull&               m_Hull;
    const std::vector<BSPWaterPlane>& m_Planes;
    CWaterBudgetMeter&                m_Meter;
};
} // namespace GoldSrcAssetConverter

#endif
