#if !defined(BSP_WATER_SURFACE_H)
#    define BSP_WATER_SURFACE_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPWaterShell.h"
#    include "BSPWaterVolume.h"
#    include "Vector3d.h"

#    include <algorithm>
#    include <cstddef>
#    include <cstdint>
#    include <vector>

//The water surface of each water body: the turbulent faces that lie on its boundary with the air, and which way each
//faces. The volume takes them for its top, so they must cover that boundary, and only it.
namespace GoldSrcAssetConverter
{
//How far a map's faces can be from where their planes put them near the origin: Valve's compile tools round many
//vertices to a grid of 0.01 units, up to 0.005 off in each coordinate, which moves an edge up to 0.005 * sqrt(3)
//across. The smallest power of two above that; on the maps of Half-Life it lets the surfaces of 258 of 273 bodies
//match, against 229 with BSPWaterLengthEpsilon. The bodies a wider tolerance would match have gaps of 0.04 units or
//more, which are in the map.
constexpr double BSPWaterVertexRounding = 1.0 / 64;

//How far, per unit of distance from the origin, a map's faces can be from where the compile tools computed them: the
//BSP stores vertices and planes as floats, which round to within 2^-24 of a coordinate, and a vertex's three
//coordinates and its plane's normal and distance add their roundings up. It exceeds BSPWaterVertexRounding past 65536
//units.
constexpr double BSPWaterRoundingPerUnit = 1.0 / (1 << 22);

//How far apart two of a map's faces can be where they meet, when their largest coordinate is magnitude:
//BSPWaterVertexRounding, or BSPWaterRoundingPerUnit of magnitude when that is more.
inline double GetWaterTolerance(double magnitude)
{
    return std::max(BSPWaterVertexRounding, magnitude * BSPWaterRoundingPerUnit);
}

//A face the engine draws as turbulence (its texture's name starts with '!', "laser" or "water"), as the matching takes
//it: the BSP plane it lies on, the side of that plane it faces and its polygon.
struct BSPTurbulentFace
{
    std::uint32_t         face{};   //index into the BSP's faces
    std::uint32_t         plane{};  //index into the BSP's planes, which hull 0's nodes share
    Vector3d              normal{}; //the unit normal of its plane on the side it faces
    std::vector<Vector3d> vertices{};
};

//A turbulent face on a body's water surface. bFacesOut is true when it faces out of the body, seen from the air. The
//compile tools mirror the faces of a liquid brush, so a surface of the world's water usually also has a face that faces
//into the body, seen from under the water; a brush entity's water has only the faces of its brushes, facing out.
struct BSPWaterSurfaceFace
{
    std::uint32_t face{}; //index into the BSP's faces
    bool          bFacesOut{};
};

//The water surface of one body: the turbulent faces that lie on its air faces, and how they fail to match them. It
//matches when neither failure flag is set; a body that does not match keeps thin walls.
//- bUncovered: part of an air face wider than the tolerance (MatchWaterSurfaces) has no turbulent face over it that the
//  body takes facing out of it. A face that faces into the body does not cover it: the volume needs the face seen from
//  the air.
//- bOverhanging: a turbulent face on the body's air faces reaches past its faces on their plane that face the same way
//  by more than the tolerance, onto air faces of another body or off the water, or lies on them facing out in one place
//  and into the body in another.
//bInvisible, which sets neither, is true when the model has no turbulent faces: the engine draws none of its water, as
//for a func_water without a water texture. The body matches without a surface, and the volume takes none of its faces
//for a top.
//buriedFaces are the turbulent faces on none of the model's air faces that lie on the body's faces of other kinds: the
//sides of a brush entity's water a wall or the floor buries, or its faces under other water. A volume of the body
//replaces them, as it does the faces of its surface, though nothing of it is drawn with them.
struct BSPWaterBodySurface
{
    bool                             bUncovered{};
    bool                             bOverhanging{};
    bool                             bInvisible{};
    std::vector<BSPWaterSurfaceFace> faces{};       //in the order of the turbulent faces
    std::vector<std::uint32_t>       buriedFaces{}; //indices into the BSP's faces, in the order of the turbulent faces
};

//The water surfaces of a model's bodies, and what matching them took: the work, and the most vertices held at once, as
//BSPWaterBudget counts them. bWithinBudget is false, and bodies empty, when matching takes more of either than the
//budget allows; work and peakHeldVertices then tell how far it got.
struct BSPWaterSurfaces
{
    bool                             bWithinBudget{};
    std::vector<BSPWaterBodySurface> bodies{}; //bodies[i] for shells[i]
    std::uint64_t                    work{};
    std::size_t                      peakHeldVertices{};
};

//Matches the model's turbulent faces with the air faces of its bodies' shells, on each BSP plane within the plane's
//tolerance: BSPWaterVertexRounding, or BSPWaterRoundingPerUnit of the largest coordinate of the bodies' faces and the
//turbulent faces on the plane when that is more. A polygon's part wider than the tolerance is its inner polygon, what
//is left inside its edges moved inward by half the tolerance; a polygon covers what its edges moved outward by half
//the tolerance enclose. A gap or an overhang then counts when it is wider than the tolerance, however the turbulent
//faces beside it split it. Each air face is compared on its own, though: where the BSP or PlaceWaterBodyShells splits
//an air face and leaves a piece no wider than the tolerance, a gap across the split up to twice the tolerance wide can
//go unnoticed.
//- A turbulent face lies on an air face when the two share a BSP plane and their inner polygons overlap. It faces out
//  of the body when its normal points along the air face's outward one. A turbulent face on no air face, such as a
//  "laser" face, a face on water a body does not cover or a face no wider than the tolerance, is in no body's surface.
//- A body takes the turbulent faces that lie on its air faces. An air face is covered when nothing is left of its inner
//  polygon after the faces its body takes on its plane that face out of it are cut away. Faces of other kinds, such as
//  those PlaceWaterBodyShells finds buried in the world's walls or against other water, need no cover.
//- A turbulent face on one body reaches past it when something is left of its inner polygon after the body's faces on
//  its plane, of every kind, that face the way of the air faces it lies on are cut away: a brush entity's face, which
//  the compile tools do not clip by the world's brushes, may reach into the wall that buries part of its side.
//- A turbulent face with area on no air face is buried in the bodies whose faces of other kinds on its plane its inner
//  polygon overlaps (BSPWaterBodySurface::buriedFaces), with the plane's tolerance as the air faces' on it take it, or
//  else that of the faces compared. A face on a plane without faces of other kinds costs nothing.
//A model without turbulent faces has invisible bodies (BSPWaterBodySurface::bInvisible), and nothing is matched.
//Matching by plane index trusts the compile tools, which put a face on its node's plane: a turbulent face on a plane
//that only duplicates the node's matches nothing, and the body is left uncovered. shells must be FindWaterBodyShells of
//the model's water, or PlaceWaterBodyShells of them, and turbulentFaces the turbulent faces of the same model, in its
//coordinates.
BSPWaterSurfaces MatchWaterSurfaces(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPWaterBudget& budget = {});
} // namespace GoldSrcAssetConverter

#endif
