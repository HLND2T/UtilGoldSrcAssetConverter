#if !defined(BSP_WATER_SURFACE_H)
#    define BSP_WATER_SURFACE_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPWaterShell.h"
#    include "BSPWaterVolume.h"
#    include "Vector3d.h"

#    include <cstddef>
#    include <cstdint>
#    include <vector>

//The water surface of each water body: the turbulent faces that lie on its boundary with the air, and which way each
//faces. The volume takes them for its top, so they must cover that boundary, and only it.
namespace GoldSrcAssetConverter
{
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

//The water surface of one body: the turbulent faces on its air faces, and how they fail to match them. It matches when
//neither flag is set; a body that does not match keeps thin walls.
//- bUncovered: part of an air face wider than BSPWaterLengthEpsilon has no turbulent face over it that faces out of the
//  body. A face that faces into it does not cover it: the volume needs the face seen from the air.
//- bOverhanging: a turbulent face on the body's air faces reaches past them by more than the tolerance, onto air faces
//  of another body or off the water, or lies on them facing out in one place and into the body in another.
struct BSPWaterBodySurface
{
    bool                             bUncovered{};
    bool                             bOverhanging{};
    std::vector<BSPWaterSurfaceFace> faces{}; //in the order of the turbulent faces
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

//Matches the model's turbulent faces with the air faces of its bodies' shells. A turbulent face lies on an air face
//when the two share a BSP plane and overlap wider than BSPWaterLengthEpsilon (HasPolygonArea); it faces out of the body
//when its normal points along the air face's outward one. A turbulent face on no air face, such as a "laser" face or a
//face on water a body does not cover, is in no body's surface. Turbulent faces without area cover nothing. A body's
//coverage is the remainder of each air face after the turbulent faces over it that face out are cut away; a turbulent
//face reaches past a body when a remainder is left after the body's air faces on its plane are cut away from it.
//Matching by plane index trusts the compile tools, which put a face on its node's plane: a turbulent face on a plane
//that only duplicates the node's matches nothing, and the body is left uncovered. shells must be FindWaterBodyShells of
//the model's water, and turbulentFaces the turbulent faces of the same model, in its coordinates.
BSPWaterSurfaces MatchWaterSurfaces(const std::vector<BSPWaterBodyShell>& shells, const std::vector<BSPTurbulentFace>& turbulentFaces, const BSPWaterBudget& budget = {});
} // namespace GoldSrcAssetConverter

#endif
