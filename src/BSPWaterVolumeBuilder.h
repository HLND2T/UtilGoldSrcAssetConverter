#if !defined(BSP_WATER_VOLUME_BUILDER_H)
#    define BSP_WATER_VOLUME_BUILDER_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "BSPPointHull.h"
#    include "BSPWaterGeometry.h"
#    include "BSPWaterMesh.h"
#    include "BSPWaterPlacement.h"
#    include "BSPWaterRelations.h"
#    include "BSPWaterSurface.h"
#    include "BSPWaterVolume.h"

#    include <cstdint>
#    include <set>
#    include <vector>

//Runs the water volume generator over the water a map places: finds the bodies of each model's water, their shells,
//surfaces and meshes, relates the bodies of all the models into groups and decides which groups are volumes. The water
//of a group that is no volume stays the thin water faces the converter exports anyway.
namespace GoldSrcAssetConverter
{
//A model's water as the map places it: where (the world's placement of model 0, or a brush water entity's), whether it
//may move (BSPBrushWaterEntity::bMoves), why none of its bodies can be a volume whatever they are (RotatedEntity,
//SharedModel), None when there is no such reason, and the turbulent faces the converter exports as its water, each with
//the material that draws it, and which of these materials are opaque; of a source with such a reason, the faces only
//tell whether its water is opaque. A rotated entity's water is not placed: the other models' water does not meet it.
struct BSPWaterVolumeSource
{
    BSPWaterPlacement             placement{};
    bool                          bMoves{};
    BSPWaterVolumeBlock           block{};
    std::vector<BSPTurbulentFace> faces{};
    std::vector<std::uint32_t>    materials{}; //materials[i] for faces[i]
    std::set<std::uint32_t>       opaqueMaterials{};
};

//A convex cell of a body's water: its leaf in hull 0, and the planes of the nodes on the leaf's BSP path, each facing
//out of the cell, in the model's coordinates. Within the model's bounds, the points behind every plane are the cell's.
struct BSPWaterVolumeCell
{
    std::uint32_t              leaf{};
    std::vector<BSPWaterPlane> planes{};
};

//A body of a model's water: its liquid (BSPWaterBody::contents), its group, why it cannot be a volume itself
//(BSPWaterBodyRelation::block), and, when its group is a volume, its mesh as PushWaterBodyMeshes leaves it, the
//turbulent faces of its surface (BSPWaterBodySurface::faces), those buried in its faces of other kinds
//(BSPWaterBodySurface::buriedFaces) and its cells, which are empty otherwise.
struct BSPWaterVolumeBody
{
    std::int32_t                     contents{};
    std::uint32_t                    group{};
    BSPWaterVolumeBlock              block{};
    BSPWaterBodyMesh                 mesh{};
    std::vector<BSPWaterPushFailure> failures{}; //kept even when the group drops its meshes
    std::vector<BSPWaterSurfaceFace> surface{};
    std::vector<std::uint32_t>       buriedFaces{};
    std::vector<BSPWaterVolumeCell>  cells{};
};

//The bodies of a model's water. bOutOfBudget is true when a step of the generator took more than the budget on the
//water: its bodies cannot be volumes (OutOfBudget), and it has no bodies when finding its cells, or their fragments,
//did.
struct BSPWaterVolumeModel
{
    bool                            bOutOfBudget{};
    std::vector<BSPWaterVolumeBody> bodies{};
};

//A group of bodies (BSPWaterBodyRelation::group): why it is not a volume, None when it is, the body that reason comes
//from (the first of the group that cannot be a volume, the first of the group for NoPushedBody and NoSurface, the first
//drawn with another material than the bodies before it for SeveralMaterials), how many bodies it has, and, when it is
//a volume, the material its surfaces are drawn with (BSPWaterVolumeSource::materials).
struct BSPWaterVolumeGroup
{
    BSPWaterVolumeBlock block{};
    std::uint32_t       model{}; //index into the sources
    std::uint32_t       body{};
    std::uint32_t       bodyCount{};
    std::uint32_t       material{};
};

//The bodies of each source's water, and the groups they form, numbered as RelateWaterBodies numbers them.
struct BSPWaterVolumes
{
    std::vector<BSPWaterVolumeModel> models{}; //models[i] for sources[i]
    std::vector<BSPWaterVolumeGroup> groups{};
};

//Whether a triangle of a volume body's mesh lies on the body's water surface, which is drawn with the textures of its
//turbulent faces: an air triangle (its source a turbulent face) of a body with a surface. An invisible body's air
//triangles (BSPWaterBodySurface::bInvisible), whose source names a face of its shell, close the volume where the
//engine draws no water, as its shell does.
bool IsWaterVolumeSurfaceTriangle(const BSPWaterVolumeBody& body, const BSPWaterMeshTriangle& triangle);

//The turbulent faces the volume bodies replace: those of their surfaces, facing out of the water or into it, and those
//buried in their faces of other kinds, as indices into the BSP's faces.
std::set<std::uint32_t> CollectWaterVolumeFaces(const std::vector<const BSPWaterVolumeBody*>& bodies);

//Finds the bodies of each source's water and decides which groups of them are volumes. A model's water goes through
//FindModelWater (the world's) or FindBrushWater, FindWaterFragments and FindWaterBodies; unless the source gives a
//reason against volumes, its bodies then go through FindWaterBodyShells, PlaceWaterBodyShells, MatchWaterSurfaces,
//WeldWaterBodyMeshes and PushWaterBodyMeshes, among the placements of the other brush water sources. RelateWaterBodies
//then joins the bodies of all the sources, and a group it makes a volume stays one when its surfaces are drawn with one
//material: a group whose surfaces have several (SeveralMaterials), or none (NoSurface), would leave the volume without
//the one material it is drawn with. A group of lava, or one drawn with opaque materials, is no volume either
//(OpaqueLiquid, in place of any other reason). A body whose mesh welding left a turbulent face of its surface facing out
//of it without triangles, as a strip narrower than the weld's reach between two faces is, cannot be a volume
//(LostSurface): the volume would draw none of the face. The sources' entities must differ, and only the world's may be 0.
BSPWaterVolumes BuildWaterVolumes(const BSPPointHull& hull, const std::vector<BSPWaterVolumeSource>& sources, const BSPWaterBudget& budget = {});
} // namespace GoldSrcAssetConverter

#endif
