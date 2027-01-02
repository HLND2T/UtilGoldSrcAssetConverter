#if !defined(BSP_CONVERTER_INTERNAL_H)
#    define BSP_CONVERTER_INTERNAL_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "GoldSrcAssetConverterCore.h"
#    include "BSPEntityLumpParser.h"
#    include "BSPFileReader.h"
#    include "BSPContentsLiquids.h"
#    include "BSPWaterTreeSplitter.h"
#    include "BSPWaterVolumeBuilder.h"
#    include "ConversionCommon.h"
#    include "GLTFDocumentBuilder.h"
#    include "ImageDecoder.h"
#    include "SHA256.h"
#    include "TextureLights.h"
#    include "Vector3d.h"

#    include <nlohmann/json.hpp>

#    include <array>
#    include <cstdint>
#    include <limits>
#    include <map>
#    include <optional>
#    include <set>
#    include <string>
#    include <tuple>
#    include <vector>

//Stages of ConvertBSP shared between its source files. Every stage reads the validated BSP through CBSPFileReader and
//the GoldSrcRender::BSPWorld built from it; nothing here outlives a conversion.
namespace GoldSrcAssetConverter
{
using GoldSrcRender::BSPNoSurface;

//The kind of geometry a primitive holds. Each kind of each model is a glTF mesh of its own. Glass is the glass of a model
//that has other surfaces too (SeparateMixedGlass); no BSPMaterialKey has this kind: glass faces are Surface to materials.
enum class BSPGeometryKind : std::uint32_t
{
    Surface,
    Sky,
    Water,
    Glass
};

constexpr std::uint32_t BSPGeometryKindCount = 4;

//A glTF mesh for each kind, -1 for none.
using BSPGeometryKindMeshes = std::array<int, BSPGeometryKindCount>;

constexpr BSPGeometryKindMeshes BSPNoGeometryKindMeshes{-1, -1, -1, -1};

const char* GetGeometryKindName(BSPGeometryKind kind);

//Binding index of faces drawn with the missing texture (see GoldSrcRender::BSPMissingTextureBinding).
constexpr std::uint32_t MissingBinding = GoldSrcRender::BSPMissingTextureBinding;

//The first character of the name of a masked texture, whose last palette color is transparent.
constexpr char BSPMaskedTexturePrefix = '{';

//The water volume of a material or primitive that belongs to none.
constexpr std::uint32_t BSPNoWaterVolume = std::numeric_limits<std::uint32_t>::max();

//The primitive of a water volume's part that has none (BSPModelWaterVolume).
constexpr int BSPNoWaterPrimitive = -1;

//The texinfo of a face that has none (see BSPSurfaceMaterials.h).
constexpr std::uint32_t BSPNoTexInfo = std::numeric_limits<std::uint32_t>::max();

//A material the request's list gives faces (BSPSurfaceMaterials.h).
enum class BSPSurfaceMaterial : std::uint32_t
{
    None,
    Mirror,
    Water
};

//The faces of a model with a texture: the model's index and the lowercased miptex name.
using BSPSurfaceMaterialTarget = std::pair<std::uint32_t, std::string>;

using BSPSurfaceMaterials = std::map<BSPSurfaceMaterialTarget, BSPSurfaceMaterial>;

//What makes faces share a material: their kind, their miptex (NoMiptexIndex without texture lump entry), the binding
//they show at scene time 0, their animation sequences (see GoldSrcRender::BSPWorldTextureGroup::animation) and
//whether they have a lightmap, which drawn faces with TEX_SPECIAL (bTexSpecial) never have, whether they shadow
//lights (bOccludesLights), the plane of the thin water of a brush model (waterPlaneDistance), whether that plane is
//not horizontal (bWaterSide, both see SeparateBrushWaterPlanes) and the amount of the glass they are (glassAmount, see
//FindBSPGlassModels; 0 for no glass), with its thickness when it is a volume (glassThickness, see AddBSPGlassVolumes),
//the material a surface material list gives them (surfaceMaterial, see FindBSPSurfaceMaterial), and the liquid
//the contents of water make it (contentsLiquid, see FindBSPContentsLiquids). Glass faces shadow no light.
struct BSPMaterialKey
{
    BSPGeometryKind kind{BSPGeometryKind::Surface};
    std::uint32_t   miptex{NoMiptexIndex};
    std::uint32_t   binding{MissingBinding};
    std::uint32_t   animationFirst{};
    std::uint32_t   animationCount{};
    std::uint32_t   alternateFirst{};
    std::uint32_t   alternateCount{};
    std::uint32_t   detailBinding{MissingBinding};
    std::uint32_t   scrollWidth{};
    bool            bTexSpecial{};
    bool            bLightmapped{};
    std::uint32_t   waterVolume{BSPNoWaterVolume}; //the volume of a water volume's material (NumberWaterVolumes)
    bool            bOccludesLights{true};         //false for the faces of a model holding a point light (BSPPointLightHolders)
    bool            bWaterSide{};                  //water GoldSrc draws only with gl_watersides (SeparateBrushWaterPlanes)
    std::uint32_t   glassAmount{};                 //the renderamt of glass faces (FindBSPGlassModels), 0 for others
    float           glassThickness{};              //the thickness of a glass volume (AddBSPGlassVolumes), 0 for others

    BSPSurfaceMaterial surfaceMaterial{BSPSurfaceMaterial::None};

    BSPContentsLiquid contentsLiquid{}; //water whose name tells no liquid, lava or slime by its contents (FindBSPContentsLiquids)

    //The plane distance of thin water faces of a brush model, as the file stores it (SeparateBrushWaterPlanes); none
    //for other faces.
    std::optional<float> waterPlaneDistance;

    //The whole sequence of miptex and its frame in it (BSPTextureFixedFrames). miptex decides both, so they tell no
    //materials apart.
    GoldSrcRender::BSPTextureAnimation sequence;
    std::uint32_t                      sequenceFrame{};

    bool operator<(const BSPMaterialKey& other) const
    {
        return std::tie(kind, miptex, binding, animationFirst, animationCount, alternateFirst, alternateCount, detailBinding, scrollWidth, bTexSpecial, bLightmapped, waterVolume, bOccludesLights, bWaterSide, glassAmount, glassThickness, surfaceMaterial, waterPlaneDistance, contentsLiquid) <
            std::tie(other.kind, other.miptex, other.binding, other.animationFirst, other.animationCount, other.alternateFirst, other.alternateCount, other.detailBinding, other.scrollWidth, other.bTexSpecial, other.bLightmapped,
                     other.waterVolume, other.bOccludesLights, other.bWaterSide, other.glassAmount, other.glassThickness, other.surfaceMaterial, other.waterPlaneDistance, other.contentsLiquid);
    }
};

//A glass face lying against solid world (IsGlassFaceBuried): its index among the BSP's faces, its outward normal and
//its corners, in its model's coordinates.
struct BSPBuriedGlassFace
{
    std::uint32_t        face{};
    Vector3              normal{};
    std::vector<Vector3> polygon;
};

//The glass of a model (FindBSPGlassModels, docs/BSPConversion.md, "Glass"): the largest renderamt of the entities
//showing it (amount), 0 when it is no glass, and its glass faces lying against solid world (buriedFaces), off which
//its glass vertices are moved (GetGlassSolidShift).
struct BSPGlassModel
{
    std::uint32_t                   amount{};
    std::vector<BSPBuriedGlassFace> buriedFaces;
};

//Faces of one model sharing a kind and a material, and the face records of the primitive (see
//docs/GoldSrcBSPExtrasSchema.md, "Face records").
struct BSPFaceRecord
{
    std::uint32_t                                              face{};
    std::uint32_t                                              firstIndex{};
    std::uint32_t                                              indexCount{};
    std::uint32_t                                              texInfo{};
    std::uint32_t                                              sourceSurface{BSPNoSurface};
    std::uint32_t                                              lightmapPage{};
    std::uint32_t                                              lightmapX{};
    std::uint32_t                                              lightmapY{};
    std::uint32_t                                              lightmapWidth{};
    std::uint32_t                                              lightmapHeight{};
    std::array<std::uint8_t, GoldSrcRender::BSPLightmapStyles> styles{};
    std::int32_t                                               lightOffset{};
    std::int32_t                                               textureMins[GoldSrcRender::BSPTextureAxes]{};
};

//A primitive of a water volume (see AddBSPWaterVolumeGeometry) names its volume in waterVolume; its shell, the faces
//that close the volume behind the solid, has bWaterVolumeShell and no face records.
struct BSPPrimitive
{
    std::uint32_t              material{};
    std::vector<Vector3>       positions;
    std::vector<Vector3>       normals;
    std::vector<Vector2>       texcoords;
    std::vector<Vector2>       lightmapTexcoords;
    std::vector<std::uint32_t> indices;
    std::vector<BSPFaceRecord> faces;
    std::uint32_t              waterVolume{BSPNoWaterVolume};
    bool                       bWaterVolumeShell{};
};

inline Vector3d ToVector3d(const Vector3& vector)
{
    return {vector.x, vector.y, vector.z};
}

//glTF fronts are counterclockwise about the BSP face normal; the renderer's index order may face the other way.
//Only swaps triangle corners, keeping vertex attributes and face index ranges intact for surfaces, sky and water.
void AlignPrimitiveWinding(BSPPrimitive& primitive);

//The part of a water volume in a model: the volume (NumberWaterVolumes), the contents of its bodies (BSPWaterBody::contents),
//its liquid type (BSPWaterVolumeMedium::szLiquid), the material it is drawn with, its surface and shell primitives among the model's water primitives (BSPNoWaterPrimitive
//for a part without one), the bounds of their vertices, the turbulent faces it replaces (CollectWaterVolumeFaces) that
//its surface has no record of, which leave the asset: those facing into the water and those buried in its bodies'
//faces of other kinds; and its bodies' cells, all in the model's coordinates.
struct BSPModelWaterVolume
{
    std::uint32_t                   id{};
    std::int32_t                    contents{};
    const char*                     szLiquid{};
    std::uint32_t                   material{};
    int                             surfacePrimitive{BSPNoWaterPrimitive};
    int                             shellPrimitive{BSPNoWaterPrimitive};
    BSPWaterBounds                  bounds{};
    std::vector<std::uint32_t>      omittedFaces{};
    std::vector<BSPWaterVolumeCell> cells{};
};

struct BSPModelGeometry
{
    std::uint32_t                                               model{};
    std::array<std::vector<BSPPrimitive>, BSPGeometryKindCount> primitives;
    std::vector<std::uint32_t>                                  degenerateFaces;
    std::vector<std::uint32_t>                                  unexportedFaces;

    //Sky faces left out because BSPConversionOptions::bPreserveSkyGeometry is off.
    std::vector<std::uint32_t> omittedSkyFaces;

    //Water faces of a brush model shown only by static props that GoldSrc never draws where they rest
    //(SeparateBrushWaterPlanes).
    std::vector<std::uint32_t> omittedWaterFaces;

    //glTF mesh of each kind, -1 for kinds without primitives.
    BSPGeometryKindMeshes meshes{BSPNoGeometryKindMeshes};

    //The water volume groups with bodies in the model, in group order.
    std::vector<BSPModelWaterVolume> waterVolumes;
};

//The source data every stage reads.
struct BSPConversionSource
{
    const BSPConversionRequestView*            pRequest{};
    CBSPFileReader                             reader;
    GoldSrcRender::BSPWorld                    world;
    std::vector<GoldSrcRender::TextureBinding> bindings;
    std::vector<std::uint32_t>                 bindingSlots;
    std::vector<BSPEntity>                     entities;
    std::vector<BSPEntityInfo>                 entityInfos;
    std::set<std::string>                      glassTextures;    //the lowercased glass texture names (ParseGlassTextureList)
    TextureLightList                           textureLights;    //the texture lights of the map (ParseTextureLightList)
    BSPSurfaceMaterials                        surfaceMaterials; //the request's surface material list (ParseBSPSurfaceMaterials)
    DecodedImage                               waterNormalMap;   //the request's or the built-in water normal map (DecodeWaterNormalMap)
};

//Decodes the water normal map of a request (BSPConversionRequestView::pWaterNormalMap), or without one the map built
//into the converter (data/WaterNormal.png); false with the reason for a request's map that is not valid.
bool DecodeWaterNormalMap(const BSPConversionRequestView& request, DecodedImage& image, std::string& error);

//extras.goldsrc.renderFlags: a package-owned instance, independent of runtime entity presentation.
constexpr std::uint32_t BSPRenderFlagStaticProp = 0x1;

//Flags by entity, with shared submodels kept dynamic when any reference is not static.
std::vector<std::uint32_t> MakeEntityRenderFlags(const BSPConversionSource& source, CConversionDiagnostics& diagnostics);

//The angles the game draws the entity's model by, as its node is rotated (BSPConverter.cpp): its angles, without the
//yaw its spawn clears (BSPEntityAngleUsage::YawCleared, func_breakable), or none when its spawn clears them all or
//turns them into a movement direction (Cleared, like func_wall and func_illusionary whatever their other keys, and
//MoveDirection).
GoldSrcRender::Vector3 GetEntityDrawnAngles(const BSPEntityInfo& info);

//Whether the entity's model is drawn rotated: its drawn angles (GetEntityDrawnAngles) turn by more than rounding
//(IsNegligibleRotation), so whole turns like a yaw of 360 degrees do not count.
bool IsEntityDrawnRotated(const BSPEntityInfo& info);

//The brush entities that hold point lights (see BSPLightEnclosures.h): entityLights[e], the entities of the lights
//entity e's model holds in solid, in lump order; lightHoldingModels[m], whether some entity showing model m holds a
//light. The faces of such a model shadow no light, wherever an entity shows it.
struct BSPPointLightHolders
{
    std::vector<std::vector<std::uint32_t>> entityLights;
    std::vector<bool>                       lightHoldingModels;
};

//Finds the brush entities whose model holds in solid the origin of one of lights, the entities of the point lights the
//asset exports (BSPLightEnclosureConverter.cpp), each model placed as its entity's node places it. The world is not
//checked, nor brush water entities, whose liquid lets light through, nor brush entities the game never draws, nor brush
//entities when the options leave them out; a model whose hull 0 tree cannot be used (see ReadPointHullFromBSP) holds
//nothing. Each entity found is a PointLightEnclosed Info diagnostic; a hull 0 that cannot be read is a
//PointLightEnclosed warning, and nothing is found.
BSPPointLightHolders FindBSPPointLightHolders(const BSPConversionSource& source, const std::vector<std::uint32_t>& lights, CConversionDiagnostics& diagnostics);

//Materials in order of first use.
class CBSPMaterialRegistry
{
public:
    std::uint32_t Register(const BSPMaterialKey& key);

    const std::vector<BSPMaterialKey>& GetKeys() const
    {
        return m_Keys;
    }

private:
    std::map<BSPMaterialKey, std::uint32_t> m_Indices;
    std::vector<BSPMaterialKey>             m_Keys;
};

//Lightmap pages placed in a grid: page p is cell (p % columns, p / columns) of an atlas of columns x rows pages.
struct BSPLightmapAtlasLayout
{
    std::uint32_t pageCount{};
    std::uint32_t columns{};
    std::uint32_t rows{};
    std::uint32_t width{};
    std::uint32_t height{};
};

BSPLightmapAtlasLayout MakeLightmapAtlasLayout(std::uint32_t pageCount);

//Lightmap coordinates of the atlas for coordinates of a page.
Vector2 ToLightmapAtlasTexcoord(const BSPLightmapAtlasLayout& layout, std::uint32_t page, const Vector2& texcoord);

//The RGB texels of lightstyle layer layer of every page, placed in the atlas.
void BuildLightmapAtlas(const GoldSrcRender::BSPWorld& world, std::uint32_t layer, const BSPLightmapAtlasLayout& layout, std::vector<std::uint8_t>& texels);

//The squared length of the cross product of two edges of a triangle, in GoldSrc units, at or below which the triangle
//has no area. Compilers leave collinear vertices on face edges where neighboring faces split them, and the fan of the
//face turns three of them into such a triangle; a path tracer sampling an emissive one as a light divides by its area
//(#2344).
constexpr double BSPZeroAreaEpsilon = 1e-12;

//Whether the triangle (a, b, c) has no area by BSPZeroAreaEpsilon, in double precision (BSPGeometryConverter.cpp).
bool IsZeroAreaTriangle(const Vector3& a, const Vector3& b, const Vector3& c);

//Builds the geometry of every model (BSPGeometryConverter.cpp): drawn surfaces from the BSPWorld, sky faces and water
//surfaces rebuilt from the file (see ExtractBSPFace), each face in exactly one primitive of its model. Triangles
//without area are left out; a face left without triangles is listed in degenerateFaces instead, and a primitive left
//without faces is removed. The materials of a model in lightHolders.lightHoldingModels shadow no light
//(BSPMaterialKey::bOccludesLights). The drawn faces of a model that is glass (glass, by model, see FindBSPGlassModels)
//whose texture is a glass texture of the source take glass materials (BSPMaterialKey::glassAmount); each of their
//vertices is moved off the faces lying against solid world (BSPGlassModel::buriedFaces) it touches (GetGlassSolidShift),
//toward the inside of their brush, so that faces sharing a corner still meet there. The drawn faces the source's surface
//material list names take the list's material instead (BSPMaterialKey::surfaceMaterial): a mirror stays a surface, and
//water becomes a thin water face, with the texture coordinates of its original texinfo (FindOriginalTexInfo) and no
//source surface (BSPFaceRecord::sourceSurface), which tells it from the water of the map. The water faces of
//contentsLiquids (FindBSPContentsLiquids) take materials of their liquids (BSPMaterialKey::contentsLiquid).
void BuildBSPModelGeometry(const BSPConversionSource& source, const BSPLightmapAtlasLayout& atlas, const BSPPointLightHolders& lightHolders, const std::vector<BSPGlassModel>& glass, const BSPContentsLiquids& contentsLiquids, CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models);

//Raw miptex index of a face, NoMiptexIndex in a file without texture lump.
std::uint32_t GetFaceMiptex(const CBSPFileReader& reader, const BSPRawFace& face);

//The texels GoldSrc's EmitWaterPolys repeats the texture of a turbulent face after, on both axes, whatever its size.
constexpr double BSPTurbulentTextureSize = 64;

//How a face maps its texture: its texinfo, and the texels its texture coordinates are divided by: the size of its
//miptex, or BSPTurbulentTextureSize on a turbulent face.
struct BSPFaceTextureMapping
{
    BSPRawTexInfo                                     texInfo{};
    std::array<double, GoldSrcRender::BSPTextureAxes> sizes{};
};

//The texture mapping of a face with a miptex that is not turbulent (BSPFaceGeometryExtractor.cpp).
BSPFaceTextureMapping ReadFaceTextureMapping(const CBSPFileReader& reader, const BSPRawFace& face);

//The texture mapping of a turbulent face, a water surface of the BSPWorld.
BSPFaceTextureMapping ReadTurbulentTextureMapping(const CBSPFileReader& reader, const BSPRawFace& face);

//The mapping of texinfo, which has a miptex, on a face that is not turbulent.
BSPFaceTextureMapping ReadTextureMapping(const CBSPFileReader& reader, std::uint32_t texInfo);

//The texture coordinates of a point on a face by its texture mapping.
Vector2 MapFaceTexcoord(const BSPFaceTextureMapping& mapping, const Vector3& position);

//Appends the triangles of a sky face or a water surface, which BuildBSPWorld leaves out or subdivides, to primitive
//(BSPFaceGeometryExtractor.cpp): its polygon as a fan in the file's winding, without the triangles that have no area,
//with the plane normal and the texture coordinates of mapping.
void ExtractBSPFace(const CBSPFileReader& reader, std::uint32_t face, const BSPFaceTextureMapping& mapping, BSPPrimitive& primitive);

//The medium of a water volume group, which its material gives the light passing through: its liquid
//type (GetWaterVolumeLiquidType) and its thickness, the height of its meshes in units, from its surface down to its lowest
//point.
struct BSPWaterVolumeMedium
{
    const char* szLiquid{};
    double      thickness{};
};

//Gives the faces of waterSources one material for the keys of registry that only the slime of their contents tells apart
//(BSPContentsLiquid::Slime): a volume takes its liquid from its bodies, whatever lies beside the middle of each of its
//faces, so these do not keep its surface from having one material (SeveralMaterials).
void MergeContentsSlimeMaterials(const CBSPMaterialRegistry& registry, std::vector<BSPWaterVolumeSource>& waterSources);

//The water volumes of a map: the placement of each model's water the generator took, the entity in the lump that
//places it (a brush water entity's; unused for the world's), and what the generator built of it. The placements name
//the world's water entity 0 and a brush water entity by its lump index plus 1 (MakeWaterPlacementEntity), so that an
//entity 0 that is brush water stays apart from the world. media holds the medium of each volume (media[i] for volume
//i, NumberWaterVolumes) once AddBSPWaterVolumeGeometry exports them.
struct BSPMapWaterVolumes
{
    std::vector<BSPWaterPlacement>    placements{}; //placements[i] for volumes.models[i]
    std::vector<std::uint32_t>        entities{};   //entities[i] for volumes.models[i]
    BSPWaterVolumes                   volumes{};
    std::vector<BSPWaterVolumeMedium> media{};
};

//Builds the volumes of the map's water (BSPWaterVolumeConverter.cpp), when the options export them, from the water
//faces the geometry exports: the world's water and, when the options keep brush entities, each brush water entity's
//(see BuildWaterVolumes), each entity's model placed as its node is. Each group that stays thin water is a
//WaterVolumeDegraded diagnostic, and the bodies and groups are counted in the statistics; lava, which is opaque, is
//neither a volume nor degraded. registry holds the materials of the models. Empty when the options export no volumes.
BSPMapWaterVolumes BuildBSPWaterVolumes(const BSPConversionSource& source, const CBSPMaterialRegistry& registry, const std::vector<BSPModelGeometry>& models, CConversionDiagnostics& diagnostics, ConversionStatistics& statistics);

//Takes the faces out of the thin water primitives and returns their records by face (BSPWaterVolumeConverter.cpp): the
//other faces keep their order, their records and their vertices, renumbered, and a thin primitive left without faces is
//removed. The primitives of water volumes are left as they are.
std::map<std::uint32_t, BSPFaceRecord> TakeWaterFaces(std::vector<BSPPrimitive>& primitives, const std::set<std::uint32_t>& faces);

//The number of each group's volume in the asset: consecutive from 0 over the volume groups in their order,
//BSPNoWaterVolume for a group that stays thin water.
std::vector<std::uint32_t> NumberWaterVolumes(const BSPWaterVolumes& volumes);

//Exports the volume groups of the map's water (BSPWaterVolumeConverter.cpp) into the models' geometry, each as its
//volume (NumberWaterVolumes): it gets a material of its own, the material of its surfaces with the volume in
//waterVolume, and its medium in water.media; in each model with bodies of the group, the turbulent faces they replace
//(CollectWaterVolumeFaces) leave the thin water primitives, and the volume's part gets a surface primitive, the bodies'
//top triangles with their faces' texture coordinates and records, and a shell primitive, the rest of their meshes,
//described in the model's waterVolumes.
void AddBSPWaterVolumeGeometry(const BSPConversionSource& source, BSPMapWaterVolumes& water, CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models);

//Sorts the thin water faces of the brush models (BSPGeometryConverter.cpp), those no water volume took, by their
//planes, for what GoldSrc's R_DrawBrushModel draws of a brush entity's water: it leaves out the water faces whose plane
//distance, in the model's space, is at most the bottom of the entity's bounds where it is drawn plus 1, and, without
//gl_watersides, those whose plane is not horizontal (PLANE_Z). renderFlags is MakeEntityRenderFlags'.
//
//A model shown only by static props (BSPRenderFlagStaticProp), which never move and which the package draws itself, is
//sorted where they rest, the lowest of their bottoms: the faces at or below it leave the asset, listed in the model's
//omittedWaterFaces, with an UnexportedFace Info diagnostic, and those whose plane is not horizontal move into
//primitives of materials of their own, with BSPMaterialKey::bWaterSide. For any other model the bottom moves with the
//entity and differs between the entities showing it, so every face stays in the asset: it moves into a primitive of a
//material of its own, the same as its own with the distance of its plane in BSPMaterialKey::waterPlaneDistance, and
//with BSPMaterialKey::bWaterSide when the plane is not horizontal, for a renderer to apply both rules to each entity.
//A model no entity shows, and the world, which draws every water face its view sees, keep their water, and so do the
//faces a surface material list makes water, which GoldSrc draws as ordinary ones.
void SeparateBrushWaterPlanes(const BSPConversionSource& source, const std::vector<std::uint32_t>& renderFlags, CBSPMaterialRegistry& materials, std::vector<BSPModelGeometry>& models, CConversionDiagnostics& diagnostics);

//Decodes a GoldSrc miptex record (header, four mips, palette) into RGBA8 texels of its first mip, as the engine's
//GL_Upload8 converts it: palette index 255 of '{' textures is transparent black. False with a reason when the record
//does not hold what its header says.
bool DecodeMiptex(const std::uint8_t* pRecord, std::size_t recordBytes, std::vector<std::uint8_t>& texels, std::uint32_t& width, std::uint32_t& height, std::string& error);

//Resolves, encodes and shares the images of a conversion (BSPTextureConverter.cpp).
//Suffixes of the sky box faces, in GoldSrcRender::SkyFace order, as the engine names their images (R_LoadSkys).
inline constexpr const char* SkyboxFaceSuffixes[GoldSrcRender::SkyFaceCount] = {"rt", "bk", "lf", "ft", "up", "dn"};

struct BSPDecodedImage
{
    std::vector<std::uint8_t> texels;
    std::uint32_t             width{};
    std::uint32_t             height{};
};

//The image of a miptex slot, or why it has none.
struct BSPMiptexImage
{
    bool            bResolved{};
    BSPDecodedImage image;
    std::string     error;
};

//The images of the sky box faces of skyName, in the order rt, bk, lf, ft, up, dn: their glTF textures, -1 for a face
//without image, and the decoded RGBA8 texels of the faces that have one (empty otherwise).
struct BSPSkyboxImages
{
    std::string                                              skyName;
    std::array<int, GoldSrcRender::SkyFaceCount>             textures{};
    std::array<BSPDecodedImage, GoldSrcRender::SkyFaceCount> images;

    bool HasImage() const
    {
        for (const auto texture : textures)
        {
            if (texture >= 0)
                return true;
        }

        return false;
    }
};

class CBSPTextureConverter
{
public:
    CBSPTextureConverter(const BSPConversionSource& source, CGLTFDocumentBuilder& document, CConversionDiagnostics& diagnostics);

    //glTF texture of a miptex slot, -1 when no image could be resolved (a warning is reported once).
    int GetMiptexTexture(std::uint32_t slot);

    //glTF texture of a detail binding, -1 when the resolver has none.
    int GetDetailTexture(std::uint32_t detailBinding);

    //Images of the six skybox faces of skyname, resolved as SkyboxFace requests (a warning for each missing face). The
    //textures clamp to the edges of their image.
    BSPSkyboxImages GetSkyboxImages(const std::string& skyName);

    //glTF texture of the water normal map (BSPConversionSource::waterNormalMap), added on the first call as an RGB PNG
    //whose texels go into the hash; it repeats over the faces' texture coordinates.
    int GetWaterNormalTexture();

    bool HasAlpha(std::uint32_t slot) const;

    //The average linear RGB of the image of a miptex slot GetMiptexTexture resolved, its sRGB texels decoded; null for
    //a slot without image or not resolved yet.
    const std::array<double, 3>* GetMiptexLinearAverage(std::uint32_t slot) const;

    //The average sRGB color of the image of a miptex slot, 0 to 1, none for a slot without image. It adds no texture to
    //the document, and reports no missing one: GetMiptexTexture does.
    std::optional<std::array<double, 3>> FindMiptexAverageColor(std::uint32_t slot);

    //Drops the decoded images but those a material of model or a frame of it (GetEmissiveFrames) emits light by.
    void RetainEmissiveImages(const tinygltf::Model& model);

    const BSPDecodedImage* GetDecodedImage(int texture) const
    {
        const auto it = m_DecodedImages.find(texture);
        return it == m_DecodedImages.end() ? nullptr : &it->second;
    }

    std::uint32_t GetTextureCount() const
    {
        return m_TextureCount;
    }

    std::uint32_t GetMissingCount() const
    {
        return m_MissingCount;
    }

    //SHA-256 of every resolved image, in the order they were resolved.
    std::string FinishHash();

private:
    int AddImage(const std::string& name, const std::vector<std::uint8_t>& texels, std::uint32_t width, std::uint32_t height, bool bAlpha, int sampler);
    int GetRepeatSampler();
    int GetClampSampler();
    //Decodes the image of a present miptex slot once, and keeps it until GetMiptexTexture takes it.
    BSPMiptexImage& LoadMiptexImage(std::uint32_t slot);

    bool Resolve(const TextureRequest& request, const BSPRawMiptex* pEmbedded, std::vector<std::uint8_t>& texels, std::uint32_t& width, std::uint32_t& height, std::string& error);

    const BSPConversionSource&                     m_Source;
    CGLTFDocumentBuilder&                          m_Document;
    CConversionDiagnostics&                        m_Diagnostics;
    std::map<std::uint32_t, int>                   m_MiptexTextures;
    std::map<std::uint32_t, BSPMiptexImage>        m_MiptexImages;
    std::map<int, BSPDecodedImage>                 m_DecodedImages;
    std::map<std::uint32_t, bool>                  m_MiptexAlpha;
    std::map<std::uint32_t, std::array<double, 3>> m_MiptexLinearAverages;
    std::map<std::uint32_t, int>                   m_DetailTextures;
    std::uint32_t                                  m_TextureCount{};
    std::uint32_t                                  m_MissingCount{};
    CSHA256                                        m_Hash;
    int                                            m_Sampler{-1};
    int                                            m_ClampSampler{-1};
    int                                            m_WaterNormalTexture{-1};
};

//extras.goldsrc of the conversion's objects (BSPMetadataWriter.cpp). Strings that are not UTF-8 are stored as
//Latin-1 decoded text and marked (see MakeJSONString).
nlohmann::json MakeEntityExtras(const BSPConversionSource& source, std::uint32_t entity, CConversionDiagnostics& diagnostics);
//The light child of a light entity: its lightstyle and targetname (see AddLocalLights).
nlohmann::json MakeLightExtras(const BSPConversionSource& source, std::uint32_t entity, CConversionDiagnostics& diagnostics);
nlohmann::json MakePrimitiveExtras(const BSPConversionSource& source, std::uint32_t model, BSPGeometryKind kind, const BSPPrimitive& primitive);
nlohmann::json MakeMaterialExtras(const BSPConversionSource& source, const BSPMaterialKey& key, CBSPTextureConverter& textures);

//The linear emission of a miptex slot that is a texture light (TextureLights.h): its material's emissiveFactor times its
//emissiveStrength. Black for another. textures must have converted the slot, whose average color the emission needs.
std::array<double, 3> GetMiptexEmission(const BSPConversionSource& source, std::uint32_t slot, const CBSPTextureConverter& textures);

//A frame of an animated material that emits light: its glTF texture and its emission (GetMiptexEmission).
struct BSPEmissiveFrame
{
    int                   texture{-1};
    std::array<double, 3> emission{};
};

//The frames of material that emit light, each texture once, from its extras.goldsrc.animation; those faces of the world
//show, which has no entity to change its state, or those of any state.
std::vector<BSPEmissiveFrame> GetEmissiveFrames(const tinygltf::Material& material, bool bWorld);

//Liquid of a water texture by its name (see BSPMetadataWriter.cpp): "lava" for a name that holds it in any case, "slime"
//for slime by the compilers' naming convention and for blood and nukage, "water" for other turbulent textures.
const char* GetLiquidType(const std::string& name);

//The liquid of a water material: a water volume's is that of its medium; thin water's that of its contents
//(BSPMaterialKey::contentsLiquid), and else by its miptex name; water without miptex.
const char* GetMaterialLiquidType(const BSPConversionSource& source, const BSPMaterialKey& key, const std::vector<BSPWaterVolumeMedium>& media);

//The liquid of a water volume whose surface is drawn with thinKey, a thin water key without contentsLiquid: slime when the
//name of its texture tells so, and else by contents, those of its bodies.
const char* GetWaterVolumeLiquidType(const BSPConversionSource& source, const BSPMaterialKey& thinKey, std::int32_t contents);

//Whether a liquid type is water, which the water* options cover.
bool IsWaterLiquid(const char* szLiquid);

//Whether a liquid type is lava, the one liquid that is opaque and glows.
bool IsLavaLiquid(const char* szLiquid);

//Display name of a miptex slot, or "missing" without one.
std::string GetMiptexName(const BSPConversionSource& source, std::uint32_t miptex);

//Embeds the optional spatial data of the options into the document's buffer and describes it (BSPSpatialDataWriter.cpp).
//Returns null when neither kind is enabled.
nlohmann::json AppendBSPSpatialData(const BSPConversionSource& source, CGLTFDocumentBuilder& document, ConversionStatistics& statistics);

//Builds world-space rectangular emitters without modifying the glTF scene.
ConversionError BuildBSPAreaLights(const BSPConversionSource& source, const std::vector<BSPModelGeometry>& models, const CBSPTextureConverter& textures, const tinygltf::Model& gltf, nlohmann::json& output, std::string& error);

nlohmann::json FitBSPAreaLightPrimitive(const BSPPrimitive& primitive, const tinygltf::Material& material, const BSPDecodedImage& image, std::uint32_t budget, nlohmann::json& statistics, std::uint32_t modelIndex);

//The sky of a converted map (BSPSkyBoxConverter.cpp): extras.goldsrc.sky, null when the map has neither sky faces nor
//a worldspawn skyname, and the cube map file, empty when it is not exported.
struct BSPSkyBox
{
    nlohmann::json            extras;
    std::vector<std::uint8_t> environmentMap;
};

//Resolves the sky box images of a map with sky faces as the engine loads them and, when a face has an image, makes the
//cube map with BSPConversionOptions::bExportSkyEnvironmentMap, which extras.goldsrc.sky names as environmentMapName
//(relative to the asset), and adds the Sky_Box node under the scene's root with bExportSkyBoxGeometry.
BSPSkyBox AddSkyBox(const BSPConversionSource& source, std::uint32_t worldspawn, const std::string& environmentMapName, CBSPTextureConverter& textures, CGLTFDocumentBuilder& document, ConversionStatistics& statistics);

//The DDS cube map (RGBA8 sRGB, one mip) of the sky box faces, oriented for the converted scene's axes (see
//AddSkyBox); faces without image are black. Every face of the cube is as large as the largest image.
std::vector<std::uint8_t> MakeSkyEnvironmentMap(const BSPSkyboxImages& images);
} // namespace GoldSrcAssetConverter

#endif
