# BSP conversion

`IUtilGoldSrcAssetConverter::ConvertBSP` converts a GoldSrc BSP30 map (`BSPLayout::GoldSrc`, Blue Shift's
`BSPLayout::BlueShift` with the entity and plane lumps swapped, or Sven Co-op's `BSPLayout::SvEngine`) into one glTF 2.0
scene asset, `.glb` or `.gltf`, on the CPU. The layout is not stored in the file: the caller gives it. SvEngine maps use
GoldSrc's lump table with SvEngine's rules, which GoldSrcRenderCore applies when it validates and builds the world:
face lightmap extents up to 1024 texels, wider initial bounds for face texture coordinates, and water cut from
+-131072. The face records keep the lightmap size the atlas packs, which GoldSrcRenderCore computes with these rules. It needs no render device and no running engine. The output loads in standard glTF viewers and in the DiligentTools
`GLTF::Model` loader; the GoldSrc information standard glTF cannot express is kept in `extras.goldsrc`, described in
[GoldSrcBSPExtrasSchema.md](GoldSrcBSPExtrasSchema.md).

## Pipeline

1. **Bindings and validation.** The options and request are checked (`InvalidRequest`). The texture lump's table is
   scanned with bounds checks for the miptex slots it holds, and every present slot is bound (the caller's bindings
   first; a binding of a slot without miptex, or of a slot twice, is `InvalidRequest`), as the engine names every
   texture it loads. The whole file then goes through `GoldSrcRender::ValidateBSPAsset` with these bindings (lump
   table, record sizes, every index and offset, face extents, lightmap ranges, world tree and visibility rows); a file
   that fails is rejected with `InvalidBSP`. Validating with every slot bound matters: an unbound slot loses its
   texinfo flags (GoldSrc's `r_notexture_mip`), which would put `TEX_SPECIAL` faces such as the `aaatrigger` brushes of
   stock maps under the 512-unit surface extent limit.
2. **World build.** `GoldSrcRender::BuildBSPWorld`, the same code the renderer uses, with the same bindings: every face
   keeps its texture name and size and every turbulent face becomes water. More than `BSPMaxLightmapPages` lightmap
   pages fail with `LimitExceeded`.
3. **Entities.** The entity lump is tokenized as `COM_Parse` reads it (`InvalidEntityLump` on a syntax error). Every
   entity keeps its index in the lump and its key values in file order, duplicates included. The worldspawn is found
   by class name, not by position; a missing or repeated worldspawn is a warning.
4. **Geometry.** Every face of every model (see below), the water volumes (see "Water volumes"), materials,
   lightmap atlases, meshes and the scene nodes.
5. **Output.** tinygltf writes the document; the asset goes to the request's output sink, which is required, with the
   external images, the sky's cube map, the area light descriptor and the render manifest after it (see "Output
   layout").

The same input, texture images and options always give the same bytes: there are no timestamps, maps are written in
key order, and `BSPConversionSummary::szCacheKey` names the input, images, converter version, schema version and
options.

## Code reused from the renderer

[`GoldSrcRenderCore`](https://github.com/HLND2T/GoldSrcRenderCore) (the parent project's target, or the pinned
commit fetched by CMake), shared with the renderer, is linked as is:

- `ValidateBSPFile` / `ValidateBSPAsset` for structural validation;
- `BuildBSPWorld` for drawn surfaces (vertex positions, normals, texture coordinates, lightmap coordinates, triangle
  indices), the texture groups (animation sequences, alternate sequences, scroll, detail textures, `TEX_SPECIAL`),
  water surfaces and their groups, lightmap pages of the four lightstyle layers, and the face → surface map;
- `SelectBSPTextureFrame` for the frame a group shows at time 0;
- `FindBSPLeaf` / `FindBSPVisibleSurfaces` in the tests, to check the exported visibility data.

The protocol gained one field for the converter, `BSPWorldFace::waterSurface`, the water surface of a face entry
(written by `BuildBSPWater`), so that the converter maps water back to its faces without guessing.

What `BuildBSPWorld` does not keep is read from the file by `CBSPFileReader`: raw faces, texinfos, planes and models,
the face polygons of sky faces, lightmap extents (mirroring the engine's `CalcSurfaceExtents`), the miptex headers and
embedded pixels, the entity text and the raw lumps of the optional spatial data.

## Coordinates

GoldSrc is right-handed with z up; glTF is right-handed with y up. Vertices and entity transforms keep GoldSrc
coordinates and units. The single root node `BSP_Root` turns them into glTF's with a rotation of -90 degrees about x,
`(x, y, z) → (x, z, -y)`, and scales by `BSPConversionOptions::scaleFactor`. This root transform preserves handedness
and face winding. Readers that want GoldSrc coordinates take the root's children as they are.

Before writing meshes, the converter aligns each triangle's winding with its BSP face normal (counterclockwise from
the front, as glTF requires), swapping two indices when necessary. Copying the renderer's winding unchanged can hide
floors and ceilings from inside rooms. This applies to ordinary surfaces, sky and water; vertex attributes and face
index ranges are preserved.

## Scene graph

```text
BSP_Root                      rotation -90° about x, scale = scaleFactor
├── BSP_World                 worldspawn entity extras
│   ├── World_Geometry        mesh Model_0_Geometry
│   ├── World_Sky             mesh Model_0_Sky
│   └── World_Water           mesh Model_0_Water
├── Brush_Entities
│   └── ent_0012_func_door    TRS of the entity, entity extras
│       ├── Model_3_Geometry  mesh of model 3 (shared)
│       ├── Model_3_Water
│       └── Model_3_Glass     its glass, when it has other surfaces too (see "Glass")
├── Point_Entities
│   └── ent_0005_info_player_start   TRS of the entity, entity extras
└── Sky_Box                   mesh Sky_Box: the sky box images, with bExportSkyBoxGeometry (see "Sky box")
```

- Every entity of the lump has exactly one node (unless `bPreserveBrushEntities` / `bPreservePointEntities` leave its
  kind out): the worldspawn is `BSP_World`; an entity whose `model` is an inline model `*N` (`1 ≤ N < model count`) is
  a brush entity under `Brush_Entities`; every other entity, including external models (`.mdl`, `.spr`) and invalid
  inline references, is a point entity under `Point_Entities`. Node names are `ent_<4-digit index>_<classname>`; the
  stable identity is `extras.goldsrc.entityIndex`, never the name.
- Each model has up to four meshes, one per geometry kind (`Geometry`, `Sky`, `Water`, `Glass`), created once. Every brush
  entity showing the model gets child nodes referencing the same meshes; meshes are never duplicated.
- A submodel no entity shows keeps its meshes in the document, outside the scene, and is reported as
  `UnreferencedSubmodel`. Its entry in `extras.goldsrc.models` lists its meshes and an empty `entities`.

## Entity transforms

Since ConverterVersion 15, ordinary un-controlled `func_wall` and `func_illusionary` brushes default to package-owned
static props (`extras.goldsrc.renderFlags`, see the extras schema for exclusions). Renderers keep these nodes as
part of the world independently of network PVS and do not create additional runtime instances. Controlled brushes and
other classes continue to require runtime entity presentation.

The node of a brush or point entity has the translation of its `origin` and the rotation the engine's
`R_GetEntityTransform` applies, `T(origin) · Rz(yaw) · Ry(pitch) · Rx(roll)` with angles in degrees:

- `angles` is read as `pitch yaw roll`. `angle` is converted as `ED_ParseEntity` does: `angle ≥ 0` sets the yaw and
  keeps pitch and roll, `-1` gives `(-90, 0, 0)` (up), any other negative value `(90, 0, 0)` (down). The keys apply in
  file order, as the game DLL receives them.
- Classes whose angles are a movement direction rather than an orientation get no rotation (their angles are kept in
  extras with `angleUsage: "moveDirection"`): `func_door`, `func_water`, `momentary_door`, `func_button`,
  `func_conveyor`, `func_plat`, `func_platrot` and every `trigger_*` (HLSDK `SetMovedir`, `InitTrigger`,
  `CFuncPlat::Setup` zero `pev->angles`).
- Classes whose spawn clears the angles without using them get no rotation either, whatever their other keys
  (`angleUsage: "cleared"`, ConverterVersion 41): `func_wall`, `func_wall_toggle` and `func_monsterclip`
  (`CFuncWall::Spawn`) and `func_illusionary` (`CFuncIllusionary::Spawn`). Before 41 a `func_wall` or
  `func_illusionary` that was no static prop, one with a `targetname` for example, was rotated, and its water was
  sorted by the bounds of a rotated entity.
- `func_breakable`, and a `func_pushable` with the `SF_PUSH_BREAKABLE` spawn flag (128), turn by their pitch and roll
  only (`angleUsage: "yawCleared"`, ConverterVersion 41): `CBreakable::Spawn` keeps the yaw for the direction of the
  gibs and clears it. A `func_pushable` without the flag keeps all its angles.
- `dmodel_t.origin` is not applied: compilers write it for origin brushes, but the engine places brush models by the
  entity's `origin` key. It is kept in the models table.
- Invalid numbers in `origin`/`angles` are read as the engine reads them (`atof`-like, missing components 0) and
  reported as `InvalidEntityValue`.

## Entity point lights

Every preserved point entity whose classname is exactly `light` gains a `<entity-node-name>_PointLight` child with
`KHR_lights_punctual` type `point`. The original entity remains an Empty with its name, transform and original
`extras.goldsrc` metadata. The light child has an identity transform, inherits the entity's position, and does not
duplicate its entity identity. Entity statistics count the original entities, not these generated children.

Some `light` and `light_spot` entities shine no light: they instruct the light compiler, and VHLT-derived compilers
rename them to a light class in the BSP. An entity with a nonempty `_tex` was a `light_surface`, which sets the texture
light of the faces showing that texture; its `_light` is in the units of texture lights, often thousands. An entity
whose `convertfrom` is `light_shadow` or `light_bounce` changes how faces shadow or reflect. Since ConverterVersion 46
these keep their entity node and gain no light. The converter does not apply their settings: texture lights take the
built-in tables (see "Materials and textures").

`_light` accepts exactly 1, 3 or 4 whitespace-separated finite nonnegative numbers, using the last matching key:

| Input | Linear contribution vector `V` |
| --- | --- |
| `brightness` | `(brightness, brightness, brightness)` |
| `R G B` | `(R, G, B)` |
| `R G B brightness` | `(R, G, B) * brightness / 255` |
| Missing `_light` | `(300, 300, 300)` |

For `P = max(V)`, the exported color is `V / P` and intensity is
`P³ / 10 * 0.2 * options.pointLightIntensityScale * options.scaleFactor²` candela. Zero contributions export white
with intensity 0. HDR color values are retained through intensity, without gamma conversion. The squared scale factor
explicitly compensates illumination for scene scaling: the glTF extension does not scale intensity with node
transforms. No `range` is written, so lights use inverse-square falloff without a distance cutoff.

The cube and the 0.2 calibrate point lights against the `light_environment` sun as GoldSrc's light compiler weighs
them. `qrad` multiplies every channel of a light other than the sun by `P² / 10`, then adds `value * cos / d²` of a
point light at `d` units and `value * cos` of the sun to the lightmap alike (Valve's HLSDK `utils/qrad/lightmap.c`;
VHLT-derived compilers keep both). With the sun at the default 0.2 lux per brightness unit
(`environmentLightIntensityScale`), a point light gives `0.2 * P³ / (10 d²)` lux at `d` units, which the squared
scale factor turns into candela in glTF units. The point lights use the default 0.2 whatever sun a request converts,
so a disabled or rescaled sun leaves them alone. For example, `_light` "255 255 255 200" exports 160000 cd at scale 1
and about 103 cd at `--scale 0.0254`; ConverterVersion 20 and earlier exported `P` candela (200, or 0.129 at
`--scale 0.0254`), which left maps lit by light entities far darker than their lightmaps.

An optional entity key `_forwardplus_cutoff_lux` writes `extras.goldsrc.forwardPlus.cutoffLux` on that light child.
It accepts one finite number in `[1e-6, 1e6]`, independently of root scale and intensity scale. Missing or invalid
values inherit the renderer's global cutoff; invalid values warn and keep the light. This maximum-RGB-channel
illuminance-equivalent threshold is a Forward+ range policy, not a photopic measurement or standard glTF `range`.
Other renderers may ignore it. No automatic radius is baked into the standard light definition.

`pointLightIntensityScale` multiplies that calibrated intensity and defaults to 1; texture lights follow it (see
`emissiveScale` in "Materials and textures"). It must be finite and
nonnegative. Set it to 0 to omit generated lights while keeping original entities; this also skips `_light`
parsing, and texture lights then take the default point light multiplier 1. Invalid parameters or final intensities exceeding float range fail with `InvalidRequest` before any output
is published. Malformed entity values instead produce an `InvalidEntityValue` warning and omit only that light.

The light child's `extras.goldsrc` carries `lightStyle`, the entity's `style` key read with `atoi` as HLSDK's
`CLight::KeyValue` does (0 when absent), and `targetname` when the entity has one (see
`GoldSrcBSPExtrasSchema.md`, "Node extras: light children"). The compilers' `qcsg` gives every light with a
`targetname` a style of its own from 32 on, shared by lights of the same name, and writes it into `style`; styles 1 to
12 are the preset animations the mapper picks. GoldSrc scales the lightmap layer of a style by its lightstyle value,
which the game switches (`a` off, `m` normal) and animates; a renderer scales the light the same way, so switched and
animated lights follow the game, and a light the map starts off (`spawnflags` 1) is dark until it is switched on. A
`style` outside 0 to 255 is reported as `InvalidEntityValue` and written as 0. The exported intensity is the light at
style value `m`; `pattern` and `spawnflags` remain metadata. Converter versions before 14 wrote no light extras.
`bPreservePointEntities = false` omits both entities and their lights. `light_spot` becomes a spot light (see "Entity
spot lights") and `light_environment` a directional light (see below); lights already removed from the BSP are not
converted. `KHR_lights_punctual` is
listed in `extensionsUsed` only when lights exist, and is not required. This is a relighting starting point, not a
physical equivalence to HLRAD. The parameter is included in the cache key. Callers request
`UTIL_GOLDSRC_ASSET_CONVERTER_INTERFACE_VERSION`; old interface versions are rejected. ConverterVersion is 35 and the
extras schema is 8. ConverterVersion 35 exports `light_spot` entities as spot lights (see "Entity spot lights") and
adds the Counter-Strike texture lights (see "Materials and textures"); earlier versions left both out. ConverterVersion
36 (`UtilGoldSrcAssetConverterAPI_018`) makes `emissiveScale` relative to `pointLightIntensityScale` and raises its
default from 4 to 8 (see "Materials and textures"), so that texture lights follow the point lights' units. ConverterVersion 19 writes empty arrays of `extras.goldsrc`, such as the `entities` of an
unreferenced model, as `[]`; earlier versions wrote them as `null`. ConverterVersion 20 converts SvEngine maps with
their face lightmap sizes, records them as `BSP30_SvEngine`, and keys every map by its layout. ConverterVersion 22
leaves out triangles without area (see "Faces"). ConverterVersion 23 writes the shadow proxy (see "Shadow proxy") and
gives every material a name no other material has; its interface is `UtilGoldSrcAssetConverterAPI_012`, whose
options add the shadow proxy's. `UtilGoldSrcAssetConverterAPI_013` adds `UpdateShadowProxy` (see "Shadow proxy") and
leaves the conversion's output and versions as they are. ConverterVersion 24 checks the shadow proxy's solids against
the map's hull 0 in its report (generator 2, report schema 2; see "hullCheck" in [ShadowProxy.md](ShadowProxy.md)).
ConverterVersion 25 (`UtilGoldSrcAssetConverterAPI_014`) exports water, slime and lava as thin dielectric
boundaries, with the water options, and rebuilds water faces as fans instead of subdividing them. ConverterVersion 26
and extras schema 6 give transmissive liquids a white base color, their texture named by the material extras'
`liquidTexture`, keep every liquid opaque at a zero `waterTransmissionFactor`, and require the water attenuation color
in (0, 1] and its distance above 0 (see "Materials and textures"). `UtilGoldSrcAssetConverterAPI_015` adds the
`WaterVolumeDegraded` diagnostic and the water volume counts of `ConversionStatistics` (see "Water volumes") and leaves
the conversion's output and versions as they are. ConverterVersion 27 and extras schema 7 export the water volumes:
their materials with `KHR_materials_volume`, their surfaces and shells, and the models' `waterVolumes` (see "Water
volumes"). ConverterVersion 28 normalizes the rotation of the environment light's child node, which rounding left with w
over 1 for a light straight down (pitch -90), out of glTF's range; that light now has no rotation. Rotations that turn
by no more than rounding, from angles of whole turns (a yaw of 360 degrees) or a light rotation that cancels its
entity's, are left out, and such an entity is not drawn rotated. ConverterVersion 29
(`UtilGoldSrcAssetConverterAPI_016`) adds `BSPConversionOptions::baselineExposureEV`, which it writes into the render
manifest when it is not 0 (see "Render manifest"); with the default 0 the output is as before. ConverterVersion 30 and
extras schema 8 mark the brush entities that hold point lights (see "Brush entities that hold point lights") and give
their models materials of their own; the shadow proxy leaves those out (generator 3). ConverterVersion 31 lets
another body of the world's water hide a world body's shell pushed past an edge where solid brushes meet only along
that edge, joining the two bodies into a group (see "Water volumes"). ConverterVersion 32 halves the default
`waterAttenuationDistance` to 64 GoldSrc units, chosen in game on c2a4 for a visible tint in shallow water.
ConverterVersion 33 retries water bodies whose uniform push fails, with local offsets at folded walls and solid edge
pinches (see "Water volumes"). ConverterVersion 34 (`UtilGoldSrcAssetConverterAPI_017`) adds
`BSPConversionOptions::autoExposure`, which it writes into the render manifest's `autoExposure` (see "Render
manifest"); with the default, which sets no member, the output is as before. ConverterVersion 37 and extras schema 9
keep only the part of the brush models' thin water that GoldSrc draws (see "Water of brush entities"). ConverterVersion
38 and extras schema 10 (`UtilGoldSrcAssetConverterAPI_019`) export the glass of translucent brush entities as thin
glass, by a list of glass textures (see "Glass"). ConverterVersion 39 and extras schema 11 keep every thin water face of
the brush models, in materials with the distance of their planes, for a renderer to apply GoldSrc's bottom rule to
each entity where it is drawn; 37 and 38 left out the faces at the bottom where the entities rest, in
`omittedWaterFaces` (see "Water of brush entities"). ConverterVersion 40 and extras schema 12 sort the water of a model
shown only by static props where they rest again, as 38 did, since they never move and the package draws them itself.
ConverterVersion 41 and extras schema 13 never rotate the classes whose spawn clears their angles, and leave out the
yaw of `func_breakable` and breakable `func_pushable` (see "Entity transforms"). ConverterVersion 43 and extras schema 14
(`UtilGoldSrcAssetConverterAPI_021`) give transmissive liquids the built-in water normal map and the scroll velocities
of its layers (see "Water ripples"). ConverterVersion 44 (`UtilGoldSrcAssetConverterAPI_022`) exports the closed glass
of brush entities as glass volumes, with `BSPConversionOptions::bExportGlassVolumes` and the `GlassVolumeDegraded`
diagnostic (see "Glass volumes"). ConverterVersion 45 reads the keys of the entvars fields whatever their case
(`model`, `origin`, `angles`, `targetname`, `globalname`, `spawnflags`, `effects`, `frame` and the render keys), as the
game's `EntvarsKeyvalue` does; `classname`, `angle` and the keys of the lights still compare with case.
ConverterVersion 46 exports no point or spot light for entities that only instruct the light compiler (see "Entity
point lights"). ConverterVersion 47 gives ordinary surfaces no specular reflection (see "Materials and textures").
ConverterVersion 48 and extras schema 15 (`UtilGoldSrcAssetConverterAPI_023`) make mirrors and water of the faces a list
of the request names, with `BSPConversionRequestView::szSurfaceMaterials` (see "Surface materials"), and find the glass
textures of faces whose light is embedded in their texture. ConverterVersion 49 and extras schema 16 write the emission
of every frame of animated textures, the area lights of the frames not shown at first (see "Adjacent LTC area light
descriptors") and the whole sequence of randomly tiling textures. ConverterVersion 50 and extras schema 17 give the
glass of a model with other surfaces a mesh of its own (see "Glass"). ConverterVersion 51 takes the texture lights from
a data file, with the intensities maps were compiled with and entries for single maps, and makes up for the hue of
their textures (see "Texture lights"). ConverterVersion 52 and extras schema 18 make slime murky: it lets a quarter of
the light through, shows its texture as its base color and absorbs light in its volumes (see "Materials and textures").
ConverterVersion 53 and extras schema 19 make lava opaque: it shows its texture, emits it and has no volumes (see
"Materials and textures"). ConverterVersion 54 and extras schema 20 find the lava whose texture's name does not tell it, by
its contents and its texture's color (see "Materials and textures"). ConverterVersion 55 and extras schema 21 repeat the
textures of liquids every 64 texels, as GoldSrc does (see "Materials and textures"). ConverterVersion 56 and extras
schema 22 make thin liquids slime by their contents, and blood and nukage by their names (see "Materials and textures").
ConverterVersion 57 adds the lamps of 12 Sven Co-op community maps (see "Texture lights"). ConverterVersion 58 leaves
sliver triangles out of the area lights (see "Adjacent LTC area light descriptors").

### Water of brush entities

GoldSrc's map compilers clip the world's water against the solid around it, but not the water of a brush entity: a
`func_door` with `!` faces keeps every face of its brushes, also those pressed against the walls and the floor of the
world. GoldSrc's `R_DrawBrushModel` leaves them out: it draws no water face of an entity whose plane distance is at most
the bottom of the entity's bounds plus a unit, and, unless `gl_watersides` is on, no water face whose plane is not
horizontal (`PLANE_Z`). A path tracer that showed them would see the transmissive faces before the wall they lie on and
pass through it: on c2a4 the water of the tower's `func_door` hid the tower's wall (#2520).

The plane distance is in the model's space, but the bottom is that of the entity's bounds where it is drawn: the
engine spreads the model's bounds by a unit and moves them to the entity's origin, or, for an entity drawn rotated,
bounds it by a cube of the model's radius around its origin (the engine's `RadiusFromBounds`). Which faces GoldSrc
leaves out therefore changes as the entity moves (c2a4's tower water `func_door` shows its bottom faces once it has
descended, #2523), and differs between the entities that show one model.

A model shown only by static props (the entities whose `renderFlags` has `STATIC_PROP`, see
`GoldSrcBSPExtrasSchema.md`) never moves, and the package draws it itself, so the converter sorts its thin water faces,
those no water volume took, where its entities rest, the lowest of their bottoms:

- A face whose plane distance is at most the bottom plus a unit leaves the asset and is listed in the model's
  `omittedWaterFaces`, with an `UnexportedFace` Info diagnostic.
- A face whose plane is not horizontal moves into a primitive of a material of its own, the same as its texture's with
  `waterSide: true` and `_side` appended to its name, which a renderer shows only with `gl_watersides`.

Static props that share a model at different heights all keep the water above the lowest of their bottoms. For every
other model shown by an entity the converter cannot decide it, so it keeps every thin water face, those no water volume
took, and marks them for the renderer:

- Each face moves into a primitive of a material of its own, the same as its texture's with `waterPlaneDistance`, the
  distance of the face's plane as the file stores it, in GoldSrc units of the model's space. Faces on planes of one
  distance share it.
- A face whose plane is not horizontal also gets `waterSide: true` and `_side` appended to its material's name, which a
  renderer shows only with `gl_watersides`.

A renderer leaves out, for each entity, the materials whose `waterPlaneDistance` is at most the bottom of that entity's
bounds plus a unit. A renderer that does not apply the rule
shows the faces GoldSrc leaves out at the bottom, such as those pressed against the floor of the world. The world's
water and the water volumes stay as they are (see "Water volumes").

### Brush entities that hold point lights

GoldSrc's light compilers only let the world shadow a light, so maps put a `light` entity inside the brush that draws
its lamp: de_dust2 puts six lamps inside `func_illusionary` boxes of 4 by 4 by 46 units. A path tracer traces the
light's shadow rays through every model, and the lamp stands in the way of every one of them. When the options keep
brush entities and export point lights, the converter checks every inline entity but the worldspawn, the brush
water entities, whose liquid lets light through, and the brush entities the game never draws (the `trigger_*` classes
and Counter-Strike's zones, whose spawn calls `InitTrigger`, `func_ladder`, which its spawn makes fully transparent, and
any entity whose model has only `aaatrigger` faces), against the point and spot lights it exports: an entity holds a light when the
light's origin, taken into the model's coordinates by the inverse of the entity node's transform, lies in solid of the
model's hull 0 tree, as the engine finds the contents of a point. The model's faces then take materials of their own,
the same as those of their textures but with `occludesLights: false`, so that the world's faces of the same textures
keep shadowing; the entity's node names the lights in `enclosedLights`, and every node showing the model says
`occludesLights: false` (see `GoldSrcBSPExtrasSchema.md`, "Node extras: entities"). Each entity that holds a light is
a `PointLightEnclosed` Info diagnostic; a model whose hull 0 tree cannot be used holds nothing; a hull 0 that cannot be read leaves every brush shadowing, with a
`PointLightEnclosed` warning. There is no size limit: a light inside a large brush makes the whole brush stop shadowing,
as the light compilers had it.

## Entity spot lights

Every preserved point entity whose classname is exactly `light_spot` gains a `<entity-node-name>_SpotLight` child with
`KHR_lights_punctual` type `spot`. The entity node and the child's extras are as for point lights, and so are its
color and intensity, which match `qrad`'s spot light on its axis; `qrad` also dims a spot light by the cosine of the
angle off its axis, even inside its cone, which glTF's spot cone does not. `pointLightIntensityScale` scales
spot lights too, and 0 leaves them out. Spot lights count as point lights for the brush entities that hold lights
(`enclosedLights`, see "Brush entities that hold point lights").

The cone is `qrad`'s: full brightness within `_cone` degrees of the axis (10 when missing or 0), fading to dark at
`_cone2` degrees, linearly in the cosine of the angle, and no fade when `_cone2` is missing, 0 or not wider.
`innerConeAngle` and `outerConeAngle` are those half angles in radians. glTF requires the inner angle below the outer
one and the outer one at most a right angle: a cone without a fade has an inner angle just below its outer one, in the
radians written and in those radians read as floats (the outer angle is at least the smallest positive float), and a
wider cone is narrowed to a right angle with an `InvalidEntityValue` warning. A cone key that is not one finite
nonnegative number, blank included, is warned and read as missing. glTF renderers fade between the two angles as they
choose; the KHR_lights_punctual sample implementation squares `qrad`'s linear fade.

The child is turned to shine where `qrad` aims the light when it bakes the lightmaps. A `target` aims it at the origin
of the first entity of that `targetname`, the map's origin when that entity has none; a `target` that names no entity,
or one at the light's origin, is warned and ignored. Otherwise the yaw is `angle`'s, or `angles`'s when `angle` is 0 or missing, and
the pitch is `pitch`'s, or `angles`'s when `pitch` is 0 or missing, in any key order. A later `angles` key does
not reset `pitch` (de_piranesi writes `pitch -30` before
`angles 0 315 0`, a light that points down). The light shines along `(cos p cos y, cos p sin y, sin p)` as the
environment light does. `angle` -1 and -2 aim it straight up and down; a pitch then turns it up or down by the sign of
its sine (a pitch of 270 points down), since `qrad` keeps only that sign. An angle key that is not finite as a float is
warned when the entity is read and read as 0. `qrad` also makes a `light` with a `target` a spot light; the
converter exports such a light as a point light.

## Environment light

The first preserved point entity, in lump order, whose classname is exactly `light_environment` gains a
`<entity-node-name>_DirectionalLight` child with `KHR_lights_punctual` type `directional`: the sun HLRAD bakes into
the surfaces that see the sky. As for point lights, the entity stays an Empty with its name, transform and extras,
the child has no entity identity, and entity statistics do not count it.

Since ConverterVersion 42 the sun follows the same `qrad` target and angle rules as spot lights, including
the fallback for a missing or coincident target. For example, de_piranesi writes `pitch -50` before
`angles 0 150 0`. The baked sun has pitch -50 and yaw 150 regardless of key order. The entity node keeps
the engine's rotation, which ignores `pitch`. The child cancels that rotation and turns glTF's light axis
-z into the baked direction. Duplicate detection uses the same direction.

`_light` is read as for point lights (`V`, `P = max(V)`, color `V / P`, white with intensity 0 for zero
contributions). The intensity is illuminance, `P * options.environmentLightIntensityScale` lux; unlike point lights it
does not depend on `scaleFactor`, since a directional light has no distance falloff. `environmentLightIntensityScale`
defaults to **0.2**, independently of the point light and emission multipliers, must be finite and nonnegative, and
is part of the cache key. The default was chosen in the path traced de_dust2 and cs_assault, lit by the sky at the
default `skyRadianceScale`, by comparing linear brightness relative to the sky (tone mapping inverted, so the ratios
do not depend on exposure) with the original lightmaps: shaded walls of de_dust2 then match them, sunlit walls are
about 1.5 times brighter, and walls facing away from the sun in cs_assault are darker, since the lightmaps of ZHLT add a
sky diffuse term that the dim sky of that map does not provide. 0 omits the light, keeps the entity and skips parsing its values. Invalid parameters and final
intensities exceeding float range fail with `InvalidRequest` before any output is published.

Maps often repeat `light_environment` with the same values. Only the first valid entity adds a light: a malformed
`_light` is an `InvalidEntityValue` warning and the next entity is tried, and a later entity whose direction, color
or brightness differs from the converted one is reported as `DuplicateEnvironmentLight` and not converted. Repeats
with the same values are not reported. The child's extras carry `lightStyle` and `targetname` as those of point lights
do; the sky's diffuse light (`_diffuse_light` of later compilers) is not converted; the sky box is a separate environment light (see "Sky box"). A renderer tracing shadow rays
must let them leave through the sky faces: the converted `World_Sky` geometry encloses outdoor areas as the BSP does.

The light child also carries `extras.goldsrc.angularSize`, the full solar disk diameter in degrees. The
`environmentLightAngularSizeDegrees` option defaults to **2** and must be finite and in `[0, 180]`; 0 requests the
hard-shadow limit. The angle is independent of `scaleFactor`, belongs to the cache key and changes neither the
direction nor the illuminance. Supporting renderers spread the light over that disk to produce real penumbrae.
This is custom metadata, not a standard `KHR_lights_punctual` property; generic glTF viewers may ignore it.

## Sky box

The engine loads a sky box only for a map with a texture named `sky*`, whether or not its sky faces are kept. The
images are `gfx/env/<skyname><suffix>` for the suffixes `rt bk lf ft up dn`, `<skyname>` being the worldspawn's
`skyname`, or `desert` (`sv_skyname`'s default) without one. When no face of the named sky loads, `desert` is loaded
instead; a face without image is drawn black. The converter asks the resolver for these images as
`TextureKind::SkyboxFace` requests named `<skyname><suffix>`, RGBA8 images oriented as the files are; a missing face
is reported as `MissingSkyboxTexture`. Without resolver, or for a map without sky texture, the asset's extras only
name the sky.

The images are kept as glTF textures, which the extras name. With at least one image, two options control what the
converter makes of them. `bExportSkyEnvironmentMap` (the default) adds the cube map and the environment light, which
renderers, path tracers and bakers use; `bExportSkyBoxGeometry` (off by default) adds the `Sky_Box` node, which only
viewers that show the glTF as it stands need. Each works without the other.

With `bExportSkyEnvironmentMap`, the converter adds:

- the cube map `<resource>/<resource>.sky.dds`: a DDS file with the DX10 header, one `DXGI_FORMAT_R8G8B8A8_UNORM_SRGB`
  cube without mip levels, faces in Direct3D order (`+x -x +y -y +z -z`) in the axes of the converted scene: Y up,
  as `BSP_Root` turns GoldSrc's `(x, y, z)` into `(x, z, -y)`. Sampled with a scene direction `(x, y, z)`, it shows
  what the engine draws in the GoldSrc direction `(x, -z, y)`. Each face is as wide as the largest sky image, texels
  take the nearest image texel, alpha is opaque and directions toward a face without image are black.
- the manifest's environment light, a graph node after the world (see "Render manifest"):

```json
{ "name": "Sky", "type": "EnvironmentLight", "path": "c1a0/c1a0.sky.dds", "radianceScale": [2, 2, 2] }
```

  It is the environment light of a Donut scene, which the RTXPT path tracer draws where rays leave the scene and
  samples as light. `radianceScale` is the radiance of a white texel, `BSPConversionOptions::skyRadianceScale` (default
  2, finite and nonnegative, part of the cache key) on each channel; the texels are sRGB and decode to linear values
  before the scale applies. The default matches the sky on screen in GoldSrc, whose gamma tables show it about 1.5
  times brighter than its linear texels, after the path tracer's tone mapping at exposure 1.

With `bExportSkyBoxGeometry`, the converter adds the `Sky_Box` node, a child of `BSP_Root` beside `BSP_World`, so that
it is not part of the world. Its mesh is a cube centered on the map's origin whose faces lie `sv_zmax × 0.57735` away, 4096 × 0.57735
GoldSrc units for the default `sv_zmax`, as `R_DrawSkyBox` sizes the box around the view. Each face is a quad seen from
inside, its normal toward the center, with an unlit material `Sky_Box_<suffix>` showing the image (black without one)
through a clamped sampler, the texture coordinates half a texel inside the edges as the engine's. Viewers see the sky
from inside the map; a renderer that draws the sky around the view, or a baker that traces the world, leaves the node
out: the box is finite, so rays leaving the map would hit it instead of the environment light.

Both options are part of the cache key. Neither changes the map's own sky faces, which `bPreserveSkyGeometry` keeps in
the models' `Sky` meshes (see "Faces"). Converter versions before 13 had one option, `bExportSkyBox` (on by default),
for both the node and the cube map. The extras (`asset.extras.goldsrc.sky`, see the schema) name the sky, the images
used, the cube map and the box.

## Faces

Every face entry of every model ends in exactly one place, so nothing is lost or duplicated:

| Face | Where it goes |
| --- | --- |
| Drawn by `BuildBSPWorld` | the model's `Geometry` mesh, or its `Glass` mesh when the face is glass and the model has other surfaces too (see "Glass"), vertices copied from the world arrays |
| Turbulent (`!`/`*` texture) | the model's `Water` mesh, rebuilt as a fan from the face's edges, not subdivided; materials are double sided instead of the bridge's reversed fans |
| Turbulent, of a brush model an entity shows | the model's `Water` mesh, in a material of its own with the distance of its plane, a side material when not horizontal; for a model shown only by static props, the model's `omittedWaterFaces` when at the bottom of their bounds, or a side material of its own (see "Water of brush entities") |
| Turbulent, on a water volume's surface | the volume's surface primitive in the model's `Water` mesh, its triangles the volume's; one facing into the water, or buried in the volume's bodies against solid, sky or other water, goes to the volume's `omittedFaces` instead (see "Water volumes") |
| Sky (miptex name starts with `sky`) | the model's `Sky` mesh, rebuilt as a fan from the face's edges, the plane normal and the texinfo texture coordinates |
| Fewer than 3 edges, or collinear corners | the model's `degenerateFaces` list (no area) |
| Sky faces with `bPreserveSkyGeometry` off | the model's `omittedSkyFaces` list |
| Anything else | the model's `unexportedFaces` list, with an `UnexportedFace` warning |

Since ConverterVersion 22 the meshes have no triangle without area: one whose doubled area, the cross product of two
of its edges, has a squared length of at most `1e-12` square GoldSrc units is left out of its face's record. Compilers
leave collinear vertices on face edges where neighboring faces split them, and the fan of the face turns three of them
into such a triangle; a path tracer sampling an emissive one as a light divides by its area (#2344 of
HLND2T-DiligentGraphics, three such triangles on c1a0). A face left without triangles goes to `degenerateFaces`, and a
primitive left without faces is not exported.

`BuildBSPWorld` skips sky faces because the renderer draws the sky box in their place, and subdivides water surfaces
into 64-unit pieces the asset does not want. The converter rebuilds both from the file's edges, inside the model that
lists them: sky and water faces of submodels stay with that submodel and move with its entity. `BuildBSPWorld`'s water
subdivision still runs and validates the map, as the engine's load does.

Primitives group faces of one material and keep them in file order. Each primitive has `POSITION`, `NORMAL` (unit
length; a zero normal, which a valid file does not have, is replaced by +z and reported as `ZeroLengthNormal`), `TEXCOORD_0` (texture coordinates divided by
the miptex size, or by 64 on the liquid faces GoldSrc warps, see "Materials and textures") and, when lightmapped, `TEXCOORD_1` (lightmap atlas coordinates), with 16-bit indices when they fit.
The primitive's `extras.goldsrc.faces` maps each face to its index range and lightmap data.

## Materials and textures

Ordinary surfaces use glTF metallic-roughness PBR (metallic 0, roughness 1), which Blender imports as Principled BSDF
for relighting. Since ConverterVersion 47 (HLND2T/HLND2T-DiligentGraphics#2789) they also have `KHR_materials_specular`
with a `specularFactor` of 0: a glTF nonmetal reflects 4% of the light specularly whatever its roughness, which veils
dark textures in gray, while GoldSrc's surfaces reflect light diffusely alone. Water, slime and glass keep their
specular reflection, lava does not. To make a surface shine, remove the extension or raise the factor in the converted
material. Alpha-tested textures retain `alphaMode: MASK` and cutoff 0.5. Sky placeholders alone retain
`KHR_materials_unlit`. Every material has `extras.goldsrc` with the original GoldSrc surface semantics; `lightmapped`
and `texSpecial` describe the source BSP, not the exported PBR material's response to scene lights.

### Texture lights

GoldSrc's light compiler lets the faces of some textures emit light: a `lights.rad` file gives each such texture a color
and an intensity. The converter embeds such a list, `data/TextureLights.json`:

```json
{
  "lights": {
    "emerglight": [255, 200, 100, 50000]
  },
  "maps": {
    "cs_estate": {"~light4a": [200, 200, 255, 11000]},
    "cs_747": {"white": null}
  }
}
```

`lights` maps a **stored** miptex name, with the `~` the engine blanks after loading, to red, green, blue (0 to 255) and
intensity, as a line of `lights.rad` does. `maps` replaces, adds or, with `null`, takes away lights of the map of that
name, the resource name without directory or extension. Names of textures and maps compare without case. The
cache key names the map when it has entries. The list needs no SDK and no external `.rad` file.

Ordinary surfaces whose texture has a light reuse their base texture and `TEXCOORD_0` as `emissiveTexture`. They remain
PBR surfaces and light nearby geometry in path tracers such as Cycles. Unlisted and unresolved textures have no emission;
sky, water and glass are no texture lights. The linear emission of a light is

`color / 255 * intensity / 255 * emissiveScale * pointLightIntensityScale`,

a point light multiplier of 0 counting as 1, and multiplies the texture's texels. The light compiler gives the face the
light's color whatever the texture shows, so each channel is divided by the texture's average linear color, and all
by one factor that keeps the luminance the texture gives: a yellow lamp does not tint its yellow light twice. A channel is
raised by at most 16 times. `emissiveFactor` is the emission with a largest channel of 1, and
`KHR_materials_emissive_strength.emissiveStrength` holds the rest. Before ConverterVersion 51 `emissiveFactor` was the
light's color and its texture's hue was not made up for. `emissiveScale` defaults to **8**: at 8 times the point
light multiplier, de_piranesi's lamps light the walls around them in RTXPT as in Legacy
(HLND2T/HLND2T-DiligentGraphics#2513).

Where the values come from (HLND2T/HLND2T-DiligentGraphics#3028):

- Most lights with published values have those of Valve's `lights.rad`, and some those of `cs_cbble.rad`, which early
  versions of Counter-Strike shipped. Up to ConverterVersion 50 all had an intensity of 2000, from Sven Co-op SDK's
  `hl_lights.rad`, where Valve's range from 30 to 60000. Sven Co-op's own maps fit Valve's values too.
- The others were measured in the maps. The light compiler adds a texture light's own light to the lightmap of its face,
  which is therefore even and mostly saturated. Maps are mostly compiled with a gamma of 0.5, so the color is the square
  of that lightmap. The intensity follows from the lightmaps around the lamp: their squares are proportional to the
  intensity times the solid angle of the lamp, weighted by the cosines at both ends and with the world blocking light.
  With the lights of known intensity as the scale, the lamps of the Half-Life and Counter-Strike maps mostly come
  out within a factor of two of `lights.rad`.
- A light that could not be measured keeps the 2000 of `hl_lights.rad`.
- Sven Co-op community maps use lamps of their own, and give the same name another color: `~light3f` is orange in
  commap1 and yellow in of2a2_mv2. They are listed under their maps alone
  (HLND2T/HLND2T-DiligentGraphics#3120). The emission keeps the luminance of the texture, which for the
  common lamps is about 0.33 in the median; a lamp with a darker texture, 0.035 for `~light11` of classic, would
  light its room that much less than it did in the light compiler. The intensities of these maps are therefore the measured ones
  multiplied by 0.33 over the luminance of the texture, where that is above 1. Only lamps whose lightmaps around them
  follow their form factors (a correlation of at least 0.8 over at least 30 samples) are listed,
  with the sister lamps of classic and `~light3dan` of extension, which measures as it does in extended.
- `maps` also holds the official maps that differ: lamps whose lightmap shows that they do not shine there, have another color, or
  have an intensity further off than a factor of two. Textures only some maps use as a light are listed there alone.

Measure a new light the same way before adding it. A bright lightmap alone does not show that a texture emits: the sun or a
light entity beside it also saturates it, but not evenly over the face.

`BSPConversionOptions::emissiveScale` is a finite nonnegative float, relative to `pointLightIntensityScale` since
ConverterVersion 36: a map whose point lights are calibrated in physical units, thousands of times the default,
keeps its texture lights in proportion without a separate emissive multiplier. Set it to 1 for the normalized RAD
intensity in the point lights' units, or 0 to omit texture emission entirely while retaining the PBR material and alpha clipping. Negative,
nonfinite and overflowing values fail with `InvalidRequest`; final emission strengths, after the point light
multiplier, must fit in a float. The
multiplier is included in the cache key and changes neither base colors nor baked lightmap data. ConverterVersion
is 13. The public interface is `UtilGoldSrcAssetConverterAPI_007` because the options/request layout changed;
callers must rebuild against the new header. `extras.goldsrc` is schema version 2.

### Glass

GoldSrc has no glass material: a map draws glass as a brush entity it blends over the scene, `kRenderTransTexture` (2)
or `kRenderTransAdd` (5) at a `renderamt` above 0, with a texture that looks like glass. de_piranesi's poster windows
are three `func_breakable`s of `glassblue2` at `kRenderTransAdd` 64 (HLND2T/HLND2T-DiligentGraphics#2514). Renderers
of the asset that draw it as a scene, such as a path tracer, need to know it is glass to let light through it; a
translucent brush entity of another texture, a light beam or a glow, is no glass.

The converter keeps a list of the textures that are glass, `data/GlassTextures.json`, which the build embeds:

```json
{
  "textures": [
    "chome_glass",
    "glass_med",
    "glassblue1",
    "glassblue2"
  ]
}
```

`textures` holds miptex names as the engine reads them, matched whatever the case of their ASCII letters, each of 1 to
15 bytes; other keys are ignored. Studio model conversions read the same list, matching the names of model textures
without their `.bmp` (see "Glass" in [MDLConversion.md](MDLConversion.md)): `chome_glass` is the texture of
`models/glassgibs.mdl`, the shards a breaking pane of glass throws. `glass_med` and `glassblue1` are the doors, windows
and partitions of the Half-Life campaign (HLND2T/HLND2T-DiligentGraphics#2797). A caller replaces the list with `BSPConversionRequestView::szGlassTextures`, the JSON
text of a list of the same format (the CLI's `--glass-textures <file.json>`), and turns glass off with
`BSPConversionOptions::bExportGlass` false (the CLI's `--no-glass`). A list that is not valid fails the conversion with
`InvalidRequest`, even with glass off. Add a texture to the list only once a map shows that it is glass.

A brush model is glass when every entity showing it draws it translucent: `rendermode` 2 or 5, read as an integer as
the game DLL reads it, with a `renderamt` above 0. Its amount is the largest `renderamt` of those entities, rounded up
and at most 255. Its drawn faces whose texture is on the list take a material of their own, the texture's with
`_glass` appended to its name:

- `KHR_materials_transmission` 1 and `KHR_materials_ior` 1.5, roughness 0 and metallic 0: smooth thin glass, which
  RTXPT takes as delta transmission. Closed glass is a volume besides (see "Glass volumes").
- The base color, which tints the light transmission lets through, is white blended toward the texture's average
  linear color by amount / 255, as GoldSrc blends a `kRenderTransTexture` entity over what lies behind it, then
  square-rooted: light crossing a closed glass brush passes two of its faces. The material shows no texture; its
  extras name it (`glassTexture`). de_piranesi's glass lets about 78 % of the light through, tinted blue.
- The extras say `glass: true`, `glassAmount` and `occludesLights: false`: renderers leave glass out of shadow rays,
  and the shadow proxy leaves it out of its casters (see "Brush entities that hold point lights").

Since ConverterVersion 50 (extras schema 17, HLND2T/HLND2T-DiligentGraphics#3022) a model with both glass and other
surfaces has its glass in a mesh of its own, `Model_<n>_Glass` (`meshes.glass` of `models[]`), beside `Model_<n>_Geometry`
under the same entity nodes: Cycles turns the shadow of an object off as a whole, so that a bake could not leave glass
alone out of the shadows, as the eight glass doors of de_nuke need. A model of glass alone keeps it in
`Model_<n>_Geometry`. When glass stood before a caster in the old mesh, the caster's primitive index and with it the
`casterDigest` change: a shadow proxy edited by hand for such a map has to be adopted again (see
[ShadowProxy.md](ShadowProxy.md), "Staleness").

The same texture elsewhere, on the world or on a brush entity drawn opaque, keeps its material. A model shown by
entities of different amounts takes the largest; a renderer draws the glass whatever amount above 0 an entity has at
runtime.

Glass often lies against the world: de_piranesi's panes stand in window frames, their backs on the posters behind
them. Such a face shares its plane with the world's face, which a ray through the glass then meets at the same
distance as the glass, and may pass by. A glass face lies against solid world when its centroid and its corners,
moved 1 unit toward the centroid, are all `CONTENTS_SOLID` in the world's hull 0 1 unit outside the face, at the
origins of all the entities showing its model. Every vertex of the model's glass faces then moves 0.125 units off
each such face it touches (on its plane, within its edges), toward the inside of the brush, each normal once however
many pieces the compiler split a face into: the faces sharing a corner move it alike, so the brush stays closed, and
the front of a pane recessed into a wall only shrinks off the side walls. Each model with such faces is a
`GlassMovedOffSolid` Info diagnostic. Faces of a model an entity draws rotated are not checked, nor any face when hull
0 cannot be read (a `GlassMovedOffSolid` warning). de_piranesi's panes keep their fronts in their plane.

The check samples points: a face over an opening in the solid smaller than the face, which no sample falls in, or
standing within the probe distance of a wall it does not touch, still counts as lying against solid world and moves.
The move is too small to see, so that costs nothing visible. A list texture starting with `{`, masked with holes that
alpha testing cuts out, is never glass: blended glass would lose the holes.

HLRAD's `zhlt_embedlightmap` draws the light of a face into a copy of its texture, named `__rad`, the five digits of the
face's original texinfo and characters of its own. Such a face goes by the name of the original texture, and its glass
takes the tint of the original.

### Surface materials

Maps draw mirrors and shallow water with ordinary textures on ordinary brush entities, which nothing in the BSP tells
from a wall: the mirror of hl_c01_a1's washroom is a `func_wall` of `generic027`, and the water in its sink one of
`water4b` (HLND2T/HLND2T-DiligentGraphics#2797). `BSPConversionRequestView::szSurfaceMaterials` (the CLI's
`--surface-materials <file.json>`) names such faces of one map:

```json
{
  "surfaces": [
    {"model": 317, "texture": "generic027", "material": "mirror"},
    {"model": 217, "texture": "water4b", "material": "water"}
  ]
}
```

An entry covers the drawn faces of the BSP model `model` with the miptex `texture`, whatever its case, or its copies with
embedded light (see "Glass"); the same texture elsewhere keeps its material. An entry takes the place of glass.

- `mirror`: metallic 1 and roughness 0, with the texture as the color it reflects, `_mirror` appended to the name, and
  `mirror: true` in the extras. A renderer without reflections of the scene shows a metal black, and may draw the texture
  as an ordinary surface instead.
- `water`: thin water, as the water options make it, with ripples. The faces move to the water mesh of their model, with
  the texture coordinates of the original texinfo. They bound no water volume, and GoldSrc's rules for the water of brush
  entities do not apply to them (see "Water of brush entities").

The render mode of the entity still decides whether a renderer draws the faces at all, as for any other surface.

A list that is not valid, that names a texture of a model twice, or that names one the model draws no face with fails the
conversion with `InvalidRequest`. The entries are part of the cache key.

### Glass volumes

Thin glass is an infinitely thin sheet to glTF: light passes it without bending, on a closed brush too. Since
ConverterVersion 44 (HLND2T/HLND2T-DiligentGraphics#2624) glass that closes a solid piece takes `KHR_materials_volume`,
so that a path tracer bends the light at both its faces. `BSPConversionOptions::bExportGlassVolumes` false (the CLI's
`--no-glass-volumes`) keeps all glass thin; the option is part of the cache key.

The faces of one glass material of a model are a volume when, after the move off the solid world:

- every edge is shared by exactly two of their triangles, which run along it in opposite directions. The compile tools
  leave T junctions where they split a face or where faces of different sizes meet; a triangle with vertices of others on
  its edge (within 0.01 units) is split there first, its face record covering the parts;
- the splits leave no triangle flat or turned over;
- the faces face out of the glass, which is not flat;
- the boxes of its pieces, faces joined by edges, are at least 0.125 units apart;
- no other entity shows glass closer than 0.125 units, by the boxes of the glass as the entities rest, or for a rotated
  entity the cube around its origin that holds the glass however it turns. Where two pieces touch, a ray meets two
  faces at one distance and may miss one of them, and with it that it left or entered the glass.

Other glass stays thin, unchanged, and is a `GlassVolumeDegraded` Info diagnostic with the reason: a sheet, a brush with
faces of another texture or without one (such as `NULL`), or panes side by side. Entities that touch glass only once they
move are not found.

The volume's material is that of thin glass, `_volume` appended to its name, except that:

- its `KHR_materials_volume` has the `thicknessFactor` of the glass in GoldSrc units, as the mesh: the least width of its
  pieces along the normals of their faces, rounded to 1/64 unit. It has no attenuation, whose default absorbs nothing;
- its base color is the tint of both faces together, not its square root: RTXPT and Cycles take the square root at each
  face of a volume themselves. A renderer that tints at each face by the base color, as for thin glass, takes the square
  root first.

Panes of the same texture, amount and thickness share the material. The thin material stays in the asset unused when all
its faces went to volumes. de_piranesi's three panes are volumes 3.875 units thick.

### Adjacent LTC area light descriptors

Every successful conversion writes `<resource>/<resource>.sh9/area-lights.json` through the output sink, beside the model.
No area light nodes or extensions are added to glTF. `bExportAreaLights` defaults to true; disabling it writes an
empty descriptor, replacing stale data. `maxAreaLightsPerGroup` defaults to 16 and accepts 1–64; both options
participate in the cache key. CLI equivalents are `--no-area-lights` and `--area-lights-per-group <count>`.
Existing SH files in that directory are neither deleted nor regenerated. A rejected sidecar returns `OutputFailed`;
the existing sink protocol does not provide rollback of previously accepted files.

The extractor consumes the final material emission parameters, decoded miptex RGBA, corrected triangles, and
exported scene transforms. Only ordinary resolved emissive surfaces participate; trigger, sky and water triangles are
omitted, and so are slivers no higher than 0.01 GoldSrc units over their longest edge, which remain in the model. Before
ConverterVersion 58 only triangles of almost no area were, and a long sliver could fail the conversion. Same-material
coplanar triangles join across positive-length shared edges, including T
junctions (plane tolerance 0.01 GoldSrc units, normal tolerance 0.1 degree). Unreferenced meshes are excluded;
shared brush models are fitted once and instantiated per exported entity at its initial pose.

Each group uses the convex hull's minimum-area bounding rectangle, a grid with 128 cells on the long side and
4×4 samples per cell. Samples reconstruct UV barycentrically, repeat-wrap, bilinearly filter linearized sRGB,
apply alpha MASK, and multiply the final emissive factor and strength. Greedy row/column splits minimize RGB
squared error until relative RMS error is at most 5% or the rectangle budget is reached. Zero borders are trimmed;
adjacent rectangles only merge if their union is rectangular and remains within the error target.
`radianceRGB` is the sampled RGB area integral divided by rectangle area: fitting preserves sampled energy,
including dark margins, but sub-grid details may be missed. High-error groups remain in the output and are listed
in `statistics.limitedGroups`. More than 100,000 instantiated rectangles fails with `LimitExceeded`.

Descriptor schema v1:

- Header: `schemaVersion`, `converterVersion`, `modelFile`, exact model-byte `modelSha256`, `cacheKey`,
  `coordinateSystem: "GLTF_Y_UP"`, original `unitScale`, and `enabled`.
- `lights`: stable `id`, world `position`, XYZW `quaternion`, `width`, `height`, linear HDR `radianceRGB`,
  and provenance `entityIndex`, `modelIndex`, `materialIndex`, `faceIndices`, `group`. These are the lights at time 0 with
  every entity in its default texture state.
- `frameTexture` (since ConverterVersion 49): only on rectangles of a material whose animated textures emit light, the
  glTF texture of the frame that emits it. The rectangle lights while its surface shows that frame.
- `frameLights` (since ConverterVersion 49): rectangles like those of `lights`, all with `frameTexture`, of the frames that
  are not shown at first, such as the lit `+a` frame of a lamp that starts dark. A reader that does not animate textures
  ignores the list. World faces have none of alternate frames, which only entities show. `group` counts apart from
  that of `lights`, and the limit of 100,000 rectangles covers both lists.
- `statistics`: unique model-space `emissiveFaceCount`, `groupCount`, instantiated `rectangleCount`,
  and `limitedGroups` entries containing group/model IDs and achieved `relativeError`. `frameStatistics` has the same of
  `frameLights`, its faces counted once for each frame.

Positions and dimensions include the root rotation/scale and entity transform exactly once. Local −Z emits light;
local X/Y span the rectangle. Geometry scaling does not change surface radiance. This descriptor contains no LTC
lookup table or Three.js-specific photometric conversion. The viewer maps the largest RGB component to intensity
and the normalized RGB to linear color, without a 4π or 683 multiplier.

`tools/LightProbeViewer` accepts these files with or without SH. It validates the model hash, uses official LTC
rectangular lights, and selects a bounded pool (32 by default) from all exported rectangles. Area lights have no
shadows: selection is not occlusion, so light can pass through walls. Keep original material emission in Cycles;
do not add these proxy lights to the bake scene. The existing SH capture excludes directly visible emission and
contains reflected light. Changing material emission requires re-baking SH, even when the new sidecar hash matches.

The intensity conversion is a documented starting point for relighting, not a physical equivalence to HLRAD. Tune
emission, scene scale and exposure in Blender. The original lightmap is not connected to these materials.

Textures are resolved per miptex slot, in this order:

1. the caller's `ITextureResolver` (RGBA8 pixels, or a whole miptex record such as `FindWAD3Texture` returns), asked
   by the name the BSP stores, which the engine looks up in WADs: GoldSrc blanks the third character of names
   containing `~` only after loading (`+0~light2a` is found as such and named `+0 light2a`), so materials carry the
   blanked `originalTextureName` and the stored `storedTextureName`;
2. the pixels embedded in the BSP's texture lump;
3. none: a magenta placeholder material, `missingTexture: true` and a `MissingTexture` warning. Geometry, UVs and the
   texture name and size are kept.

Miptexes are decoded as the engine does: the palette applies, and palette index 255 of `{` textures is transparent
`(0, 0, 0, 0)`, giving `alphaMode: MASK` with cutoff 0.5. Images are PNG, embedded in the buffer by default or written as
external files `textures/<index>_<name>.png` beside the asset without `bEmbedTextures`. The image directory does not
carry the resource name; the asset directory `<resource>/` keeps the images of two maps apart.

No two materials share a name: since ConverterVersion 23 a name an earlier material has gets the first free suffix
of `_2`, `_3` and so on, as the shadow proxy names the world material its masked casters take their texture from.

Sky materials are a sky-blue placeholder (`isGoldSrcSky: true`); the sky box itself is converted separately (see
"Sky box"). Water materials are double sided and name their liquid, with `KHR_materials_transmission` and
`KHR_materials_ior` so path tracers refract through them: water uses the `water*` options (transmission 1, IOR 1.333,
roughness 0.02 by default), slime built-in values (transmission 0.25, IOR 1.333, roughness 0.02), and lava neither
extension. Transmission is tinted by the base color and GoldSrc liquid textures are dark, so transmissive water
keeps the default white base color; its texture stays in the asset, as the material extras' `liquidTexture`,
and a missing one still gives the magenta placeholder. Slime is murky instead (HLND2T/HLND2T-DiligentGraphics#3088):
its texture is its base color, whose diffuse reflection is most of what it shows, as GoldSrc draws it nearly opaque,
and which tints the little light it lets through. It looks the same whether its water is a volume or stays thin. A zero `waterTransmissionFactor` keeps every liquid opaque: it writes no
transmission, IOR or volume extensions and keeps the texture as the base color.

Lava is opaque whatever the options (HLND2T/HLND2T-DiligentGraphics#3105): a diffuse surface with its texture as its base
color, without ripples, that also emits the texture, as GoldSrc draws it at full brightness in the dark. The emission's
strength is `1.25 * 2^-baselineExposureEV`, 1.25 times what the map's baseline exposure shows as 1, so that lava looks
the same whatever units the map's lights are in (calibrated in game against GoldSrc's brightness on q1_start); an
exposure written into the manifest by hand does not change it, and the map has to be converted again. A zero
`emissiveScale` turns it off. Lava is no texture light: `area-lights.json` leaves it out, so Forward+ lights nothing by
it, while a path tracer does, as by any emissive surface. Each face stands 1/32 GoldSrc unit off its plane, along its
normal: the compile tools mirror most liquid faces, and of two coincident faces a path tracer may hit the back of the
mirrored one, which emits nothing.

A liquid face is lava when its texture's name holds `lava`, in any case (`!lava1`, `!PRXLAVA`, `!mod_lava`). Under a
name that tells no liquid, neither lava nor slime, it is lava when it has both lava contents and the color of lava
(HLND2T/HLND2T-DiligentGraphics#3108), as `!dmclva`, `!hotmetal` and `!tloz_5` have; the contents alone do not make it
lava, as maps give blood, slime and water lava contents for the damage, nor does the color alone.

- A face has lava contents when the world has lava on either side of its middle, or when every water entity that shows
  its brush model has the lava `skin`, -5.
- The color is the average of the texture's sRGB texels: its hue must be from 5 to 45 degrees, red orange to orange
  yellow, its saturation at least 0.7 and its value (the largest component) at least 0.45. The bounds come from the
  liquids on lava contents of 424 Sven Co-op maps: lava and molten metal have hues of 8 to 41 degrees and values of 0.58
  and more, while blood has hue 0, and the dark red and brown liquids values up to 0.33. A bright blood that leans
  towards orange would still be taken for lava.
- A texture that cannot be resolved has no color.

Under a name that tells no liquid, slime contents make a face slime by themselves (HLND2T/HLND2T-DiligentGraphics#3116),
found as lava contents are (a `skin` of -4): of the liquids on slime contents of the same 424 maps, such as `!radio`
and `!toxicgrn`, none looks like clear water, and water volumes take their liquid from the contents too. A
liquid whose name holds `blood` or `nukage`, in any case (`!BLOOD2`, `!NUKAGE`), is slime whatever its contents, which
maps mix.

Any other pool of lava contents looks like its texture's liquid. A face that a surface material list makes water is
water, whatever its texture's name and color.

A liquid's texture repeats every 64 texels on both axes, whatever its size (HLND2T/HLND2T-DiligentGraphics#3109), as
GoldSrc's `EmitWaterPolys` draws it: a 256x256 texture is shown at a quarter of its size. This holds for every turbulent
face, thin or the surface of a volume. The faces a surface material list makes water are not turbulent: GoldSrc draws
them as ordinary surfaces, and their coordinates stay divided by the texture's size.

The volume options
(`bExportWaterVolumes`, `waterAttenuationColor`, `waterAttenuationDistance`) describe the closed water volumes (see
"Water volumes"): they are validated (color components in (0, 1], white meaning no absorption; distance finite and
above 0) and part of the cache key, which `area-lights.json` records; the attenuation goes to the volumes' materials
and changes no thin water.
### Water ripples

GoldSrc waves its water faces (`EmitWaterPolys`); the package keeps the faces flat and lets the renderer ripple them per
pixel instead. Each transmissive liquid's material, a water volume's too, reads the converter's built-in water normal
map as its `normalTexture`, on the faces' texture coordinates (`TEXCOORD_0`), so that on turbulent faces
the ripples have the same size and speed whatever the size of the liquid's texture, with a repeating sampler, scaled by `waterRippleStrength` (default 1). The material extras' `waterRipple` gives the
scroll velocities of its four layers in texture coordinates per second, those of the water shader of MetaHookSv's
Renderer plugin: (0.2, 0.15), (-0.13, 0.11), (-0.14, -0.16) and (0.17, 0.15). A renderer that understands them samples
the normal map once per layer at the texture coordinates plus the velocity times the scene time and averages the
samples; one that does not shows the normal map still. Their primitives carry `TANGENT`, which glTF asks of a mesh whose
material reads a normal map: the direction of increasing U of the face made orthogonal to its normal, with the
handedness that points the bitangent towards increasing V. The shell of a water volume shares the material, with zero
texture coordinates; its tangents are perpendicular to its normals, along the axis the normal is least aligned with. The
map is `data/WaterNormal.png`, MetaHookSv's `water_normalmap.dds` (MIT, see `NOTICE`) decoded to an RGB PNG, built into
the converter by CMake. A request's `pWaterNormalMap` (`--water-normal-map <image>`), a PNG, TGA, BMP or JPEG file of at
most `MaxWaterNormalMapBytes` bytes, replaces it; one that does not decode is `InvalidRequest`, even without ripples.
Either is one texture of the asset, `water_normal`, re-encoded as an RGB PNG whichever liquids use it; it counts in
`textureCount` and its texels go into the texture hash, and with it the cache key. `bExportWaterRipples` false
(`--no-water-ripples`) or a zero `waterTransmissionFactor` writes neither; both options are part of the cache key.

Animated textures (`+0name`…), random tiling (`-0name`…), alternate sequences
(`+aname`), scrolling textures and detail textures are described in the material's extras; the base color texture is
the frame shown at time 0.

## Water volumes

When `bExportWaterVolumes` is on and `waterTransmissionFactor` above 0, the converter exports the map's water that can
be a closed volume as one: a medium a path tracer enters through its surface, which refracts the light and absorbs it
along its way through the water. The rest stays the thin water described in "Materials and textures", as all water
does with the option off.

The water is the world's (its leaves of liquid contents) and, unless `bPreserveBrushEntities` leaves brush entities
out of the asset, each brush water entity's (an entity whose `skin` is liquid contents and whose model is an inline
submodel: the non-empty leaves of the model, as the engine gives a point there the skin). The connected cells of one liquid of a model are a body. Each body's boundary is matched with the
water faces the converter exports for its model, welded into a mesh, and its faces on walls and floors pushed into the
solid behind them, and those against other water into that water. Where solid brushes meet only along an edge, the
water diagonally past it may be another body's: a world body's shell pushed past the edge into another world body's
water is hidden by it, as by a brush entity's. Bodies whose boundaries meet another model's water, or whose pushed
shells reach another body's, join a group: a group is one volume or none. A group is no volume, its water staying thin, for the first reason
found:

- an entity rotates its model (the generator does not place rotated water, and other water does not meet it), or
  more than one entity shows the model (one mesh would serve all of them);
- finding a model's water takes more than the generator's budget;
- a body borders water of another liquid;
- an entity may move: it has a `targetname`, is a door that starts open, or is of a class that moves by itself;
- a body's surface does not close it, or no body of the group could be pushed behind the solid around it (a wall
  is too thin, or the air or the body's own water lies diagonally past an edge where solid brushes meet);
- a body meets water it cannot name: an entity no water source is placed by, a leaf no body holds, or a leaf of
  more than one body;
- two bodies meet face to face, the liquid faces of both staying where they are;
- welding a body's mesh leaves a water face of its surface without triangles, as a strip narrower than the weld's
  reach between two faces is: the volume would draw none of it;
- the water faces of the group have more than one texture, or the group has none, so there is no one material to
  draw it with;
- the group is lava, by its contents or by its texture, which is opaque. This is no degradation: it is not
  reported or counted as one, whatever other reason of these applies to the lava.

When uniform pushes fail even at 1/8 unit, a body without liquid boundary triangles can retry locally if its
last wall triangle check found a flip, lost area or contact with its own water. The retry limits movement near
short edges and keeps vertices at pinches in place. If all corners of a triangle become fixed, its center moves
into the wall and three triangles replace it. The converter checks clearance beyond the center, winding, closure,
positive volume and intersections before accepting the new mesh. A thin wall alone does not trigger this retry.

Each group that is no volume is an `Info` diagnostic `WaterVolumeDegraded` naming the group, its bodies, the reason
and the body it comes from; so is a model whose water exceeds the budget before it has bodies, and the map's water
when its hull 0 cannot be read (a `Warning`). `ConversionStatistics` counts the bodies (`waterBodyCount`), the groups
that are volumes (`waterVolumeCount`) and their bodies (`waterVolumeBodyCount`), and the groups that stay thin water
(`degradedWaterGroupCount`); all are 0 when the options export no volumes.

A closed body whose push fails also reports an info diagnostic per rejection reason, separating strip checks
from triangle checks, even when another body makes the group a volume. Each attempt reports one failed check. A local retry can examine several rejected hulls to decide which vertices
to pin together. The count covers attempts that reached that failure and the details describe the first such attempt.
Triangle indices are local to the body. The corners are in GoldSrc world coordinates before the push, except
for newly generated strip triangles. For a rejected world leaf the check point is the vertex average of the
rejected polygon after clipping. The clearance check can extend beyond the pushed triangle. These messages
do not add to the number of degraded groups.

The volumes are numbered from 0 in the asset (`id`), in the order of their groups; the groups that stay thin water
have no number, and the numbers in `WaterVolumeDegraded` diagnostics are the groups', not volumes'. Each volume has a
material of its own: its water faces' material, with the volume's `id` in the extras' `waterVolume`
and its liquid (`liquidType`, which then gives its transmission and IOR): slime when its water faces are, by their
texture's name, and else by the contents of its bodies. It is
single-sided, as `KHR_materials_volume` asks, and its `KHR_materials_volume` has `thicknessFactor` the volume's height
from its surface down to its lowest point, the height of its surfaces and shells, in GoldSrc units like the mesh, and for water the options'
`attenuationColor` and `attenuationDistance` (`waterAttenuationDistance` times `scaleFactor`, in the scene's units);
slime absorbs by the linear average color of its texture over 256 GoldSrc units, chosen in game on 6doors to keep the
walls of a pool visible from inside it. A material whose faces all went to volumes stays in the asset unused.

In each model with bodies of a volume, the water faces the volume replaces leave the thin water primitives: those of
the bodies' surfaces, and those on no surface that lie on the bodies' boundary with solid, sky or other water, such
as the sides and bottom of a `func_water` against a wall, a floor or a pool it is sunk in, which would otherwise stand
inside or on the edge of the medium. The volume's part is two primitives of the model's `Water` mesh, drawn with the
volume's material: its surface, the bodies' triangles on their water faces, which keep the faces' records and texture
coordinates, and its shell, the rest of the bodies' boundary pushed behind the solid, each triangle with its own
normal, zero texture coordinates and no face records (`waterVolumeShell` in its extras). A face facing into the water,
which the compile tools mirror from the one facing out, has no triangles of its own: the surface serves both sides,
and the face is listed in the volume's `omittedFaces`, as is a face on the boundary with solid, sky or other water. A body whose water faces cover all of it, such as a `func_water` in the open, has no shell. The shadow
proxy keeps the surface as a face that bounds the solid and leaves out the shell. The model's `waterVolumes` (see
[GoldSrcBSPExtrasSchema.md](GoldSrcBSPExtrasSchema.md)) describe each part, with its bodies' convex cells, which tell a
renderer whether a point such as the camera is in the water.

## Shadow proxy

Since ConverterVersion 23 every map conversion also generates the map's shadow proxy, geometry that only casts
shadows: the opaque faces thickened into closed solids toward the inside of the brushes, and the masked faces copied
as they are. It is generated from the world model as written, and written with its report and the manifest's
`shadowProxy` entry; [ShadowProxy.md](ShadowProxy.md) is its contract and describes the generation and the report.
Since ConverterVersion 30 (generator 3) it leaves out the faces whose material shadows no light (see "Brush entities
that hold point lights").
Since ConverterVersion 24 the report checks the solids against the map's hull 0: that of the spatial data the world
model embeds (`bEmbedBSPCollisionData`, else `bEmbedBSPVisibilityData`, which has the world's tree only), else that of
the BSP being converted. A later rebuild has the world model only, so it checks with the embedded data or not at all.

`BSPConversionOptions::bExportShadowProxy` (default true) turns it off: neither file nor the entry is written.
`shadowProxyThickness` (default 8 GoldSrc units, finite and above 0) is the depth of the solids where nothing closer
is behind a face, and `shadowProxyChunkSize` (default 1024 units, finite and at least `MinShadowProxyChunkSize`, 1) the
edge of the static set's chunks. Other values are `InvalidRequest`. The three options are part of the cache key; the
CLI equivalents are `--no-shadow-proxy`, `--shadow-proxy-thickness <units>` and `--shadow-proxy-chunk-size <units>`.
A world model the generator cannot read back, which the converter never writes, fails the conversion with
`InternalError`.

`IUtilGoldSrcAssetConverter::UpdateShadowProxy` works on a converted package through a file reader and an output sink:
`Rebuild` generates the proxy again from the world model as it is now, `Adopt` names a proxy corrected by hand, and
`Reconcile` applies the rebuild rules to the files of a new conversion, which the caller holds back until then, so that
converting a map again keeps a proxy edited by hand. A conversion itself never reads the package it replaces: its
output depends only on its request. The rules are in "Rebuild and adopt" of [ShadowProxy.md](ShadowProxy.md); the CLI
runs them with `--shadow-proxy rebuild|adopt <manifest>`, and reconciles every map it converts.

## Output layout

Every path the output sink receives is relative to its root, in this order:

| File | Content |
| --- | --- |
| `<resource>/<resource>.glb` or `.gltf` | the asset |
| `<resource>/textures/<index>_<name>.png` | the external images, without `bEmbedTextures`; the asset's URIs name them relative to it |
| `<resource>/<resource>.sky.dds` | the sky's cube map, with `bExportSkyEnvironmentMap` (see "Sky box") |
| `<resource>/<resource>.sh9/area-lights.json` | the area light descriptor |
| `<resource>/<resource>.shadow.glb` | the shadow proxy, with `bExportShadowProxy` (see "Shadow proxy") |
| `<resource>/<resource>.shadow.report.json` | the shadow proxy's report, with `bExportShadowProxy` |
| `<resource>.manifest.json` | the render manifest, written last |

`<resource>` is `szResourceName`, or the identifier's file name without extension, with characters other than letters,
digits, `-`, `_` and `.` replaced by `_`. A name of dots only would leave the root and is `InvalidRequest`. Assets
written to one root need distinct resource names. With the root at a game's `maps/`, `maps/c1a0.bsp` gives
`maps/c1a0/c1a0.glb` and `maps/c1a0.manifest.json` beside the map. The sink protocol has no rollback: the manifest comes
last, so that it is only written once the files it names were accepted.

### Render manifest

The manifest (schema `RenderManifestSchemaVersion`, 2) tells a game which glTF models make up the map's rendering, and
how the models are placed. Its paths are relative to the manifest's directory, use `/`, and stay inside it. It is also
a scene file in the Donut format that the RTXPT path tracer reads: `models` and `graph` are what such a scene loader
needs, and it ignores the other keys. Loaded as a scene, the manifest's directory is the assets root. The manifest, its
directory and everything under it form the map's world package: a renderer reads the files from there as it needs
them, the models from the manifest, their buffers and images through the URIs of each glTF file (relative to that
file), and the light probes from `lightProbes`; nothing outside the directory belongs to the package. The converter
writes one model, the world:

```json
{
  "schemaVersion": 2,
  "converterVersion": 14,
  "bspSha256": "<SHA-256 of the BSP bytes, lowercase hex>",
  "unitScale": 0.0254,
  "models": ["c1a0/c1a0.glb"],
  "graph": [{ "name": "World", "model": 0, "role": "world" }],
  "lightProbes": { "type": "SH9", "header": "c1a0/c1a0.sh9/runtime.json", "atlas": "c1a0/c1a0.sh9/atlas_rgba32f.bin" }
}
```

- `bspSha256` is `sourceHash`, the digest of the converted BSP bytes: a reader checks that the manifest belongs to the
  map it loads, also after `asset.extras` was lost in an editor round trip.
- `unitScale` is the conversion's `scaleFactor`, scene units per GoldSrc unit: the scene position of the GoldSrc point
  `(x, y, z)` is `(x, z, -y) × unitScale`, the transform of `BSP_Root` (see "Coordinates"). A game uses it to place its
  camera and entities in the scene.
- `models` names the glTF files.
- `graph` places the models by index (`model`, an unsigned integer). TRS (`translation`, `rotation` as xyzw
  quaternion, `scaling`) are in scene space, the space of the world model: Y up, in scene units. They are omitted for
  the world, and nodes may nest under `children`. `role: "world"` marks the model that stands for the BSP world; other
  nodes are static decorations a reader may add. A node without model whose `type` is `"EnvironmentLight"` is the
  sky's environment light (see "Sky box"), which the converter adds after the world when it writes a cube map.
- `lightProbes` names the SH9 header and atlas of `gltf-bake-lighting`, which do not exist until the map is baked; a
  reader treats them as not baked yet, not as an error, while they are missing.
- `shadowProxy`, optional, names the map's shadow proxy, geometry that only casts shadows, with the digests that tell
  whether it is current. It is described in [ShadowProxy.md](ShadowProxy.md); the converter writes it with every proxy
  it generates.
- `baselineExposureEV`, optional, is the display exposure in EV that shows the map at a manual exposure multiplier of 1
  and no compensation: `BSPConversionOptions::baselineExposureEV` (`--baseline-exposure-ev`), a finite number in
  `[MinBaselineExposureEV, MaxBaselineExposureEV]`, -16 to 16, part of the cache key. The converter writes it only when
  it is not 0, and a missing key means 0. In the asset it only sets the emission of lava. A renderer adds it to every
  view of the map: it multiplies the manual exposure by `2^baselineExposureEV`, and under auto exposure moves the limits
  by it as well, so that the player's exposure settings stay relative to the map's. It suits lights in physical units:
  de_dust2, lit by a sun of about 100000 lux and a sky of radiance scale 14285.7, looks right at -14. Half the
  renderer's auto exposure range of [-32, 32] EV, the range keeps its default limits of -16 and 16 EV, moved by the
  baseline, inside it. A reader warns about a value that is not a number in that range and takes 0, loading the package
  as usual. The shadow proxy commands keep the key, and a new conversion writes the one of its options.
- `autoExposure`, optional, sets the map's own auto exposure parameters, in place of the player's, while auto exposure
  is on: an object of any of `key` (the target of the metered mean luminance, a positive number), `minEV` and `maxEV`
  (the limits of the final exposure in stops, both or neither, the lower not above the upper), `brightenTimeSeconds`
  and `darkenTimeSeconds` (adaptation time constants, at least 0). Each member present replaces the player's setting
  of the same name (`r_autoexposure_key`, `r_autoexposure_min_ev`, ...) for the views of the map; the others stay the
  player's. The limits are written in the same space as the player's: the renderer moves them by `baselineExposureEV`
  afterwards, and they must stay within [-32, 32] EV once moved. A reader warns about an entry that is not such an
  object (another type, an unknown member, a value out of range, a single limit) and ignores all of it, loading the
  package as usual. The converter writes it from `BSPConversionOptions::autoExposure` (`--auto-exposure-key`,
  `--auto-exposure-min-ev` / `--auto-exposure-max-ev`, `--auto-exposure-brighten-time`, `--auto-exposure-darken-time`),
  part of the cache key, only the members whose flags are set and no entry when none is; it refuses options the
  renderers would ignore. The shadow proxy commands keep the entry, and a new conversion writes the one of its
  options.

Converters before version 10 also wrote `files`, a list of the other files for a game to collect, with wildcards. It
is no longer written, and readers ignore it: the files a model needs are the ones its glTF references.

Readers ignore unknown keys. The manifest can be maintained by hand after conversion (for example to add decorations);
a normal convert, edit and bake cycle needs no change to it.

## Lightmaps and lightstyles

`BuildBSPWorld` packs lightmaps into 128×128 pages, one set of pages per lightstyle layer. The converter lays the pages
out as a square grid (`atlasColumns` × `atlasRows`) and writes one RGB PNG per used layer (`lightmap_layer0` …
`lightmap_layer3`). The texels are the BSP's samples, before lightstyle scaling and overbright; `TEXCOORD_1` addresses
the same atlas cell in every layer. A surface's four style numbers (`style0`–`style3`, 255 for none) are in its face
record, so the runtime can combine `Σ layer[k] × lightstyle(styleK)` as the engine does.

Standard glTF has no slot for a lightmap: the atlases are referenced from `extras.goldsrc.lightmaps.layers` and
`TEXCOORD_1` is unused by the materials. glTF-Validator reports them as unused objects (information, not warnings).

Maps without lighting (`bFullbright`) or with `bPreserveLightmaps` off have no lightmaps and no `TEXCOORD_1`;
`bPreserveLightstyles` off keeps layer 0 only.

## Optional spatial data

`bEmbedBSPVisibilityData` and `bEmbedBSPCollisionData` are off by default. When both are off, the document has no
buffer view, accessor or extras entry for them. When on, the raw lumps are stored as the file stores them (little-endian
BSP30 records) in buffer views and described in `extras.goldsrc.spatialData`:

- visibility: planes, nodes, leaves, marksurfaces and the compressed PVS, with the root node and visible leaf count;
- collision: planes, clipnodes, nodes and leaves, the four hull sizes and each model's hull roots and bounds.

A lump used by both is stored once. These are GoldSrc structures in GoldSrc coordinates; glTF viewers ignore them.

## Diagnostics and errors

`ConvertBSP` never throws. A failure sets the summary's `error` and `szErrorMessage` (cut to `ErrorMessageCapacity`
bytes at a UTF-8 character boundary): `InvalidRequest`, `InvalidBSP`, `InvalidEntityLump`, `LimitExceeded`,
`OutputFailed`, `OutOfMemory`, `InternalError`. Everything a successful conversion could not keep exactly is a
diagnostic given to the request's `IDiagnosticSink` as found, each naming its source object; `warningCount` counts
them.

## Usage

The DLL publishes `IUtilGoldSrcAssetConverter` through `CreateInterface`. Nothing the converter allocates outlives a
call: the caller implements the sinks and the resolver, and everything they receive is borrowed for the callback.

```cpp
#include "IUtilGoldSrcAssetConverter.h"

using namespace GoldSrcAssetConverter;

class CWADTextureResolver final : public ITextureResolver
{
public:
    bool ResolveTexture(const TextureRequest& texture, ResolvedTexture* pResolved) noexcept override
    {
        return texture.kind == TextureKind::Miptex && m_pConverter->FindWAD3Texture(m_Wad.data(), m_Wad.size(), texture.szName, pResolved);
    }
    // m_pConverter, m_Wad
};

class CFileOutputSink final : public IConversionOutputSink
{
public:
    bool WriteFile(const char* szRelativePath, const std::uint8_t* pData, std::uint64_t bytes) noexcept override
    {
        // The asset first, then its external images, the sky's cube map, the area light descriptor and the manifest.
    }
};

auto* hModule    = Sys_LoadModule("UtilGoldSrcAssetConverter.dll");
auto  factory    = hModule ? Sys_GetFactory(hModule) : nullptr;
auto* pConverter = factory ? static_cast<IUtilGoldSrcAssetConverter*>(factory(UTIL_GOLDSRC_ASSET_CONVERTER_INTERFACE_VERSION, nullptr)) : nullptr;

BSPConversionRequestView request;
request.asset.szIdentifier = "c1a0.bsp";
request.asset.pFile        = bsp.data();
request.asset.fileBytes    = static_cast<std::uint32_t>(bsp.size());
request.options.format     = OutputFormat::GLB;
request.pTextureResolver   = &resolver;
request.pOutputSink        = &outputSink;

const auto summary = pConverter->ConvertBSP(request);
```

`GoldSrcAssetConverterCLI` (`tools/GoldSrcAssetConverterCLI.cpp`) is a complete command line tool. It loads
`UtilGoldSrcAssetConverter.dll` from its own directory:

```text
GoldSrcAssetConverterCLI <map> [-basedir <directory> [-game <mod>] [-addons] [-nohdmodels]] [-o <directory>]
                         [--wad <file.wad>]... [--wad-dir <directory>] [--gltf] [--blueshift] [--external-textures]
                         [--visibility] [--collision] [--scale <factor>]
                         [--emissive-scale <factor>] [--point-light-intensity-scale <factor>]
                         [--environment-light-intensity-scale <factor>] [--no-sky-environment-map]
                         [--environment-light-angular-size <degrees>]
                         [--sky-box-geometry] [--sky-radiance-scale <factor>] [--baseline-exposure-ev <EV>]
                         [--auto-exposure-key <key>] [--auto-exposure-min-ev <EV> --auto-exposure-max-ev <EV>]
                         [--auto-exposure-brighten-time <seconds>] [--auto-exposure-darken-time <seconds>]
```

`--emissive-scale` overrides the default texture emission multiplier of 8, relative to
`--point-light-intensity-scale`; for example,
`GoldSrcAssetConverterCLI c1a0 -basedir <game-directory> --emissive-scale 4 -o <output-directory>`.
Use `--emissive-scale 0` to disable texture emission. Invalid numeric strings are rejected rather than parsed as 0.

`--point-light-intensity-scale` independently multiplies the calibrated entity point lights (default 1). Use 0 to retain the original
entity nodes without generating lights; texture emission then takes the default multiplier 1. Other values scale
texture emission alike. For example,
`GoldSrcAssetConverterCLI c1a0 -basedir <game-directory> --point-light-intensity-scale 4 -o <output-directory>`.

`--environment-light-intensity-scale` sets the lux per `_light` brightness unit of the `light_environment` sun
(default 0.2). Use 0 to retain the entity without generating the directional light.

`--environment-light-angular-size` sets the full sun angular diameter in degrees (default 2, range `[0, 180]`). For
example, `GoldSrcAssetConverterCLI de_dust2 -basedir <game-directory> -game cstrike --environment-light-angular-size 5`.
It controls the physical light disk rather than a denoiser blur radius. Reconvert existing assets to write the value.

`--no-sky-environment-map` exports neither the sky's cube map nor its environment light, `--sky-box-geometry` also
exports the `Sky_Box` node for glTF viewers, and `--sky-radiance-scale` sets the radiance of a white sky texel in the
manifest's environment light (default 2). The tool reads sky images through the game's file system,
so only with `-basedir`: `gfx/env/<skyname><suffix>.tga`, then `.bmp`.

`--baseline-exposure-ev` writes the manifest's `baselineExposureEV` (default 0, which writes nothing; range `[-16, 16]`;
see "Render manifest") and sets how strongly lava emits (see "Materials and textures"). For example,
`GoldSrcAssetConverterCLI de_dust2 -basedir <game-directory> -game cstrike --baseline-exposure-ev -14`.

`--auto-exposure-key`, `--auto-exposure-min-ev` with `--auto-exposure-max-ev`, `--auto-exposure-brighten-time` and
`--auto-exposure-darken-time` write the members of the manifest's `autoExposure` (none by default, which writes no
entry; see "Render manifest"). For example, `GoldSrcAssetConverterCLI c1a0 -basedir <game-directory>
--auto-exposure-key 0.18`.

Without `-basedir`, the map and the WAD files are local paths. With `-basedir`, the tool loads `filesystem_stdio.dll`
(not built by this project; see the README) from its own directory and mounts the search paths the engine's `FileSystem_SetGameDirectory` mounts for an English,
non-low-violence installation: `<game>_addon` (with `-addons`), `<game>_hd` (unless `-nohdmodels`), `<game>`,
`<game>_downloads`, the `fallback_dir` chain of `liblist.gam`, then `valve_hd`, the base directory and `valve`. The map is
a path relative to them, or a name looked up as `maps/<name>.bsp`; the WAD files of the worldspawn's `wad` key are
opened through them as `Mod_LoadEntities` and `TEX_InitFromWad` do (file name only, `.wad` extension, decal WADs
skipped), and a missing one is reported and skipped. Textures are searched in the worldspawn's WAD files, then in the
`--wad` files. The output directory (`-o`, the current directory by default) is the sink's root (see "Output layout"):
`maps/c1a0.bsp` gives `c1a0/c1a0.glb` (`c1a0/c1a0.gltf` with `--gltf`), the images in `c1a0/textures/` with
`--external-textures`, and `c1a0.manifest.json`. Pass a game's `maps/` directory to install the result beside the map.

## Building and testing

The project builds standalone: CMake fetches GoldSrcRenderCore, tinygltf, FreeImage and nlohmann/json at pinned versions
unless their source trees are given, and the Valve SDK interface files are in `thirdparty/ValveSDK` (see the README). A
parent build may instead add it with `add_subdirectory` and pass its own dependency locations and GoldSrcRenderCore
target; HLND2T-DiligentGraphics does so and installs the DLL and the tool next to the game executable. `UTILGOLDSRCASSETCONVERTER_BUILD_CLI=OFF` leaves the tool out. The converter itself is
the static `UtilGoldSrcAssetConverterCore`, linked into the DLL and the BSP tests; `src/GoldSrcAssetConverterCore.h` is
internal to this project. Standalone, it also builds the tests:

```bash
cmake -S . -B build -DUTILGOLDSRCASSETCONVERTER_VALIDATOR_TESTS=ON
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
```

- `UtilGoldSrcAssetConverter.BSP` converts a generated test BSP in every configuration and checks the documents with
  an independent GLB reader and tinygltf.
- `UtilGoldSrcAssetConverter.ShadowProxy` generates shadow proxies from small world models written in code and
  checks their solids, the report and `casterDigest`, and runs `UpdateShadowProxy` on packages held in memory: rebuild,
  the rules that keep an edited proxy or refuse to replace a file they cannot tell from one, external buffers and
  their uris, reconcile, the checks of adopt and the open edge count.
- `UtilGoldSrcAssetConverter.DLL` loads the built DLL, resolves the interface through `CreateInterface` and converts
  through caller-implemented sinks only; a rebuild of the converted package gives the conversion's proxy again.
- `UtilGoldSrcAssetConverter.GLTFValidator` (`UTILGOLDSRCASSETCONVERTER_VALIDATOR_TESTS=ON`, needs node and npm) runs
  the Khronos glTF-Validator on every output and fails on any error. `UtilGoldSrcAssetConverter.ShadowProxyDigest`
  (same option, needs Python) computes `casterDigest` again from [ShadowProxy.md](ShadowProxy.md) alone on the world
  models the shadow proxy tests write, and fails when it differs from the converter's.
  `UtilGoldSrcAssetConverter.ShadowProxyCLI` (same option) converts the test map with the command line tool, then
  rebuilds, edits, converts again, converts without the manifest, adopts and converts again, checking what each step
  keeps, and converts a map whose name ends with `.shadow`.
- `UtilGoldSrcAssetConverter.DiligentLoader` (when `DILIGENT_INCLUDE_DIRS`, `DILIGENT_LIBRARY_DIRS` and
  `DILIGENT_LIBRARIES` name the prebuilt DiligentEngine) loads every output with `GLTF::Model` without a device.

## Limitations

- Only BSP30 maps; the `.mdl` and `.spr` assets entities name stay point entities naming them. Studio models convert on
  their own with `ConvertMDL` (see [MDLConversion.md](MDLConversion.md)).
- Lightmaps are kept as metadata and are not applied to the PBR materials; scene lights or texture emission provide lighting.
- Sky geometry is kept with a placeholder material. The optional `Sky_Box` node has a fixed size around the map's
  origin, not the view; renderers draw the sky from the cube map instead.
- The tool does not decode `.dds` sky images, which the engine tries before `.tga`; such a sky converts only when a
  TGA or BMP image of the same name exists.
- Water is static geometry without the engine's per-vertex wave; the warp, the wave height and the leaf contents are
  runtime behavior and only described. Consumers that reproduce the wave can subdivide a water face's polygon with
  GoldSrcRenderCore's `SubdivideBSPWaterPolygon`.
- Brush entities are placed by their key values at load time; movement, render modes and triggers are not simulated.
- Detail textures and sky box images are only converted when the resolver provides them.
