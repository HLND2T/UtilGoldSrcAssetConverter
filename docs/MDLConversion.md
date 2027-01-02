# MDL conversion

`IUtilGoldSrcAssetConverter::ConvertMDL` converts a GoldSrc studio model (MDL version 10), with its `<model>T.mdl` when
its textures are there, into a Studio Runtime Replacement package: one self-contained `.glb` and a manifest naming it.
The GLB holds the model's geometry in the bind pose, skinned to a skeleton of its bones, with every bodypart, submodel
and texture. Animations are not converted: the package's `animationSource` is the original MDL, whose sequences drive
the skeleton by bone index. Every field of `extras.goldsrc` and of the manifest is described in
[GoldSrcStudioExtrasSchema.md](GoldSrcStudioExtrasSchema.md).

Studio output has its own versions, independent of BSP output: `StudioConverterVersion` and
`StudioExtrasSchemaVersion` (`include/Interface/GoldSrcAssetConverterVersions.h`), and `StudioManifestSchemaVersion`
(`src/GoldSrcAssetConverterCore.h`). A change of studio output leaves BSP cache keys
valid, and the other way round.

`StudioConverterVersion` 2 adds skin families as material variants, scaled materials for families whose textures
differ in size, and the remap masks of player color textures. The schema versions stay 1: these are new fields.

`StudioConverterVersion` 3 converts the material file `<model>_external.txt` and `Packed_` textures (see "Material file"
and "Packed textures"). Texture coordinates are normalized by the size of the base color map a texture is drawn with,
materials record their flags, and the cache key covers the material file and the images it names.
`StudioExtrasSchemaVersion` 2: `TEXCOORD_0` is the texel coordinates `_GOLDSRC_TEXEL_UV` divided by
`textures[].texcoordSize` rather than by the texture's own size, which they differ from for a replacement, and maps
record the offsets of `Packed_` columns. The manifest schema version stays 1: its fields are new. The interface is
`UtilGoldSrcAssetConverterAPI_010`, whose request adds the material file and its file reader.

`UtilGoldSrcAssetConverterAPI_011` adds `ComputeMDLCacheKey`, which gives a request's cache key without converting it
(see "Cache key" under "Usage"). Output and versions are unchanged.

`UtilGoldSrcAssetConverterAPI_012` adds the shadow proxy options of `BSPConversionOptions` (see "Shadow proxy" in
[BSPConversion.md](BSPConversion.md)). Studio output, its versions and its cache keys are unchanged.

`UtilGoldSrcAssetConverterAPI_013` adds `UpdateShadowProxy`, which rebuilds or adopts a converted map's shadow proxy
(see [ShadowProxy.md](ShadowProxy.md)). Studio output, its versions and its cache keys are unchanged.

`StudioConverterVersion` 4 and `StudioExtrasSchemaVersion` 3 require a baked tangent and smooth normal on every
primitive. Discard old generated Studio packages and convert their source models again. The manifest stays at v1.

`StudioConverterVersion` 5 makes the material of a texture with `MDLTextureAlpha` (`STUDIO_NF_ALPHA`) `BLEND`, so that
it is blended by the alpha of its base color (see "Materials"). The schema versions stay: no field changes.

`StudioConverterVersion` 6 computes both directions in the bind pose with GoldSrcRenderCore. Rebuild generated
models for corrected cross-bone outlines and tangent seams. The attributes and extras schema remain unchanged.

`StudioConverterVersion` 7 exports `MDLTextureFullbright` (`STUDIO_NF_FULLBRIGHT`) as emissive and approximates
`MDLTextureAdditive` (`STUDIO_NF_ADDITIVE`) with blended emission. Reconvert existing models to pick up these
materials. The manifest and extras schemas are unchanged.

`StudioConverterVersion` 8 raises fullbright emission to 4 times the linear texture color. Reconvert existing
models to pick up the new strength.

`StudioConverterVersion` 9 and `UtilGoldSrcAssetConverterAPI_020` export the textures on the glass texture list as thin
glass (see "Glass"). The request adds the list (`MDLConversionRequestView::szGlassTextures`) and the options
`bExportGlass`, and the cache key covers both. The extras schema stays 3: the material extras only add fields.

`StudioConverterVersion` 10 decodes the DDS images of a material file and writes copies of them beside the GLB (see
"DDS images"). The extras and manifest schemas stay 3 and 1: `ddsImage` and `externalImages` are new fields. A reader
must accept images with a `uri`, which only the DDS images have.

`StudioConverterVersion` 11 leaves out outline shells (see "Outline shells"). The extras schema stays 3: `outlineShell`
is a new field. Packages made by an earlier version keep their shells: convert the models again.

`StudioConverterVersion` 12 exports additive textures named after glass as clear thin glass, and leaves the glass of
additive textures on the glass texture list untinted (see "Glass"). The schema versions stay: no field changes.

`StudioConverterVersion` 13 gives materials no specular reflection, but for glass and textures with a base specular or a
specular map (see "Materials"). The schema versions stay.

`StudioConverterVersion` 14 encodes the other images of a material file as BC7 DDS files (see "Encoded images"). The
schema versions stay: a DDS image is named and listed as a copied one is, but several textures may name one file.

`StudioConverterVersion` 15 marks the materials that occlude light with both faces (see "Double-sided occlusion"). The
extras schema stays 3: `doubleSidedOcclusion` is a new field, whose absence means what it did. Convert the models of
players and of the weapons they carry again to pick it up.

`StudioConverterVersion` 16 exports chrome textures as metal (see "Chrome"). The extras schema stays 3: `chrome` is a new
field of the material.

## Pipeline

1. **Request.** The options (`scaleFactor` finite and above 0), the files, the output sink and the source model path
   are checked (`InvalidRequest`). The source model path names the package (see "Output layout").
2. **Model.** `GoldSrcRender::BuildMDLModel`, the code the renderer uses, validates the whole file and triangulates
   every submodel as GoldSrc draws its triangle commands (`InvalidMDL` on failure). A file without bodyparts, a texture
   model or a sequence group, is `InvalidRequest`. A texture model given with a main file that has textures of its own
   is `InvalidRequest`, as the engine reads `T.mdl` only for a main file without textures; it is otherwise validated
   with the main file. A main file without textures, with meshes and without texture model, converts with a
   `MissingTextureModel` warning: its meshes have no material. A texture whose width or height is 0, which GoldSrc's
   loader accepts, is `InvalidMDL`: it has no image and no size to normalize texture coordinates by. A header without
   skin references has no skin table, whatever family count it stores.
3. **Skeleton.** `GoldSrcRender::BuildMDLSkeleton` chains the bones in their default pose (`mstudiobone_t::value`) into
   bind matrices, as `StudioSetupBones` does without animation. A parent after its child, or values or matrices that
   are not finite, are `InvalidMDL`.
4. **Material file.** The request's material file is read and resolved against the model, and the images it names are
   read through the file reader (see "Material file").
5. **Materials.** A material per texture of the texture header (see "Materials").
6. **Geometry.** A glTF mesh per submodel with triangles, a primitive per source mesh with triangles (see "Geometry").
7. **Nodes and scenes.** `Studio_Root`, the bone nodes, the skin and a node per submodel mesh (see "Scene graph").
8. **Output.** tinygltf writes the GLB; the output sink receives it, then the manifest, which records its SHA-256.

The same files and options always give the same bytes.

## Coordinates

Vertices, normals and bone transforms are in GoldSrc model coordinates (z up, GoldSrc units). `Studio_Root` turns them
into glTF's: `(x, y, z)` becomes `(x, z, -y)`, then scales them by `scaleFactor`. Bone nodes sit below it with the
bone's default position and rotation; the rotation is GoldSrc's `AngleQuaternion` of the radians the file stores, the
rotation `Rz(z) * Ry(y) * Rx(x)`.

## Scene graph

```text
scene 0 "Default"                    scene 1 "AllVariants"
├── Studio_Root                      ├── Studio_Root
│   └── bone nodes (by parent)       ├── every submodel mesh node
└── submodel 0 of each bodypart
```

- `Studio_Root` holds the root bones; every bone node is a child of its parent's, by `mstudiobone_t::parent`.
- Mesh nodes are scene roots with the identity transform, as glTF requires of skinned meshes: the skin's joints place
  them. Every mesh node uses the one skin, `Studio_Skeleton`, whose joints are the bone nodes in bone order and whose
  `skeleton` is `Studio_Root`.
- `Default` shows what body value 0 selects, the first submodel of every bodypart; `AllVariants` shows every submodel at
  once. Submodels without triangles have no mesh and no node.

## Geometry

GoldSrc stores each point in the coordinates of one bone and its normal in those of another. The GLB stores both in
model coordinates of the bind pose: the position is `B_positionBone * p`, the normal `rotation(B_normalBone) * n`,
normalized; a normal without direction is written as `(0, 0, 1)` with a `ZeroLengthNormal` warning. Skinning a vertex
with `JointMatrix = GlobalBone * InverseBind` then moves it as GoldSrc's `StudioSetupBones` and `StudioDrawPoints` do,
for any pose.

| Attribute | Type | Content |
| --- | --- | --- |
| `POSITION` | float VEC3 | position in the bind pose, with bounds |
| `NORMAL` | float VEC3 | unit normal in the bind pose |
| `TANGENT` | float VEC4 | unit tangent perpendicular to the normal, followed by the orientation sign |
| `_GOLDSRC_SMOOTH_NORMAL` | float VEC3 | independent direction for outline expansion in the bind pose |
| `TEXCOORD_0` | float VEC2 | texel coordinates divided by the size of the texture the mesh draws |
| `JOINTS_0` | ubyte VEC4 | `{positionBone, 0, 0, 0}`: the joint of a bone is its index |
| `WEIGHTS_0` | float VEC4 | `{1, 0, 0, 0}`: GoldSrc skinning is rigid |
| `_GOLDSRC_BONES` | ubyte VEC4 | `{positionBone, normalBone, 0, 0}` |
| `_GOLDSRC_TEXEL_UV` | float VEC2 | texel coordinates as the file stores them |

- **Winding.** GoldSrc draws studio models culling counterclockwise triangles, so the front faces of its triangle
  commands are clockwise. glTF's front faces are counterclockwise: every triangle `(a, b, c)` is written `(a, c, b)`.
- **Texture coordinates.** A mesh's skin reference picks a texture per skin family. `TEXCOORD_0` is normalized by the
  size of the base color map of the texture of the first family, else of the first family that has one (see
  "Materials"); a mesh no family draws keeps texel coordinates and is reported as `UndrawnMesh`. The engine normalizes
  by the size of the texture it draws: a family whose base color map differs in size draws a scaled material (see
  "Skin families").
- **Smoothing.** Group points across the model by position bone and coordinates truncated to thousandths of a
  GoldSrc unit in that bone. Compute edges, area, corner angle and weighted face directions in the common bind pose.
  The source normal is rotated into the same pose, compared and blended at its stored length, as the renderer's MDL
  path does. Keep the original direction at hard edges (dot product below 0.5), blending toward the average from that
  cutoff. Opposite faces use the mean negative edge direction, or zero when that cancels too. Normalize the result in
  model space.
- **Tangents.** Compute the U derivative from bind positions and exported UVs. Keep mirrored orientations
  separate, sum projected directions for matching corners, and orthogonalize against the exported normal.
  A collapsed UV chart or a cancelled sum uses a deterministic perpendicular direction.
- **Vertices.** Points can merge when their bind attributes, UVs, bones, smooth normals and tangent signs agree.
  Sort directions before grouping and keep every pair within a right angle. A seam is independent of triangle order.
  Primitives share submodel vertex accessors and have their own index accessors. Every source mesh with triangles keeps its own primitive, in
  file order, so a primitive's skin reference and the source mesh index stay known.
- **Normal bones.** Rigid skinning moves a normal with its position's bone. Normals of points whose normal bone differs
  from their position bone move with the wrong bone in a generic glTF viewer; `_GOLDSRC_BONES` lets a GoldSrc-aware
  renderer use the right one.

### Outline shells

Some models draw their own outline with a copy of a mesh, pushed out and turned inside out: back face culling hides its
near side, and its far side shows around the mesh. A path tracer cannot draw such a shell: light rays from the mesh hit
the front of its faces, and the mesh stays black. A renderer that draws outlines itself would draw two.

`GoldSrcRender::BuildMDLModel` recognizes them and leaves out their triangles. A shell

- draws a texture of a single color in every skin family, without `MDLTextureAlpha`, `MDLTextureAdditive`,
  `MDLTextureMasked` or `MDLTextureDoubleFace` in its file (the material file does not count);
- encloses a negative volume in the bind pose, seen from its centroid: its faces point inwards;
- has at least 95% of its area in triangles that copy one of another mesh: the other triangle faces the opposite way,
  has at least a quarter of the area, and its center lies behind, within 2% of the diagonal of the model's bounds. Only
  meshes that every body value showing the shell shows count. This tells a shell from the inside of a sky, a cabin or a
  mouth.

A shell whose triangles are split differently from those of the mesh it wraps is not recognized.

The mesh keeps its record, with `primitive` -1 and `outlineShell` true, so the other meshes keep their indices. The
material of its texture is still exported.

## Materials

A material per texture of the texture header, in texture order, including textures no mesh draws:

- The texture's image, palette colors and opaque alpha, is embedded as PNG. Palette index 255 of a texture with
  `MDLTextureMasked` in its file is transparent black, as the engine uploads it before reading the material file.
- The base color map is that image or the material file's replacement, offset to its diffuse column for a `Packed_`
  texture (see "Material file" and "Packed textures"). Each map spans an extent in texels, its image's size or the size
  the material file gives it, by which the engine normalizes the texel coordinates it samples it at; `TEXCOORD_0` is
  normalized by the base color map's (`extras.goldsrc.textures[].texcoordSize`). A map of another extent samples at
  `TEXCOORD_0` scaled by the ratio, and a column of a `Packed_` texture at it offset to the column, with
  `KHR_texture_transform`.
- The material uses the flags after the material file has been applied. `MDLTextureAdditive` takes precedence over
  `MDLTextureAlpha` and `MDLTextureMasked` (see "Fullbright and additive textures" below). For other textures,
  `MDLTextureAlpha` makes the material `BLEND`, blended by the alpha of its base color as GoldSrc draws it, whose own
  image is opaque but where masked, so that only a material file's replacement with an alpha channel makes it
  translucent; otherwise `MDLTextureMasked` makes it `MASK` with cutoff 0.5. A texture with both is `BLEND`, without a
  cutoff. The masked texels of its own image are transparent either way, but where a replacement or filtering gives an
  alpha between 0 and 1, the package blends all of it, while GoldSrc, alpha testing a masked texture, discards what is
  below its cutoff and blends the rest. `MDLTextureDoubleFace` makes it double sided.
- Metallic 0, roughness 1 and `KHR_materials_specular` with a `specularFactor` of 0, as GoldSrc lights models without
  specular reflection: a glTF nonmetal reflects 4% of the light specularly whatever its roughness, which veils dark
  textures in gray. A texture whose material file sets `base_specular`, or that has a specular map, keeps glTF's default
  reflection.
- Samplers repeat. The texture's own image is mipmapped (`LINEAR_MIPMAP_LINEAR`) unless its file's flags have
  `MDLTextureNoMips` (`LINEAR`); an image of the material file is mipmapped unless the flags after the entity naming it
  have it.
- Images keep their size. GoldSrc resamples textures to powers of two when uploading them; glTF does not need it, and
  glTF-Validator reports the sizes as `IMAGE_NPOT_DIMENSIONS` infos.
- The converter preserves other flags (chrome that is no metal, flat shade and renderer extensions) in `extras.goldsrc.textures[].flags`
  for the source texture and `extras.goldsrc.flags` for the effective material.

Primitives use the material of skin family 0; the other families are material variants (see "Skin families").

### Glass

GoldSrc has no glass material: it blends the shards a breaking pane throws, `models/glassgibs.mdl`, over the scene as
temporary entities of `kRenderTransTexture` at amount 128, which fade out (HLND2T/HLND2T-DiligentGraphics#2546).
Renderers of the package that draw it as a scene, such as a path tracer, need to know that such a texture is glass to
let light through it.

The converter reads the glass texture list of map conversions (see "Glass" in [BSPConversion.md](BSPConversion.md)),
`data/GlassTextures.json` built in, or the request's `szGlassTextures` (the CLI's `--glass-textures <file.json>`); a list
that is not valid fails the conversion with `InvalidRequest`, even with glass off. A texture whose name, without its
`.bmp` whatever its case, is on the list, and whose flags after the material file are not `MDLTextureMasked`, as alpha
testing cuts out the holes of a masked texture, is glass, unless `MDLConversionOptions::bExportGlass` is false (the
CLI's `--no-glass`).

So is an additive texture (`MDLTextureAdditive`) with `glass` in its name, whatever its case, or with `Lens` or `_lens`,
in this case, that is neither masked nor `MDLTextureFullbright`, such as `battery_glass.bmp` or `Grunt_Goggle_Lens.bmp`,
whatever the list says (HLND2T/HLND2T-DiligentGraphics#2778). GoldSrc models draw a pane of glass that way: the texture holds the reflections,
painted on black, and adds them to what lies behind. Renderers that let light through the glass reflect the scene in it
instead. A fullbright additive texture glows by itself, as the light of a lamp does, and stays emissive.

The glass material, the texture's name with `_glass` appended, takes the place of the one its flags give:

- `KHR_materials_transmission` 1 and `KHR_materials_ior` 1.5, roughness 0 and metallic 0: smooth thin glass, which
  RTXPT takes as delta transmission.
- The base color factor is the square root of the average linear color of its base color image, the texture's own or
  the material file's replacement: a shard is closed, so light crossing it passes two faces and takes the average color.
  The amount an entity draws it at is left out, as the package serves every entity of the model. An additive texture is
  black where it covers nothing, so its color is no tint: its glass is clear, with a factor of 1. The material shows
  no texture and no normal map; its extras name the base color texture (`glassTexture`), the image a tint is taken
  from: an additive texture keeps it, without the additive image derived from it for other materials.
- The extras say `glass: true` and `occludesLights: false`: renderers leave glass out of shadow rays.
- Flags other than `MDLTextureDoubleFace`, alpha, additive or fullbright among them, are kept in the extras only.

A renderer draws a part's glass whatever render mode the entity has, while it leaves the part's other materials to its
render mode (see the renderer's documentation).

### Chrome

GoldSrc looks a texture with `MDLTextureChrome` (`STUDIO_NF_CHROME`) up by the normal and the view instead of the texture
coordinates of the mesh, which may all be the same. Its image is a painted reflection, with highlights, of surroundings
that are not there (HLND2T/HLND2T-DiligentGraphics#3087). The converter exports such a texture as metal, which reflects the
scene instead:

- Metallic 1 and roughness 0.1, without `KHR_materials_specular`.
- One color, that of a single texel: the 90th percentile by brightness of the opaque texels that have at least 0.9 times the
  median saturation of them all, which leaves out the highlights painted in white. An image in gray has no highlights to
  tell apart, and keeps all its texels. Of a texture a player's colors remap, only the texels they remap count, if any.
- The base color texture is the texture's own image, sampled at that texel by every vertex: its `KHR_texture_transform` has
  a scale of 0 and the center of the texel as offset. A renderer that replaces the image, as for the colors of a player,
  finds the replaced color there. The metal takes one color: of a texture with a top and a bottom color, that of the texel.
- With `MDLTextureFullbright` it also emits 0.5 times its color, by the same image and transform, without
  `KHR_materials_emissive_strength`: metal alone is as dark as its surroundings, while the full color would cover the
  reflection.
- The extras say `chrome: true`. Metal is black where a renderer has nothing for it to reflect, so that it may want to fall
  back to other light there.

A texture keeps the material its other flags give it when its flags after the material file have `MDLTextureAdditive`,
`MDLTextureAlpha`, `MDLTextureMasked` or `MDLTextureCelshade`, when it is glass, when it is a `Packed_` texture, when its name contains
`glove` in any case (the `rubbergloveCHROME.bmp` of Half-Life's first person weapons is the sheen of rubber), or when the
material file gives it an image or a `base_specular`. To keep a single texture from becoming metal, name it in the material
file with one of these, or clear its flag with `-STUDIO_NF_CHROME`, which also takes the chrome from GoldSrc's own renderer.

### Double-sided occlusion

A first person view may hide the player's body, and the weapon it carries, from its camera only, so that they keep
casting shadows. The surfaces they cover show then, also where a foot sinks into the ground: a shadow ray from there
starts within the foot, meets only back faces, which a single sided material lets through, and the ground is lit
(HLND2T/HLND2T-DiligentGraphics#2960). `extras.goldsrc.doubleSidedOcclusion` true tells renderers that such rays stop at the back faces too.
The material still shows one side, and `doubleSided` stays false.

The converter sets it on a material when all of this holds:

- The model is `models/player.mdl`, is below `models/player/`, or has a file name that starts with `p_`, whatever the
  case: by the naming of the games, a player or a weapon a player carries. A model with another name that a mod attaches
  to a player is not recognized, and light still passes through its back faces.
- The material is opaque and single sided: its texture is not glass, and its flags after the material file have none of
  `MDLTextureAdditive`, `MDLTextureAlpha`, `MDLTextureMasked` and `MDLTextureDoubleFace`.
- The surface is closed: at most 10% of the triangles that any skin family draws with the texture lie in sheets.
  Triangles without area do not count.
  Triangles of a submodel that share corners in the bind pose, whatever their meshes, form a piece, and a piece is a
  sheet when at least 25% of the edges of its triangles belong to one triangle alone. Eyes and teeth in front of or
  within a face are such sheets, and their back faces would shadow it; the open neck of a body or a sleeve is not enough
  to make it one.

### Fullbright and additive textures

Both use the same texture, sampler and UV transform for base color and emission. The base color factor
`[0, 0, 0, 1]` keeps coverage and suppresses diffuse reflection. The emissive factor `[1, 1, 1]` supplies
the texture color independently of scene lighting. Path tracers may also use the material as a light source.

Fullbright uses the selected diffuse image unchanged, including any replacement. It keeps the usual opaque,
masked or blended coverage. `KHR_materials_emissive_strength` sets `emissiveStrength` to 4 for fullbright
materials. Readers without this optional extension retain unit strength. When both flags are set, the same
multiplier applies to the additive conversion below. Additive alone stays at unit strength.

For additive textures the converter derives a single RGBA image from the selected diffuse image.
It keeps the original images for the texture records and any packed data maps. For each texel, it decodes sRGB
to linear RGB, uses the maximum channel as alpha and divides RGB by that maximum before encoding it back to sRGB.
Black stays transparent black. A masked texel with source alpha below 0.5 also becomes transparent black.
Otherwise source alpha is ignored, as in GoldSrc's additive blend.

At a texel center, ignoring quantization, multiplying emission by coverage recovers the source RGB times the strength.
glTF `BLEND` still attenuates the background by `1 - alpha`. A saturated channel can therefore cover the
background completely.

### Player colors

GoldSrc's studio renderer remaps textures to a player's top and bottom colors by their names (`DM_Base.bmp`,
`Remap?_LLL_MMM_HHH.bmp`, `Remapc_LLL_MMM.bmp`; see `GoldSrcRender::ResolveMDLRemapTexture`): the top color gives its
hue to palette entries `low` to `mid`, the bottom color to entries `mid + 1` to `high` unless `high` is 0, each entry
keeping its brightness and saturation (see the schema for the exact formula). The base color image holds the texture's
own colors; for such a texture the GLB
also holds a remap mask, one channel at the texture's size, telling for every texel which color remaps it (see
[GoldSrcStudioExtrasSchema.md](GoldSrcStudioExtrasSchema.md), "Remap mask"). A renderer recolors the base color with
it, without the original MDL. glTF-Validator reports the mask images, which no texture references, as
`UNUSED_OBJECT` infos.

## Material file

The engine reads a model's material file `<model>_external.txt` beside `<model>.mdl`: entities as in a BSP entity lump,
whose classnames set texture flags and images (`studio_texture`), model flags (`studio_efx`), shading parameters
(`studio_celshade_control`) and bone flags (`studio_bone`). The request carries its bytes, its text ending at the first
null byte, and an `IConversionFileReader` for the images it names. GoldSrcRenderCore's `ParseStudioMaterialFile` and
`ApplyStudioMaterialFile` read it as the engine does; `studio_sequence` and `studio_lowerbody_control`, which belong to
animation and first person play, are left to the original MDL.

- **Flags.** A `studio_texture` entity sets or clears the flags of the texture it names (`*` names every texture);
  the material follows them (see "Materials").
- **Replacement.** `replacetexture` is drawn instead of the texture, as the base color map, spanning the extent its
  `replacescale` gives: a positive scale times the replacement's size, the absolute value of a negative one times the
  texture's size, the texture's size for 0 or none. One number scales both axes. An extent below
  `1 / MaxTextureDimension` or above `MaxTextureDimension` squared texels, whose texture coordinates and scales would
  not stay finite, is reported as `InvalidMaterialFile`, and the replacement spans the texture's size.
- **Normal map.** `normaltexture` is the material's `normalTexture`, sampled as the engine samples it, at the texture
  coordinates normalized by the whole base color image.
- **Parallax and specular maps.** `parallaxtexture` and `speculartexture` have no glTF counterpart: the material's
  `extras.goldsrc` names their images (`parallaxMap`, `specularMap`).
- **Base specular, model, shading and bones.** `base_specular` is in the material's `extras.goldsrc`; the model flags
  the file adds, every bone's flags and the shading parameters it sets are in `extras.goldsrc.materialFile`.

Images are looked up as the engine does (`GoldSrcRender::ListStudioMaterialImagePaths`): the value itself when it starts
with `models/` or `models\`, then under `gfx/`; a value without extension gets `.tga`. The reader is asked for each path
with `/` separators until one is there. The converter decodes TGA, PNG, BMP, JPEG and DDS, as FreeImage reads them, and
embeds them as PNG. A file of these formats that does not decode, an uncompressed TGA or a DDS file that ends before its
last texel included, is passed over for the next path, as the engine's loader fails on it; a file of another format, such as
KTX or WebP, which the engine may load, ends the lookup with `UnsupportedMaterialImage`. When no path gives an
image the lookup reports `MissingMaterialImage`. A texture named by several entities draws the image of the last one
whose image loads, as the engine keeps the earlier image when a later one fails; the other values are the last entity's.

A file with a syntax error sets nothing, as the engine ignores it, and is reported as `InvalidMaterialFile`, as is
every entity or key the reader leaves out; its digest is still recorded. Every path the reader was asked for is
recorded in the manifest's `materialDependencies`, with its digest, or `null` when the reader had no such file: a
package is out of date when a recorded file changes, appears or goes. The cache key covers the material file and that
list. Paths are the bytes of the material file: one that is not UTF-8 is stored decoded as Latin-1 and marked
`pathLatin1`, as names are.

### DDS images

The largest mip level of a DDS file is decoded: uncompressed RGB and BC1 to BC7, without the signed formats of BC4 and
BC5. The values are taken as stored, as the engine samples them, whatever color space the file names. BC6H holds
floats, which are cut at 1.

A DDS file is also copied beside the GLB, for renderers that sample its blocks and mip levels directly. The base color
and normal textures name it with `MSFT_texture_dds`, whose fallback `source` stays the embedded PNG image; the
parallax and specular maps name it as `ddsImage`. The copy's blocks are the source file's. Its header names the sRGB format
for a base color map and the linear one for the other maps, since the engine reads both kinds alike and files name
either. The manifest lists the files with their digests in `externalImages`. There is none, only the PNG image, for:

- BC6H, which has no sRGB format, BC5 as a base color map for the same reason, BC4, which samples as red rather than gray, and uncompressed files;
- a size that is not a multiple of 4, or a file that ends before the last mip level its header names;
- an additive replacement, whose texels are converted, and the images of a `Packed_` texture, which hold colors and
  data in one image;
- the maps of a glass texture other than its base color, which its material leaves out.

As in the engine, a file that is not one 2D image (a cube map, a volume or an array) does not decode.

### Encoded images

A replacement, normal or specular map that is no DDS file (TGA, PNG, BMP or JPEG) is encoded as a BC7 DDS file, named and
listed as the copies above are, while its PNG image stays embedded for renderers that cannot use the file. In video
memory it takes a quarter of the PNG image's RGBA8 texels; the package grows by about 1.33 bytes a texel.
Textures that name the same path with the same use share one file.

- **Which.** Images whose width and height are multiples of 4 and that have at least 256 x 256 texels. As for DDS files,
  additive replacements, the images of `Packed_` textures and the maps of glass other than its base color are left out;
  so are parallax maps, which no renderer is known to sample. A DDS file without a copy is not encoded either.
- **Values.** The base color is written as sRGB, its error weighed as it is seen; normal and specular maps as linear
  data, every channel counting alike. Normal maps are BC7 rather than BC5, which would drop their Z.
- **Mip levels.** Each level averages the area its texels cover, colors as linear light, down to 1 x 1. An image the
  material file does not mipmap has one level.
- **Alpha tested images.** The alpha of every level of a masked texture (`alphaMode` `MASK`) is scaled so that as large a
  part of it passes the cutoff as of the image itself. The PNG image, whose levels a renderer averages, loses more of
  such a texture with distance: this difference is intended.
- **Encoder.** [bc7enc](https://github.com/richgel999/bc7enc_rdo) at its fastest refinement level with up to all 64
  partitions, on the calling thread; the engine converts several models at once instead. On one laptop core, a
  1024 x 1024 color texture takes about 0.5 seconds with its mip levels, 2048 x 2048 about 2 and 4096 x 4096 about 8.
  On the textures measured the result was above 55 dB PSNR; higher levels gained 0.2 to 1.4 dB for 1.4 to 4 times the time.
- **Determinism.** The same input gives the same file on every platform.

## Packed textures

A texture whose name starts with `Packed_` holds up to four images side by side, named by `_D<n>`, `_N<n>`, `_P<n>` and
`_S<n>` parts (diffuse, normal, parallax and specular), each a `1 / count` wide column
(`GoldSrcRender::ParseMDLPackedTextureName`). The engine samples its diffuse image, the texture's own or the material
file's replacement, whole, at the texture coordinates normalized by its whole size plus `i / count` for column `i`. The
converter keeps the image whole and samples it the same way, offsetting each map with `KHR_texture_transform`
(`extras.goldsrc.textures[].packed` tells the columns):

- the base color map samples the diffuse column, or the first column without one, at no offset;
- the `normalTexture` samples the normal column, replacing the material file's normal map; the parallax and specular
  columns replace the material file's in `extras.goldsrc`, with their `texcoordOffset`.

Filtering and mipmapping therefore match the engine's, which samples across the columns' borders, and a width that is
not a multiple of `count` keeps the engine's fractional offsets. `count` is the number of parts the name gives, while a
column is the part's digit: a column not below `count` is reported as `InvalidPackedTexture` and sampled past the last
column, wrapped around by the repeating sampler, as the engine samples it.

## Skin families

Every skin family of a model with more than one is a variant of `KHR_materials_variants`, named `Skin<f>`, variant `f`
being family `f`. A primitive maps each family that draws it with another material than its own to the material of
that family's texture; the other families have no mapping and keep the primitive's material, as `KHR_materials_variants`
defines. A family that draws no texture for the mesh, which GoldSrc leaves out, keeps it too, as glTF cannot leave a
primitive out; `extras.goldsrc.skinFamilies` tells.

A family whose base color map differs in size from the one that normalizes the primitive's `TEXCOORD_0` draws a copy of
its texture's material whose maps sample with `KHR_texture_transform`, scaled by the ratio of the sizes, so that they
sample at the texel coordinates divided by their own sizes, as GoldSrc does. One copy is made for each texture and
scale, named `<texture>@<width>x<height>` after the size normalizing the coordinates; its `extras.goldsrc` holds
`textureIndex` and `texcoordScale`. A `Packed_` texture's offsets are added after the scale, as the engine adds them to
the coordinates normalized by the texture's size. The metal of a chrome texture (see "Chrome") samples one texel whatever the
coordinates are: its copy keeps the scale of 0 and has no `texcoordScale`.

## Output layout

The API_010 material input is the optional material file plus an `IConversionFileReader` for image bytes.
Core resolves names, roles and flags from the file. Callers can supply an in-memory file and image data without
building a second set of material records or passing renderer handles through the interface.

The source model path is the main file's path relative to the game directory, as the engine names models:
`models/scientist.mdl`, `models/player/gign/gign.mdl`. Its directory and file name name the package:

```text
models/scientist.mdl  ->  models/scientist/scientist.glb
                          models/scientist/textures/<image>.dds    (see "DDS images")
                          models/scientist.manifest.json
```

- `\` separators become `/`; the path keeps its case. Its file name must end with `.mdl`, whatever the case.
- Absolute paths, empty components, `.` and `..`, control characters, `<>:"|?*`, components ending with `.` or a
  space and device names Windows reserves (`CON`, `PRN`, `AUX`, `NUL`, `COM1` to `COM9`, `LPT1` to `LPT9`, whatever
  their case and extension) are `InvalidRequest`, so every package is a valid relative path on Windows and Linux.
- The CLI checks the spelling of each output component, rejects case collisions and refuses links below the
  output directory. Use a stable output tree and one writer per package.
- The CLI renames each temporary file into place, the GLB first and the manifest last. Until the manifest succeeds it
  keeps a copy of every other file it replaces, with `.bak` appended to its name. If publication fails it restores the
  copies and removes the files it created. DDS files of an earlier conversion that the new one does not write stay.
  A reader must check `renderAssetSHA256`, and `sha256` of the `externalImages` it reads, before use because it can observe the interval between renames.
  After an interruption or failed restore, compare the GLB and backup against the manifest digest before recovery.
  The CLI refuses to overwrite existing temporary or backup files. Custom output sinks handle their own recovery.

## Diagnostics and errors

| Diagnostic | Severity | When |
| --- | --- | --- |
| `MissingTextureModel` | warning | the main file has no textures, has meshes and no texture model was given |
| `UndrawnMesh` | warning | a mesh with triangles whose skin reference names no texture in any family |
| `ZeroLengthNormal` | warning | points whose normal has no direction (one diagnostic per conversion) |
| `InvalidMaterialFile` | warning | a syntax error of the material file, which then sets nothing; an entity or key it leaves out; values that are not finite; a replace scale giving an unusable extent |
| `MissingMaterialImage` | warning | an image a material file names that no path gives, or none that decodes |
| `UnsupportedMaterialImage` | warning | an image a material file names in a format the converter does not decode |
| `InvalidPackedTexture` | warning | a `Packed_` texture naming a column not below its column count |
| `NonUTF8Text` | info | a bone, bodypart, submodel or texture name that is not UTF-8, stored decoded as Latin-1 |

| Error | When |
| --- | --- |
| `InvalidRequest` | bad options, files, sink or source model path; a file without bodyparts; a texture model for a textured file; a texture model or material file without bytes |
| `InvalidMDL` | the main or texture model fails validation; a texture without texels; bones that cannot be chained; a vertex not finite in the bind pose |
| `OutputFailed` | the sink rejects a file |
| `OutOfMemory`, `InternalError` | as for BSP conversion |

## Usage

```cpp
GoldSrcAssetConverter::MDLConversionRequestView request;
request.pModelFile            = model.data();
request.modelFileBytes        = static_cast<std::uint32_t>(model.size());
request.pTextureModelFile     = textureModel.empty() ? nullptr : textureModel.data(); // <model>T.mdl
request.textureModelFileBytes = static_cast<std::uint32_t>(textureModel.size());
request.pMaterialFile         = materialFile.empty() ? nullptr : materialFile.data(); // <model>_external.txt
request.materialFileBytes     = static_cast<std::uint32_t>(materialFile.size());
request.pFileReader           = &fileReader;     // the images it names, by their game paths
request.szSourceModelPath     = "models/scientist.mdl";
request.pOutputSink           = &outputSink;     // models/scientist/scientist.glb, then models/scientist.manifest.json
request.pDiagnosticSink       = &diagnosticSink; // optional

const auto summary = pConverter->ConvertMDL(request);
// summary.error, summary.statistics, summary.szSkeletonSignature, summary.szMaterialFileHash, summary.szRenderAssetHash,
// summary.szCacheKey
```

`GoldSrcAssetConverterCLI` converts an input with the `.mdl` extension as a model, and takes `--glass-textures` and
`--no-glass` for it as for a map:

```text
GoldSrcAssetConverterCLI "D:/Half-Life/valve/models/scientist.mdl" -o out
GoldSrcAssetConverterCLI models/player/gign/gign.mdl -basedir "D:/Half-Life" -game cstrike -o out
GoldSrcAssetConverterCLI crowbar.mdl --source-model models/w_crowbar.mdl --scale 0.0254 -o out
```

A local file's source model path starts at its last `models` directory, whatever its case, or is given with
`--source-model`. With `-basedir` the input is the game path and the file is read through the game's search paths,
`_hd` directories included unless `-nohdmodels` is given. A model without textures takes them from `<model>T.mdl`
beside it, found whatever its case as the game's file system does; a missing one leaves the model untextured, and one
that exists but cannot be read, or is empty, fails the conversion. The material file `<model>_external.txt` beside the
model is found the same way: a missing or empty one sets nothing, and one that cannot be read fails the conversion. The
images it names are read through the game's search paths with `-basedir`, otherwise from the local game directory, the
directory holding the model's game path (the one before its `models` directory); a local model whose path does not end
with its game path, as `--source-model` may give, has none, and its images are missing. Map options are refused for
models.

### Cache key

`ComputeMDLCacheKey` takes the same request and returns an `MDLCacheKeySummary`: the error, diagnostics count,
versions, source digests and cache key `ConvertMDL` gives it, without building or writing the package. The output sink
is not used and may be null. It runs every step of the conversion up to the cache key: the request and the model are
checked, the texture model read and the material file's images read and decoded through the file reader, since the
files the key covers depend on which images decode (see "Material file"). It skips building the GLB and encoding its
images, which take most of a conversion.

A caller keeping converted packages, such as a cache of the engine, computes the key first and converts only when it
has no package under that key. A request that fails here fails `ConvertMDL` with the same error; one that passes can
still fail `ConvertMDL` on what only building the package finds, such as a vertex that is not finite in the bind pose,
or on its output sink. The key's diagnostics are those the conversion reports before it builds the package, in the
same order.

```cpp
request.pOutputSink = nullptr;

const auto key = pConverter->ComputeMDLCacheKey(request);
// key.error, key.szCacheKey, key.szSourceHash, key.szTextureModelHash, key.szMaterialFileHash
```

## Building and testing

`UtilGoldSrcAssetConverter.MDL` (`tests/MDLConverterTests.cpp`) builds its models in code with GoldSrcRenderCore's
`MakeTestMDL` and reads back the GLB the converter wrote, with its own GLB reader (`tests/GLBTestReader.h`):

- **Skinning oracle.** For 16 random poses, every triangle of every source mesh, skinned from the GLB's accessors,
  joints and inverse bind matrices, lands where GoldSrc draws it: positions within 1e-4, normals of their normal bone
  with a dot product of at least 0.99999, texel coordinates and bones as stored, in the swapped winding. The joint
  world matrices times their inverse bind matrices are checked against `Studio_Root` in the bind pose.
- Joint mapping, package paths and digests, scenes and bodyparts, materials, texture models, diagnostics, rejected
  requests and determinism.
- **Material file.** Flags, replacements at the sizes their replace scales give (TGA), normal maps (PNG), base
  specular, model, bone and shading records, parallax maps scaled for the families, images missing, in a format the
  converter does not decode, not decoding or truncated, the last request that loads, Latin-1 paths, the dependencies
  in the manifest and the cache key, a replace scale giving an unusable extent, a file with a syntax error and a
  request without file reader.
- **Encoded images.** PNG and TGA images made in code: format, levels, the error of every level as FreeImage decodes it
  and the digests of the files; the averages and coverage of mip levels; the images left out; encoding on several
  threads.
- **DDS images.** BC1, BC7 and BC6H files, with and without the extended header, built in code: the texels of the
  embedded images, the copies' blocks and formats, and the manifest's records; files cut in their mip levels or of a
  size that is no multiple of 4 give no copy, and one cut in its largest level does not decode.
- **Cache key without conversion.** For a model with textures of its own, a scaled one, one without textures with and
  without its texture model, and one with a material file and images, `ComputeMDLCacheKey` gives the conversion's
  cache key, digests and versions, reads the same files in the same order and reports the diagnostics the conversion
  reports before building the package; requests the conversion rejects early are rejected with the same error, and
  only the conversion needs an output sink.
- **Glass.** A texture on the list, whatever the case of its name and with its `.bmp`, becomes glass tinted by the
  square root of the average linear color of its image; the built-in list applies without one; a masked texture and a
  conversion without glass export none; the list is part of the cache key, whatever the order and case of its names;
  a list that is not valid fails the conversion and the cache key.
- **Packed textures.** The whole image offset to each column for the base color, normal, parallax and specular maps,
  coordinates normalized by the whole image, a material file's normal map over a packed texture, a column past the
  last one, and columns that do not divide the image.

`UtilGoldSrcAssetConverter.DLL` converts a model through the published interface and computes its cache key, and
`UtilGoldSrcAssetConverter.GLTFValidator` validates the GLBs the MDL tests write.
With the CLI and validator tests enabled, `UtilGoldSrcAssetConverter.StudioCLI` generates a model, converts it
through the CLI and reopens the manifest and GLB for the pose and material checks. It also exercises recovery
from a failed manifest write and rejection of a truncated payload.

## Limitations

These are left to later stages:

- Blender 4.3 and 4.5 can fail to import the two custom attributes when their importer iterates its set of
  attribute names in a different order from the arrays it allocated. The error reports dimensions 4 and 2.
  In the Linux Blender 4.5.17 Python module, starting Python with `PYTHONHASHSEED=3` allowed both the test
  model and a multi-mesh model to import with their armatures. This workaround depends on the Python build.

- Images of a material file in formats other than TGA, PNG, BMP, JPEG and DDS (KTX, WebP and the others FreeImage
  reads), and animated replacements, which the engine shows frame by frame.
- The material file's `studio_sequence` and `studio_lowerbody_control` entities, and animations, bone controllers,
  hitboxes and attachments, which the original MDL keeps providing.
