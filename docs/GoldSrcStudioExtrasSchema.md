# Studio `extras.goldsrc` and manifest schema

Studio extras schema version 3 (`MDLConversionSummary::extrasSchemaVersion`, `StudioExtrasSchemaVersion`) and studio
manifest schema version 1 (`StudioManifestSchemaVersion`), written by `ConvertMDL` (see
[MDLConversion.md](MDLConversion.md)). They are versioned apart from the BSP schema
([GoldSrcBSPExtrasSchema.md](GoldSrcBSPExtrasSchema.md)). Readers must check `schemaVersion` and ignore fields they do
not know; fields are only added within a version, never removed or reinterpreted. Changing a field's meaning raises the
version, and with it the cache key.

Version 3 requires both `TANGENT` and `_GOLDSRC_SMOOTH_NORMAL`. Regenerate earlier Studio packages from the MDL.

Version 2 normalizes `TEXCOORD_0` by `textures[].texcoordSize`, the size of the base color map a texture is drawn with,
where version 1 normalized it by the texture's own size; they differ for a material file's replacement. It also keeps a
`Packed_` texture's image whole, offsetting its maps to their columns (`texcoordOffset`), where version 1 had no packed
textures.

General rules:

- Vectors and matrices are in GoldSrc model coordinates and units (z up), below `Studio_Root`'s rotation and scale.
- Indices into glTF arrays (`nodes`, `meshes`, `materials`, `images`, `skins`, primitives) are integers. glTF extras
  cannot hold `null`, so an index of nothing is `-1` and a value that may be absent is left out. An empty list is `[]`.
- MDL indices (bones, bodyparts, submodels, meshes, textures, skin references) are the file's own indices.
- Strings are UTF-8. GoldSrc names are bytes: a name that is not valid UTF-8 is decoded as Latin-1 (each byte one code
  point), its record has `nameLatin1: true` and a `NonUTF8Text` diagnostic is reported.
- Standard glTF fields are authoritative for rendering in generic viewers; `extras.goldsrc` adds what glTF cannot
  express and never contradicts it.

## Manifest

`<directory>/<name>.manifest.json`, plain JSON beside the package directory. It is written after the render asset.

| Field | Type | Meaning |
| --- | --- | --- |
| `schemaVersion` | integer | `1` |
| `assetType` | string | `"studio"` |
| `sourceModel` | string | the source model path, `/` separators, case kept: `models/player.mdl` |
| `renderAsset` | string | the GLB relative to the manifest's directory: `player/player.glb` |
| `animationSource` | string | `"originalMDL"`: sequences come from the source model, by bone index |
| `coordinateSystem` | string | `"GoldSrc_Z_UP"` |
| `unitScale` | number | `scaleFactor`: `Studio_Root`'s scale, glTF units per GoldSrc unit |
| `skeletonSignature` | string | SHA-256 of `GoldSrcRender::SerializeMDLSkeletonSignature` (see below) |
| `sourceMDLSHA256` | string | SHA-256 of the main file |
| `sourceTextureMDLSHA256` | string or `null` | SHA-256 of the texture model, `null` without one |
| `materialFileSHA256` | string or `null` | SHA-256 of the material file `<model>_external.txt`, `null` without one |
| `materialDependencies` | object[] | every file the material file's images were looked up in, in the order asked for: `path` (game path, `/` separators), `pathLatin1` (present and `true` when `path` was decoded as Latin-1) and `sha256`, `null` for a file the reader did not have; `[]` without material file |
| `converterVersion` | integer | `StudioConverterVersion` |
| `studioExtrasSchemaVersion` | integer | `StudioExtrasSchemaVersion` of the render asset |
| `renderAssetSHA256` | string | SHA-256 of the render asset's bytes |
| `externalImages` | object[] | the DDS images beside the render asset (see "DDS images" in [MDLConversion.md](MDLConversion.md)): `path`, relative to the manifest's directory, and `sha256`; `[]` without any, absent before `converterVersion` 10 |
| `cacheKey` | string | the summary's `szCacheKey` |

Hashes are lowercase hex. A reader of the package checks, before using the render asset:

- `renderAssetSHA256` against the GLB: a mismatch is a render asset of another conversion, for example one replaced
  after the manifest was read.
- `sourceMDLSHA256` (and `sourceTextureMDLSHA256`) against the model it loads, or at least `skeletonSignature` against
  the loaded model's skeleton: the original MDL's animations drive the GLB's joints by bone index, so the skeletons
  must match.
- `materialFileSHA256` and `materialDependencies` against the material file and the files at those paths, to know
  whether the package's materials are current: a file that changed, appeared or went changes them.
- `schemaVersion`, `studioExtrasSchemaVersion` and `coordinateSystem` against what it supports.

The cache key is
`mdl:<sourceMDLSHA256>:<sourceTextureMDLSHA256 or none>:converter<converterVersion>:schema<studioExtrasSchemaVersion>:scale=<bits>:source=<path digest>:material=<materialFileSHA256 or none>:images=<dependencies digest>:glass=<glass key>`,
`<bits>` being the IEEE 754 bits of `scaleFactor` as 8 lowercase hex digits, `<path digest>` the SHA-256 of
`sourceModel`, which the GLB holds, and `<dependencies digest>` the SHA-256 of `materialDependencies`, each as the
decimal length of its path, `:`, its path, `:`, its `sha256` (empty for `null`), `!` when the converter
decodes its format but not the file, and `;`. `<glass key>` identifies the glass texture list, or that glass is
off.

### Skeleton signature

Version `MDLSkeletonSignatureVersion` (1) of the bytes, little endian: `uint32 version`, `uint32 bone count`, then for
each bone in file order its `uint32` name length, the name's bytes as the file stores them, its `int32` parent and the
IEEE 754 bits of its default position and rotation (`mstudiobone_t::value[0..5]`). Bone flags are not part of it.

## `asset.extras.goldsrc`

| Field | Type | Meaning |
| --- | --- | --- |
| `schemaVersion` | integer | `3` |
| `converterVersion` | integer | `StudioConverterVersion` |
| `assetType` | string | `"studio"` |
| `sourceFormat` | string | `"MDL10"` |
| `sourceModel` | string | as in the manifest |
| `coordinateSystem` | string | `"GoldSrc_Z_UP"` |
| `unitScale` | number | as in the manifest |
| `skinningProfile` | string | `"GoldSrcRigid"`: one joint per vertex with the whole weight (see below) |
| `sourceHash` | string | SHA-256 of the main file |
| `textureModelHash` | string | SHA-256 of the texture model; absent without one |
| `materialFile` | object | what the material file sets on the model; absent without one (see below) |
| `cacheKey` | string | as in the manifest |
| `modelFlags` | integer | `studiohdr_t::flags` of the main file |
| `scenes` | object | `default`: the scene of body value 0; `allVariants`: the scene of every submodel |
| `attributes` | object | `bones` (`"_GOLDSRC_BONES"`), `texelTexcoord` (`"_GOLDSRC_TEXEL_UV"`), `smoothNormal` (`"_GOLDSRC_SMOOTH_NORMAL"`) |
| `skeleton` | object | see below |
| `bodyParts` | object[] | every bodypart, in file order (see below) |
| `textures` | object[] | every texture of the texture header, in file order (see below) |
| `skinFamilies` | integer[][] | the skin table: per family, the texture index of each skin reference; empty without a table, as for a header without skin references |

The render asset's hash is not in the GLB, which cannot hold its own digest; it is in the manifest.

### `materialFile`

| Field | Type | Meaning |
| --- | --- | --- |
| `hash` | string | as the manifest's `materialFileSHA256` |
| `applied` | boolean | `false` for a file the engine ignores: a syntax error or values that are not finite; the fields below are then absent. A file without entities is applied and sets nothing |
| `extraModelFlags` | integer | the model flags the file adds to `modelFlags` (it cannot clear them), such as `MDLModelOutline` |
| `boneFlags` | integer[] | the flags of every bone, in file order, after the file's `studio_bone` entities (`bones[].flags` keeps the file's) |
| `shading` | object | the shading parameters the file sets, by their keys (`outline_size`, `rimlight_color`, see `GoldSrcRender::StudioShadingKeys`): arrays of their values, colors normalized to 0-1 |

### `skeleton`

| Field | Type | Meaning |
| --- | --- | --- |
| `signature` | string | as the manifest's `skeletonSignature` |
| `signatureVersion` | integer | `MDLSkeletonSignatureVersion` |
| `rootNode` | integer | the node `Studio_Root` |
| `skin` | integer | the skin every mesh node uses, `-1` for a model without bones |
| `bones` | object[] | every bone, in file order |

`bones[]`:

| Field | Type | Meaning |
| --- | --- | --- |
| `name` | string | the bone's name; also its node's name |
| `nameLatin1` | boolean | present and `true` when `name` was decoded as Latin-1 |
| `parent` | integer | the parent bone, `-1` for a root bone |
| `flags` | integer | `mstudiobone_t::flags` |
| `node` | integer | the bone's node |
| `joint` | integer | the bone's index in the skin's `joints` |

In versions 1 through 3 `joint` is the bone index. Readers map bones to joints through it rather than assuming so: the
animation of bone `i` drives joint `bones[i].joint`, and `JOINTS_0` holds joints, not bones.

### `bodyParts[]`

| Field | Type | Meaning |
| --- | --- | --- |
| `name`, `nameLatin1` | string, boolean | as for bones |
| `base` | integer | `mstudiobodyparts_t::base`, unchecked: the submodel of body value `body` is `(body / base) % submodelCount` |
| `submodels` | object[] | every submodel, in file order |

`submodels[]`:

| Field | Type | Meaning |
| --- | --- | --- |
| `name`, `nameLatin1` | string, boolean | as for bones |
| `mesh` | integer | the glTF mesh, `-1` for a submodel without triangles |
| `node` | integer | the mesh's node, `-1` without mesh |
| `primitives` | object[] | every mesh of the submodel, in file order: `sourceMesh` (its index in the submodel), `skinRef` (`mstudiomesh_t::skinref`) and `primitive` (its index in the glTF mesh, `-1` for a mesh without triangles); `outlineShell` is `true` for an outline shell, whose triangles are left out (see "Outline shells" in [MDLConversion.md](MDLConversion.md)), and absent otherwise |

The converter derives `sourceMesh` from the position in the submodel's ordered range of Core meshes. This keeps
the original numbering even when a mesh contributes no triangles. Empty submodels retain their slot with both
indices set to `-1`, so a body value still selects the same submodel.

A primitive's material is the texture skin family 0 gives its skin reference. Another family `f` draws the texture
`skinFamilies[f][skinRef]`; its material is the primitive's `KHR_materials_variants` mapping of variant `f`, which
scales the texture coordinates when that texture differs in size (see "Skin variants").

### `textures[]`

| Field | Type | Meaning |
| --- | --- | --- |
| `name`, `nameLatin1` | string, boolean | as for bones |
| `flags` | integer | `mstudiotexture_t::flags` |
| `width`, `height` | integer | size in texels |
| `material` | integer | the texture's material |
| `image` | integer | the texture's image |
| `texcoordSize` | number[2] | the size, in texels, by which `TEXCOORD_0` of the primitives drawing the texture's material is normalized: its base color map's (see MDLConversion.md, "Materials") |
| `remap` | object | present for a texture whose name declares player colors: `low`, `mid` and `high`, the palette entries as its name gives them (see `GoldSrcRender::ResolveMDLRemapTexture`), unclamped, and `mask`, the image of its remap mask; it recolors the texture's image, which a material file's replacement draws over |
| `materialFile` | object | present for a texture the material file names: `flags`, the texture's flags after the file's, `replaceScale` (`[0, 0]` without one), `baseSpecular` when set, and `images`, the images that loaded by their keys (`replacetexture`, `normaltexture`, `parallaxtexture`, `speculartexture`), each `path`, `pathLatin1` (present and `true` when `path` was decoded as Latin-1) and `image` |
| `packed` | object | present for a `Packed_` texture: `count`, the number of parts its name gives, and the columns of its `diffuse`, `normal`, `parallax` and `specular` images (`-1` for none), as the name gives them, possibly not below `count`. Its maps sample the whole base color image offset to their columns (see `texcoordOffset`) |

### Remap mask

A PNG image of one channel with the texture's size, rows from the top row as the texture's image's. Each texel holds
the color that remaps its palette entry:

| Value | Entries | Color |
| --- | --- | --- |
| `0` | the others | none |
| `1` | `low` to `mid` | the top color |
| `2` | `mid + 1` to `high`, when `high` is not 0 | the bottom color |

Entries outside the palette (0 to 255) are left out. The mask records what the name declares: whether a renderer
remaps the texture also depends on its limits, such as how many textures of a model GoldSrc's renderer remaps.

GoldSrc's `PaletteHueReplace` recolors a palette entry, here a texel's base color `(R, G, B)` in 0-255, for a player
color `c` in 0-255. With the hue `h = c * 360 / 255` degrees, `v = max(R, G, B) / 255` and `m = min(R, G, B) / 255`:

| Hue | Red | Green | Blue |
| --- | --- | --- | --- |
| `h < 60` | `v` | `m + h (v - m) / (120 - h)` | `m` |
| `60 <= h <= 120` | `m + (120 - h)(v - m) / h` | `v` | `m` |
| `120 < h < 180` | `m` | `v` | `m + (h - 120)(v - m) / (240 - h)` |
| `180 <= h <= 240` | `m` | `m + (240 - h)(v - m) / (h - 120)` | `v` |
| `240 < h < 300` | `m + (h - 240)(v - m) / (360 - h)` | `m` | `v` |
| `300 <= h` | `v` | `m` | `m + (360 - h)(v - m) / (h - 240)` |

Each channel is then multiplied by 255 and truncated toward zero. This is not the HSV hue rotation: a fully saturated
red texel with `c = 17` (24 degrees) becomes `(255, 63, 0)`, where HSV gives `(255, 102, 0)`. A black texel (`v = 0`)
has no defined result in GoldSrc; a reader keeps it black.

## Material extras

| Field | Type | Meaning |
| --- | --- | --- |
| `textureIndex` | integer | the index of the material's texture in `textures` |
| `flags` | integer | the texture's flags after the material file's, which the material is drawn with |
| `texcoordScale` | number[2] | present on the copy of a texture's material that a skin family draws at scaled texture coordinates (see "Skin variants"): the scale of s and t of its base color, also its `KHR_texture_transform` |
| `texcoordOffset` | number[2] | present when the base color samples a column of a `Packed_` texture other than the first: `column / count` and 0, added to the scaled coordinates, also its `KHR_texture_transform` |
| `baseSpecular` | number[2] | the material file's `base_specular`, when it sets one |
| `parallaxMap`, `specularMap` | object | the material's parallax and specular maps, which glTF has no slot for: `image`, `texcoordScale`, the scale of `TEXCOORD_0` that samples it, and `texcoordOffset`, added after the scale, the offset of its column of a `Packed_` texture, `[0, 0]` otherwise, and `ddsImage`, the external DDS image of the same texels, absent without one |
| `glass` | boolean | present and `true` on the material of a glass texture (see "Glass" in [MDLConversion.md](MDLConversion.md)): thin glass, `KHR_materials_transmission` and `KHR_materials_ior`, without maps |
| `glassTexture` | integer | present on a glass material: the glTF texture of the texture's base color map, which the material does not sample |
| `occludesLights` | boolean | present and `false` on a glass material: renderers leave it out of shadow rays |
| `chrome` | boolean | present and `true` on the metal of a chrome texture (see "Chrome" in [MDLConversion.md](MDLConversion.md)), whose `KHR_texture_transform` has a scale of 0 |
| `doubleSidedOcclusion` | boolean | present and `true` on a material that occludes light with both faces, though it shows only its front (see "Double-sided occlusion" in [MDLConversion.md](MDLConversion.md)) |

The image of `textures[].image` is embedded even when the material draws another, such as a replacement; with no
texture referencing it, glTF-Validator reports it as an `UNUSED_OBJECT` info, as it does the parallax and specular
maps.

## Skin variants

With more than one skin family, the document's `KHR_materials_variants` has a variant per family, in family order,
named `Skin<f>`. A primitive has a mapping for each family that draws it with another material than its own; the other
families keep the primitive's material. A family that draws no texture for the mesh keeps it too, and `skinFamilies`
tells that GoldSrc leaves the mesh out. `TEXCOORD_0` is normalized by the `texcoordSize` of the texture the first
drawing family draws: a family whose texture has another `texcoordSize` maps to a copy of its texture's material,
named `<texture>@<width>x<height>`, whose base color and normal textures have `KHR_texture_transform` with the scale
`(width / mapWidth, height / mapHeight)`, width and height being the normalizing size and mapWidth and mapHeight the
extent of each map. The metal of a chrome texture (`chrome`) keeps its scale of 0, and its copy has no `texcoordScale`.

## Vertex attributes and conventions

Use column vectors and multiply a child's local transform on the right of its parent's global transform.
For a joint with source bind matrix B and animated model-space matrix A, the point stored is B p. In the GLB
scene the skinned point is R A inverse(B) B p, where R is the rotation and scale on `Studio_Root`. An importer
working from scene-space joint matrices removes R once by left-multiplying by inverse(R). An importer using
GoldSrc bone matrices directly already has the correct basis and skips R. Apply the entity transform once for
model-space bones and omit it for bones already in world space. The identity mesh node contributes no transform.

- Positions and normals are in model coordinates of the bind pose (`B * p` and `rotation(B) * n` of their own bones).
  Inverse bind matrices are the inverses of the bones' bind matrices, column-major as glTF stores matrices; the joint
  matrix `GlobalBone * InverseBind` of a pose moves a vertex as GoldSrc's bone transform moves it in the bone's
  coordinates.
- `JOINTS_0` is `{joint, 0, 0, 0}` and `WEIGHTS_0` `{1, 0, 0, 0}` (`GoldSrcRigid`).
- `_GOLDSRC_BONES` (unsigned byte VEC4) is `{positionBone, normalBone, 0, 0}`, bone indices: GoldSrc moves a normal
  with its own bone, which may differ from its position's.
- `TANGENT` (float VEC4) holds a unit direction perpendicular to `NORMAL` and a sign of +1 or -1 shared by all
  corners of the triangle. The bitangent is `cross(NORMAL, TANGENT.xyz) * TANGENT.w`.
- `_GOLDSRC_SMOOTH_NORMAL` (float VEC3) holds a unit outline direction or zero when opposing directions cancel.
  Transform both it and the tangent into the normal bone's coordinates using its inverse bind rotation.
- `_GOLDSRC_TEXEL_UV` (float VEC2) is the texture coordinates in texels, as the file stores them. `TEXCOORD_0` is them
  divided by the `texcoordSize` of the texture of the first skin family that draws the mesh; a renderer that draws
  another family's texture divides `_GOLDSRC_TEXEL_UV` by that texture's `texcoordSize` instead.
- Triangles are wound counterclockwise for glTF: GoldSrc's triangle `(a, b, c)` is `(a, c, b)` in the index accessors.
