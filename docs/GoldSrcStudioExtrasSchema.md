# Studio `extras.goldsrc` and manifest schema

Studio extras schema version 1 (`MDLConversionSummary::extrasSchemaVersion`, `StudioExtrasSchemaVersion`) and studio
manifest schema version 1 (`StudioManifestSchemaVersion`), written by `ConvertMDL` (see
[MDLConversion.md](MDLConversion.md)). They are versioned apart from the BSP schema
([GoldSrcBSPExtrasSchema.md](GoldSrcBSPExtrasSchema.md)). Readers must check `schemaVersion` and ignore fields they do
not know; fields are only added within a version, never removed or reinterpreted. Changing a field's meaning raises the
version, and with it the cache key.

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
| `converterVersion` | integer | `StudioConverterVersion` |
| `studioExtrasSchemaVersion` | integer | `StudioExtrasSchemaVersion` of the render asset |
| `renderAssetSHA256` | string | SHA-256 of the render asset's bytes |
| `cacheKey` | string | the summary's `szCacheKey` |

Hashes are lowercase hex. A reader of the package checks, before using the render asset:

- `renderAssetSHA256` against the GLB: a mismatch is a render asset of another conversion, for example one replaced
  after the manifest was read.
- `sourceMDLSHA256` (and `sourceTextureMDLSHA256`) against the model it loads, or at least `skeletonSignature` against
  the loaded model's skeleton: the original MDL's animations drive the GLB's joints by bone index, so the skeletons
  must match.
- `schemaVersion`, `studioExtrasSchemaVersion` and `coordinateSystem` against what it supports.

The cache key is
`mdl:<sourceMDLSHA256>:<sourceTextureMDLSHA256 or none>:converter<converterVersion>:schema<studioExtrasSchemaVersion>:scale=<bits>:source=<path digest>`,
`<bits>` being the IEEE 754 bits of `scaleFactor` as 8 lowercase hex digits and `<path digest>` the SHA-256 of
`sourceModel`, which the GLB holds.

### Skeleton signature

Version `MDLSkeletonSignatureVersion` (1) of the bytes, little endian: `uint32 version`, `uint32 bone count`, then for
each bone in file order its `uint32` name length, the name's bytes as the file stores them, its `int32` parent and the
IEEE 754 bits of its default position and rotation (`mstudiobone_t::value[0..5]`). Bone flags are not part of it.

## `asset.extras.goldsrc`

| Field | Type | Meaning |
| --- | --- | --- |
| `schemaVersion` | integer | `1` |
| `converterVersion` | integer | `StudioConverterVersion` |
| `assetType` | string | `"studio"` |
| `sourceFormat` | string | `"MDL10"` |
| `sourceModel` | string | as in the manifest |
| `coordinateSystem` | string | `"GoldSrc_Z_UP"` |
| `unitScale` | number | as in the manifest |
| `skinningProfile` | string | `"GoldSrcRigid"`: one joint per vertex with the whole weight (see below) |
| `sourceHash` | string | SHA-256 of the main file |
| `textureModelHash` | string | SHA-256 of the texture model; absent without one |
| `cacheKey` | string | as in the manifest |
| `modelFlags` | integer | `studiohdr_t::flags` of the main file |
| `scenes` | object | `default`: the scene of body value 0; `allVariants`: the scene of every submodel |
| `attributes` | object | names of the custom attributes: `bones` (`"_GOLDSRC_BONES"`), `texelTexcoord` (`"_GOLDSRC_TEXEL_UV"`) |
| `skeleton` | object | see below |
| `bodyParts` | object[] | every bodypart, in file order (see below) |
| `textures` | object[] | every texture of the texture header, in file order (see below) |
| `skinFamilies` | integer[][] | the skin table: per family, the texture index of each skin reference; empty without a table, as for a header without skin references |

The render asset's hash is not in the GLB, which cannot hold its own digest; it is in the manifest.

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

In version 1 `joint` is the bone index. Readers map bones to joints through it rather than assuming so: the animation
of bone `i` drives joint `bones[i].joint`, and `JOINTS_0` holds joints, not bones.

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
| `primitives` | object[] | every mesh of the submodel, in file order: `sourceMesh` (its index in the submodel), `skinRef` (`mstudiomesh_t::skinref`) and `primitive` (its index in the glTF mesh, `-1` for a mesh without triangles) |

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
| `remap` | object | present for a texture whose name declares player colors: `low`, `mid` and `high`, the palette entries as its name gives them (see `GoldSrcRender::ResolveMDLRemapTexture`), unclamped, and `mask`, the image of its remap mask |

### Remap mask

A PNG image of one channel with the texture's size, rows from the top row as the base color image's. Each texel holds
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

`materials[].extras.goldsrc.textureIndex`: the index of the material's texture in `textures`.
`materials[].extras.goldsrc.texcoordScale`: present on the copy of a texture's material that a skin family draws at
scaled texture coordinates (see "Skin variants"): the scale of s and t, also the material's `KHR_texture_transform`.

## Skin variants

With more than one skin family, the document's `KHR_materials_variants` has a variant per family, in family order,
named `Skin<f>`. A primitive has a mapping for each family that draws it with another material than its own; the other
families keep the primitive's material. A family that draws no texture for the mesh keeps it too, and `skinFamilies`
tells that GoldSrc leaves the mesh out. `TEXCOORD_0` is normalized by the size of the texture the first drawing family draws: a family whose texture
differs in size maps to a copy of its texture's material whose base color texture has `KHR_texture_transform` with the
scale `(width / drawnWidth, height / drawnHeight)`, width and height being the normalizing texture's.

## Vertex attributes and conventions

- Positions and normals are in model coordinates of the bind pose (`B * p` and `rotation(B) * n` of their own bones).
  Inverse bind matrices are the inverses of the bones' bind matrices, column-major as glTF stores matrices; the joint
  matrix `GlobalBone * InverseBind` of a pose moves a vertex as GoldSrc's bone transform moves it in the bone's
  coordinates.
- `JOINTS_0` is `{joint, 0, 0, 0}` and `WEIGHTS_0` `{1, 0, 0, 0}` (`GoldSrcRigid`).
- `_GOLDSRC_BONES` (unsigned byte VEC4) is `{positionBone, normalBone, 0, 0}`, bone indices: GoldSrc moves a normal
  with its own bone, which may differ from its position's.
- `_GOLDSRC_TEXEL_UV` (float VEC2) is the texture coordinates in texels, as the file stores them. `TEXCOORD_0` is them
  divided by the size of the texture of the first skin family that draws the mesh; a renderer that draws another
  family's texture of another size divides `_GOLDSRC_TEXEL_UV` by that size instead.
- Triangles are wound counterclockwise for glTF: GoldSrc's triangle `(a, b, c)` is `(a, c, b)` in the index accessors.
