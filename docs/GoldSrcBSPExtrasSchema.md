# `extras.goldsrc` schema

Version 22 (`BSPConversionSummary::extrasSchemaVersion`). Every object the converter annotates carries its GoldSrc data
in `extras.goldsrc`, with a `schemaVersion` field. Readers must check `schemaVersion` and ignore fields they do not
know; fields are only added within a version, never removed or reinterpreted. Changing a field's meaning raises the
version, and with it the cache key (see `BSPConversionSummary::szCacheKey`).

Version 22 gives `liquidType` `"slime"` to thin water of slime contents under a name that tells no liquid, and to
liquids whose name holds `blood` or `nukage`, in water volumes of water contents too (HLND2T/HLND2T-DiligentGraphics#3116).

Version 21 divides the texture coordinates of the materials with `turbulent` `true` by 64 instead of `textureSize`
(HLND2T/HLND2T-DiligentGraphics#3109).

Version 20 gives `liquidType` `"lava"` to thin water whose contents and texture colour are those of lava, under a name
that tells no liquid, neither lava nor slime (HLND2T/HLND2T-DiligentGraphics#3108).

Version 19 leaves `liquidTexture` and `waterRipple` out of the materials of lava (HLND2T/HLND2T-DiligentGraphics#3105),
which is opaque and has its texture as its base colour, and lava is in no `waterVolumes` (see "Material extras").

Version 18 leaves `liquidTexture` out of the materials of transmissive slime (HLND2T/HLND2T-DiligentGraphics#3088), whose
base colour is now that texture (see "Material extras").

Version 17 adds `meshes.glass` of `models[]`, the glass of a model that has other surfaces too, which was in
`meshes.surface` before (HLND2T/HLND2T-DiligentGraphics#3022; see "`models[]`"), and the `geometryKind` `"glass"` of its
primitives.

Version 16 adds to `animation` of the materials the emission of each frame (HLND2T/HLND2T-DiligentGraphics#3030) and,
for randomly tiling textures, the whole sequence (HLND2T/HLND2T-DiligentGraphics#3029; see "Material extras").

Version 15 adds the surfaces a list of the request makes mirrors or water (HLND2T/HLND2T-DiligentGraphics#2797):
`mirror` of their materials, and water materials whose `turbulent` is `false` (see "Material extras").

Version 14 adds `waterRipple` to the materials of transmissive liquids (#2547), which also read the converter's
built-in water normal map as their `normalTexture` (see "Material extras").

Version 13 adds `angleUsage: "cleared"` for the classes whose spawn clears their angles unused (`func_wall`,
`func_wall_toggle`, `func_monsterclip`, `func_illusionary`), whose nodes never rotate, whatever their other keys;
version 12 called them `"rotation"` and rotated those that were no static prop (#2524). It also adds
`angleUsage: "yawCleared"` for `func_breakable` and a `func_pushable` with the `SF_PUSH_BREAKABLE` spawn flag (128),
whose spawn clears the yaw: their nodes turn by the pitch and roll only, where version 12 turned them by the yaw too.

Version 12 writes `omittedWaterFaces` of `models[]` again, for the brush models shown only by static props, whose
water carries no `waterPlaneDistance` (see `BSPConversion.md`, "Water of brush entities").

Version 11 keeps every thin water face of a brush model (#2523): `waterPlaneDistance` of their materials (see
"Material extras") replaces `omittedWaterFaces` of `models[]`, which version 11 no longer writes.

Version 10 added the glass of translucent brush entities (#2514): `glass`, `glassAmount` and `glassTexture` of
their materials (see "Material extras").

Version 9 added the water a brush entity draws only with `gl_watersides` or never (#2520):
`omittedWaterFaces` of `models[]` (see "`models[]`") and `waterSide` of the materials of the side faces (see "Material
extras").

Version 8 added the brush entities that hold point lights (#2495): `occludesLights` and `enclosedLights` of their
nodes (see "Node extras: entities") and `occludesLights` of their materials (see "Material extras").

Version 7 added the water volumes: `waterVolumes` of `models[]` (see "`models[].waterVolumes[]`"), `waterVolume`
and `waterVolumeShell` of their primitives (see "Primitive extras") and `waterVolume` of their materials (see "Material
extras").

Version 6 added `liquidTexture` to the materials of transmissive liquids, whose base colour is white (see "Material
extras").

Version 5 added optional `forwardPlus.cutoffLux` to point-light child nodes, an automatic range policy independent
of standard glTF light definitions and node scale. Missing values inherit the renderer's global setting.

Version 4 added `angularSize` to directional light children: the sun's full angular diameter in degrees.

Version 3 added the extras of light children (see "Node extras: light children").

Version 2 changed `sky`: it is also present for a map with a sky texture and no `skyname` key, whose `skyname` is then
`desert`, and its `faceTextures` are the images of the sky the engine loads, which may be `desert`'s (`imageSkyname`).
It added the sky box (`box`, `environmentMap`) and the sky box materials (`surfaceType: "skybox"`).

General rules:

- Vectors are `[x, y, z]` arrays in GoldSrc coordinates and units (z up), before the root node's rotation and scale.
- Indices into glTF arrays (`textures`, `meshes`, `bufferViews`) are integers; `-1` means none.
- BSP indices (faces, texinfos, miptex slots, models, entities) are the file's own indices.
- Strings are UTF-8. GoldSrc text is bytes: text that is not valid UTF-8 is decoded as Latin-1 (each byte one code
  point) and marked where the schema says so.
- Standard glTF fields are authoritative for rendering in generic viewers; `extras.goldsrc` adds what glTF cannot
  express and never contradicts it.

## `asset.extras.goldsrc`

| Field | Type | Meaning |
| --- | --- | --- |
| `schemaVersion` | integer | the version of this schema |
| `converterVersion` | integer | `ConverterVersion` of the converter that wrote the file |
| `assetType` | string | `"BSP"` |
| `sourceFormat` | string | the layout: `"BSP30"`, `"BSP30_BlueShift"` (entity and plane lumps swapped) or `"BSP30_SvEngine"` (Sven Co-op's extents and water bounds) |
| `coordinateSystem` | string | `"GoldSrc_Z_UP"`: the coordinates below the root node |
| `unitScale` | number | the root node's uniform scale, glTF units per GoldSrc unit (`scaleFactor`, default 1) |
| `resourceName` | string | base name of the output files |
| `sourcePath` | string | the request's `sourcePath`, when given; metadata only |
| `faceRecordFields` | string[] | column names of the face records of primitives (see below) |
| `worldspawnEntity` | integer | entity index of the worldspawn, `-1` when the lump has none |
| `entityCount` | integer | number of entities in the lump; entity indices are `0 … entityCount-1` |
| `models` | object[] | one entry per BSP model, by model index (see below) |
| `texInfos` | `[miptex, flags][]` | every texinfo of the file: its miptex slot and its flags (`1` is `TEX_SPECIAL`) |
| `lightmaps` | object | lightmap atlases (see below) |
| `sky` | object | present when the worldspawn has a `skyname` key or the map has a sky texture (see below) |
| `spatialData` | object | present only when visibility or collision data is embedded (see below) |
| `sourceHash` | string | SHA-256 (lowercase hex) of the BSP file |
| `textureHash` | string | SHA-256 of every resolved image, in resolution order |

### `models[]`

| Field | Type | Meaning |
| --- | --- | --- |
| `index` | integer | model index; 0 is the world |
| `mins`, `maxs` | vector | the model's bounds from `dmodel_t` |
| `origin` | vector | `dmodel_t.origin`, written by compilers for origin brushes; not applied (entities are placed by their `origin` key, as the engine does) |
| `firstFace`, `faceCount` | integer | the model's face range |
| `entities` | integer[] | indices of the entities whose node shows the model; empty for an unreferenced submodel |
| `meshes` | object | `{"surface": m, "sky": m, "water": m, "glass": m}`, glTF mesh indices or `-1`. `glass` (from version 17) is the glass of a model that has other surfaces too; the glass of a model of glass alone is in `surface`. Meshes of an unreferenced submodel are outside the scene |
| `degenerateFaces` | integer[] | faces with no area: fewer than 3 edges, or (ConverterVersion 22) collinear corners; omitted when empty |
| `unexportedFaces` | integer[] | faces that are neither drawn, water nor sky; omitted when empty |
| `omittedSkyFaces` | integer[] | sky faces left out by `bPreserveSkyGeometry = false`; omitted when empty |
| `omittedWaterFaces` | integer[] | thin water faces of a brush model at or below the bottom of its entities' bounds where they rest, which GoldSrc does not draw there: in versions 9 and 10 of any brush model, from version 12 of a model shown only by static props (see `BSPConversion.md`, "Water of brush entities"); omitted when empty |
| `waterVolumes` | object[] | the water volumes with bodies in the model, in `id` order (see below); omitted when empty |

With `bPreserveSurfaceMetadata`, every face of the model's range is in exactly one of: a face record of one of its
meshes, `degenerateFaces`, `unexportedFaces`, `omittedSkyFaces`, `omittedWaterFaces`, the `omittedFaces` of one of its
`waterVolumes`.
Without it the primitives have no face records, and the lists alone account for the faces left out.

### `models[].waterVolumes[]`

The part of a water volume in the model (see "Water volumes" in [BSPConversion.md](BSPConversion.md)): a group of
connected bodies of one liquid, which may have bodies in several models (a pool and a `func_water` in it), drawn with
one material. Coordinates are the model's: a brush entity's volume moves with its node. An entity that may move has
no volume.

| Field | Type | Meaning |
| --- | --- | --- |
| `id` | integer | the volume, the same in every model with bodies of it; the asset's volumes are numbered 0 to their count minus 1, within the asset, not across conversions |
| `contents` | integer | the bodies' liquid contents: `-3` water (water currents included) or `-4` slime; before version 19 also `-5` lava, which is no volume since |
| `liquidType` | string | `"water"` or `"slime"` by `contents`, and since version 22 `"slime"` too when the name of its texture tells slime, blood or nukage; before version 19 also `"lava"` |
| `material` | integer | the glTF material of the volume's surface and shell |
| `surfacePrimitive` | integer | the primitive of the model's water mesh holding the bodies' surface: the triangles on their water faces, with the faces' records and texture coordinates; `-1` when the bodies have none here |
| `shellPrimitive` | integer | the primitive of the model's water mesh holding the rest of the bodies' boundary, pushed behind the solid (`waterVolumeShell`); `-1` when water faces cover all of it |
| `mins`, `maxs` | vector | the bounds of the bodies' surface and shell |
| `omittedFaces` | integer[] | water faces the volume replaces that no face record holds: those of the bodies' surfaces facing into the water, which the compile tools mirror and the volume's surface serves, and those on no surface that lie on the bodies' boundary with solid, sky or other water, such as a `func_water`'s sides against a wall |
| `cells` | object[] | the bodies' convex cells: `leaf`, the hull 0 leaf, and `planes`, `[x, y, z, dist]` of each plane of the leaf's BSP path with its unit normal facing out of the cell; a point within the model's bounds lies in the cell when it is not in front of any plane (`dot(normal, point) <= dist`) and in the volume when it lies in one of its cells |

### `lightmaps`

| Field | Type | Meaning |
| --- | --- | --- |
| `present` | boolean | whether lightmaps are exported; when false only `fullbright` follows |
| `fullbright` | boolean | the file has no lighting at all: GoldSrc draws every surface fully bright |
| `texCoord` | integer | `1`: lightmapped primitives store atlas coordinates in `TEXCOORD_1` |
| `encoding` | string | `"rgb8"`: the BSP's 8-bit samples, before lightstyle scaling, gamma and overbright |
| `pageSize` | integer | `128`: luxels per side of a `BuildBSPWorld` lightmap page |
| `pageCount` | integer | number of pages |
| `atlasColumns`, `atlasRows` | integer | grid of pages in the atlas; page `p` is at column `p % atlasColumns`, row `p / atlasColumns` |
| `atlasSize` | `[width, height]` | atlas size in luxels |
| `layers` | `{layer, texture}[]` | one RGB atlas per exported lightstyle layer (0–3), as a glTF texture index; all layers share the layout and `TEXCOORD_1` |
| `luxelSize` | integer | `16`: texture-space units per luxel |

A face's lightmap is `Σ layers[k] × lightstyle(style_k)` over the face's styles (face record `style0`–`style3`, `255`
for none), as the engine combines them. Without `bPreserveLightstyles` only layer 0 is exported and `style1`–`style3`
are written as 255. The lightmap textures are referenced only from here: standard glTF materials do not use them.

### `sky`

| Field | Type | Meaning |
| --- | --- | --- |
| `skyname` | string | the worldspawn `skyname`, `"desert"` (`sv_skyname`'s default) without one |
| `faceOrder` | string[] | `["rt", "bk", "lf", "ft", "up", "dn"]`: the image name suffixes, in the engine's order |
| `imageSkyname` | string | the sky whose images were looked up last: `skyname`, or `"desert"` when no face of `skyname` was resolved; only for a map with a sky texture and a resolver |
| `faceTextures` | integer[6] | glTF texture of each face of `imageSkyname` in `faceOrder`, `-1` when unresolved (the engine draws it black); only with `imageSkyname` |
| `box` | object | `{node, mesh, halfExtent}`: the `Sky_Box` node and mesh, and the distance of its faces from the map's origin in GoldSrc units; only when the sky box geometry is exported (`bExportSkyBoxGeometry`) |
| `environmentMap` | string | the sky's cube map, relative to the asset's directory; only when it is exported (`bExportSkyEnvironmentMap`). Converter versions before 13 wrote it only with `box` |

The engine loads a sky box only for a map with a texture named `sky*`; without one only `skyname` and `faceOrder` are
present. The sky geometry itself is in the models' `sky` meshes. The `Sky_Box` mesh has one primitive per face in
`faceOrder`, without primitive extras.

### `spatialData`

Present only with `bEmbedBSPVisibilityData` or `bEmbedBSPCollisionData`. Lumps are stored as the BSP stores them
(little-endian BSP30 records) in buffer views; a lump used by both kinds is stored once.

A lump description is `{"byteLength": n, "recordBytes": r, "count": n / r, "bufferView": v}`; `recordBytes` and `count`
are absent for byte data (the visibility rows), and `bufferView` is absent for an empty lump (glTF buffer views cannot
be empty).

`visibility`:

| Field | Type | Meaning |
| --- | --- | --- |
| `present` | boolean | `true` |
| `encoding` | string | `"goldsrc-bsp30"` |
| `formatVersion` | integer | `1` |
| `rootNode` | integer | the world's hull 0 head node |
| `visibleLeafCount` | integer | `dmodel_t.visleafs` of the world: leaves 1 … n have PVS rows of `(n + 7) / 8` bytes decompressed |
| `lumps` | object | `planes` (20 bytes), `nodes` (24), `leaves` (28), `markSurfaces` (2), `visibility` (bytes) |
| `byteLength` | integer | bytes of the lumps referenced |

To query: walk `nodes` from `rootNode` with `planes` to the point's leaf; its `visofs` points into `visibility`
(GoldSrc run-length coding: a zero byte is followed by the count of zero bytes); set bits name visible leaves, whose
`firstmarksurface`/`nummarksurfaces` select face indices in `markSurfaces`.

`collision`:

| Field | Type | Meaning |
| --- | --- | --- |
| `present` | boolean | `true` |
| `encoding` | string | `"goldsrc-bsp30"` |
| `formatVersion` | integer | `1` |
| `lumps` | object | `planes` (20 bytes), `clipNodes` (8), `nodes` (24), `leaves` (28) |
| `hulls` | object[4] | `{index, mins, maxs, tree}`: hull 0 (point, `tree: "nodes"`), 1 (standing, ±16 ±16 ±36), 2 (large, ±32), 3 (crouching, ±16 ±16 ±18), hulls 1–3 using `tree: "clipNodes"` |
| `models` | object[] | `{index, headNodes[4], mins, maxs, origin}` per model: the root of each hull's tree |
| `byteLength` | integer | bytes of the lumps referenced |

Hull 0 descends `nodes` to `leaves` (their `contents`); hulls 1–3 descend `clipNodes`, whose negative children are
contents. A model is collided in its entity's space, as the engine transforms the trace.

## Node extras: entities

The worldspawn's node (`BSP_World`) and the node of every brush and point entity carry:

| Field | Type | Meaning |
| --- | --- | --- |
| `schemaVersion` | integer | the version of this schema |
| `entityIndex` | integer | the entity's index in the lump: its stable identity (node names are not) |
| `renderFlags` | integer | rendering ownership bits; `STATIC_PROP = 0x1` makes this inline entity subtree package-owned, independent of runtime entities; zero or absent keeps runtime ownership |
| `classname` | string | the `classname` value (last occurrence), `""` when absent |
| `originalModelString` | string | the `model` value, when present |
| `modelKind` | string | `"inline"` (`*N`, valid model), `"external"` (a file such as `.mdl`/`.spr`), `"invalid"` (`*N` out of range or malformed), `"none"` |
| `bspModelIndex` | integer | the inline model shown (0 for the worldspawn), else `-1` |
| `originalOrigin` | vector | the `origin` key as parsed, when present |
| `originalAngles` | vector | `pitch yaw roll` from `angles`/`angle` as the engine parses them, when present |
| `angleUsage` | string | `"rotation"`: the node's rotation applies the angles; `"moveDirection"`: the class uses them as a movement direction (doors, buttons, plats, conveyors, water, triggers) and the node has no rotation; `"cleared"` (version 13): the class's spawn clears them unused (`func_wall`, `func_wall_toggle`, `func_monsterclip`, `func_illusionary`) and the node has no rotation; `"yawCleared"` (version 13): the class's spawn clears the yaw (`func_breakable`, `func_pushable` with `SF_PUSH_BREAKABLE`) and the node's rotation applies the pitch and roll only |
| `render` | object | `rendermode`, `renderamt`, `renderfx` (integers, as `atoi`) and `rendercolor` (`[r, g, b]`), those present; omitted when none |
| `keyvalues` | array | every pair in file order, duplicates and unknown keys included: `[key, value]`, or `[key, value, "latin1"]` when the pair was not UTF-8; omitted without `bPreserveEntityKeyValues` |
| `occludesLights` | boolean | `false` for a brush entity whose model holds a point light (see below), or is shown by another entity whose model holds one: its geometry shadows no light; absent otherwise |
| `enclosedLights` | integer[] | the `entityIndex` of each exported point or spot light whose origin lies in solid of this entity's model, in lump order; absent when there is none |

Without worldspawn, `BSP_World` carries `{schemaVersion, entityIndex: -1, bspModelIndex: 0}`.

ConverterVersion 15 adds this field within schema 3 as `render_flags`; ConverterVersion 16 renames it `renderFlags`, like
the other fields, and readers ignore `render_flags`. It is independent of GoldSrc `spawnflags` and is written even
without raw key values. The converter defaults `func_wall` and `func_illusionary` inline entities to `STATIC_PROP` only
without a non-empty `targetname` or `globalname`, and with `rendermode`, `renderfx`, `effects`, `frame` and `spawnflags`
zero or absent. Malformed values keep runtime ownership. If a submodel has both static and runtime references, all its
references remain runtime-owned, with a diagnostic. Other entities have zero flags. Readers ignore unknown bits.
Static props retain their original metadata; their nodes have no rotation, as for every `func_wall` and
`func_illusionary` (`angleUsage: "cleared"`). Package renderers retain the marked subtree and suppress runtime instances of the same
submodel. The flag does not change game logic or collision. Old packages without it need reconversion for this behavior.

GoldSrc's light compilers only let the world (model 0) shadow a light, so maps put light entities inside the brush that
draws their lamp, as de_dust2 puts its lamps inside `func_illusionary` boxes. A renderer that traces the light's shadow
rays through every model would find the lamp in the way of every ray. The converter checks every inline entity but the
worldspawn, brush water entities (a liquid `skin`, whose liquid lets light through) and brush entities the game never
draws (the `trigger_*` classes, Counter-Strike's `func_buyzone`, `func_bomb_target`, `func_hostage_rescue`,
`func_escapezone`, `func_vip_safetyzone`, `func_rain` and `func_snow`, `func_ladder`, and any entity whose model's faces
all have the `aaatrigger` texture, ignoring case) against the point lights it exports (`light` entities, see "Node extras: light children"), when the options keep both brush entities and point
lights: an entity holds a light when the light's origin, taken into the model's coordinates by the inverse of the
node's transform, lies in solid contents of the model's hull 0 tree, as the engine finds the contents of a point. The
model then gets materials of its own, which say `occludesLights: false` (see "Material extras"), so that the world's
faces of the same texture keep shadowing; and every entity showing the model says so too. Each entity whose
`enclosedLights` is not empty is one `PointLightEnclosed` Info diagnostic; the other entities showing its model are
not reported. A model whose hull 0 tree cannot be used (a cycle) holds nothing, as for the water volumes.

The node's TRS is the entity transform in GoldSrc coordinates: translation = origin, rotation = the engine's
`R_GetEntityTransform` rotation (yaw about z, pitch about y, roll about x) for `angleUsage: "rotation"`, and the
same rotation with a yaw of 0 for `angleUsage: "yawCleared"`. Brush entity
nodes show their model through child nodes named `Model_<n>_<Geometry|Sky|Water|Glass>` that reference the model's shared
meshes; point entity nodes have no mesh.

## Node extras: light children

The `<entity-node-name>_PointLight` child of a `light` entity, the `<entity-node-name>_SpotLight` child of a
`light_spot` entity (ConverterVersion 35 and later) and the `<entity-node-name>_DirectionalLight` child of the
converted `light_environment` (see `BSPConversion.md`) carry:

| Field | Type | Meaning |
| --- | --- | --- |
| `schemaVersion` | integer | the version of this schema |
| `lightStyle` | integer | the entity's `style` as `atoi` reads it, 0 to 255; `0` when absent or out of range |
| `targetname` | string | the entity's `targetname`, when it has a non-empty one |
| `angularSize` | number | directional light children only: full sun angular diameter in degrees, finite in `[0, 180]`; default `2`, configurable through `environmentLightAngularSizeDegrees` / `--environment-light-angular-size`. Zero requests the hard-shadow limit |
| `forwardPlus.cutoffLux` | number | optional point-light policy, finite in `[1e-6, 1e6]`, exported from `_forwardplus_cutoff_lux`; maximum RGB channel illuminance-equivalent cutoff, not photopic luminance. Missing/invalid values inherit the renderer's global policy. An explicit standard glTF `range` takes precedence |

The glTF light is the light at lightstyle value `m` (264, normal brightness). Scale its intensity by
`lightstyle(lightStyle) / 264`, the factor GoldSrc gives the lightmap layer of that style: `qcsg` writes the style it
gives each targetname (32 and up, one per name) into `style`, so a switch the game toggles turns these lights off
(`a`, 0) and on (`m`), and styles 1–12 animate as the engine's preset patterns. The child carries no entity identity;
its parent's `entityIndex` is the entity.

Consumers that support `angularSize` spread the same illuminance over the sun disk, independently of node scale.
It is custom metadata: standard `KHR_lights_punctual` has no angular-size field, so generic viewers may ignore it.
Assets converted before schema 4 have no value; consumers retain their previous default (0.53 degrees in RTXPT).

## Primitive extras

| Field | Type | Meaning |
| --- | --- | --- |
| `schemaVersion` | integer | the version of this schema |
| `bspModelIndex` | integer | the model the primitive belongs to |
| `geometryKind` | string | `"surface"`, `"sky"`, `"water"` or `"glass"`, the key of the primitive's mesh in `meshes` |
| `faceCount` | integer | number of faces in the primitive |
| `waterVolume` | integer | the `id` of the water volume whose surface or shell the primitive holds; absent otherwise |
| `waterVolumeShell` | boolean | `true` for a water volume's shell, which has no faces; absent otherwise |
| `faces` | array[] | one record per face in file order, columns named by the asset's `faceRecordFields`; omitted without `bPreserveSurfaceMetadata` |

Face record columns:

| Column | Meaning |
| --- | --- |
| `face` | BSP face index |
| `firstIndex`, `indexCount` | the face's triangles in the primitive's index accessor; since ConverterVersion 22 without the triangles that have no area, so possibly fewer than the polygon's corners minus two |
| `texInfo` | the face's texinfo |
| `sourceSurface` | `BSPWorld` surface (surface kind) or water surface (water kind) index; `-1` for sky |
| `lightmapPage`, `lightmapX`, `lightmapY` | page and luxel position of the face's lightmap block (0 when unlit) |
| `lightmapWidth`, `lightmapHeight` | the block's size in luxels (`extents / 16 + 1`; 0 when unlit) |
| `style0` … `style3` | the face's lightstyles, `255` for none |
| `lightOffset` | the face's byte offset in the lighting lump, `-1` for none |
| `textureMinS`, `textureMinT` | `texturemins` of `CalcSurfaceExtents`: the lightmap's origin in texture space |

## Material extras

| Field | Type | Meaning |
| --- | --- | --- |
| `schemaVersion` | integer | the version of this schema |
| `miptexIndex` | integer | the miptex slot of the faces, `-1` without texture lump |
| `originalTextureName` | string | the miptex name as the engine reads it (with the `~` rule applied) |
| `storedTextureName` | string | the name as stored in the file, when it differs |
| `textureSize` | `[width, height]` | the miptex header's size: the texture coordinate scale, but for materials with `turbulent` `true`, whose texture coordinates are texels divided by 64 on both axes since version 21 |
| `embedded` | boolean | the BSP holds the miptex pixels |
| `surfaceType` | string | `"regular"`, `"sky"` or `"water"`; `"skybox"` for the `Sky_Box` faces (see below) |
| `isGoldSrcSky` | boolean | sky material: the runtime draws the sky box there (the material is a placeholder colour) |
| `placeholder` | boolean | the base colour is a placeholder, not the texture (sky) |
| `liquidType` | string | water: `"water"`, `"slime"` or `"lava"`. By the texture's name: the compilers' convention (`*slime`, …), and since version 19 `"lava"` for any name that holds `lava`, in any case (`!PRXLAVA`). Since version 20 also `"lava"` for water whose name tells no liquid, with lava contents and the colour of lava (see `BSPConversion.md`, "Materials and textures"), so that one texture may have materials of two liquids. Since version 22 also `"slime"` for a name that holds `blood` or `nukage`, in any case, and for thin water whose name tells no liquid, with slime contents. A water volume's is the `liquidType` of its entry in `waterVolumes` |
| `waterVolume` | integer | a water volume's material: the volume's `id`; absent otherwise |
| `turbulent` | boolean | water: GoldSrc warps the texture; `false` for the faces a surface material list makes water (see `BSPConversion.md`, "Surface materials"), whose face records have no `sourceSurface` |
| `mirror` | boolean | `true` for the faces a surface material list makes a mirror, a smooth metal; absent otherwise |
| `waterSide` | boolean | `true` for the thin water faces of a brush model whose plane is not horizontal, which GoldSrc draws only with `gl_watersides` (see `BSPConversion.md`, "Water of brush entities"); absent otherwise |
| `waterPlaneDistance` | number | the thin water faces of a brush model not shown only by static props: the distance of their plane as the file stores it, in GoldSrc units of the model's space; a renderer leaves them out of an entity whose bounds' bottom where it is drawn, plus a unit, is at least this (see `BSPConversion.md`, "Water of brush entities"); absent for other faces |
| `liquidTexture` | integer | transmissive water (a transmission extension): the glTF texture of the miptex, which the base colour leaves out because transmission is tinted by it; absent when the liquid is opaque, its texture is missing or, from version 18, it is slime, or from version 19 lava, whose base colour is the texture |
| `waterRipple` | object | transmissive liquids (a transmission extension), unless the options turn ripples off: `{scrollVelocities: [[u, v], ...]}`, the velocity of each layer of the material's `normalTexture` (the built-in water normal map) in its texture coordinates per second; a renderer samples the normal map once per layer, each offset by its velocity times the scene time, and averages them (see `BSPConversion.md`, "Water ripples"); absent otherwise |
| `occludesLights` | boolean | `false` for the faces of a model that holds a point light (see "Node extras: entities") and for glass: a renderer leaves them out of shadow rays, and the shadow proxy leaves them out of its casters; absent otherwise, when the faces shadow lights |
| `glass` | boolean | `true` for the glass faces of a translucent brush model (see `BSPConversion.md`, "Glass"), a glass material of transmission and IOR extensions, thin or, with `KHR_materials_volume`, a volume (since ConverterVersion 44); absent otherwise |
| `glassAmount` | integer | glass: the largest `renderamt` of the entities showing the model, 1 to 255, which tints the glass: thin glass at each face, a volume by both together |
| `glassTexture` | integer | glass: the glTF texture of the miptex, which the base colour leaves out because transmission is tinted by it; absent when the texture is missing |
| `lightmapped` | boolean | the faces have a lightmap (`TEXCOORD_1`) |
| `alphaTest` | boolean | `{` texture: palette index 255 is transparent (`alphaMode: MASK`) |
| `missingTexture` | boolean | no image was resolved: the base colour is a magenta placeholder |
| `texSpecial` | boolean | surfaces: the texinfo has `TEX_SPECIAL` (drawn unlit and tiled) |
| `scroll` | object | `{width, tiled: true}`: the surface scrolls with its entity (`scroll*` textures and `TEX_SPECIAL` faces), wrapping at `width` texels |
| `displayedMiptexIndex` | integer | the slot of the frame shown at time 0 when it differs from `miptexIndex` (animations) |
| `animation` | object | animated textures (see below) |
| `detail` | object | `{scale: [s, t], assetId, texture}`: the detail texture of the slot, `texture` a glTF texture or `-1` |

The materials of the `Sky_Box` faces carry `schemaVersion`, `surfaceType: "skybox"`, `skyFace` (the face's suffix
in `sky.faceOrder`) and `missingTexture` (the face has no image and is black); none of the fields above apply.

`animation`:

| Field | Type | Meaning |
| --- | --- | --- |
| `framesPerSecond` | number | the engine's texture animation rate |
| `randomTiling` | boolean | `-` prefix: each surface shows one frame of the sequence, picked by its place, which does not change with time |
| `frames`, `frameTextures` | integer[] | the sequence of the texture as miptex slots and glTF textures (`-1` unresolved); with `randomTiling` only the frame the faces pick |
| `alternateFrames`, `alternateFrameTextures` | integer[] | the other sequence, `+a`…`+j` for `+0`…`+9`, an entity's `frame` toggles to; the same as `frames` without one |
| `sequenceFrames`, `sequenceFrameTextures` | integer[] | with `randomTiling` only: the whole sequence of the texture, through which Sven Co-op's `EF_FRAMEANIMTEXTURES` steps |
| `sequenceFrame` | integer | with `randomTiling` only: the index in `sequenceFrames` of the texture itself, `miptexIndex`, from which the steps count |
| `frameEmissions`, `alternateFrameEmissions`, `sequenceFrameEmissions` | number[3][] | for each frame of the lists above, the linear RGB emission the material has while it shows the frame: `emissiveFactor` times `emissiveStrength`, multiplied by the frame's texture; zeros for a frame that is no texture light, and for every frame of glass |

The material's own `emissiveFactor` and `emissiveTexture` are those of the frame shown at time 0. A lamp whose `+a` frame
is dark emits no light while an entity shows that frame.

## Reading the asset at runtime

- Locate entities by `extras.goldsrc.entityIndex`, not by node name or order.
- Place nodes in GoldSrc space by ignoring `BSP_Root`'s rotation and scale, or work in glTF space with them.
- Render lightmaps from `asset.extras.goldsrc.lightmaps.layers` and `TEXCOORD_1`, weighting by the face records'
  styles, and scale the lights of light children by their `lightStyle` the same way; render the sky box from `sky` (its cube map, or its images) where `isGoldSrcSky` materials are, leaving the
  `Sky_Box` node out; animate water and textures from the material extras.
- Use `spatialData` only when present; otherwise read PVS and collision from the original BSP.
