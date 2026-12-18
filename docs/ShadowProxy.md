# Shadow proxy

Status: this document is the contract of the shadow proxy of a converted map. From ConverterVersion 23 every map
conversion generates the proxy and its report and writes the manifest entry (see "Generation"), unless
`BSPConversionOptions::bExportShadowProxy` is off. From `UtilGoldSrcAssetConverterAPI_013`,
`IUtilGoldSrcAssetConverter::UpdateShadowProxy` and the command-line tool's `--shadow-proxy rebuild|adopt` carry out
"Rebuild and adopt".

A map's faces are the boundaries between empty and solid space, one sided and without thickness. The faces of brushes
against the sky or the outside of the map are removed when the map is compiled, so the outer side of a roof or of an
outer wall is often missing. A shadow map rendered from these faces lets the sun through where depth bias, filtering
or the size of a cascade's texels is larger than what the faces leave, and no bias or filter brings back an occluder
that is not there. The shadow proxy is separate geometry that only casts shadows: the opaque faces are thickened into
closed solids toward the inside of the map's brushes, and the masked faces (fences, grates) are kept as they are,
alpha tested. It is not drawn in views, path traced, baked into light probes, collided with, culled with the PVS or
decaled.

## Files

| File | Content |
| --- | --- |
| `<resource>/<resource>.shadow.glb` | the generated proxy |
| `<resource>/<resource>.shadow.edited.glb` | a proxy corrected by hand and adopted (see "Rebuild and adopt") |
| `<resource>/<resource>.shadow.generated.glb` | a new proxy that `rebuild` leaves beside an edited one whose casters changed |
| `<resource>/<resource>.shadow.report.json` | what the generator could not decide by itself, for a person to check |

The paths are relative to the manifest's directory, like every path of the world package (see "Render manifest" in
[BSPConversion.md](BSPConversion.md)). The manifest's `shadowProxy` entry names the proxy in use; the other files are
not read by renderers.

## Manifest entry

```json
"shadowProxy": {
  "schemaVersion": 1,
  "model": "c1a0/c1a0.shadow.glb",
  "origin": "generated",
  "worldModel": { "sha256": "<SHA-256 of c1a0/c1a0.glb>", "buffers": [] },
  "proxySha256": "<SHA-256 of c1a0/c1a0.shadow.glb>",
  "casterDigest": { "version": 1, "sha256": "<digest of the world's casters>" },
  "generator": "UtilGoldSrcAssetConverter shadowproxy 3",
  "parameters": { "thickness": 8, "chunkSize": 1024 }
}
```

| Key | Read by | Meaning |
| --- | --- | --- |
| `schemaVersion` | renderers, tools | the schema of this entry and of the proxy document, 1 |
| `model` | renderers, tools | the proxy's path; it is not in `models`, and no graph node names it |
| `origin` | renderers, tools | `"generated"` or `"edited"`; renderers only report it |
| `worldModel.sha256` | renderers, tools | the SHA-256 of the world model's file (the model of the graph's world node) when the entry was written |
| `worldModel.buffers` | renderers, tools | for each buffer of the world model whose `uri` is not a `data:` URI, in buffer order: `uri` as the glTF writes it and `sha256` of the file it names (relative to the glTF file); empty for a GLB that keeps its buffer in its binary chunk |
| `proxySha256` | tools | the SHA-256 of the proxy's file when it was generated or adopted; restamping (see "Rebuild and adopt") keeps it, so that a proxy edited in place stays recognized as edited |
| `casterDigest` | tools | the digest of the world's casters when the entry was written (see "Staleness") |
| `generator` | nobody | the generator that wrote the proxy, for people |
| `parameters` | `rebuild` | the generator's parameters: `thickness` and `chunkSize` in GoldSrc units, which `rebuild` keeps unless it is given others |

Digests are 64 hexadecimal digits, written in lowercase and compared ignoring case. The manifest keeps schema 2: a
reader that does not know `shadowProxy` ignores it, and scene loaders such as the RTXPT path tracer never load the
proxy, because it is neither in `models` nor in `graph`.

A renderer uses the proxy only when the entry and the proxy are valid and current; otherwise it reports why once and
casts shadows from the world's own geometry, the same as without the entry. It never rejects the package for the
proxy:

- no `shadowProxy`: the world's geometry, nothing reported;
- `schemaVersion` other than 1, a `model` that is not a path, an unknown `origin` or `worldModel` without its digests:
  not used;
- the proxy file missing, outside the package directory, unreadable or not a valid proxy (see "The proxy document"):
  not used;
- the world model's file or one of the listed buffers no longer has its digest, or the world model has buffers the
  entry does not list: not used, the proxy is stale (see "Staleness").

## The proxy document

The proxy is a GLB that references no other file. Its default scene has one root node, `BSP_Root`, whose children are
the groups:

```text
BSP_Root                      the world model's root transform
├── ShadowProxy_Static        GoldSrc coordinates of the map
│   ├── chunk meshes
│   └── ...
└── ShadowProxy_Model_12      GoldSrc coordinates of BSP model 12
```

- `BSP_Root` has the world model's root transform, `(x, y, z) → (x, z, -y) × unitScale` with the manifest's
  `unitScale` (see "Coordinates" in [BSPConversion.md](BSPConversion.md)), given as TRS or as `matrix`: no element of
  its matrix differs from that transform's by more than 1e-5 × `unitScale`. Loaded together, the proxy and the world
  model line up.
- `ShadowProxy_Static` holds the static set (see "What casts shadows") in the map's GoldSrc coordinates.
- `ShadowProxy_Model_<N>` holds the casters of the runtime brush model `N` (decimal, no leading zeros, `N ≥ 1`) in the
  coordinates of that model, the space of the world model's `Model_<N>_Geometry` mesh. A renderer places it with the
  transform of each entity showing the model, every frame. A brush model without a group casts with its own geometry.
- A group name appears at most once. A primitive's coordinates are its node's: the product of the transforms from the
  group node (included) down to the node with the mesh. Nodes outside the groups may exist (an editor adds cameras or
  lights) but carry no mesh.
- Every primitive is `TRIANGLES`, indexed with at least one whole triangle, with a `POSITION` accessor of float `VEC3`
  whose positions are finite and lie within its `min` and `max`, as glTF requires: a renderer uses them as the
  primitive's bounds. The static set is split into chunks of about `chunkSize` units, so that a light's view culls
  them.
- An opaque caster has no material, or a material whose `alphaMode` is `OPAQUE`. Its other attributes are ignored.
  The generator writes opaque casters without a material.
- A masked caster has a material whose `alphaMode` is `MASK` and a float `VEC2` `TEXCOORD_0` accessor, finite, with an
  element for each position. The material's name is the
  name of exactly one material of the world model: a renderer takes that material's base color texture, with its
  texture transform, and the proxy material's `alphaCutoff` and `doubleSided`. The proxy embeds no texture; textures
  of proxy materials are ignored.
- `ShadowProxy_Static` is required, since the proxy replaces the static set as a whole; a brush model's group is not.
  A `BLEND` material, a primitive of another mode, a missing static group, a repeated group, a mesh outside the groups
  or one without primitives, or a scene more than 256 nodes deep (`BSP_Root` included) makes the proxy invalid.

## What casts shadows

The casters are defined on the converter's output, through `extras.goldsrc` (see
[GoldSrcBSPExtrasSchema.md](GoldSrcBSPExtrasSchema.md)). They are what the proxy replaces, and what the generator and
`casterDigest` read:

- The static set: the primitives of the world's surface mesh (`models[]` entry 0, `meshes.surface`) and of the
  subtrees of package-owned entities. An inline entity is package-owned when its `renderFlags` has `STATIC_PROP` and
  its node name is unique, and every entity showing its brush model is package-owned too; its subtree ends at nested
  entity nodes.
- The runtime brush models: for every other brush model `N ≥ 1`, the primitives of its surface mesh
  (`models[]` entry `N`, `meshes.surface`).
- Left out: primitives whose material's `surfaceType` is `sky`, `skybox` or `water`; trigger primitives, whose
  material's `originalTextureName` is `aaatrigger` ignoring case or, without that field, whose material name starts
  with `aaatrigger`; `BLEND` primitives; primitives whose material's `occludesLights` is `false`, the faces of a brush
  that holds a point light, which shadow no light (generator 3); primitives without indices or of a mode other than `TRIANGLES`. Studio models
  and point entities are not covered: they cast with their own geometry.
- A primitive is masked when its material's `alphaMode` is `MASK`, opaque otherwise.

## Generation

The converter generates the proxy from the world model's file as it wrote it, read back the way any tool reads it, so
that a proxy generated during a conversion and one `rebuild` generates later from the same file are the same bytes.
`thickness` (`BSPConversionOptions::shadowProxyThickness`, default 8, above 0) and `chunkSize`
(`shadowProxyChunkSize`, default 1024, at least 1) are in GoldSrc units. Each group is generated on its own, in its
own coordinates:

1. The group's triangles: its casters (see "What casts shadows"), and the faces that bound its solid without casting,
   the primitives of sky, sky box and water (for the static set, those of the world's sky and water meshes and those
   among its casters' meshes; for a brush model, those of its own meshes), but for the shells of water volumes
   (`waterVolumeShell`), which lie behind the solid they close the water against. Zero-area triangles are dropped. A
   triangle under a mirroring transform (one whose 3x3 part has a negative determinant) has its last two corners
   swapped, so that it still faces where it did.
2. Polygons: an opaque caster's triangles are cut into BSP faces by the primitive's face records (`face`,
   `firstIndex`, `indexCount`, see `faceRecordFields` in [GoldSrcBSPExtrasSchema.md](GoldSrcBSPExtrasSchema.md)); a
   primitive whose records do not all place whole triangles inside its indices, or place a triangle twice, and a
   triangle no record places, give one polygon per triangle. A polygon's normal is the sum of its triangles' normals, and its centroid is weighted by
   area.
3. Depth: a ray from the centroid of each of the polygon's triangles goes backward along the normal, starting 1/64
   unit away, and meets the group's other triangles (casters, masked or opaque, and bounding faces alike); the
   polygon's depth is the nearest meeting, at most `thickness`.
4. Decision: a polygon that shares an edge with a masked triangle is kept one-sided, so that the fence or grate and
   the face it is set into still meet; a polygon whose depth is below 1/8 unit is kept one-sided too (thin); the
   others are thickened by their depth.
5. Solids: thickened polygons that share an edge, lie in one plane (their normals' dot product at least 1 − 1e-6)
   and have depths within 1/64 unit of each other form one patch, whose depth is the smallest of theirs. Each polygon
   gives its front, its back (the front moved back along the patch's normal by the patch's depth, wound the other
   way) and a wall on each of its edges that the patch has more often in that direction than in the other (an edge two
   of its faces share has none; one that three faces share has the one the third needs), so that a patch is one
   closed solid and a hole in it stays open.
6. Masked casters are copied as they are, with their `TEXCOORD_0`; their material is the world material's name,
   `MASK`, its `alphaCutoff`, and `doubleSided`, whatever the world material says, as both sides of a fence cast.
7. Chunks: every polygon and masked triangle of the static set goes to the cell `floor(centroid / chunkSize)` of its
   centroid, each axis kept to the 32-bit range, and each cell that has triangles is the chunk
   `ShadowProxy_Static_<x>_<y>_<z>`, in increasing cell order. A brush model's group is a single mesh. Positions are
   written once per distinct position (and texture coordinates), with 32-bit indices.

A polygon is reported as flipped when, from its centroid, its front first meets the back of another oriented face (an
opaque polygon, or a bounding face whose material is neither double-sided nor a water volume's, with a
`KHR_materials_volume` `thicknessFactor` above 0, which has water behind it; at 0, the extension's default, the
material is thin-walled) and its back first meets the front of one: it
faces into solid with the space it should face behind it, so its winding is wrong for its side. A polygon covered by
an entity's brush meets that brush's back in front of it too, but has solid behind it, and is not reported. Faces a
ray meets within a millionth of a unit of each other are met together, at the nearest of their distances, and of
those it meets a front first, so that of two faces back to back in one plane the one facing the ray counts. A
flipped polygon is thickened all the same, as its depth was measured.

The generator rejects a world model whose casters it cannot read whole: a scene that is not a tree of at most 256
levels, a node or primitive naming a mesh or material the document does not have, a caster's position or texture
coordinate that is not finite, or a transform that takes a position beyond the float range. During a conversion
this is `InternalError`, as the converter never writes such a world model.

## Report

`<resource>/<resource>.shadow.report.json` lists what a person should check. It is written beside every generated
proxy and read by no renderer; the same world model, parameters and hull (see `hullCheck`) give the same report
bytes, without times or paths.

```json
{
  "schemaVersion": 2,
  "generator": "UtilGoldSrcAssetConverter shadowproxy 3",
  "parameters": { "thickness": 8, "chunkSize": 1024 },
  "casterDigest": { "version": 1, "sha256": "<digest of the world's casters>" },
  "statistics": {
    "opaquePrimitives": 0, "maskedPrimitives": 0, "polygons": 0, "thickenedPolygons": 0,
    "maskAdjacentPolygons": 0, "thinPolygons": 0, "flippedPolygons": 0,
    "opaqueTriangles": 0, "maskedTriangles": 0, "staticChunks": 0, "brushModelGroups": 0
  },
  "flippedNormals": [ { "group": 0, "face": 812, "material": "c1a0_wall", "position": [0, 0, 0], "normal": [0, 0, 1] } ],
  "maskAdjacentFaces": [],
  "thinFaces": [ { "group": 0, "face": 77, "position": [0, 0, 0], "normal": [0, 0, 1], "thickness": 0.0625 } ],
  "hullCheck": {
    "source": "worldModel", "checkedPolygons": 0, "uncheckedPolygons": 0, "nonSolidPolygons": 0,
    "nonSolidFaces": [ { "group": 0, "face": 639, "material": "c1a0_floor", "position": [0, 0, 0], "normal": [0, 0, 1],
                         "thickness": 8, "sample": [0, 0, -4], "contents": -1 } ]
  }
}
```

- `statistics` counts the casters read, the polygons by decision, the triangles written (`opaqueTriangles` includes
  backs and walls) and the groups.
- `flippedNormals`, `maskAdjacentFaces` and `thinFaces` hold the polygons that face into solid, were kept beside a
  masked caster, or were kept thin, at most 1000 each, in group and polygon order; the statistics count them all.
  Each entry has the group, the BSP face (absent for a polygon without a face record), the world material's name
  (absent without a material), the centroid and the normal in the group's coordinates, and for a thin face the depth
  measured.
- `hullCheck` checks the thickened solids against the map's hull 0, the BSP tree GoldSrc traces points through: a
  solid stands for the wall behind a face, so it should lie in solid space, and one that does not casts a shadow
  where no wall is (a face whose solid comes out of a thin wall, a face wound the wrong way, geometry moved away from
  where the BSP has it). The solid of each thickened polygon is sampled below the center of each of its triangles in
  turn, at half and at 7/8 of its patch's depth, in the coordinates of the BSP model it comes from: the world's
  surface and a brush model's group are in them already, and a package-owned entity of the static set is taken back
  into them by the inverse of its entity node's transform; nodes below the entity node are not undone. A sample's
  contents are those of the leaf the model's tree takes it to, as GoldSrc's `SV_HullPointContents` finds it in float:
  at each node the distance in front of the plane (the coordinate on the axis of an axial plane, the dot product with
  the normal of another, less the plane's distance) goes to `children[1]` when below 0 and to `children[0]`
  otherwise, so a point on the plane is in front of it. The first sample whose contents are not solid (-2) reports
  the polygon, with its patch's depth, that sample in the group's coordinates and its contents.
  - `source` names the hull: `worldModel`, the spatial data the world model embeds (`extras.goldsrc.spatialData`, see
    [GoldSrcBSPExtrasSchema.md](GoldSrcBSPExtrasSchema.md)), its collision data with the roots of every model, else
    its visibility data with the world's root only; `bsp`, the map's BSP, which only a conversion has, when the world
    model has neither that can be used; `none` otherwise (a `rebuild` of a world model without spatial data).
  - `problem` says why spatial data the world model has cannot be used, also when the hull comes from other data:
    another `encoding` or `formatVersion`, a lump whose `byteLength`, `recordBytes`, `count` and buffer view do not
    agree, a model named twice, a plane that is not finite, or a node that names a record the data does not have or
    is below itself.
  - `checkedPolygons` counts the thickened polygons sampled and `uncheckedPolygons` the others, of a model the hull
    has no tree for (the brush models, with visibility data only) or all of them without a hull; the two add up to
    `thickenedPolygons`. `nonSolidPolygons` counts those reported, and `nonSolidFaces` holds at most 1000 of them.

  As the world model's data comes first, a `rebuild` writes the report the conversion wrote, unless the conversion
  fell back to the BSP: the report depends on the world model, the parameters and the hull it was checked against.

## Replacement

- The static set is replaced as a whole: with a proxy in use, the static set casts the proxy's opaque and masked
  casters of `ShadowProxy_Static`; without one, the world's own opaque and masked primitives. Neither draws twice and
  neither leaves anything out.
- A runtime brush model with a group casts the group instead of its surface primitives; one without casts its own,
  but for the primitives whose material's `occludesLights` is `false`, which a renderer leaves out of its own casters
  as the proxy does: a runtime model holding a point light has no group.
- When a renderer finds anything wrong with the entry or the proxy, it uses none of the proxy.
- Only shadow casting changes. Views, path tracing, light probe bakes, collision, the PVS and decals keep the world's
  own geometry.

## Staleness

Renderers and tools check different things:

- A renderer hashes the world model's file and the buffers the entry lists (they are hashed once per package version)
  and uses the proxy only when every digest still matches. Any change of those bytes makes the proxy stale, even one
  that does not move a caster; `rebuild` stamps it again.
- The tools decide whether a change moved a caster with `casterDigest`, so that `rebuild` neither throws away a
  correction made by hand nor keeps a proxy whose casters moved.
- `proxySha256` tells the tools whether the proxy was edited after the entry was written.

`casterDigest` version 1 is the SHA-256 of one record per caster primitive of the world model, sorted by group (the
static set, then the brush models by number), then by the names of the nodes on the primitive's path, its mesh name
and its primitive index, with document order breaking ties. Integers are little-endian `uint32`, real numbers
little-endian IEEE 754 `float64` unless noted, and a string is its UTF-8 byte count as `uint32` followed by the bytes.
A record is:

1. the group: 0 for the static set, `N` for brush model `N`;
2. the path: the number of nodes, then for each node from the scene's root node down to the node with the mesh, its
   name and its local transform as 16 `float64` in column-major order (from `matrix`, or from `translation`,
   `rotation` and `scale`); no nodes for a brush model's group, which the entity places at run time;
3. the mesh name and the primitive index;
4. the kind, 0 for opaque and 1 for masked; for a masked primitive, the material name, `alphaCutoff` (0.5 when
   absent, as glTF defines) and `doubleSided` as `uint32`;
5. the positions: their count, then `x`, `y`, `z` of each as `float32`;
6. for a masked primitive, the texture coordinates of `TEXCOORD_0`: their count, then `u`, `v` of each as `float32`;
7. the indices: their count, then each as `uint32`.

Nothing else is covered: textures, colors and other material factors, normals, lightmaps, lights and the other
extras can change without changing the digest, and so can the order of nodes or meshes in the document.

## Rebuild and adopt

Both commands work on a converted package, through its manifest, and leave the world model alone. The world model is
the model of the manifest's single graph node whose `role` is `"world"`, at the top of `graph` or nested in
`children`; it is read with the buffers it keeps in other files (a `.gltf` exported with a separate `.bin`), and
without its images. A buffer's `uri` has its percent escapes decoded, and nothing else (`+` stays `+`); resolved
relative to the world model, it must stay in the package: no empty, `.` or `..` component, `\`, `:` or null
character. A manifest that cannot be read, no world node or more than one, a world model or buffer that is missing,
or a document tinygltf reads only by leaving out one of its primitives, fails with `InvalidPackage` and writes
nothing.

The previous entry is the manifest's `shadowProxy` before the command:

- none: there is no proxy to keep;
- an entry that is not valid (another `schemaVersion`, a `model` that is not a path of the package, an unknown
  `origin`), one whose proxy cannot be read, or the entry of a previous manifest that cannot be parsed: it cannot be
  used, which is reported (`UnusableShadowProxyEntry`), and there is no proxy to keep;
- `origin` `"generated"` and the proxy still has `proxySha256`: a generated proxy, which is replaced;
- `origin` `"edited"`, or a proxy that no longer has `proxySha256`: an edited proxy, which is kept.

`rebuild` generates a proxy from the world model as it is now, with the parameters given, else those of the previous
entry, else the conversion's defaults, and applies the rules:

- a generated proxy at `<resource>.shadow.glb`, or no proxy to keep and no file there: the proxy goes to
  `<resource>.shadow.glb`, its report beside it, and the manifest gets its entry;
- no proxy to keep, or a generated proxy elsewhere, and a file at `<resource>.shadow.glb`: nothing says that file is
  not an edit, so the command fails (`InvalidPackage`) and replaces nothing. Delete the file to generate the proxy
  again, or rename it to `<resource>.shadow.edited.glb` and adopt it;
- an edited proxy whose entry has no `casterDigest` of the current version: whether its casters moved cannot be told,
  and the command fails (`InvalidPackage`); adopt the proxy again;
- an edited proxy whose `casterDigest` (same version and digest) is the new proxy's: only `worldModel` is written again,
  in the manifest; the proxy is kept and the renderer uses it again;
- an edited proxy whose casters moved: the new proxy goes to `<resource>.shadow.generated.glb` with the report, and the
  manifest keeps the edited proxy's entry, reported (`StaleShadowProxy`); the renderer finds the edited proxy stale
  until a person merges the two and adopts the result. An edited proxy that is itself
  `<resource>.shadow.generated.glb` or the report, in any letter case, fails the command (`InvalidPackage`) rather than
  be replaced.

The manifest is written last, as JSON indented by two spaces, as a conversion writes it. The command-line tool keeps
the files of a command until it has succeeded, then writes them in that order, each beside its path and renamed over
it, and only inside the manifest's directory once links are resolved; a command that fails writes nothing. Should a
write fail after the proxy is replaced, the manifest still names the previous proxy's digest and the next `rebuild`
takes the new file for an edit: delete it and rebuild.

`adopt` reads `<resource>.shadow.edited.glb` beside the world model and checks it against "The proxy document" and the
world model: a GLB that references no other file and that tinygltf reads without leaving out a primitive, the single
root `BSP_Root` with the world model's root transform for the manifest's `unitScale`, the group `ShadowProxy_Static`
and groups `ShadowProxy_Model_<N>` of runtime brush models, each once, meshes only under the groups and none without
primitives, a scene at most 256 nodes deep, primitives of whole indexed triangles with a float `POSITION` whose
positions are finite, within `min` and `max`, and finite still in the group's coordinates, and materials that are
none, `OPAQUE`, or `MASK` with a finite float `TEXCOORD_0` for each position and the name of exactly one world
material. A name with Blender's `.001` suffix is reported as such. Any problem fails the command
(`InvalidShadowProxy`) and names what is wrong. Edges of a group's opaque casters that a triangle bounds and none bounds
the other way, between positions with the same coordinates, are reported for a person to check (`OpenShadowProxyEdges`,
information): the faces the generator keeps one-sided have them too. How often an edge occurs does not matter, so the
faces where the solids of a thin brush coincide, which Blender merges on import, do not open it. A valid proxy gets an
entry with `origin` `"edited"`, its `proxySha256`, the world model's digests and `casterDigest`, and the `generator`
and `parameters` of the previous entry, which name the proxy the edit started from.

A conversion writes the manifest again, and depends on nothing but its request. The command-line tool holds back the
proxy, the report and the manifest a conversion writes, at the paths the converter gives them for the map's resource
name, and passes them to `UpdateShadowProxy`'s `Reconcile`, which applies the `rebuild` rules to them against the
package's previous manifest before writing them, so that converting a map again does not drop a correction made by
hand. Without a previous manifest, or with one that cannot be parsed, a file at `<resource>.shadow.glb` is not
replaced and the conversion fails after writing the world model. `Reconcile` refuses a converted manifest without a
world model, and a converted entry whose proxy or report the request does not give, or whose `proxySha256` is not the
given proxy's. A conversion without a proxy writes its manifest without an entry, and reports an edited proxy it no
longer names.
