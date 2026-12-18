"""Recomputes casterDigest version 1 (docs/ShadowProxy.md, "What casts shadows" and "Staleness") of the world models the
shadow proxy tests write as <name>.world.json, from the document alone, and compares it with the digest the converter
computed for them, <name>.sha256. Fails when a digest differs or no world model is found.
"""

import argparse
import base64
import collections
import hashlib
import json
import pathlib
import struct
import sys

STOPPER_SURFACE_TYPES = {"sky", "skybox", "water"}
TRIGGER_TEXTURE = "aaatrigger"
STATIC_PROP = 0x1
MODE_TRIANGLES = 4
GEOMETRY_KINDS = ("surface", "sky", "water")
COMPONENT_COUNTS = {"SCALAR": 1, "VEC2": 2, "VEC3": 3}
COMPONENT_FORMATS = {5121: "B", 5123: "H", 5125: "I", 5126: "f"}
DEFAULT_ALPHA_CUTOFF = 0.5
OPAQUE_KIND = 0
MASKED_KIND = 1


def read_buffers(gltf):
    buffers = []

    for buffer in gltf["buffers"]:
        header, _, data = buffer["uri"].partition(",")
        assert header.endswith(";base64"), "the test world models embed their buffers"
        buffers.append(base64.b64decode(data))

    return buffers


def read_accessor(gltf, buffers, index):
    accessor = gltf["accessors"][index]
    view = gltf["bufferViews"][accessor["bufferView"]]
    count = COMPONENT_COUNTS[accessor["type"]]
    element = "<%d%s" % (count, COMPONENT_FORMATS[accessor["componentType"]])
    stride = view.get("byteStride", struct.calcsize(element))
    start = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
    data = buffers[view["buffer"]]

    values = []

    for i in range(accessor["count"]):
        values.extend(struct.unpack_from(element, data, start + i * stride))

    return values


def local_matrix(node):
    """The node's transform relative to its parent, 16 numbers column-major, as glTF defines it."""
    if "matrix" in node:
        return [float(value) for value in node["matrix"]]

    x, y, z, w = (float(value) for value in node.get("rotation", [0, 0, 0, 1]))
    scale = [float(value) for value in node.get("scale", [1, 1, 1])]
    translation = [float(value) for value in node.get("translation", [0, 0, 0])]

    columns = [
        [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)],
        [2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)],
        [2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)],
    ]

    matrix = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]

    for column in range(3):
        for row in range(3):
            matrix[column * 4 + row] = columns[column][row] * scale[column]

    matrix[12:15] = translation

    return matrix


def integer(value):
    if isinstance(value, bool):
        return None

    if isinstance(value, int):
        return value

    if isinstance(value, float) and value.is_integer():
        return int(value)

    return None


def goldsrc(item):
    return item.get("extras", {}).get("goldsrc", {}) if isinstance(item.get("extras"), dict) else {}


def caster_kind(gltf, primitive):
    """OPAQUE_KIND or MASKED_KIND for a caster primitive, None for one that casts nothing."""
    if primitive.get("mode", MODE_TRIANGLES) != MODE_TRIANGLES or "indices" not in primitive:
        return None

    if "material" not in primitive:
        return OPAQUE_KIND

    material = gltf["materials"][primitive["material"]]
    extras = goldsrc(material)
    original = extras.get("originalTextureName")

    if extras.get("surfaceType") in STOPPER_SURFACE_TYPES:
        return None

    if isinstance(original, str):
        trigger = original.lower() == TRIGGER_TEXTURE
    else:
        trigger = material.get("name", "").lower().startswith(TRIGGER_TEXTURE)

    if trigger or material.get("alphaMode") == "BLEND" or extras.get("occludesLights") is False:
        return None

    return MASKED_KIND if material.get("alphaMode") == "MASK" else OPAQUE_KIND


class Record:
    def __init__(self):
        self.data = bytearray()

    def uint32(self, value):
        self.data += struct.pack("<I", value)

    def float32s(self, values):
        self.data += struct.pack("<%df" % len(values), *values)

    def float64(self, value):
        self.data += struct.pack("<d", value)

    def string(self, text):
        encoded = text.encode("utf-8")
        self.uint32(len(encoded))
        self.data += encoded


def caster_digest(gltf):
    buffers = read_buffers(gltf)
    nodes = gltf["nodes"]
    models = goldsrc(gltf["asset"])["models"]
    model_meshes = [{kind: model["meshes"].get(kind) for kind in GEOMETRY_KINDS} for model in models]

    # Who shows each brush model: package-owned when every entity node showing it is a static prop of a unique name.
    name_counts = collections.Counter(node.get("name", "") for node in nodes)
    ownership = ["unreferenced"] * len(models)
    entity_models = [None] * len(nodes)

    for index, node in enumerate(nodes):
        model = integer(goldsrc(node).get("bspModelIndex"))

        if model is None:
            continue

        entity_models[index] = model if 0 <= model < len(models) else len(models)

        if not 0 < model < len(models):
            continue

        flags = integer(goldsrc(node).get("renderFlags"))
        name = node.get("name", "")
        package = flags is not None and flags >= 0 and bool(flags & STATIC_PROP) and bool(name) and name_counts[name] == 1
        ownership[model] = "package" if package and ownership[model] != "runtime" else "runtime"

    records = []

    def add_mesh(group, mesh, path):
        for index, primitive in enumerate(gltf["meshes"][mesh]["primitives"]):
            kind = caster_kind(gltf, primitive)

            if kind is None:
                continue

            record = Record()
            record.uint32(group)
            record.uint32(len(path))

            for node in path:
                record.string(nodes[node].get("name", ""))

                for element in local_matrix(nodes[node]):
                    record.float64(element)

            mesh_name = gltf["meshes"][mesh].get("name", "")
            record.string(mesh_name)
            record.uint32(index)
            record.uint32(kind)

            if kind == MASKED_KIND:
                material = gltf["materials"][primitive["material"]]
                record.string(material.get("name", ""))
                record.float64(float(material.get("alphaCutoff", DEFAULT_ALPHA_CUTOFF)))
                record.uint32(1 if material.get("doubleSided", False) else 0)

            positions = read_accessor(gltf, buffers, primitive["attributes"]["POSITION"])
            record.uint32(len(positions) // 3)
            record.float32s(positions)

            if kind == MASKED_KIND:
                texcoords = read_accessor(gltf, buffers, primitive["attributes"]["TEXCOORD_0"])
                record.uint32(len(texcoords) // 2)
                record.float32s(texcoords)

            indices = read_accessor(gltf, buffers, primitive["indices"])
            record.uint32(len(indices))
            record.data += struct.pack("<%dI" % len(indices), *indices)

            path_names = [nodes[node].get("name", "") for node in path]
            records.append(((group, path_names, mesh_name, index, len(records)), bytes(record.data)))

    # The static set: the world's surface mesh and the subtrees of package-owned entities, down from the scene's root.
    def visit(node, path, scope):
        path = path + [node]
        model = entity_models[node]

        if model == 0:
            scope = "world"
        elif model is not None:
            scope = "package" if model < len(models) and ownership[model] == "package" else "runtime"

        mesh = nodes[node].get("mesh")

        if mesh is not None and (mesh == model_meshes[0]["surface"] or scope == "package"):
            add_mesh(0, mesh, path)

        for child in nodes[node].get("children", []):
            visit(child, path, scope)

    scene = gltf["scenes"][gltf.get("scene", 0)]
    visit(scene["nodes"][0], [], "outside")

    # The runtime brush models, without a path.
    for model in range(1, len(models)):
        if ownership[model] != "package" and model_meshes[model]["surface"] is not None:
            add_mesh(model, model_meshes[model]["surface"], [])

    digest = hashlib.sha256()

    for _, data in sorted(records, key=lambda record: record[0]):
        digest.update(data)

    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", help="the directory the shadow proxy tests wrote the world models to")
    arguments = parser.parse_args()

    worlds = sorted(pathlib.Path(arguments.directory).glob("*.world.json"))

    if not worlds:
        print(f"no world models in {arguments.directory}", file=sys.stderr)
        return 1

    failures = 0

    for world in worlds:
        expected = world.with_name(world.name[: -len(".world.json")] + ".sha256").read_text().strip()
        actual = caster_digest(json.loads(world.read_text()))
        print(f"{world.name}: {'ok' if actual == expected else 'DIFFERS'} {actual}")
        failures += actual != expected

    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
