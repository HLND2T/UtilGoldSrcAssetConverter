"""Exercise the real CLI and reopen a generated Studio package through the CPU oracle."""
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

DDS_SIZE = 4
BC1_RED = 0xF800
BC1_BLUE = 0x001F


def convert(source, output, *options, success=True):
    result = subprocess.run([cli, source, "-o", output, *options], capture_output=True)
    if result.returncode != (0 if success else 1):
        raise RuntimeError(f"{result.args}: {result.returncode} {result.stderr!r}")


def package(manifest):
    data = json.loads(manifest.read_bytes())
    payload = (manifest.parent / data["renderAsset"]).read_bytes()
    if hashlib.sha256(payload).hexdigest() != data["renderAssetSHA256"]:
        raise ValueError("manifest and GLB are from different conversions")
    return manifest.read_bytes(), payload


def bc1_dds(color):
    """A DDS file of one BC1 block of an RGB565 color."""
    pixel_format = struct.pack("<2I4s5I", 32, 0x4, b"DXT1", 0, 0, 0, 0, 0)
    header = struct.pack("<7I44x", 124, 0x81007, DDS_SIZE, DDS_SIZE, 8, 0, 1) + pixel_format + struct.pack("<5I", 0x1000, 0, 0, 0, 0)
    return b"DDS " + header + struct.pack("<2HI", color, color, 0)


def external_images(manifest):
    """The external images of a package by path, checked against the manifest's digests."""
    images = {}
    for record in json.loads(manifest.read_bytes())["externalImages"]:
        images[record["path"]] = (manifest.parent / record["path"]).read_bytes()
        if hashlib.sha256(images[record["path"]]).hexdigest() != record["sha256"]:
            raise ValueError("an external image is from a different conversion")
    return images


def exercise_external_images(root):
    """A failed publication restores the DDS images beside the GLB, or removes new ones."""
    source = root / "models/test/dds_model.mdl"
    texture = root / "models/test/skin.dds"
    output = root / "dds"
    manifest = output / "models/test/dds_model.manifest.json"
    subprocess.run([oracle, "--fixture", source], check=True)
    source.with_name("dds_model_external.txt").write_text(
        '{\n"classname" "studio_texture"\n"basetexture" "*"\n"replacetexture" "models/test/skin.dds"\n}\n')
    blocked = manifest.with_suffix(".json.tmp")

    blocked.mkdir(parents=True)
    texture.write_bytes(bc1_dds(BC1_RED))
    convert(source, output, success=False)
    if any(path.is_file() for path in output.rglob("*")):
        raise ValueError("failed first publication left files")
    blocked.rmdir()
    convert(source, output)
    original = package(manifest), external_images(manifest)
    if not original[1]:
        raise ValueError("the DDS replacement was not written beside the GLB")

    blocked.mkdir()
    texture.write_bytes(bc1_dds(BC1_BLUE))
    convert(source, output, success=False)
    if (package(manifest), external_images(manifest)) != original:
        raise ValueError("failed replacement lost the previous external images")
    blocked.rmdir()
    convert(source, output)
    if external_images(manifest) == original[1] or any(output.rglob("*.bak")):
        raise ValueError("successful replacement did not update the external images")


def exercise(root):
    source = root / "models/test/test_model.mdl"
    output = root / "out"
    manifest = output / "models/test/test_model.manifest.json"
    source.parent.mkdir(parents=True)
    subprocess.run([oracle, "--fixture", source], check=True)
    convert(source, output)
    original = package(manifest)
    subprocess.run([oracle, "--check", manifest], check=True)
    asset = manifest.parent / json.loads(original[0])["renderAsset"]
    asset.write_bytes(original[1][:-1])
    damaged = subprocess.run([oracle, "--check", manifest], capture_output=True)
    if damaged.returncode == 0 or b"published payload digest" not in damaged.stderr:
        raise ValueError("the oracle did not report the truncated payload")
    asset.write_bytes(original[1])

    # Fail publication of the second file with a different GLB already written.
    blocked = manifest.with_suffix(".json.tmp")
    blocked.mkdir()
    convert(source, output, "--scale", "2", success=False)
    if package(manifest) != original:
        raise ValueError("failed replacement lost the previous package")
    blocked.rmdir()
    fresh = root / "fresh"
    obstruction = fresh / blocked.relative_to(output)
    obstruction.mkdir(parents=True)
    convert(source, fresh, success=False)
    if (fresh / asset.relative_to(output)).exists() or (fresh / manifest.relative_to(output)).exists():
        raise ValueError("failed first publication left a partial package")
    convert(source, output, "--scale", "2")
    if package(manifest) == original:
        raise ValueError("successful replacement did not update the package")
    convert(source, output)
    convert(source, output, "--source-model", "models/other/test_model.mdl")
    package(output / "models/other/test_model.manifest.json")
    for path in ("models/test/Test_Model.mdl", "Models/test/test_model.mdl", "models/../test_model.mdl"):
        convert(source, output, "--source-model", path, success=False)
    if sys.platform != "win32":
        outside = root / "outside"
        outside.mkdir()
        (output / "models/link").symlink_to(outside, target_is_directory=True)
        convert(source, output, "--source-model", "models/link/test_model.mdl", success=False)
        if any(outside.iterdir()):
            raise ValueError("files created outside the output tree")
        target = outside / "keep"
        target.write_bytes(b"unchanged")
        blocked.symlink_to(target)
        convert(source, output, "--scale", "2", success=False)
        if target.read_bytes() != b"unchanged" or not blocked.is_symlink():
            raise ValueError("existing temporary link modified")
        blocked.unlink()
    source.write_bytes(b"invalid model")
    convert(source, output, success=False)
    if package(manifest) != original:
        raise ValueError("rerun did not reproduce the original bytes")


if __name__ == "__main__":
    cli, oracle = sys.argv[1:]
    with tempfile.TemporaryDirectory() as directory:
        exercise(Path(directory))
        exercise_external_images(Path(directory))
