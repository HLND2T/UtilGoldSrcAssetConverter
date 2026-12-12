"""Exercise the real CLI and reopen a generated Studio package through the CPU oracle."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile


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
