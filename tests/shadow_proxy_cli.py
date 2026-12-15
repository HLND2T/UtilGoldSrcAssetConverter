"""Exercises the shadow proxy commands of the real command line tool on the test map the BSP tests write
(docs/ShadowProxy.md, "Rebuild and adopt"): a conversion, rebuild, a proxy edited in place kept by a new conversion,
casters that move, adopt, and a conversion that keeps the adopted proxy.

usage: shadow_proxy_cli.py <GoldSrcAssetConverterCLI> <test output directory>
"""

import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

RESOURCE = "converter_test"
SCALE_THAT_MOVES_CASTERS = "2"


def run(*arguments, success=True):
    result = subprocess.run([cli, *arguments], capture_output=True, text=True)

    if result.returncode != (0 if success else 1):
        raise RuntimeError(f"{arguments}: exit {result.returncode}\n{result.stdout}\n{result.stderr}")

    return result.stdout + result.stderr


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def entry(manifest):
    return json.loads(manifest.read_text())["shadowProxy"]


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def exercise(root):
    source = root / f"{RESOURCE}.bsp"
    shutil.copyfile(bsp, source)

    output = root / "out"
    manifest = output / f"{RESOURCE}.manifest.json"
    proxy = output / RESOURCE / f"{RESOURCE}.shadow.glb"
    edited = output / RESOURCE / f"{RESOURCE}.shadow.edited.glb"
    generated = output / RESOURCE / f"{RESOURCE}.shadow.generated.glb"

    def convert(*options):
        return run(str(source), "-o", str(output), *options)

    expect("shadow proxy generated" in convert(), "a conversion generates the proxy")
    converted = digest(proxy)

    expect("shadow proxy generated" in run("--shadow-proxy", "rebuild", str(manifest)), "rebuild generates the proxy")
    expect(digest(proxy) == converted, "rebuild gives the conversion's proxy")

    # A proxy edited in place survives a new conversion.
    proxy.write_bytes(proxy.read_bytes() + b"\0")
    in_place = digest(proxy)
    expect("stamped with the world model" in convert(), "a new conversion keeps the edited proxy")
    expect(digest(proxy) == in_place and entry(manifest)["proxySha256"] == converted, "the edited proxy and its entry stay")

    # Casters that move leave the edited proxy stale, with the new proxy beside it.
    output_text = convert("--scale", SCALE_THAT_MOVES_CASTERS)
    expect("kept but stale" in output_text and generated.is_file(), "moved casters leave the new proxy beside the edited one")
    expect(digest(proxy) == in_place and entry(manifest)["model"] == f"{RESOURCE}/{RESOURCE}.shadow.glb", "the manifest keeps the edited proxy")

    # The merged proxy is adopted, and later conversions keep it.
    run("--shadow-proxy", "adopt", str(manifest), success=False)
    shutil.copyfile(generated, edited)
    expect("adopted" in run("--shadow-proxy", "adopt", str(manifest)), "adopt names the edited proxy")
    adopted = entry(manifest)
    expect(adopted["model"] == f"{RESOURCE}/{RESOURCE}.shadow.edited.glb" and adopted["origin"] == "edited", "the entry names the adopted proxy")
    expect(adopted["proxySha256"] == digest(edited), "the entry has the adopted proxy's digest")
    expect("stamped with the world model" in convert("--scale", SCALE_THAT_MOVES_CASTERS), "a new conversion keeps the adopted proxy")

    # Command lines that mix the commands with conversion options are refused.
    run("--shadow-proxy", "adopt", str(manifest), "--shadow-proxy-thickness", "4", success=False)
    run("--shadow-proxy", "rebuild", str(manifest), "--gltf", success=False)
    run("--shadow-proxy", "merge", str(manifest), success=False)


if __name__ == "__main__":
    cli = Path(sys.argv[1])
    bsp = Path(sys.argv[2]) / f"{RESOURCE}.bsp"

    with tempfile.TemporaryDirectory() as directory:
        exercise(Path(directory))

    print("UtilGoldSrcAssetConverter shadow proxy CLI tests passed")
