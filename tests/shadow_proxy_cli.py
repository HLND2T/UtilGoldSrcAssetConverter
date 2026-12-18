"""Exercises the shadow proxy commands of the real command line tool on the test map the BSP tests write
(docs/ShadowProxy.md, "Rebuild and adopt"): a conversion, rebuild, a proxy edited in place kept by a new conversion,
casters that move, adopt, a conversion that keeps the adopted proxy, a package whose manifest is gone, a map whose
name ends like a proxy's, and the manifest's baseline exposure and auto exposure through conversions and the proxy
commands.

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
# A map whose resource name ends with ".shadow": its world model, <name>.glb, ends like a proxy.
SHADOW_NAMED_RESOURCE = "converter_test.shadow"
SCALE_THAT_MOVES_CASTERS = "2"
REFUSED_THICKNESS = "4"
MISSING_DIRECTORY = "no such directory"

# The baseline exposure de_dust2's physical lights need, and values --baseline-exposure-ev refuses: out of [-16, 16],
# not finite, or no number.
BASELINE_EXPOSURE_EV = -14
REFUSED_BASELINE_EXPOSURES = ["-16.5", "16.5", "nan", "inf", "dark"]

# c1a0's auto exposure key, the options that write every member of the manifest's autoExposure with the entry they
# write, and option sets the tool refuses: a key that is not above 0, a negative time, one limit only, crossed limits,
# and limits out of [-32, 32] once the baseline moves them.
AUTO_EXPOSURE_KEY = 0.18
AUTO_EXPOSURE_OPTIONS = ["--auto-exposure-key", "0.25", "--auto-exposure-min-ev", "-8", "--auto-exposure-max-ev", "4",
                         "--auto-exposure-brighten-time", "0.5", "--auto-exposure-darken-time", "0.125"]
AUTO_EXPOSURE_ENTRY = {"key": 0.25, "minEV": -8, "maxEV": 4, "brightenTimeSeconds": 0.5, "darkenTimeSeconds": 0.125}
REFUSED_AUTO_EXPOSURES = [["--auto-exposure-key", "0"], ["--auto-exposure-key", "nan"], ["--auto-exposure-darken-time", "-1"],
                          ["--auto-exposure-min-ev", "-8"], ["--auto-exposure-min-ev", "4", "--auto-exposure-max-ev", "-8"],
                          ["--baseline-exposure-ev", "-14", "--auto-exposure-min-ev", "-20", "--auto-exposure-max-ev", "4"]]

# An edit that changes nothing but the proxy's digest.
EDIT_BYTES = b"\0"

# What the tool prints for each outcome (GetShadowProxyOutcomeName).
GENERATED = "shadow proxy generated"
RESTAMPED = "stamped with the world model"
DIVERGED = "kept but stale"
ADOPTED = "adopted"


def run(*arguments, success=True):
    result = subprocess.run([cli, *arguments], capture_output=True, text=True)

    if result.returncode != (0 if success else 1):
        raise RuntimeError(f"{arguments}: exit {result.returncode}\n{result.stdout}\n{result.stderr}")

    return result.stdout + result.stderr


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_manifest(manifest):
    return json.loads(manifest.read_text())


def entry(manifest):
    return read_manifest(manifest)["shadowProxy"]


def expect(condition, message):
    if not condition:
        raise AssertionError(message)


def exercise_rules(root):
    source = root / f"{RESOURCE}.bsp"
    shutil.copyfile(bsp, source)

    output = root / "out"
    manifest = output / f"{RESOURCE}.manifest.json"
    proxy = output / RESOURCE / f"{RESOURCE}.shadow.glb"
    edited = output / RESOURCE / f"{RESOURCE}.shadow.edited.glb"
    generated = output / RESOURCE / f"{RESOURCE}.shadow.generated.glb"

    def convert(*options, success=True):
        return run(str(source), "-o", str(output), *options, success=success)

    expect(GENERATED in convert(), "a conversion generates the proxy")
    converted = digest(proxy)

    expect(GENERATED in run("--shadow-proxy", "rebuild", str(manifest)), "rebuild generates the proxy")
    expect(digest(proxy) == converted, "rebuild gives the conversion's proxy")

    # A proxy edited in place survives a new conversion.
    proxy.write_bytes(proxy.read_bytes() + EDIT_BYTES)
    in_place = digest(proxy)
    expect(RESTAMPED in convert(), "a new conversion keeps the edited proxy")
    expect(digest(proxy) == in_place and entry(manifest)["proxySha256"] == converted, "the edited proxy and its entry stay")

    # Casters that move leave the edited proxy stale, with the new proxy beside it.
    output_text = convert("--scale", SCALE_THAT_MOVES_CASTERS)
    expect(DIVERGED in output_text and generated.is_file(), "moved casters leave the new proxy beside the edited one")
    expect(digest(proxy) == in_place and entry(manifest)["model"] == f"{RESOURCE}/{RESOURCE}.shadow.glb", "the manifest keeps the edited proxy")

    # Without its manifest, the package no longer says the proxy is generated: a conversion does not replace it.
    saved = manifest.read_bytes()
    manifest.unlink()
    convert("--scale", SCALE_THAT_MOVES_CASTERS, success=False)
    expect(digest(proxy) == in_place, "a conversion without the manifest does not replace the edited proxy")
    manifest.write_bytes(saved)

    # The merged proxy is adopted, and later conversions keep it.
    run("--shadow-proxy", "adopt", str(manifest), success=False)
    shutil.copyfile(generated, edited)
    expect(ADOPTED in run("--shadow-proxy", "adopt", str(manifest)), "adopt names the edited proxy")
    adopted = entry(manifest)
    expect(adopted["model"] == f"{RESOURCE}/{RESOURCE}.shadow.edited.glb" and adopted["origin"] == "edited", "the entry names the adopted proxy")
    expect(adopted["proxySha256"] == digest(edited), "the entry has the adopted proxy's digest")
    expect(RESTAMPED in convert("--scale", SCALE_THAT_MOVES_CASTERS), "a new conversion keeps the adopted proxy")

    # Command lines that mix the commands with conversion options are refused before anything is read.
    run("--shadow-proxy", "adopt", str(manifest), "--shadow-proxy-thickness", REFUSED_THICKNESS, success=False)
    run("--shadow-proxy", "rebuild", str(manifest), "--gltf", success=False)
    run("--shadow-proxy", "rebuild", str(manifest), "--wad-dir", str(root / MISSING_DIRECTORY), success=False)
    run("--shadow-proxy", "merge", str(manifest), success=False)


def exercise_shadow_named_map(root):
    source = root / f"{SHADOW_NAMED_RESOURCE}.bsp"
    shutil.copyfile(bsp, source)

    for options in [(), ("--no-shadow-proxy",)]:
        output = root / ("out" + "".join(options))
        run(str(source), "-o", str(output), *options)

        manifest = read_manifest(output / f"{SHADOW_NAMED_RESOURCE}.manifest.json")
        world = output / manifest["models"][0]
        expect(world.name == f"{SHADOW_NAMED_RESOURCE}.glb" and world.is_file(), "the world model of a map named like a proxy is written")
        expect(("shadowProxy" in manifest) == (not options), "the proxy is generated unless it is turned off")

        if not options:
            expect((output / entry(output / f"{SHADOW_NAMED_RESOURCE}.manifest.json")["model"]).is_file(), "its proxy is written beside it")


def exercise_baseline_exposure(root):
    source = root / f"{RESOURCE}.bsp"
    shutil.copyfile(bsp, source)

    output = root / "out"
    manifest = output / f"{RESOURCE}.manifest.json"

    def convert(*options, success=True):
        return run(str(source), "-o", str(output), *options, success=success)

    convert("--baseline-exposure-ev", str(BASELINE_EXPOSURE_EV))
    expect(read_manifest(manifest)["baselineExposureEV"] == BASELINE_EXPOSURE_EV, "the option writes the baseline exposure")

    # A new conversion reconciles its manifest with the package's proxy, and rebuild rewrites the entry only.
    convert("--baseline-exposure-ev", str(BASELINE_EXPOSURE_EV))
    expect(read_manifest(manifest)["baselineExposureEV"] == BASELINE_EXPOSURE_EV, "a new conversion keeps the baseline exposure")
    run("--shadow-proxy", "rebuild", str(manifest))
    expect(read_manifest(manifest)["baselineExposureEV"] == BASELINE_EXPOSURE_EV, "rebuild keeps the baseline exposure")

    for value in REFUSED_BASELINE_EXPOSURES:
        convert("--baseline-exposure-ev", value, success=False)

    expect(read_manifest(manifest)["baselineExposureEV"] == BASELINE_EXPOSURE_EV, "a refused value leaves the manifest alone")

    convert()
    expect("baselineExposureEV" not in read_manifest(manifest), "a conversion without the option writes no baseline exposure")


def exercise_auto_exposure(root):
    source = root / f"{RESOURCE}.bsp"
    shutil.copyfile(bsp, source)

    output = root / "out"
    manifest = output / f"{RESOURCE}.manifest.json"

    def convert(*options, success=True):
        return run(str(source), "-o", str(output), *options, success=success)

    convert("--auto-exposure-key", str(AUTO_EXPOSURE_KEY))
    expect(read_manifest(manifest)["autoExposure"] == {"key": AUTO_EXPOSURE_KEY}, "the key option writes the key only")

    convert(*AUTO_EXPOSURE_OPTIONS)
    expect(read_manifest(manifest)["autoExposure"] == AUTO_EXPOSURE_ENTRY, "the options write every member")
    run("--shadow-proxy", "rebuild", str(manifest))
    expect(read_manifest(manifest)["autoExposure"] == AUTO_EXPOSURE_ENTRY, "rebuild keeps the auto exposure")

    for options in REFUSED_AUTO_EXPOSURES:
        convert(*options, success=False)

    expect(read_manifest(manifest)["autoExposure"] == AUTO_EXPOSURE_ENTRY, "refused options leave the manifest alone")

    convert()
    expect("autoExposure" not in read_manifest(manifest), "a conversion without the options writes no auto exposure")


if __name__ == "__main__":
    cli = Path(sys.argv[1])
    bsp = Path(sys.argv[2]) / f"{RESOURCE}.bsp"

    with tempfile.TemporaryDirectory() as directory:
        exercise_rules(Path(directory))

    with tempfile.TemporaryDirectory() as directory:
        exercise_shadow_named_map(Path(directory))

    with tempfile.TemporaryDirectory() as directory:
        exercise_baseline_exposure(Path(directory))

    with tempfile.TemporaryDirectory() as directory:
        exercise_auto_exposure(Path(directory))

    print("UtilGoldSrcAssetConverter shadow proxy CLI tests passed")
