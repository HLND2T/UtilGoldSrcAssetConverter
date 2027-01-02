# Repository guidance

UtilGoldSrcAssetConverter converts GoldSrc BSP maps and studio models into glTF 2.0 / GLB on the CPU. Read `README.md`
for the build, the dependencies and the interface, then `docs/BSPConversion.md` (pipeline, scene graph, materials,
lightmaps, tests) and `docs/GoldSrcBSPExtrasSchema.md` (`extras.goldsrc`) for maps, or `docs/MDLConversion.md` and
`docs/GoldSrcStudioExtrasSchema.md` (manifest and `extras.goldsrc`) for models, instead of reading the sources first.

## Layout

- `include/Interface/`: the public headers, `IUtilGoldSrcAssetConverter.h` and the output versions in
  `GoldSrcAssetConverterVersions.h`. `src/`: the converter (the static
  `UtilGoldSrcAssetConverterCore`) and the DLL entry. `tools/`: `GoldSrcAssetConverterCLI`. `tests/`: BSP, MDL, DLL,
  glTF-Validator and DiligentTools loader tests; `tests/GLBTestReader.h` reads back the GLBs the tests write.
- `thirdparty/ValveSDK`: the Valve SDK interface files, under their original terms. Keep them identical to the
  HLND2T-DiligentGraphics copies.
- `thirdparty/bc7enc`: the BC7 encoder, unmodified copies of the files of
  [bc7enc_rdo](https://github.com/richgel999/bc7enc_rdo) at the commit `NOTICE` names. Updating it changes output bytes.
- No submodules. GoldSrcRenderCore, tinygltf, FreeImage and nlohmann/json come from source trees given in
  `GSRENDERCORE_SOURCE_PATH`, `TINYGLTF_SOURCE_PATH`, `FREEIMAGE_SOURCE_PATH` and `NLOHMANN_JSON_SOURCE_PATH` (or a
  parent project's `GoldSrcRenderCore` and `FreeImage::FreeImage` targets and `NLOHMANN_JSON_INCLUDE_DIRS`), else CMake fetches the versions pinned in
  `CMakeLists.txt`. Core changes are merged in its own repository first, then `UTILGOLDSRCASSETCONVERTER_CORE_COMMIT`
  is updated here.

## Compatibility

- Keep the DLL, CLI and CMake target names, `UTIL_GOLDSRC_ASSET_CONVERTER_INTERFACE_VERSION` and the interface layout
  unless an interface change is requested; a layout change needs a new interface version.
- The interface is ABI stable across modules and build configurations: plain data only, views borrowed for the call,
  `noexcept` methods, `std::bad_alloc` turned into error codes.
- A change of the converted output, other than how its PNG files are compressed, raises `ConverterVersion` (`include/Interface/GoldSrcAssetConverterVersions.h`), which invalidates
  cache keys; a change of `extras.goldsrc` raises `ExtrasSchemaVersion` and updates the schema document. Studio output
  has its own `StudioConverterVersion`, `StudioExtrasSchemaVersion` and `StudioManifestSchemaVersion`: a change of one
  kind of output leaves the other's versions and cache keys alone. HLND2T-DiligentGraphics keys its cached packages by
  these versions alone, so a changed default, such as a built-in texture list, raises them too.
- tinygltf stays pinned to the DiligentTools version and FreeImage to the one HLND2T-DiligentGraphics ships; updating
  them changes output bytes.

## Code style

- Follow the surrounding code: `p` prefix for pointers, `b` for bools, `sz` for C strings, `m_` for members, `s_` for
  file statics; file-local helpers are `static`, not in an anonymous namespace. No magic numbers, tests included.
- Comments that name GoldSrc engine functions describe the behavior being reproduced; never copy engine code.
- Tests generate their BSP and MDL files in code. Do not commit real maps, models, WADs or other game data.
- Format with clang-format 23.1.3 through the `format` / `format-check` targets. Line endings are normalized before
  formatting; do not pass CRLF files to clang-format directly.

## Verification

Build and run CTest (`UtilGoldSrcAssetConverter.BSP`, `.MDL`, `.DLL`, and `.GLTFValidator` with
`UTILGOLDSRCASSETCONVERTER_VALIDATOR_TESTS=ON`) on x64, the only
architecture tested and released; run `format-check`. For output changes, also convert real maps or models locally and compare. Do not commit, push or publish without
authorization.
