cmake_minimum_required(VERSION 3.20)

# UtilGoldSrcAssetConverter.dll: GoldSrc BSP -> glTF 2.0 / GLB, CPU only. It reuses the BSP reading of GoldSrcRenderCore
# and writes documents with tinygltf. Callers load the DLL and resolve UTIL_GOLDSRC_ASSET_CONVERTER_INTERFACE_VERSION
# through CreateInterface; nothing links its import library.
# Also usable as a standalone project that builds the converter, its tests and the command line tool.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  # Formatting check only: needs Python and clang-format, no compiler.
  option(FORMAT_VALIDATION_ONLY "Configure only the clang-format targets" OFF)
  if(FORMAT_VALIDATION_ONLY)
    project(UtilGoldSrcAssetConverterFormatValidation LANGUAGES NONE)
    include(cmake/FormatValidation.cmake)
    return()
  endif()
  project(UtilGoldSrcAssetConverter LANGUAGES CXX)
  option(UTILGOLDSRCASSETCONVERTER_BUILD_TESTS "Build the converter tests" ON)
else()
  option(UTILGOLDSRCASSETCONVERTER_BUILD_TESTS "Build the converter tests" OFF)
endif()

# On 32-bit x86, GCC and Clang compute doubles in x87 registers, whose extended precision gives results x64 and MSVC do
# not: the shadow proxy and its casterDigest, which hashes doubles, would differ between builds of one map. SSE2 math,
# as the HLND2T-DiligentGraphics build uses (tools/x86-sse2.cmake); MSVC uses SSE2 on x86 already.
if(CMAKE_SIZEOF_VOID_P EQUAL 4 AND NOT MSVC AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(i[3-6]86|x86|x86_64|AMD64)$")
  add_compile_options(-msse2 -mfpmath=sse)
endif()

option(UTILGOLDSRCASSETCONVERTER_BUILD_CLI "Build the GoldSrcAssetConverterCLI command line tool" ON)

option(UTILGOLDSRCASSETCONVERTER_VALIDATOR_TESTS "Run the Khronos glTF-Validator (node + npm package gltf-validator) on the test outputs" OFF)

# Dependencies. A parent project may pass its own source trees, also read from the environment; an empty one is fetched
# at the version pinned here. tinygltf is pinned to the version DiligentTools ships, so that every build writes the same
# bytes. FreeImage is the fork HLND2T-DiligentGraphics ships, which reads BC6H and BC7 DDS files. GoldSrcRenderCore and
# FreeImage come from the parent project's targets first. The Valve SDK interface files
# are part of this repository (thirdparty/ValveSDK).
set(GSRENDERCORE_SOURCE_PATH "$ENV{GSRENDERCORE_SOURCE_PATH}" CACHE PATH
  "GoldSrcRenderCore source tree; empty fetches the pinned commit")
set(TINYGLTF_SOURCE_PATH "$ENV{TINYGLTF_SOURCE_PATH}" CACHE PATH
  "Directory of tiny_gltf.h; empty fetches the pinned commit")
set(FREEIMAGE_SOURCE_PATH "$ENV{FREEIMAGE_SOURCE_PATH}" CACHE PATH
  "FreeImage source tree, unused when the FreeImage::FreeImage target exists; empty fetches the pinned commit")
set(NLOHMANN_JSON_SOURCE_PATH "$ENV{NLOHMANN_JSON_SOURCE_PATH}" CACHE PATH
  "nlohmann/json source tree, unused when NLOHMANN_JSON_INCLUDE_DIRS is set; empty fetches the pinned release")
set(UTILGOLDSRCASSETCONVERTER_INTERFACE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ValveSDK" CACHE PATH
  "Directory of interface.h and interface.cpp, and of filesystem.h for the command line tool")

set(UTILGOLDSRCASSETCONVERTER_CORE_REPOSITORY https://github.com/HLND2T/GoldSrcRenderCore.git)
set(UTILGOLDSRCASSETCONVERTER_CORE_COMMIT f68d2f4eaaa821169369281e563a6729c71503de)
set(UTILGOLDSRCASSETCONVERTER_TINYGLTF_REPOSITORY https://github.com/syoyo/tinygltf.git)
set(UTILGOLDSRCASSETCONVERTER_TINYGLTF_COMMIT 73b2d0926fbc7538d5329e728e45d475e12ef86a)
set(UTILGOLDSRCASSETCONVERTER_FREEIMAGE_REPOSITORY https://github.com/hzqst/FreeImage.git)
set(UTILGOLDSRCASSETCONVERTER_FREEIMAGE_COMMIT 29289ee4f2c0bdf150c63240b548b62f534acaa5)
set(UTILGOLDSRCASSETCONVERTER_JSON_URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz)
set(UTILGOLDSRCASSETCONVERTER_JSON_SHA256 42f6e95cad6ec532fd372391373363b62a14af6d771056dbfc86160e6dfff7aa)

# Sets variable to the fetched source tree of name, unless the variable already names one. The sources are only
# populated: their own CMake projects are not configured.
function(utilgoldsrcassetconverter_fetch_source name variable)
  if(NOT ${variable})
    include(FetchContent)
    FetchContent_Declare(${name} ${ARGN} SOURCE_SUBDIR _utilgoldsrcassetconverter_source_only)
    FetchContent_MakeAvailable(${name})
    set(${variable} "${${name}_SOURCE_DIR}" PARENT_SCOPE)
  endif()
endfunction()
utilgoldsrcassetconverter_fetch_source(utilgoldsrcassetconverter_tinygltf TINYGLTF_SOURCE_PATH
  GIT_REPOSITORY "${UTILGOLDSRCASSETCONVERTER_TINYGLTF_REPOSITORY}" GIT_TAG "${UTILGOLDSRCASSETCONVERTER_TINYGLTF_COMMIT}"
  GIT_SUBMODULES "")
# tinygltf includes nlohmann's "json.hpp" by file name.
if(NOT NLOHMANN_JSON_INCLUDE_DIRS)
  utilgoldsrcassetconverter_fetch_source(utilgoldsrcassetconverter_json NLOHMANN_JSON_SOURCE_PATH
    URL "${UTILGOLDSRCASSETCONVERTER_JSON_URL}" URL_HASH "SHA256=${UTILGOLDSRCASSETCONVERTER_JSON_SHA256}"
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  set(NLOHMANN_JSON_INCLUDE_DIRS "${NLOHMANN_JSON_SOURCE_PATH}/include" "${NLOHMANN_JSON_SOURCE_PATH}/include/nlohmann")
endif()

function(utilgoldsrcassetconverter_require_files variable)
  foreach(required IN LISTS ARGN)
    if(NOT EXISTS "${${variable}}/${required}")
      message(FATAL_ERROR "${variable} has no ${required}: '${${variable}}' (leave it empty to fetch the pinned version)")
    endif()
  endforeach()
endfunction()
utilgoldsrcassetconverter_require_files(UTILGOLDSRCASSETCONVERTER_INTERFACE_DIR interface.h interface.cpp filesystem.h)
utilgoldsrcassetconverter_require_files(TINYGLTF_SOURCE_PATH tiny_gltf.h)
set(json_found FALSE)
foreach(json_dir IN LISTS NLOHMANN_JSON_INCLUDE_DIRS)
  if(EXISTS "${json_dir}/json.hpp")
    set(json_found TRUE)
  endif()
endforeach()
if(NOT json_found)
  message(FATAL_ERROR "NLOHMANN_JSON_INCLUDE_DIRS has no json.hpp: '${NLOHMANN_JSON_INCLUDE_DIRS}'")
endif()

if(NOT TARGET GoldSrcRenderCore)
  if(GSRENDERCORE_SOURCE_PATH)
    if(NOT EXISTS "${GSRENDERCORE_SOURCE_PATH}/CMakeLists.txt")
      message(FATAL_ERROR "GSRENDERCORE_SOURCE_PATH is not a GoldSrcRenderCore source tree: '${GSRENDERCORE_SOURCE_PATH}' (leave it empty to fetch the pinned commit)")
    endif()
    add_subdirectory("${GSRENDERCORE_SOURCE_PATH}" GoldSrcRenderCore)
  else()
    include(FetchContent)
    FetchContent_Declare(GoldSrcRenderCore
      GIT_REPOSITORY "${UTILGOLDSRCASSETCONVERTER_CORE_REPOSITORY}"
      GIT_TAG "${UTILGOLDSRCASSETCONVERTER_CORE_COMMIT}"
      GIT_SUBMODULES "")
    FetchContent_MakeAvailable(GoldSrcRenderCore)
  endif()
  if(NOT TARGET GoldSrcRenderCore)
    message(FATAL_ERROR "GoldSrcRenderCore did not define the GoldSrcRenderCore target")
  endif()
endif()

# FreeImage reads and writes the images. It is a shared library, installed beside the converter: by the parent project
# when it gives the FreeImage::FreeImage target, otherwise here.
if(TARGET FreeImage::FreeImage)
  # The fork's version number does not tell an installation that lacks the formats.
  if(NOT FREEIMAGE_DDS_BC6H_BC7)
    message(FATAL_ERROR "The installed FreeImage does not read BC6H and BC7 DDS files: update the FreeImage submodule and build it again (scripts/build-FreeImage-*)")
  endif()
  set(UTILGOLDSRCASSETCONVERTER_FREEIMAGE FreeImage::FreeImage)
else()
  utilgoldsrcassetconverter_fetch_source(utilgoldsrcassetconverter_freeimage FREEIMAGE_SOURCE_PATH
    GIT_REPOSITORY "${UTILGOLDSRCASSETCONVERTER_FREEIMAGE_REPOSITORY}" GIT_TAG "${UTILGOLDSRCASSETCONVERTER_FREEIMAGE_COMMIT}"
    GIT_SUBMODULES "")
  utilgoldsrcassetconverter_require_files(FREEIMAGE_SOURCE_PATH CMakeLists.txt Source/FreeImage.h Source/bcdec/bcdec.h)
  add_subdirectory("${FREEIMAGE_SOURCE_PATH}" FreeImage EXCLUDE_FROM_ALL)
  set(UTILGOLDSRCASSETCONVERTER_FREEIMAGE FreeImage)
  if(WIN32)
    install(FILES "$<TARGET_FILE:FreeImage>" DESTINATION .)
  else()
    install(FILES "$<TARGET_FILE:FreeImage>" DESTINATION . RENAME "$<TARGET_SONAME_FILE_NAME:FreeImage>")
  endif()
endif()

# The modules find FreeImage beside them once installed.
if(NOT WIN32 AND NOT CMAKE_INSTALL_RPATH)
  set(CMAKE_INSTALL_RPATH "$ORIGIN")
endif()

# The published interface: include/Interface, the GoldSrcRenderCore asset types it uses and interface.h.
add_library(UtilGoldSrcAssetConverterInterface INTERFACE)
target_include_directories(UtilGoldSrcAssetConverterInterface INTERFACE
  "${CMAKE_CURRENT_SOURCE_DIR}/include/Interface" "${UTILGOLDSRCASSETCONVERTER_INTERFACE_DIR}")
target_link_libraries(UtilGoldSrcAssetConverterInterface INTERFACE GoldSrcRenderCore)

# The converter, linked into the DLL and the converter tests.
add_library(UtilGoldSrcAssetConverterCore STATIC
  src/BC7Encoder.cpp
  src/BSPConverter.cpp
  src/BSPAreaLightConverter.cpp
  src/BSPEntityLumpParser.cpp
  src/BSPFileReader.cpp
  src/BSPGlass.cpp
  src/BSPGlassVolume.cpp
  src/BSPGeometryConverter.cpp
  src/BSPContentsLiquids.cpp
  src/BSPLightEnclosureConverter.cpp
  src/BSPLightEnclosures.cpp
  src/BSPLightmapConverter.cpp
  src/BSPMetadataWriter.cpp
  src/BSPPointHull.cpp
  src/BSPSkyBoxConverter.cpp
  src/BSPFaceGeometryExtractor.cpp
  src/BSPSpatialDataWriter.cpp
  src/BSPSurfaceMaterials.cpp
  src/BSPTextureConverter.cpp
  src/BSPWaterBodies.cpp
  src/BSPWaterFragments.cpp
  src/BSPWaterPlacement.cpp
  src/BSPWaterMesh.cpp
  src/BSPWaterPush.cpp
  src/BSPWaterRelations.cpp
  src/BSPWaterShell.cpp
  src/BSPWaterSurface.cpp
  src/BSPWaterTreeSplitter.cpp
  src/BSPWaterVolume.cpp
  src/BSPWaterVolumeBuilder.cpp
  src/BSPWaterVolumeConverter.cpp
  src/CompressedDDS.cpp
  src/ConversionCommon.cpp
  src/CoordinateConverter.cpp
  src/GLTFBinaryWriter.cpp
  src/GLTFDocumentBuilder.cpp
  src/GlassTextures.cpp
  src/ImageDecoder.cpp
  src/MDLConverter.cpp
  src/MDLMaterialFile.cpp
  src/PNGEncoder.cpp
  src/SHA256.cpp
  src/ShadowProxyAdopt.cpp
  src/ShadowProxyCasters.cpp
  src/ShadowProxyGenerator.cpp
  src/ShadowProxyGLTF.cpp
  src/ShadowProxyHull.cpp
  src/ShadowProxyPackage.cpp
  src/ShadowProxyTriangleTree.cpp
  src/StudioChrome.cpp
  src/StudioDoubleSidedOcclusion.cpp
  src/TextureLights.cpp
  src/TextureMips.cpp
  src/TinyGLTF.cpp
  thirdparty/bc7enc/bc7enc.cpp)
target_compile_features(UtilGoldSrcAssetConverterCore PUBLIC cxx_std_17)

# bc7enc computes with floats: fused multiply-adds, which GCC and Clang may use where the processor has them, would give
# other blocks than the other builds.
if(NOT MSVC)
  set_source_files_properties(thirdparty/bc7enc/bc7enc.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
endif()

# The glass texture list built into the converter (docs/BSPConversion.md, "Glass"): data/GlassTextures.json as a raw
# string literal, regenerated whenever the file changes.
set(UTILGOLDSRCASSETCONVERTER_GLASS_TEXTURES "${CMAKE_CURRENT_SOURCE_DIR}/data/GlassTextures.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${UTILGOLDSRCASSETCONVERTER_GLASS_TEXTURES}")
file(READ "${UTILGOLDSRCASSETCONVERTER_GLASS_TEXTURES}" UTILGOLDSRCASSETCONVERTER_GLASS_TEXTURES_TEXT)
file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/generated/BuiltInGlassTextures.inc"
  CONTENT "R\"glass(${UTILGOLDSRCASSETCONVERTER_GLASS_TEXTURES_TEXT})glass\"\n" @ONLY)

# The texture light list built into the converter (docs/BSPConversion.md, "Texture lights"): data/TextureLights.json, like
# the glass texture list, but with a literal for each line, as MSVC takes literals of up to 16380 bytes.
set(UTILGOLDSRCASSETCONVERTER_TEXTURE_LIGHTS "${CMAKE_CURRENT_SOURCE_DIR}/data/TextureLights.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${UTILGOLDSRCASSETCONVERTER_TEXTURE_LIGHTS}")
file(READ "${UTILGOLDSRCASSETCONVERTER_TEXTURE_LIGHTS}" UTILGOLDSRCASSETCONVERTER_TEXTURE_LIGHTS_TEXT)
string(REPLACE "\n" ")lights\"\nR\"lights(" UTILGOLDSRCASSETCONVERTER_TEXTURE_LIGHTS_TEXT "${UTILGOLDSRCASSETCONVERTER_TEXTURE_LIGHTS_TEXT}")
file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/generated/BuiltInTextureLights.inc"
  CONTENT "R\"lights(${UTILGOLDSRCASSETCONVERTER_TEXTURE_LIGHTS_TEXT})lights\"\n" @ONLY)

# The water normal map built into the converter (docs/BSPConversion.md, "Water ripples"): the bytes of
# data/WaterNormal.png as an array initializer, 16 to a line, regenerated whenever the file changes.
set(UTILGOLDSRCASSETCONVERTER_WATER_NORMAL "${CMAKE_CURRENT_SOURCE_DIR}/data/WaterNormal.png")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${UTILGOLDSRCASSETCONVERTER_WATER_NORMAL}")
file(READ "${UTILGOLDSRCASSETCONVERTER_WATER_NORMAL}" UTILGOLDSRCASSETCONVERTER_WATER_NORMAL_HEX HEX)
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," UTILGOLDSRCASSETCONVERTER_WATER_NORMAL_BYTES "${UTILGOLDSRCASSETCONVERTER_WATER_NORMAL_HEX}")
string(REPEAT "0x[0-9a-f][0-9a-f]," 16 UTILGOLDSRCASSETCONVERTER_BYTE_LINE)
string(REGEX REPLACE "(${UTILGOLDSRCASSETCONVERTER_BYTE_LINE})" "\\1\n"
  UTILGOLDSRCASSETCONVERTER_WATER_NORMAL_BYTES "${UTILGOLDSRCASSETCONVERTER_WATER_NORMAL_BYTES}")
file(CONFIGURE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/generated/BuiltInWaterNormal.inc"
  CONTENT "${UTILGOLDSRCASSETCONVERTER_WATER_NORMAL_BYTES}\n" @ONLY)

target_include_directories(UtilGoldSrcAssetConverterCore
  PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src"
  PRIVATE ${NLOHMANN_JSON_INCLUDE_DIRS} "${TINYGLTF_SOURCE_PATH}" "${CMAKE_CURRENT_BINARY_DIR}/generated"
    "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/bc7enc")
target_link_libraries(UtilGoldSrcAssetConverterCore
  PUBLIC UtilGoldSrcAssetConverterInterface GoldSrcRenderCore
  PRIVATE ${UTILGOLDSRCASSETCONVERTER_FREEIMAGE})
set_target_properties(UtilGoldSrcAssetConverterCore PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(MSVC)
  target_compile_options(UtilGoldSrcAssetConverterCore PRIVATE /bigobj /utf-8)
endif()

add_library(UtilGoldSrcAssetConverter SHARED
  src/UtilGoldSrcAssetConverter.cpp
  "${UTILGOLDSRCASSETCONVERTER_INTERFACE_DIR}/interface.cpp")
target_link_libraries(UtilGoldSrcAssetConverter PRIVATE UtilGoldSrcAssetConverterCore)
set_target_properties(UtilGoldSrcAssetConverter PROPERTIES PREFIX "" POSITION_INDEPENDENT_CODE ON)
if(WIN32)
  # The tool and the tests run from the build directory, where Windows looks for FreeImage.dll beside them.
  add_custom_command(TARGET UtilGoldSrcAssetConverter POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different "$<TARGET_FILE:${UTILGOLDSRCASSETCONVERTER_FREEIMAGE}>" "$<TARGET_FILE_DIR:UtilGoldSrcAssetConverter>")
endif()
install(TARGETS UtilGoldSrcAssetConverter RUNTIME DESTINATION . LIBRARY DESTINATION .)
if(MSVC)
  install(FILES "$<TARGET_PDB_FILE:UtilGoldSrcAssetConverter>" DESTINATION . OPTIONAL)
endif()

# Command line tool: converts a .bsp, resolving textures from the BSP and from WAD files, given or found through the
# game's search paths. It loads the DLL, and filesystem_stdio.dll for -basedir, from its own directory, so it is
# installed next to them.
if(UTILGOLDSRCASSETCONVERTER_BUILD_CLI)
  add_executable(GoldSrcAssetConverterCLI
    tools/GoldSrcAssetConverterCLI.cpp
    src/ImageDecoder.cpp
    "${UTILGOLDSRCASSETCONVERTER_INTERFACE_DIR}/interface.cpp")
  target_compile_features(GoldSrcAssetConverterCLI PRIVATE cxx_std_17)
  target_include_directories(GoldSrcAssetConverterCLI PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  target_link_libraries(GoldSrcAssetConverterCLI PRIVATE UtilGoldSrcAssetConverterInterface ${UTILGOLDSRCASSETCONVERTER_FREEIMAGE})
  if(NOT WIN32)
    target_link_libraries(GoldSrcAssetConverterCLI PRIVATE ${CMAKE_DL_LIBS})
  endif()
  add_dependencies(GoldSrcAssetConverterCLI UtilGoldSrcAssetConverter)
  if(TARGET filesystem_stdio)
    add_dependencies(GoldSrcAssetConverterCLI filesystem_stdio)
  endif()
  install(TARGETS GoldSrcAssetConverterCLI RUNTIME DESTINATION .)
  if(MSVC)
    install(FILES "$<TARGET_PDB_FILE:GoldSrcAssetConverterCLI>" DESTINATION . OPTIONAL)
  endif()
endif()

if(UTILGOLDSRCASSETCONVERTER_BUILD_TESTS)
  enable_testing()
  find_package(Threads REQUIRED)

  add_executable(UtilGoldSrcAssetConverterTests tests/BSPConverterTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterTests PRIVATE UtilGoldSrcAssetConverterCore GoldSrcRenderCoreTestFiles)
  target_include_directories(UtilGoldSrcAssetConverterTests PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src" ${NLOHMANN_JSON_INCLUDE_DIRS} "${TINYGLTF_SOURCE_PATH}")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterTests PRIVATE /bigobj /utf-8)
  endif()

  set(UTILGOLDSRCASSETCONVERTER_TEST_OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/test-output")
  add_test(NAME UtilGoldSrcAssetConverter.BSP COMMAND UtilGoldSrcAssetConverterTests "${UTILGOLDSRCASSETCONVERTER_TEST_OUTPUT}")
  set_tests_properties(UtilGoldSrcAssetConverter.BSP PROPERTIES FIXTURES_SETUP UtilGoldSrcAssetConverterOutputs)

  add_executable(UtilGoldSrcAssetConverterMDLTests tests/MDLConverterTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterMDLTests PRIVATE UtilGoldSrcAssetConverterCore GoldSrcRenderCoreTestFiles Threads::Threads)
  target_include_directories(UtilGoldSrcAssetConverterMDLTests PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src" ${NLOHMANN_JSON_INCLUDE_DIRS})
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterMDLTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.MDL COMMAND UtilGoldSrcAssetConverterMDLTests "${UTILGOLDSRCASSETCONVERTER_TEST_OUTPUT}")
  set_tests_properties(UtilGoldSrcAssetConverter.MDL PROPERTIES FIXTURES_SETUP UtilGoldSrcAssetConverterOutputs)

  add_executable(UtilGoldSrcAssetConverterShadowProxyTests tests/ShadowProxyTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterShadowProxyTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterShadowProxyTests PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src" ${NLOHMANN_JSON_INCLUDE_DIRS} "${TINYGLTF_SOURCE_PATH}")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterShadowProxyTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.ShadowProxy COMMAND UtilGoldSrcAssetConverterShadowProxyTests "${UTILGOLDSRCASSETCONVERTER_TEST_OUTPUT}")
  set_tests_properties(UtilGoldSrcAssetConverter.ShadowProxy PROPERTIES FIXTURES_SETUP UtilGoldSrcAssetConverterOutputs)

  add_executable(UtilGoldSrcAssetConverterBSPLightEnclosuresTests tests/BSPLightEnclosuresTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPLightEnclosuresTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPLightEnclosuresTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPLightEnclosuresTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPLightEnclosures COMMAND UtilGoldSrcAssetConverterBSPLightEnclosuresTests)

  add_executable(UtilGoldSrcAssetConverterBSPGlassTests tests/BSPGlassTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPGlassTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPGlassTests PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src" ${NLOHMANN_JSON_INCLUDE_DIRS} "${TINYGLTF_SOURCE_PATH}")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPGlassTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPGlass COMMAND UtilGoldSrcAssetConverterBSPGlassTests)

  add_executable(UtilGoldSrcAssetConverterBSPWaterVolumeTests tests/BSPWaterVolumeTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPWaterVolumeTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPWaterVolumeTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPWaterVolumeTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPWaterVolume COMMAND UtilGoldSrcAssetConverterBSPWaterVolumeTests)

  add_executable(UtilGoldSrcAssetConverterBSPWaterBodiesTests tests/BSPWaterBodiesTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPWaterBodiesTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPWaterBodiesTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPWaterBodiesTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPWaterBodies COMMAND UtilGoldSrcAssetConverterBSPWaterBodiesTests)

  add_executable(UtilGoldSrcAssetConverterBSPWaterShellTests tests/BSPWaterShellTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPWaterShellTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPWaterShellTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPWaterShellTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPWaterShell COMMAND UtilGoldSrcAssetConverterBSPWaterShellTests)

  add_executable(UtilGoldSrcAssetConverterBSPWaterSurfaceTests tests/BSPWaterSurfaceTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPWaterSurfaceTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPWaterSurfaceTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPWaterSurfaceTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPWaterSurface COMMAND UtilGoldSrcAssetConverterBSPWaterSurfaceTests)

  add_executable(UtilGoldSrcAssetConverterBSPWaterPlacementTests tests/BSPWaterPlacementTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPWaterPlacementTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPWaterPlacementTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPWaterPlacementTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPWaterPlacement COMMAND UtilGoldSrcAssetConverterBSPWaterPlacementTests)

  add_executable(UtilGoldSrcAssetConverterBSPWaterMeshTests tests/BSPWaterMeshTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPWaterMeshTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPWaterMeshTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPWaterMeshTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPWaterMesh COMMAND UtilGoldSrcAssetConverterBSPWaterMeshTests)

  add_executable(UtilGoldSrcAssetConverterBSPWaterPushTests tests/BSPWaterPushTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPWaterPushTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPWaterPushTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPWaterPushTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPWaterPush COMMAND UtilGoldSrcAssetConverterBSPWaterPushTests)

  add_executable(UtilGoldSrcAssetConverterBSPWaterRelationsTests tests/BSPWaterRelationsTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPWaterRelationsTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPWaterRelationsTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPWaterRelationsTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPWaterRelations COMMAND UtilGoldSrcAssetConverterBSPWaterRelationsTests)

  add_executable(UtilGoldSrcAssetConverterBSPWaterVolumeBuilderTests tests/BSPWaterVolumeBuilderTests.cpp)
  target_link_libraries(UtilGoldSrcAssetConverterBSPWaterVolumeBuilderTests PRIVATE UtilGoldSrcAssetConverterCore)
  target_include_directories(UtilGoldSrcAssetConverterBSPWaterVolumeBuilderTests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  if(MSVC)
    target_compile_options(UtilGoldSrcAssetConverterBSPWaterVolumeBuilderTests PRIVATE /bigobj /utf-8)
  endif()
  add_test(NAME UtilGoldSrcAssetConverter.BSPWaterVolumeBuilder COMMAND UtilGoldSrcAssetConverterBSPWaterVolumeBuilderTests)

  # The DLL through its published interface only, loaded from the path given.
  add_executable(UtilGoldSrcAssetConverterDllTests
    tests/DllTests.cpp
    "${UTILGOLDSRCASSETCONVERTER_INTERFACE_DIR}/interface.cpp")
  target_compile_features(UtilGoldSrcAssetConverterDllTests PRIVATE cxx_std_17)
  # The core only builds the test BSP; the converter is reached through the interface alone.
  target_link_libraries(UtilGoldSrcAssetConverterDllTests PRIVATE UtilGoldSrcAssetConverterInterface GoldSrcRenderCoreTestFiles Threads::Threads)
  if(NOT WIN32)
    target_link_libraries(UtilGoldSrcAssetConverterDllTests PRIVATE ${CMAKE_DL_LIBS})
  endif()
  add_dependencies(UtilGoldSrcAssetConverterDllTests UtilGoldSrcAssetConverter)
  add_test(NAME UtilGoldSrcAssetConverter.DLL COMMAND UtilGoldSrcAssetConverterDllTests "$<TARGET_FILE:UtilGoldSrcAssetConverter>")

  if(UTILGOLDSRCASSETCONVERTER_VALIDATOR_TESTS)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    if(TARGET GoldSrcAssetConverterCLI)
      add_test(NAME UtilGoldSrcAssetConverter.StudioCLI
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/studio_cli.py"
          "$<TARGET_FILE:GoldSrcAssetConverterCLI>" "$<TARGET_FILE:UtilGoldSrcAssetConverterMDLTests>"
        WORKING_DIRECTORY "$<TARGET_FILE_DIR:UtilGoldSrcAssetConverter>")
      # The shadow proxy commands of the command line tool on the test map the BSP tests write.
      add_test(NAME UtilGoldSrcAssetConverter.ShadowProxyCLI
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/shadow_proxy_cli.py"
          "$<TARGET_FILE:GoldSrcAssetConverterCLI>" "${UTILGOLDSRCASSETCONVERTER_TEST_OUTPUT}"
        WORKING_DIRECTORY "$<TARGET_FILE_DIR:UtilGoldSrcAssetConverter>")
      set_tests_properties(UtilGoldSrcAssetConverter.ShadowProxyCLI PROPERTIES FIXTURES_REQUIRED UtilGoldSrcAssetConverterOutputs)
    endif()
    add_test(NAME UtilGoldSrcAssetConverter.GLTFValidator
      COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/run_gltf_validator.py"
        --cache "${CMAKE_CURRENT_BINARY_DIR}/gltf-validator" "${UTILGOLDSRCASSETCONVERTER_TEST_OUTPUT}")
    set_tests_properties(UtilGoldSrcAssetConverter.GLTFValidator PROPERTIES FIXTURES_REQUIRED UtilGoldSrcAssetConverterOutputs)
    # casterDigest computed again from docs/ShadowProxy.md, on the world models the shadow proxy tests write.
    add_test(NAME UtilGoldSrcAssetConverter.ShadowProxyDigest
      COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/shadow_proxy_digest.py" "${UTILGOLDSRCASSETCONVERTER_TEST_OUTPUT}/shadow_digest")
    set_tests_properties(UtilGoldSrcAssetConverter.ShadowProxyDigest PROPERTIES FIXTURES_REQUIRED UtilGoldSrcAssetConverterOutputs)
  endif()

  # The tests that link the converter find FreeImage.dll where building the DLL copies it.
  if(WIN32)
    foreach(test IN ITEMS "" MDL ShadowProxy BSPLightEnclosures BSPGlass BSPWaterVolume BSPWaterBodies BSPWaterShell
        BSPWaterSurface BSPWaterPlacement BSPWaterMesh BSPWaterPush BSPWaterRelations BSPWaterVolumeBuilder)
      add_dependencies(UtilGoldSrcAssetConverter${test}Tests UtilGoldSrcAssetConverter)
    endforeach()
  endif()

  # DiligentTools GLTF loader compatibility: needs the prebuilt DiligentEngine of the main build (DILIGENT_* cache
  # variables of the HLND2T-DiligentGraphics build scripts).
  if(DILIGENT_LIBRARIES AND DILIGENT_INCLUDE_DIRS)
    add_executable(UtilGoldSrcAssetConverterDiligentLoaderTests tests/DiligentLoaderTests.cpp)
    target_compile_features(UtilGoldSrcAssetConverterDiligentLoaderTests PRIVATE cxx_std_20)
    target_include_directories(UtilGoldSrcAssetConverterDiligentLoaderTests PRIVATE ${DILIGENT_INCLUDE_DIRS} ${NLOHMANN_JSON_INCLUDE_DIRS})
    target_link_directories(UtilGoldSrcAssetConverterDiligentLoaderTests PRIVATE ${DILIGENT_LIBRARY_DIRS})
    target_link_libraries(UtilGoldSrcAssetConverterDiligentLoaderTests PRIVATE ${DILIGENT_LIBRARIES})
    if(WIN32)
      target_compile_definitions(UtilGoldSrcAssetConverterDiligentLoaderTests PRIVATE PLATFORM_WIN32=1)
    endif()
    add_test(NAME UtilGoldSrcAssetConverter.DiligentLoader COMMAND UtilGoldSrcAssetConverterDiligentLoaderTests "${UTILGOLDSRCASSETCONVERTER_TEST_OUTPUT}")
    set_tests_properties(UtilGoldSrcAssetConverter.DiligentLoader PROPERTIES FIXTURES_REQUIRED UtilGoldSrcAssetConverterOutputs)
  endif()
endif()
