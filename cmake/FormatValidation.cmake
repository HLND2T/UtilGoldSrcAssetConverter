# Formatting check of include/, src/, tests/ and tools/ with the shared MetaHookSv/FormatValidation tooling
# (clang-format 23.1.3, DiligentCore style); thirdparty/ is not scanned. FORMAT_VALIDATION_SOURCE_PATH may point to a
# local copy; empty fetches the pinned commit.
if(NOT DEFINED FORMAT_VALIDATION_SOURCE_PATH)
  set(FORMAT_VALIDATION_SOURCE_PATH "$ENV{FORMAT_VALIDATION_SOURCE_PATH}" CACHE PATH
    "FormatValidation source tree; empty fetches the pinned tooling")
endif()
if(FORMAT_VALIDATION_SOURCE_PATH)
  get_filename_component(_format_validation_source "${FORMAT_VALIDATION_SOURCE_PATH}"
    ABSOLUTE BASE_DIR "${CMAKE_CURRENT_LIST_DIR}/..")
else()
  include(FetchContent)
  FetchContent_Declare(utilgoldsrcassetconverter_format_validation
    GIT_REPOSITORY https://github.com/MetaHookSv/FormatValidation.git
    GIT_TAG 9be498ac76c40c14a58d6ae5b2a18d99f6b23e9b # v1.1.0
    GIT_SUBMODULES ""
    # Populate the tooling without configuring its own test project.
    SOURCE_SUBDIR cmake)
  FetchContent_MakeAvailable(utilgoldsrcassetconverter_format_validation)
  set(_format_validation_source "${utilgoldsrcassetconverter_format_validation_SOURCE_DIR}")
endif()
foreach(_format_validation_file .clang-format clang-format-validate.py cmake/FormatValidation.cmake)
  if(NOT EXISTS "${_format_validation_source}/${_format_validation_file}")
    message(FATAL_ERROR "FORMAT_VALIDATION_SOURCE_PATH is missing ${_format_validation_file}: ${_format_validation_source}")
  endif()
endforeach()
include("${_format_validation_source}/cmake/FormatValidation.cmake")
format_validation_add_component(UtilGoldSrcAssetConverter "${CMAKE_CURRENT_SOURCE_DIR}" DIRECTORIES include src tests tools)
