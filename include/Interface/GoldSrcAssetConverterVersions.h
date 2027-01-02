#if !defined(GOLDSRC_ASSET_CONVERTER_VERSIONS_H)
#    define GOLDSRC_ASSET_CONVERTER_VERSIONS_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include <cstdint>

//The versions of the converter's output. A loaded converter gives its own in the summaries of its conversions; a caller
//that only looks up packages converted before, without the converter, takes them from here.
namespace GoldSrcAssetConverter
{
//Changes whenever the same input converts to different output; part of the cache key (see BSPConversionSummary).
constexpr std::uint32_t ConverterVersion = 58;

//Version of the extras.goldsrc schema (docs/GoldSrcBSPExtrasSchema.md).
constexpr std::uint32_t ExtrasSchemaVersion = 22;

//Changes whenever the same studio model converts to different output; part of its cache key (see MDLConversionSummary).
constexpr std::uint32_t StudioConverterVersion = 16;

//Version of the studio extras.goldsrc schema (docs/GoldSrcStudioExtrasSchema.md).
constexpr std::uint32_t StudioExtrasSchemaVersion = 3;
} // namespace GoldSrcAssetConverter

#endif
