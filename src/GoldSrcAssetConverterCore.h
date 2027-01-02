#if !defined(GOLDSRC_ASSET_CONVERTER_CORE_H)
#    define GOLDSRC_ASSET_CONVERTER_CORE_H

#    ifdef _WIN32
#        pragma once
#    endif

#    include "GoldSrcAssetConverterVersions.h"
#    include "IUtilGoldSrcAssetConverter.h"

#    include <cstdint>

//The converter behind IUtilGoldSrcAssetConverter, linked into UtilGoldSrcAssetConverter.dll and the converter tests.
//Callers outside this project use the interface instead.
namespace GoldSrcAssetConverter
{
//Supported numerical domain of the optional point-light node metadata (GoldSrcBSPExtrasSchema.md). Keep in sync with
//GoldSrcRender::MinForwardPlusPointCutoffLux / MaxForwardPlusPointCutoffLux of the renderer that reads it.
constexpr double MinForwardPlusCutoffLux = 1e-6;
constexpr double MaxForwardPlusCutoffLux = 1e6;

//Version of the render manifest <resource>.manifest.json (docs/BSPConversion.md, "Render manifest").
constexpr std::uint32_t RenderManifestSchemaVersion = 2;

//Version of the studio package manifest <name>.manifest.json (docs/GoldSrcStudioExtrasSchema.md, "Manifest").
constexpr std::uint32_t StudioManifestSchemaVersion = 1;

//See IUtilGoldSrcAssetConverter::ConvertBSP.
BSPConversionSummary ConvertBSP(const BSPConversionRequestView& request) noexcept;

//See IUtilGoldSrcAssetConverter::FindWAD3Texture.
bool FindWAD3Texture(const std::uint8_t* pWad, std::uint64_t wadBytes, const char* szName, ResolvedTexture* pTexture) noexcept;

//See IUtilGoldSrcAssetConverter::ConvertMDL.
MDLConversionSummary ConvertMDL(const MDLConversionRequestView& request) noexcept;

//See IUtilGoldSrcAssetConverter::ComputeMDLCacheKey.
MDLCacheKeySummary ComputeMDLCacheKey(const MDLConversionRequestView& request) noexcept;

//See IUtilGoldSrcAssetConverter::UpdateShadowProxy.
ShadowProxySummary UpdateShadowProxy(const ShadowProxyRequestView& request) noexcept;
} // namespace GoldSrcAssetConverter

#endif
