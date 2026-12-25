#if !defined(FREEIMAGE_MEMORY_H)
#    define FREEIMAGE_MEMORY_H

#    ifdef _WIN32
#        pragma once
#        ifndef NOMINMAX
#            define NOMINMAX
#        endif
//FreeImage.h declares its own BOOL, DWORD, RGBQUAD and so on unless windows.h, which defines _WINDOWS_, came first.
#        include <windows.h>
#    endif

#    include <FreeImage.h>

#    include <memory>

//Owners of FreeImage's objects.
namespace GoldSrcAssetConverter
{
struct FreeImageBitmapDeleter
{
    void operator()(FIBITMAP* pBitmap) const
    {
        FreeImage_Unload(pBitmap);
    }
};

struct FreeImageMemoryDeleter
{
    void operator()(FIMEMORY* pMemory) const
    {
        FreeImage_CloseMemory(pMemory);
    }
};

using FreeImageBitmapPtr = std::unique_ptr<FIBITMAP, FreeImageBitmapDeleter>;
using FreeImageMemoryPtr = std::unique_ptr<FIMEMORY, FreeImageMemoryDeleter>;
} // namespace GoldSrcAssetConverter

#endif
