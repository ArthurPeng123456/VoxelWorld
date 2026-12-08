// Symbolized crash trace for the command line tools.
//
// A wrong pointer in the terrain pipeline shows up as a bare 0xC0000005 with no
// hint about which of the thousands of chunk samples went out of bounds. Debug
// and RelWithDebInfo binaries carry a PDB, so an unhandled exception can be
// reported as file:line instead of an address that has to be matched against a
// map file by hand.
//
// This lives in its own translation unit on purpose: <windows.h> must not be
// pulled into a header that other code sees, and the rest of the project builds
// without the min/max macros.

#include <cstdio>
#include <iterator>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <dbghelp.h>
#pragma comment(lib, "dbghelp.lib")
#endif

namespace voxel {

#ifdef _WIN32

namespace {

LONG WINAPI reportCrash(EXCEPTION_POINTERS* info) {
    const auto* record = info->ExceptionRecord;
    std::fprintf(stderr, "\nfatal: exception 0x%08lx at %p\n", record->ExceptionCode,
                 record->ExceptionAddress);
    SymSetOptions(SYMOPT_LOAD_LINES | SYMOPT_UNDNAME | SYMOPT_DEFERRED_LOADS | SYMOPT_NO_PROMPTS);
    SymInitialize(GetCurrentProcess(), nullptr, TRUE);
    void* frames[96];
    const USHORT count = CaptureStackBackTrace(0, USHORT(std::size(frames)), frames, nullptr);
    for (USHORT i = 0; i < count; ++i) {
        char storage[sizeof(SYMBOL_INFO) + 256]{};
        auto* symbol = reinterpret_cast<SYMBOL_INFO*>(storage);
        symbol->SizeOfStruct = sizeof(SYMBOL_INFO);
        symbol->MaxNameLen = 255;
        DWORD64 offset = 0;
        const auto address = reinterpret_cast<DWORD64>(frames[i]);
        IMAGEHLP_LINE64 line{};
        line.SizeOfStruct = sizeof(line);
        DWORD displacement = 0;
        if (!SymFromAddr(GetCurrentProcess(), address, &offset, symbol)) {
            std::fprintf(stderr, "  %2d %p\n", int(i), frames[i]);
            continue;
        }
        if (SymGetLineFromAddr64(GetCurrentProcess(), address, &displacement, &line))
            std::fprintf(stderr, "  %2d %s:%lu  %s +0x%llx\n", int(i), line.FileName, line.LineNumber,
                         symbol->Name, offset);
        else
            std::fprintf(stderr, "  %2d %s +0x%llx\n", int(i), symbol->Name, offset);
    }
    std::fflush(stderr);
    return EXCEPTION_CONTINUE_SEARCH;
}

}  // namespace

void installCrashTrace() { SetUnhandledExceptionFilter(reportCrash); }

#else

void installCrashTrace() {}

#endif

}  // namespace voxel