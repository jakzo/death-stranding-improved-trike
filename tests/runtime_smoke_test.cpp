#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "runtime/sdk.hpp"
#include <iostream>
int wmain(int argc, wchar_t **argv) {
    if (argc != 8)
        return 2;
    // Keep modules resident until this test process exits. The host has a worker
    // thread and must not be freed while that thread is returning.
    for (int i = 1; i < argc; ++i) {
        HMODULE module = LoadLibraryW(argv[i]);
        if (!module) {
            std::cerr << "DLL load failed: " << GetLastError() << "\n";
            return 1;
        }
        if (i == 1)
            continue; // DSDevHost bootstraps through DllMain.
        auto start = reinterpret_cast<DSDevStartFn>(GetProcAddress(module, "DSDevStart"));
        auto stop = reinterpret_cast<DSDevStopFn>(GetProcAddress(module, "DSDevStop"));
        if (!start || !stop || !GetProcAddress(module, "DSDevCommand")) {
            std::cerr << "Missing plugin ABI export\n";
            return 1;
        }
        DSDevHostApi invalid{};
        invalid.abi = DSDEV_ABI;
        if (start(nullptr, "") || start(&invalid, "") || !stop()) {
            std::cerr << "Invalid ABI accepted or unstarted plugin cannot stop\n";
            return 1;
        }
    }
    std::cout << "PASS DLL dependencies, exported plugin ABI and invalid-start rejection\n";
    return 0;
}
