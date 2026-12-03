#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "MinHook.h"
#include "prologues.hpp"
#include <cstring>
#include <iostream>
void replacement() {}
int main() {
    if (MH_Initialize() != MH_OK)
        return 1;
    for (const auto &entry : prologues) {
        auto *memory = static_cast<unsigned char *>(
            VirtualAlloc(nullptr, 4096, MEM_RESERVE | MEM_COMMIT, PAGE_EXECUTE_READWRITE));
        if (!memory)
            return 2;
        memcpy(memory, entry.bytes, 64);
        void *original = nullptr;
        auto status = MH_CreateHook(memory, &replacement, &original);
        if (status != MH_OK) {
            std::cerr << "Cannot relocate " << entry.name << " status " << status << "\n";
            return 3;
        }
        if (MH_EnableHook(memory) != MH_OK || MH_DisableHook(memory) != MH_OK ||
            memcmp(memory, entry.bytes, 64)) {
            std::cerr << "Hook restoration failure\n";
            return 4;
        }
        MH_RemoveHook(memory);
        VirtualFree(memory, 0, MEM_RELEASE);
        std::cout << "PASS native prologue relocation and byte restoration: " << entry.name << "\n";
    }
    MH_Uninitialize();
    return 0;
}
