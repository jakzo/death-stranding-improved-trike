#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <xinput.h>
#include "MinHook.h"
#include "sdk.hpp"
#include <algorithm>
#include <atomic>
#include <cstdio>
namespace {
using GetState = DWORD(WINAPI *)(DWORD, XINPUT_STATE *);
GetState original[8]{};
SRWLOCK gate = SRWLOCK_INIT;
void *owner{};
std::atomic<bool> active{};
std::atomic<unsigned> testButtons{};
std::atomic<ULONGLONG> buttonsUntil{};
std::atomic<float> testLean{};
std::atomic<ULONGLONG> testUntil{};
unsigned hooks{};
XINPUT_GAMEPAD testPad{};
SRWLOCK testGate = SRWLOCK_INIT;
std::atomic<ULONGLONG> padUntil{};
DWORD raw(int index, DWORD user, XINPUT_STATE *out) {
    auto result = original[index](user, out);
    if (out && user == 0 && GetTickCount64() < padUntil) {
        if (result != ERROR_SUCCESS)
            *out = {};
        AcquireSRWLockShared(&testGate);
        out->Gamepad = testPad;
        ReleaseSRWLockShared(&testGate);
        out->dwPacketNumber = DWORD(GetTickCount64());
        result = ERROR_SUCCESS;
    }
    if (out && user == 0 && active && GetTickCount64() < testUntil) {
        if (result != ERROR_SUCCESS)
            *out = {};
        out->Gamepad.sThumbRY = SHORT(testLean.load() * 32767);
        result = ERROR_SUCCESS;
    }
    if (out && user == 0 && GetTickCount64() < buttonsUntil) {
        if (result != ERROR_SUCCESS)
            *out = {};
        out->Gamepad.wButtons = WORD(testButtons.load());
        out->dwPacketNumber = DWORD(GetTickCount64());
        result = ERROR_SUCCESS;
    }
    // If no physical pad is connected, report a brief neutral state before
    // disconnecting. Otherwise the game can retain the last simulated trigger.
    auto latest = std::max(padUntil.load(), std::max(buttonsUntil.load(), testUntil.load()));
    auto now = GetTickCount64();
    if (out && user == 0 && result != ERROR_SUCCESS && latest && now >= latest &&
        now < latest + 500) {
        *out = {};
        out->dwPacketNumber = DWORD(now);
        result = ERROR_SUCCESS;
    }
    return result;
}
DWORD dispatch(int index, DWORD user, XINPUT_STATE *out) {
    auto result = raw(index, user, out);
    if (result == ERROR_SUCCESS && out && active)
        out->Gamepad.sThumbRY = 0;
    return result;
}
template <int I> DWORD WINAPI stateHook(DWORD u, XINPUT_STATE *s) {
    return dispatch(I, u, s);
}
} // namespace
extern "C" __declspec(dllexport) DWORD DSDevInputReadRawV2(DWORD user, XINPUT_STATE *out) {
    return original[0] ? raw(0, user, out) : ERROR_DEVICE_NOT_CONNECTED;
}
extern "C" __declspec(dllexport) int DSDevInputRegisterV2(void *who) {
    AcquireSRWLockExclusive(&gate);
    bool ok = !owner || owner == who;
    if (ok)
        owner = who;
    ReleaseSRWLockExclusive(&gate);
    return ok;
}
extern "C" __declspec(dllexport) void DSDevInputSetActiveV2(void *who, int value) {
    AcquireSRWLockShared(&gate);
    if (owner == who)
        active = value != 0;
    ReleaseSRWLockShared(&gate);
}
extern "C" __declspec(dllexport) void DSDevInputUnregisterV2(void *who) {
    AcquireSRWLockExclusive(&gate);
    if (owner == who) {
        active = false;
        owner = nullptr;
        testUntil = 0;
    }
    ReleaseSRWLockExclusive(&gate);
}
extern "C" __declspec(dllexport) int DSDevStart(const DSDevHostApi *h, const char *) {
    if (!h || h->abi != DSDEV_ABI || h->size < sizeof(DSDevHostApi) || MH_Initialize() != MH_OK)
        return 0;
    const wchar_t *names[] = {L"xinput1_4.dll", L"xinput1_3.dll", L"xinput9_1_0.dll",
                              L"xinputuap.dll"};
    GetState wrappers[] = {stateHook<0>, stateHook<1>, stateHook<2>, stateHook<3>,
                           stateHook<4>, stateHook<5>, stateHook<6>, stateHook<7>};
    void *targets[8]{};
    for (int i = 0; i < 4; ++i) {
        auto module = LoadLibraryExW(names[i], nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
        if (!module)
            continue;
        for (int ex = 0; ex < 2; ++ex) {
            auto target = GetProcAddress(module, ex ? MAKEINTRESOURCEA(100) : "XInputGetState");
            if (!target)
                continue;
            bool duplicate = false;
            for (unsigned j = 0; j < hooks; ++j)
                if (targets[j] == target)
                    duplicate = true;
            if (duplicate || hooks == 8)
                continue;
            if (MH_CreateHook(target, wrappers[hooks],
                              reinterpret_cast<void **>(&original[hooks])) == MH_OK) {
                targets[hooks] = target;
                MH_QueueEnableHook(target);
                ++hooks;
            }
        }
    }
    if (!original[0] || MH_ApplyQueued() != MH_OK) {
        MH_RemoveHook(MH_ALL_HOOKS);
        MH_Uninitialize();
        hooks = 0;
        return 0;
    }
    h->log("Resident rider-input host installed; vertical camera suppression is scoped to active "
           "mounted custom physics");
    return 1;
}
extern "C" __declspec(dllexport) int DSDevStop() {
    return hooks == 0;
}
extern "C" __declspec(dllexport) int DSDevCommand(const char *command, char *out, std::size_t n) {
    float lean{}, seconds{};
    unsigned buttons{};
    float lt{}, rt{}, lx{}, ly{}, rx{}, ry{};
    if (sscanf_s(command, "testpad %f %f %f %f %f %f %f", &lt, &rt, &lx, &ly, &rx, &ry, &seconds) ==
        7) {
        AcquireSRWLockExclusive(&testGate);
        testPad = {};
        testPad.bLeftTrigger = BYTE(std::clamp(lt, 0.f, 1.f) * 255);
        testPad.bRightTrigger = BYTE(std::clamp(rt, 0.f, 1.f) * 255);
        testPad.sThumbLX = SHORT(std::clamp(lx, -1.f, 1.f) * 32767);
        testPad.sThumbLY = SHORT(std::clamp(ly, -1.f, 1.f) * 32767);
        testPad.sThumbRX = SHORT(std::clamp(rx, -1.f, 1.f) * 32767);
        testPad.sThumbRY = SHORT(std::clamp(ry, -1.f, 1.f) * 32767);
        padUntil = GetTickCount64() + ULONGLONG(std::clamp(seconds, 0.f, 2.f) * 1000);
        ReleaseSRWLockExclusive(&testGate);
    }
    if (sscanf_s(command, "testbuttons %x %f", &buttons, &seconds) == 2) {
        testButtons = buttons;
        buttonsUntil = GetTickCount64() + ULONGLONG(std::clamp(seconds, 0.f, 2.f) * 1000);
    }
    if (sscanf_s(command, "testlean %f %f", &lean, &seconds) == 2) {
        testLean = std::clamp(lean, -1.f, 1.f);
        testUntil = GetTickCount64() + ULONGLONG(std::clamp(seconds, 0.f, 2.f) * 1000);
    }
    snprintf(out, n, "hooks=%u active=%d client=%d testLean=%g remainingMs=%lld", hooks,
             active.load(), owner != nullptr, testLean.load(),
             static_cast<long long>(testUntil.load()) - static_cast<long long>(GetTickCount64()));
    return 1;
}
