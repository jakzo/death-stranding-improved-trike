#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include "MinHook.h"
#include "sdk.hpp"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
namespace {
// The caller tests AL and rebuilds dependent settings when this returns true.
// Dropping this return value spuriously runs that path on ordinary frames.
using Update = bool (*)(void *, void *);
Update original{};
using Sync = void (*)(void *, void *);
Sync originalSync{};
void *syncTarget{};
using Layout = bool (*)();
Layout originalLayout{};
void *layoutTarget{};
SRWLOCK layoutGate = SRWLOCK_INIT;

using Canvas = void (*)(float *, float, float);
Canvas originalCanvas{};
void *canvasTarget{};
SRWLOCK canvasGate = SRWLOCK_INIT;
std::atomic<int> canvasCalls{};
std::atomic<float> canvasW{}, canvasH{};
using Perspective = void (*)(unsigned char *, void *);
Perspective originalPerspective{};
void *perspectiveTarget{};
std::atomic<int> perspectiveCalls{};
const DSDevHostApi *host{};
void *target{};
HWND window{};
std::atomic<bool> enabled{true};
std::atomic<int> width{}, height{}, calls{}, requests{};
std::atomic<int> layoutCalls{}, layoutFits{};
std::atomic<int> nativeChanges{};
std::atomic<bool> restore{};
HANDLE restored{};
int lastWidth{}, lastHeight{};
std::atomic<int> savedWidth{}, savedHeight{};
std::atomic<int> requestedWindowed{-1};
ULONGLONG lastRequest{};
SRWLOCK gate = SRWLOCK_INIT, syncGate = SRWLOCK_INIT;
bool installed{};
BOOL CALLBACK findWindow(HWND w, LPARAM) {
    DWORD pid{};
    GetWindowThreadProcessId(w, &pid);
    if (pid == GetCurrentProcessId() && IsWindowVisible(w) && !GetWindow(w, GW_OWNER)) {
        window = w;
        return FALSE;
    }
    return TRUE;
}
void sync(void *profile, void *manager) {
    AcquireSRWLockShared(&syncGate);
    // This function only reads these three fields from the manager. Keep the
    // startup-supported resolution in settings.cfg, while rendering at the
    // unrestricted dimensions. Other graphics settings and window mode persist.
    if (enabled && savedWidth > 0) {
        alignas(16) unsigned char copy[0x410]{};
        memcpy(copy + 0x3f8, static_cast<unsigned char *>(manager) + 0x3f8, 8);
        copy[0x408] = static_cast<unsigned char *>(manager)[0x408];
        *reinterpret_cast<int *>(copy + 0x3f8) = savedWidth;
        *reinterpret_cast<int *>(copy + 0x3fc) = savedHeight;
        originalSync(profile, copy);
    } else
        originalSync(profile, manager);
    ReleaseSRWLockShared(&syncGate);
}
bool readable(void *p, size_t n) {
    MEMORY_BASIC_INFORMATION m{};
    return p && VirtualQuery(p, &m, sizeof(m)) && m.State == MEM_COMMIT &&
           !(m.Protect & (PAGE_NOACCESS | PAGE_GUARD)) &&
           reinterpret_cast<uintptr_t>(p) + n <=
               reinterpret_cast<uintptr_t>(m.BaseAddress) + m.RegionSize;
}
// Decima's UI projections use X/Z for screen coordinates and Y for depth.
// Scale both clip-space axes about the screen centre. At narrow ratios this
// fits the authored 16:9 canvas by width without changing the gameplay camera.
void fitProjection(float *matrix, float ratio) {
    if (enabled && ratio > 0 && ratio < 16.f / 9) {
        float scale = ratio / (16.f / 9);
        for (int j = 0; j < 4; ++j) {
            matrix[j * 4] *= scale;
            matrix[j * 4 + 2] *= scale;
        }
    }
}
void canvas(float *p, float w, float h) {
    AcquireSRWLockShared(&canvasGate);
    originalCanvas(p, w, h);
    ++canvasCalls;
    canvasW = w;
    canvasH = h;
    if (height > 0)
        fitProjection(*reinterpret_cast<float **>(reinterpret_cast<unsigned char *>(p) + 0x18) +
                          0x80 / 4,
                      float(width) / height);
    ReleaseSRWLockShared(&canvasGate);
}
void perspective(unsigned char *p, void *camera) {
    AcquireSRWLockShared(&canvasGate);
    int i = *reinterpret_cast<int *>(p + 0x10);
    originalPerspective(p, camera);
    ++perspectiveCalls;
    if (height > 0)
        fitProjection(reinterpret_cast<float *>(*reinterpret_cast<unsigned char **>(p + 0x18) +
                                                i * 0xc0 + 0x80),
                      float(width) / height);
    ReleaseSRWLockShared(&canvasGate);
}
bool layout() {
    AcquireSRWLockShared(&layoutGate);
    ++layoutCalls;
    bool result = originalLayout();
    auto renderer = *reinterpret_cast<unsigned char **>(host->gameBase + 0x548c210);
    float ratio = *reinterpret_cast<float *>(renderer + 0x5ba1f8);
    if (ratio > 0) {
        auto players = *reinterpret_cast<unsigned char **>(host->gameBase + 0x54a3930);
        if (readable(players, 0x48)) {
            int count = *reinterpret_cast<int *>(players + 0x38);
            auto list = *reinterpret_cast<unsigned char ***>(players + 0x40);
            if (count > 0 && count < 32 && readable(list, count * sizeof(void *)))
                for (int i = 0; i < count; ++i) {
                    auto player = list[i];
                    if (!readable(player, 0xd8) || *reinterpret_cast<int *>(player + 0x88) != 0)
                        continue;
                    auto component = *reinterpret_cast<unsigned char **>(player + 0xd0);
                    if (!readable(component, 0x618))
                        break;
                    auto ui = *reinterpret_cast<unsigned char **>(component + 0x610);
                    if (readable(ui, 0x290)) {
                        if (enabled && ratio < 16.f / 9) {
                            fitProjection(reinterpret_cast<float *>(ui + 0x250), ratio);
                            ++layoutFits;
                        }
                    }
                    break;
                }
        }
    }
    if (enabled && ratio > 0 && ratio < 16.f / 9)
        reinterpret_cast<bool (*)(void *, float, float)>(host->gameBase +
                                                         0x3563d30)(nullptr, 1920.f, 1080.f);
    ReleaseSRWLockShared(&layoutGate);
    return result;
}
void queue(void *manager, int w, int h, int mode = -1) {
    int values[0x22];
    for (auto &v : values)
        v = -1;
    reinterpret_cast<void (*)(void *, int *)>(host->gameBase + 0x26e2730)(manager, values);
    auto request = reinterpret_cast<int *>(host->gameBase + 0x49b4250);
    // The native apply path requires valid monitor coordinates and mode, even
    // for a size-only request. Merge any pending user settings into that snapshot.
    for (int i = 0; i < 0x22; ++i)
        if (request[i] != -1)
            values[i] = request[i];
    if (w > 0) {
        values[0] = w;
        values[1] = h;
    }
    if (mode >= 0)
        values[3] = mode;
    memcpy(request, values, sizeof(values));
    *reinterpret_cast<unsigned char *>(host->gameBase + 0x548d74d) = 1;
}
bool update(void *manager, void *profile) {
    AcquireSRWLockShared(&gate);
    ++calls;
    auto renderer = *reinterpret_cast<unsigned char **>(host->gameBase + 0x548c210);
    bool queued = false;
    if (!savedWidth) {
        savedWidth = *reinterpret_cast<int *>(static_cast<unsigned char *>(manager) + 0x3f8);
        savedHeight = *reinterpret_cast<int *>(static_cast<unsigned char *>(manager) + 0x3fc);
    }
    bool restoring = restore.exchange(false);
    if (restoring) {
        queue(manager, savedWidth, savedHeight);
        queued = true;
    }
    int mode = requestedWindowed.exchange(-1);
    if (mode >= 0) {
        queue(manager, 0, 0, mode);
        queued = true;
    }
    if (enabled && IsWindow(window) && !IsIconic(window)) {
        RECT r{};
        if (GetClientRect(window, &r)) {
            int w = r.right - r.left, h = r.bottom - r.top;
            width = w;
            height = h;
            int renderW = *reinterpret_cast<int *>(static_cast<unsigned char *>(manager) + 0x3f8),
                renderH = *reinterpret_cast<int *>(static_cast<unsigned char *>(manager) + 0x3fc);
            if (w >= 320 && h >= 240 && (renderW != w || renderH != h) &&
                (w != lastWidth || h != lastHeight || GetTickCount64() - lastRequest > 2000)) {
                // Use the Graphics Settings queue. Its native update flushes render work
                // before reallocating buffers on the correct thread.
                queue(manager, w, h, mode);
                lastWidth = w;
                lastHeight = h;
                lastRequest = GetTickCount64();
                ++requests;
                queued = true;
            }
        }
    }
    if (queued)
        reinterpret_cast<void (*)(void *)>(host->gameBase + 0x19f0b00)(renderer);
    bool changed = original(manager, profile);
    if (changed)
        ++nativeChanges;
    if (restoring)
        SetEvent(restored);
    ReleaseSRWLockShared(&gate);
    return changed;
}
} // namespace
extern "C" __declspec(dllexport) int DSDevStart(const DSDevHostApi *h, const char *) {
    if (!h || h->abi != DSDEV_ABI || h->size < sizeof(DSDevHostApi))
        return 0;
    host = h;
    EnumWindows(findWindow, 0);
    if (!window)
        return 0;
    target = reinterpret_cast<void *>(h->gameBase + 0x26e1750);
    const unsigned char signature[]{0x48, 0x89, 0x5c, 0x24, 0x18, 0x55, 0x56, 0x57,
                                    0x41, 0x54, 0x41, 0x55, 0x41, 0x56, 0x41, 0x57};
    if (!readable(target, sizeof(signature)) || memcmp(target, signature, sizeof(signature)))
        return 0;
    syncTarget = reinterpret_cast<void *>(h->gameBase + 0x26e2b20);
    const unsigned char syncSignature[]{0x48, 0x8b, 0xc4, 0x48, 0x89, 0x58, 0x10, 0x48,
                                        0x89, 0x70, 0x18, 0x48, 0x89, 0x78, 0x20};
    if (!readable(syncTarget, sizeof(syncSignature)) ||
        memcmp(syncTarget, syncSignature, sizeof(syncSignature)))
        return 0;
    layoutTarget = reinterpret_cast<void *>(h->gameBase + 0x3563b60);
    canvasTarget = reinterpret_cast<void *>(h->gameBase + 0x1bf25c0);
    perspectiveTarget = reinterpret_cast<void *>(h->gameBase + 0x1bf38b0);
    const unsigned char layoutSignature[]{0x48, 0x8b, 0xc4, 0x48, 0x81, 0xec, 0xb8, 0, 0, 0};
    const unsigned char canvasSignature[]{0x48, 0x8b, 0xc4, 0x48, 0x81, 0xec, 0xa8, 0, 0, 0};
    const unsigned char perspectiveSignature[]{0x48, 0x8b, 0xc4, 0x48, 0x89, 0x58, 8,    0x48,
                                               0x89, 0x70, 0x10, 0x57, 0x48, 0x81, 0xec, 0x40};
    if (!readable(layoutTarget, sizeof(layoutSignature)) ||
        memcmp(layoutTarget, layoutSignature, sizeof(layoutSignature)) ||
        !readable(canvasTarget, sizeof(canvasSignature)) ||
        memcmp(canvasTarget, canvasSignature, sizeof(canvasSignature)) ||
        !readable(perspectiveTarget, sizeof(perspectiveSignature)) ||
        memcmp(perspectiveTarget, perspectiveSignature, sizeof(perspectiveSignature)))
        return 0;
    restored = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    if (!restored)
        return 0;
    if (MH_Initialize() != MH_OK)
        return 0;
    if (MH_CreateHook(target, update, reinterpret_cast<void **>(&original)) != MH_OK ||
        MH_CreateHook(syncTarget, sync, reinterpret_cast<void **>(&originalSync)) != MH_OK ||
        MH_CreateHook(layoutTarget, layout, reinterpret_cast<void **>(&originalLayout)) != MH_OK ||
        MH_CreateHook(canvasTarget, canvas, reinterpret_cast<void **>(&originalCanvas)) != MH_OK ||
        MH_EnableHook(MH_ALL_HOOKS) != MH_OK) {
        MH_Uninitialize();
        return 0;
    }
    if (MH_CreateHook(perspectiveTarget, perspective,
                      reinterpret_cast<void **>(&originalPerspective)) != MH_OK ||
        MH_EnableHook(perspectiveTarget) != MH_OK) {
        MH_DisableHook(MH_ALL_HOOKS);
        MH_Uninitialize();
        return 0;
    }
    installed = true;
    h->log("Independent screen-aspect plugin loaded; native graphics request path");
    return 1;
}
extern "C" __declspec(dllexport) int DSDevStop() {
    if (!installed) {
        if (restored)
            CloseHandle(restored);
        return 1;
    }
    enabled = false;
    restore = true;
    if (WaitForSingleObject(restored, 5000) != WAIT_OBJECT_0)
        return 0;
    MH_DisableHook(MH_ALL_HOOKS);
    AcquireSRWLockExclusive(&gate);
    ReleaseSRWLockExclusive(&gate);
    AcquireSRWLockExclusive(&syncGate);
    ReleaseSRWLockExclusive(&syncGate);
    AcquireSRWLockExclusive(&layoutGate);
    ReleaseSRWLockExclusive(&layoutGate);
    AcquireSRWLockExclusive(&canvasGate);
    ReleaseSRWLockExclusive(&canvasGate);
    MH_RemoveHook(MH_ALL_HOOKS);
    MH_Uninitialize();
    installed = false;
    CloseHandle(restored);
    restored = nullptr;
    return 1;
}
extern "C" __declspec(dllexport) int DSDevCommand(const char *cmd, char *out, size_t n) {
    if (!strcmp(cmd, "refresh")) {
        AcquireSRWLockExclusive(&gate);
        lastWidth = lastHeight = 0;
        ReleaseSRWLockExclusive(&gate);
    } else if (!strcmp(cmd, "windowed 0"))
        requestedWindowed = 0;
    else if (!strcmp(cmd, "windowed 1"))
        requestedWindowed = 1;
    else if (strcmp(cmd, "status"))
        return 0;
    snprintf(out, n,
             "screen=%dx%d aspect=%.6f updates=%d requests=%d nativeChanges=%d layouts=%d fits=%d "
             "canvas=%d %.1fx%.1f perspective=%d",
             int(width), int(height), height ? float(width) / height : 0.f, int(calls),
             int(requests), int(nativeChanges), int(layoutCalls), int(layoutFits), int(canvasCalls),
             float(canvasW), float(canvasH), int(perspectiveCalls));
    return 1;
}
