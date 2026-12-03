#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include "MinHook.h"
#include "sdk.hpp"
#include <cstdint>
#include <cstdio>
namespace {
using Step = void (*)(void *, float);
using Callback = int (*)(void *, void *);
using Park = void (*)(void *);
Park originalPark{};
Step original{};
SRWLOCK gate = SRWLOCK_INIT;
Callback callback{};
void *owner{}, *context{};
bool installed{};
const DSDevHostApi *host{};
std::uint64_t hash(const unsigned char *p) {
    std::uint64_t h = 14695981039346656037ull;
    for (int i = 0; i < 32; ++i)
        h = (h ^ p[i]) * 1099511628211ull;
    return h;
}
int invoke(Callback fn, void *u, void *entity) {
    __try {
        return fn(u, entity);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        host->log("Constraint callback fault");
        return 0;
    }
}
void dispatch(void *entity, float dt) {
    AcquireSRWLockShared(&gate);
    if (callback)
        invoke(callback, context, entity);
    ReleaseSRWLockShared(&gate);
    original(entity, dt);
}
void parkDispatch(void *entity) {
    AcquireSRWLockShared(&gate);
    bool custom = callback && invoke(callback, context, entity);
    ReleaseSRWLockShared(&gate);
    if (!custom)
        originalPark(entity);
}
} // namespace
extern "C" __declspec(dllexport) int DSDevConstraintRegisterV2(void *who, Callback fn, void *u) {
    AcquireSRWLockExclusive(&gate);
    if (owner && owner != who) {
        ReleaseSRWLockExclusive(&gate);
        return 0;
    }
    owner = who;
    callback = fn;
    context = u;
    ReleaseSRWLockExclusive(&gate);
    return 1;
}
extern "C" __declspec(dllexport) void DSDevConstraintUnregisterV2(void *who) {
    AcquireSRWLockExclusive(&gate);
    if (owner == who) {
        callback = nullptr;
        owner = context = nullptr;
    }
    ReleaseSRWLockExclusive(&gate);
}
extern "C" __declspec(dllexport) int DSDevStart(const DSDevHostApi *h, const char *) {
    if (!h || h->abi != DSDEV_ABI || h->size < sizeof(DSDevHostApi))
        return 0;
    host = h;
    auto *p = reinterpret_cast<unsigned char *>(h->gameBase + 0x34d1fb0);
    // Supported Director's Cut build fingerprint.
    auto *park = reinterpret_cast<unsigned char *>(h->gameBase + 0x34d3230);
    if (hash(park) != 0x108e9c7b145032feull)
        return 0;
    if (MH_Initialize() != MH_OK)
        return 0;
    if (hash(p) != 0x5099394a9cd226acull) {
        MH_Uninitialize();
        return 0;
    }
    if (MH_CreateHook(p, dispatch, reinterpret_cast<void **>(&original)) != MH_OK) {
        MH_Uninitialize();
        return 0;
    }
    if (MH_CreateHook(park, parkDispatch, reinterpret_cast<void **>(&originalPark)) != MH_OK) {
        MH_RemoveHook(MH_ALL_HOOKS);
        MH_Uninitialize();
        return 0;
    }
    if (MH_EnableHook(MH_ALL_HOOKS) != MH_OK) {
        MH_RemoveHook(MH_ALL_HOOKS);
        MH_Uninitialize();
        return 0;
    }
    installed = true;
    h->log("Permanent native position-hold and parking dispatcher installed");
    return 1;
}
extern "C" __declspec(dllexport) int DSDevStop() {
    return !installed;
}
extern "C" __declspec(dllexport) int DSDevCommand(const char *, char *out, std::size_t n) {
    snprintf(out, n, "installed=%d client=%d; resident until game exit", installed,
             callback != nullptr);
    return 1;
}
