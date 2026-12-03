#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include "MinHook.h"
#include "pose_bindings.hpp"
#include "sdk.hpp"
#include <cstdint>
#include <cstdio>
namespace {
using Step = void (*)(void *, float);
using Callback = void (*)(void *, void *);
Step original[2]{};
SRWLOCK gate = SRWLOCK_INIT;
Callback callback{};
void *owner{}, *user{};
const DSDevHostApi *host{};
bool installed{};
std::uint64_t hash(const unsigned char *p) {
    std::uint64_t h = 14695981039346656037ull;
    for (int i = 0; i < 32; ++i)
        h = (h ^ p[i]) * 1099511628211ull;
    return h;
}
void guarded(Callback fn, void *u, void *e) {
    __try {
        fn(u, e);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        host->log("Pose callback exception");
    }
}
void dispatch(int which, void *e, float dt) {
    original[which](e, dt);
    AcquireSRWLockShared(&gate);
    if (callback)
        guarded(callback, user, e);
    ReleaseSRWLockShared(&gate);
}
void idle(void *e, float dt) {
    dispatch(0, e, dt);
}
void driving(void *e, float dt) {
    dispatch(1, e, dt);
}
} // namespace
extern "C" __declspec(dllexport) int DSDevPoseRegister(void *who, Callback fn, void *context) {
    AcquireSRWLockExclusive(&gate);
    if (owner && owner != who) {
        ReleaseSRWLockExclusive(&gate);
        return 0;
    }
    owner = who;
    callback = fn;
    user = context;
    ReleaseSRWLockExclusive(&gate);
    return 1;
}
extern "C" __declspec(dllexport) void DSDevPoseUnregister(void *who) {
    AcquireSRWLockExclusive(&gate);
    if (owner == who) {
        callback = nullptr;
        owner = nullptr;
        user = nullptr;
    }
    ReleaseSRWLockExclusive(&gate);
}
extern "C" __declspec(dllexport) int DSDevStart(const DSDevHostApi *h, const char *) {
    if (!h || h->abi != DSDEV_ABI || h->size < sizeof(DSDevHostApi))
        return 0;
    host = h;
    for (auto &b : poseBindings)
        if (hash(reinterpret_cast<unsigned char *>(h->gameBase + b.rva)) != b.hash)
            return 0;
    if (MH_Initialize() != MH_OK)
        return 0;
    Step wrappers[] = {idle, driving};
    for (int i = 0; i < 2; ++i)
        if (MH_CreateHook(reinterpret_cast<void *>(h->gameBase + poseBindings[i].rva), wrappers[i],
                          reinterpret_cast<void **>(&original[i])) != MH_OK) {
            MH_Uninitialize();
            return 0;
        }
    for (auto &b : poseBindings)
        MH_QueueEnableHook(reinterpret_cast<void *>(h->gameBase + b.rva));
    if (MH_ApplyQueued() != MH_OK) {
        MH_Uninitialize();
        return 0;
    }
    installed = true;
    h->log("Permanent native pose dispatch installed");
    return 1;
}
// Native animation stacks may retain this dispatch after a callback returns.
// Keep the tiny dispatcher resident, while its gated client is hot reloaded.
extern "C" __declspec(dllexport) int DSDevStop() {
    return !installed;
}
extern "C" __declspec(dllexport) int DSDevCommand(const char *, char *out, std::size_t n) {
    snprintf(out, n, "installed=%d client=%d; permanent dispatcher, clients can reload", installed,
             callback != nullptr);
    return 1;
}
