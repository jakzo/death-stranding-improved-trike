#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include "MinHook.h"
#include "impact_feedback.hpp"
#include "physics/bridge.hpp"
#include "sdk.hpp"
#include <atomic>
#include <cstdio>
namespace {
using Update = void (*)(void *, float);
using Notify = void (*)(void *, void *);
using Filter = int (*)(void *, void *);
Update originalWheel{};
Notify originalNotify{};
SRWLOCK gate = SRWLOCK_INIT;
Filter filter{};
void *owner{}, *context{};
const DSDevHostApi *host{};
bool installed{};
std::atomic<unsigned> wheelEvents{}, suppressedEvents{}, restoredRumble{};
struct Scope {
    void *entity{};
    bool custom{}, suppressed{};
};
thread_local Scope *wheelScope{};
std::uint64_t hash(const unsigned char *p) {
    std::uint64_t h = 14695981039346656037ull;
    for (int i = 0; i < 32; ++i)
        h = (h ^ p[i]) * 1099511628211ull;
    return h;
}
int invoke(void *entity) {
    __try {
        return filter ? filter(context, entity) : 0;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        host->log("Impact filter callback fault; native feedback retained");
        return 0;
    }
}
void notifyDispatch(void *entity, void *message) {
    auto *s = wheelScope;
    if (s && s->entity == entity &&
        trike::ds::at<std::uintptr_t>(message, 0) == host->gameBase + 0x4468f28 &&
        trike::ds::at<unsigned>(message, 0x10) == trike::wheelImpactNotification) {
        ++wheelEvents;
        if (trike::suppressWheelImpact(s->custom, true, true, true,
                                       trike::wheelImpactNotification)) {
            s->suppressed = true;
            ++suppressedEvents;
            return;
        }
    }
    originalNotify(entity, message);
}
void wheelDispatch(void *sound, float dt) {
    // Native vehicle sound instance +0x80 owns the entity. This is not the
    // Havok suspension solver or the independent chassis-collision sound path.
    auto *entity = trike::ds::ptr(sound, 0x80);
    AcquireSRWLockShared(&gate);
    Scope scope{entity, invoke(entity) != 0, false};
    int before = scope.custom ? trike::ds::at<int>(entity, 0x888) : 10;
    auto *previous = wheelScope;
    wheelScope = &scope;
    __try {
        originalWheel(sound, dt);
    } __finally {
        wheelScope = previous;
        if (scope.suppressed) {
            auto &rumble = trike::ds::at<int>(entity, 0x888);
            int after = trike::finishWheelRumble(true, before, rumble);
            if (after != rumble) {
                rumble = after;
                ++restoredRumble;
            }
        }
        ReleaseSRWLockShared(&gate);
    }
}
} // namespace
extern "C" __declspec(dllexport) int DSDevImpactRegister(void *who, Filter fn, void *u) {
    AcquireSRWLockExclusive(&gate);
    if (owner && owner != who) {
        ReleaseSRWLockExclusive(&gate);
        return 0;
    }
    owner = who;
    filter = fn;
    context = u;
    ReleaseSRWLockExclusive(&gate);
    return 1;
}
extern "C" __declspec(dllexport) void DSDevImpactUnregister(void *who) {
    AcquireSRWLockExclusive(&gate);
    if (owner == who) {
        filter = nullptr;
        owner = context = nullptr;
    }
    ReleaseSRWLockExclusive(&gate);
}
extern "C" __declspec(dllexport) int DSDevStart(const DSDevHostApi *h, const char *) {
    if (!h || h->abi != DSDEV_ABI || h->size < sizeof(DSDevHostApi))
        return 0;
    host = h;
    auto *w = reinterpret_cast<unsigned char *>(h->gameBase + 0x34e4cc0);
    auto *n = reinterpret_cast<unsigned char *>(h->gameBase + 0x34d14f0);
    if (hash(w) != 0x3fde6ea17481e64cull || hash(n) != 0x1baaafd5e5ec8041ull)
        return 0;
    if (MH_Initialize() != MH_OK)
        return 0;
    if (MH_CreateHook(w, wheelDispatch, reinterpret_cast<void **>(&originalWheel)) != MH_OK ||
        MH_CreateHook(n, notifyDispatch, reinterpret_cast<void **>(&originalNotify)) != MH_OK ||
        MH_EnableHook(MH_ALL_HOOKS) != MH_OK) {
        MH_DisableHook(MH_ALL_HOOKS);
        MH_Uninitialize();
        return 0;
    }
    installed = true;
    host->log("Impact dispatcher installed: scoped wheel notifications; native chassis feedback "
              "retained");
    return 1;
}
extern "C" __declspec(dllexport) int DSDevStop() {
    return !installed;
}
extern "C" __declspec(dllexport) int DSDevCommand(const char *, char *out, std::size_t n) {
    snprintf(
        out, n,
        "installed=%d wheelEvents=%u suppressed=%u rumbleRestored=%u; resident until game exit",
        installed, wheelEvents.load(), suppressedEvents.load(), restoredRumble.load());
    return 1;
}
