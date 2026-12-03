#pragma once
#include <cstddef>
#include <cstdint>
constexpr std::uint32_t DSDEV_ABI = 1;
using DSControllerCallback = int (*)(void *, void *, float);
using DSMessageCallback = void (*)(void *, void *, void *);
struct DSDevHostApi {
    std::uint32_t abi, size;
    std::uintptr_t gameBase;
    void *owner;
    void (*log)(const char *);
    int (*setCallbacks)(void *, DSControllerCallback, DSMessageCallback, void *);
    void (*clearCallbacks)(void *);
};
// Persistent plugin contract. Stop must join threads and return nonzero only
// after its own work is quiescent. Host-owned callback gates drain native hooks
// before unloading the DLL. Never unload a plugin that refuses Stop.
using DSDevStartFn = int (*)(const DSDevHostApi *, const char *);
using DSDevStopFn = int (*)();
using DSDevCommandFn = int (*)(const char *, char *, std::size_t);
// One-shot code must finish all work synchronously and retain no callbacks.
using DSDevRunFn = int (*)(const DSDevHostApi *, char *, std::size_t);
