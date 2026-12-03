#pragma once
#include <cstdint>
namespace trike::build {
struct Fingerprint {
    const char *name;
    std::uintptr_t rva;
    std::uint64_t hash;
};
inline constexpr Fingerprint functions[] = {
    {"ControllerStep", 0x1cb8eb0, 0xab1cc9a8aa25fc2aull},
    {"BikeMessageUpdate", 0x34a9050, 0x2aea41ffb08f8288ull},
    {"ApplyVelocity", 0x21d2940, 0xbbea36c82f2d4698ull},
    {"UpdateWheelInfo", 0x21d0140, 0x3a522fa4c438aae8ull},
    {"RefreshController", 0x1cb6610, 0x6c970c13f40a9d53ull},
    {"SlipEffect", 0x34b19d0, 0x2b5d47bbfcfb728aull},
    {"WheelQuery", 0x1c73880, 0x7dd05da62dc47a72ull},
};
inline constexpr std::uint32_t timestamp = 0x698aa5db, imageSize = 0x86e0000;
inline constexpr std::uintptr_t BikeVtable = 0x4560db0, Registry = 0x54a4c40,
                                PhysicsWorld = 0x5ac9ad0, BodyLocks = 0x5adc940,
                                Materials = 0x548d840;
} // namespace trike::build
