#pragma once
struct ExtraBinding {
    unsigned rva;
    unsigned long long hash;
};
constexpr ExtraBinding extraBindings[] = {
    {0x2972a00,
     0xc7e1c0c7befcc2daull}, // Native player damage-reaction request, no damage application
    {0x27b9bc0, 0xd71f28c2aebf9bbbull}, // Native controller event clock
    {0x2767500, 0xfc8492acb174c6efull}, // Script-exported RideOffVehicleForcibly, no arguments
    {0x1cb7670, 0x0929b54f55e111e4ull}, // Native bank cache used by rider animation
    {0x28c6390, 0xe32dc04c14e1ef75ull}, // PlayerInput
    {0x1ca6e00, 0x4828820430a3a13dull}, // WakeBody
    {0x34d3170, 0xde2c03cb3d821a72ull}, // WakeVehicle
    {0x34b1420, 0xc3050b18db53f474ull}, // RiderAnimation
    {0x196b410, 0x5ab50a2631ed2a08ull}, // WideString
    {0x1a25e10, 0xebc85e7307a0795bull}, // FreeString
    {0x35e4e50, 0x3d48e83697fef08dull}, // QueueInfoLog
};
