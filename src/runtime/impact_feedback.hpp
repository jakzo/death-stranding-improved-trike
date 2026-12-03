#pragma once
#include <cstdint>
namespace trike {
// Only this native notification, raised inside the wheel-sound update, is a
// wheel landing jolt. The same dispatcher carries EMP, story and damage events.
constexpr std::uint32_t wheelImpactNotification = 0x1868b2a7;
inline bool suppressWheelImpact(bool improved, bool insideWheelUpdate, bool sameEntity,
                                bool nativeNotify, std::uint32_t event) {
    return improved && insideWheelUpdate && sameEntity && nativeNotify &&
           event == wheelImpactNotification;
}
inline int finishWheelRumble(bool suppressed, int before, int after) {
    // 2/3 are the wheel update's small/medium impact requests. Keep other
    // requests (boost, battery, water, explosion) and the separate body update.
    return suppressed && (after == 2 || after == 3) ? before : after;
}
} // namespace trike
