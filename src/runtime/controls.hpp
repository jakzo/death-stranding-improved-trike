#pragma once
#include "physics/physics.hpp"
namespace trike {
inline float axisDeadzone(float x, float dead) {
    x = clamp(x, -1, 1);
    return std::abs(x) <= dead ? 0 : std::copysign((std::abs(x) - dead) / (1 - dead), x);
}
inline float stickAxis(short value, float dead = .18f) {
    return axisDeadzone(value / 32767.f, dead);
}
inline float riderStickLean(short leftY, short rightY, float dead = .18f) {
    float right = stickAxis(rightY, dead);
    return right != 0 ? right : stickAxis(leftY, dead);
}
inline float mappedRiderLean(bool rawAvailable, short leftY, short rightY, float nativeY,
                             bool grounded) {
    // Live capture confirms native +Y and physical stick +Y are both forward.
    // A fallback must preserve that sign rather than negate native input.
    return rawAvailable ? riderStickLean(leftY, rightY, grounded ? .25f : .18f)
                        : axisDeadzone(nativeY, grounded ? .25f : .12f);
}
inline bool invertedLandingImpact(V previous, V current, V up, bool wasAirborne) {
    return wasAirborne && up.z < -.25f && previous.z < -1.f && current.z - previous.z > 1.f;
}
inline bool strandedInverted(float &dwell, V velocity, V angular, V up, float dt) {
    // A flip's apex is briefly slow too. Require half a second of low linear
    // and angular motion; gravity prevents a free-falling apex satisfying this.
    if (up.z < -.55f && length(velocity) < 1.2f && length(angular) < .8f)
        dwell += dt;
    else
        dwell = 0;
    return dwell >= .5f;
}
inline int nextPhysicsMode(int mode) {
    return (mode + 1) % 3;
}
inline const char *physicsModeName(int mode) {
    return mode == 2 ? "Fun" : mode == 1 ? "Improved trike physics" : "Stock";
}
inline const wchar_t *physicsModeMessage(int notification) {
    return notification == 3   ? L"Trike physics: Fun"
           : notification == 2 ? L"Improved trike physics"
                               : L"Trike physics: Stock";
}
inline V landingMomentum(V previous, V current, V normal, V up, bool landing) {
    normal = unit(normal);
    if (!landing || normal.z < .85f || dot(up, normal) < .35f)
        return current;
    float incoming = dot(previous, normal), outgoing = dot(current, normal);
    V tangent = previous - normal * incoming;
    float speed = length(tangent);
    if (incoming > -1.5f || outgoing - incoming < 1.f || speed < 4)
        return current;
    V direction = tangent / speed;
    float retained = dot(current, direction);
    // Preserve the incoming surface-tangent momentum only when the native
    // chassis collision has lost over a quarter of it. Do not restore downward
    // impact energy or add speed beyond the pre-impact tangential velocity.
    V other = current - direction * retained;
    float energyLimit = std::sqrt(std::max(0.f, dot(previous, previous) - dot(other, other)));
    float target = std::min({speed * .90f, energyLimit, retained + 3.f});
    return retained < speed * .75f && target > retained ? other + direction * target : current;
}
enum class ExitReaction : int { None = 0, Tumble = 16, Drop = 8 };
inline ExitReaction exitReaction(float speed, float drop) {
    return drop >= 2.5f           ? ExitReaction::Drop
           : speed >= 30.f / 3.6f ? ExitReaction::Tumble
                                  : ExitReaction::None;
}
struct ExitTracker {
    bool mounted{}, airborne{};
    float speed{}, speedAge{}, drop{}, dropAge{}, peakHeight{};
    ExitReaction update(bool riding, V velocity, float height, bool air, float dt) {
        if (!riding) {
            if (!mounted)
                return ExitReaction::None;
            mounted = false;
            return exitReaction(speed, drop);
        }
        if (!mounted) {
            *this = {};
            mounted = true;
            peakHeight = height;
        }
        float current = std::hypot(velocity.x, velocity.y);
        speedAge += dt;
        dropAge += dt;
        if (current >= speed || speedAge > .75f) {
            speed = current;
            speedAge = 0;
        }
        if (dropAge > .75f)
            drop = 0;
        if (air) {
            if (!airborne)
                peakHeight = height;
            peakHeight = std::max(peakHeight, height);
            float fallen = std::max(0.f, peakHeight - height);
            if (velocity.z < 0)
                fallen = std::max(fallen, velocity.z * velocity.z / (2 * 9.81f));
            if (fallen > drop) {
                drop = fallen;
                dropAge = 0;
            }
        }
        airborne = air;
        return ExitReaction::None;
    }
};
struct PedalState {
    float reverseHold{};
    bool reverse{};
};
inline constexpr std::uint64_t odradekCameraSequence = 1ull << 24; // EDSUISequence::OdradekCamera
inline constexpr unsigned char odradekStopSimulation = 0x20;
inline constexpr std::uint64_t vehicleBlockedSequences = 0x10420041441932ull;
inline constexpr std::uint64_t playerMotionSequence = 1ull
                                                      << 23; // Short scripted player animation.
inline constexpr unsigned blockedVehiclePedals = 0x2000 | 0x4000;
inline bool vehicleDriveBlocked(int driveMode, unsigned pendingFlags) {
    // Vehicle state 2 is running. Startup, shutdown, dead battery/damage and
    // scripted stop states all use native automatic braking. Electric hits
    // request state 5 through these pending flags before the state update.
    return driveMode != 2 || (pendingFlags & ((1u << 21) | (1u << 24))) != 0;
}
inline bool scannerSceneActive(std::uint64_t uiSequences, unsigned char odradekFlags) {
    return (uiSequences & odradekCameraSequence) != 0 ||
           (odradekFlags & odradekStopSimulation) != 0;
}
inline bool controlTakeoverActive(std::uint64_t uiSequences, unsigned blockedActions,
                                  unsigned char odradekFlags) {
    return scannerSceneActive(uiSequences, odradekFlags) ||
           (uiSequences & (vehicleBlockedSequences | playerMotionSequence)) != 0 ||
           (blockedActions & blockedVehiclePedals) == blockedVehiclePedals;
}
inline Input controlTakeoverBrake(State &s, PedalState &pedals) {
    // This is an automatic stop, not the player's LT-to-reverse gesture.
    pedals = {};
    s.lean = 0;
    s.pitchIntent = false;
    s.pitchControlActive = false;
    s.havePitchTarget = false;
    s.pitchTarget = s.pitchError = 0;
    s.havePitchReference = false;
    s.pitchGroundNormal = {0, 0, 1};
    Input stop;
    stop.brake = 1;
    return stop;
}
inline Input scannerSceneBrake(State &s, PedalState &pedals) {
    return controlTakeoverBrake(s, pedals);
}
inline Input pedals(PedalState &s, Input raw, float forwardSpeed, float dt) {
    Input out = raw;
    out.throttle = 0;
    out.brake = 0;
    if (raw.throttle > .03f) {
        s.reverseHold = 0;
        if (forwardSpeed < -.2f) {
            out.brake = raw.throttle;
            s.reverse = true;
        } else {
            s.reverse = false;
            out.throttle = raw.throttle;
            out.brake = raw.brake;
        }
    } else if (raw.brake > .03f) {
        if (forwardSpeed > .05f) {
            out.brake = raw.brake;
            s.reverse = false;
            s.reverseHold = 0;
        } else {
            if (std::abs(forwardSpeed) <= .05f)
                s.reverseHold += dt;
            else
                s.reverseHold = 0;
            if (s.reverse || forwardSpeed < -.15f || s.reverseHold >= .25f) {
                s.reverse = true;
                out.throttle = -raw.brake * .35f;
            } else
                out.brake = raw.brake;
        }
    } else {
        s.reverseHold = 0;
        if (std::abs(forwardSpeed) < .1f)
            s.reverse = false;
    }
    return out;
}
} // namespace trike
