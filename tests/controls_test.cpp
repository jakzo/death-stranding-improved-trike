#include "runtime/controls.hpp"
#include "runtime/impact_feedback.hpp"
#include "runtime/pose.hpp"
#include "support/assertions.hpp"
#include <cstdio>
using namespace trike;
int main() {
    assert(suppressWheelImpact(true, true, true, true, wheelImpactNotification));
    assert(!suppressWheelImpact(false, true, true, true, wheelImpactNotification));
    assert(!suppressWheelImpact(true, false, true, true, wheelImpactNotification));
    assert(!suppressWheelImpact(true, true, false, true, wheelImpactNotification));
    assert(!suppressWheelImpact(true, true, true, false, wheelImpactNotification));
    assert(!suppressWheelImpact(true, true, true, true, 0x62c97077));
    for (int old = 0; old <= 10; ++old)
        for (int next = 0; next <= 10; ++next) {
            assert(finishWheelRumble(false, old, next) == next);
            assert(finishWheelRumble(true, old, next) == ((next == 2 || next == 3) ? old : next));
        }
    puts("PASS wheel-only notification scope; Stock, body collisions, other vehicles/events and "
         "non-impact rumble retained");
    assert(!vehicleDriveBlocked(2, 0));
    for (int mode = 0; mode <= 6; ++mode)
        if (mode != 2)
            assert(vehicleDriveBlocked(mode, 0));
    assert(vehicleDriveBlocked(2, 1u << 21) && vehicleDriveBlocked(2, 1u << 24));
    assert(!vehicleDriveBlocked(2, 4 | 8 | 0x80));
    puts("PASS native running/disabled/startup/shutdown states and immediate pending electric-hit "
         "braking");
    assert(nextPhysicsMode(0) == 1 && nextPhysicsMode(1) == 2 && nextPhysicsMode(2) == 0);
    assert(modeConfig(1).virtualTireScale == 1 && modeConfig(2).virtualTireScale == 1.5f);
    assert(modeConfig(2).topSpeed == 2 * modeConfig(1).topSpeed &&
           modeConfig(2).boostTopSpeed == 2 * modeConfig(1).boostTopSpeed);
    assert(physicsModeMessage(1) != physicsModeMessage(2) &&
           physicsModeMessage(2) != physicsModeMessage(3));
    puts("PASS Stock/Improved/Fun cycle, independent presets and distinct notification labels");
    assert(!scannerSceneActive(0, 0));
    assert(scannerSceneActive(odradekCameraSequence, 0));
    assert(scannerSceneActive(0, odradekStopSimulation));
    for (int bit = 0; bit < 64; ++bit)
        if (bit != 24)
            assert(!scannerSceneActive(1ull << bit, 0));
    for (int bit = 0; bit < 8; ++bit)
        if (bit != 5)
            assert(!scannerSceneActive(0, static_cast<unsigned char>(1u << bit)));
    State stunt;
    stunt.pitchIntent = stunt.pitchControlActive = stunt.havePitchTarget =
        stunt.havePitchReference = true;
    stunt.pitchTarget = 1;
    stunt.pitchError = .5f;
    stunt.lean = -1;
    stunt.pitchGroundNormal = {0, -.5f, .8f};
    PedalState reversing;
    reversing.reverse = true;
    reversing.reverseHold = 2;
    for (int frame = 0; frame < 600; ++frame) {
        auto automatic = scannerSceneBrake(stunt, reversing);
        assert(automatic.brake == 1 && automatic.throttle == 0 && automatic.lean == 0 &&
               automatic.steer == 0 && !automatic.boost);
        assert(!reversing.reverse && reversing.reverseHold == 0);
        assert(!stunt.pitchIntent && !stunt.pitchControlActive && !stunt.havePitchTarget &&
               !stunt.havePitchReference);
        assert(stunt.pitchTarget == 0 && stunt.pitchError == 0 && stunt.lean == 0);
    }
    Input resume;
    resume.throttle = 1;
    assert(pedals(reversing, resume, 0, 1.f / 60).throttle == 1);
    puts("PASS scanner-only scene selection, clearing stunt target, continuous service brake "
         "without reverse, immediate forward release");
    assert(!controlTakeoverActive(0, 0, 0));
    assert(controlTakeoverActive(playerMotionSequence, 0, 0));
    assert(controlTakeoverActive(0, blockedVehiclePedals, 0));
    assert(controlTakeoverActive(0, blockedVehiclePedals | 0x100, 0));
    assert(!controlTakeoverActive(0, 0x2000, 0) && !controlTakeoverActive(0, 0x4000, 0));
    assert(!controlTakeoverActive(0, 0x100, 0));
    assert(controlTakeoverActive(odradekCameraSequence, 0, 0));
    assert(controlTakeoverActive(0, 0, odradekStopSimulation));
    for (int bit = 0; bit < 64; ++bit)
        if (vehicleBlockedSequences & (1ull << bit))
            assert(controlTakeoverActive(1ull << bit, 0, 0));
    assert(
        !controlTakeoverActive(1ull << 27, 0, 0)); // Compass camera does not itself block driving.
    assert(!controlTakeoverActive(1ull << 40, 0, 0)); // Racing remains controllable.
    reversing.reverse = true;
    stunt.pitchIntent = true;
    auto takeover = controlTakeoverBrake(stunt, reversing);
    assert(takeover.brake == 1 && takeover.throttle == 0 && !reversing.reverse &&
           !stunt.pitchIntent);
    assert(pedals(reversing, resume, 0, 1.f / 60).throttle == 1);
    puts("PASS generic blocked-control events, scripted player motion, scanner compatibility, "
         "partial-lock exclusions and release");
    assert(riderStickLean(0, 0) == 0 && riderStickLean(3000, -3000) == 0);
    assert(riderStickLean(32767, 0) == 1 && riderStickLean(-32768, 0) == -1);
    assert(riderStickLean(32767, -32768) == -1 && riderStickLean(-32768, 32767) == 1);
    puts("PASS left/right rider-stick mapping, right-stick priority, signs and deadzone");
    assert(riderStickLean(8191, 0, .25f) == 0 && riderStickLean(0, -8191, .25f) == 0);
    assert(riderStickLean(8192, 0, .25f) > 0 && riderStickLean(0, -8192, .25f) < 0);
    assert(riderStickLean(7000, 0, .18f) > 0 && riderStickLean(0, -7000, .18f) < 0);
    puts("PASS grounded 25-percent raw stick threshold; airborne deadzone unchanged");
    for (bool grounded : {false, true})
        for (float direction : {-1.f, 1.f}) {
            short physical = direction > 0 ? 32767 : -32768;
            auto rawLean = mappedRiderLean(true, physical, 0, direction, grounded);
            auto nativeLean = mappedRiderLean(false, physical, 0, direction, grounded);
            assert(rawLean == nativeLean && nativeLean == direction);
            for (int frame = 0; frame < 20; ++frame) {
                auto lean = mappedRiderLean(frame % 2 == 0, physical, 0, direction, grounded);
                assert(lean * direction > 0);
            }
        }
    assert(mappedRiderLean(false, 0, 0, .5f, true) > 0 &&
           mappedRiderLean(false, 0, 0, -.5f, true) < 0);
    assert(mappedRiderLean(false, 0, 0, .2f, true) == 0 &&
           mappedRiderLean(false, 0, 0, .2f, false) > 0);
    puts("PASS native fallback and physical left-stick direction agree; source switching cannot "
         "invert lean");
    PedalState s;
    Input raw{};
    raw.brake = 1;
    auto pedalInput = pedals(s, raw, 5, .016f);
    assert(pedalInput.brake == 1 && pedalInput.throttle == 0 && !s.reverse);
    for (int n = 0; n < 20; ++n)
        pedalInput = pedals(s, raw, 0, .016f);
    assert(s.reverse && pedalInput.throttle < 0 && pedalInput.brake == 0);
    raw = {};
    raw.throttle = 1;
    pedalInput = pedals(s, raw, -1, .016f);
    assert(pedalInput.brake == 1 && pedalInput.throttle == 0);
    pedalInput = pedals(s, raw, 0, .016f);
    assert(!s.reverse && pedalInput.throttle == 1);
    raw = {};
    pedalInput = pedals(s, raw, 3, .016f);
    assert(pedalInput.throttle == 0 && pedalInput.brake == 0);
    raw.lean = .7f;
    raw.steer = -.4f;
    pedalInput = pedals(s, raw, 0, .016f);
    assert(pedalInput.lean == .7f && pedalInput.steer == -.4f);
    puts("PASS braking, delayed reverse, braking out of reverse, forward selection, neutral "
         "coasting, independent lean and steer");
    V arm{0, -.707f, -.22f}, flatUp{0, 0, 1};
    float contactHeight = -.44f;
    float theta = hingeForHeight(arm, flatUp, contactHeight, 0);
    V moved = rotate({std::sin(theta / 2), 0, 0, std::cos(theta / 2)}, arm);
    assert(std::abs(moved.z - contactHeight) < 1e-5f);
    assert(std::abs(length(moved) - length(arm)) < 1e-5f);
    puts("PASS rear swingarm reaches contact height without changing arm length");
    for (float pitch : {-.7f, -.3f, 0.f, .3f, .7f}) {
        V up = rotate({std::sin(pitch / 2), 0, 0, std::cos(pitch / 2)}, {0, 0, 1});
        float last = .2f;
        for (int frame = 0; frame < 1000; ++frame) {
            float height = -.2f - .8f * std::abs(std::sin(frame * .01f));
            float angle = limitedHingeForHeight(arm, up, height, last);
            assert(std::isfinite(angle) && angle >= -.20001f && angle <= .70001f);
            V p = rotate({std::sin(angle / 2), 0, 0, std::cos(angle / 2)}, arm);
            assert(p.y < -.35f); // Never underneath the pivot, even past reachable droop.
            last = angle;
        }
    }
    assert(limitedHingeForHeight(arm, flatUp, NAN, .2f) == .2f);
    puts("PASS swingarm limits across slopes, unreachable contacts and invalid heights");
    for (float bank : {-.7f, .7f})
        for (float pitch : {-.3f, .3f}) {
            Q p{std::sin(pitch / 2), 0, 0, std::cos(pitch / 2)},
                r{0, std::sin(bank / 2), 0, std::cos(bank / 2)};
            Q corrected = withoutForwardTwist(multiply(p, r));
            assert(length(rotate(corrected, {0, 0, 1}) - rotate(p, {0, 0, 1})) < 1e-5f);
        }
    puts("PASS native visual bank removal preserves suspension pitch");
    for (float spin : {-3.f, -1.f, 0.f, 2.f, 3.f})
        for (float steer : {-.7f, 0.f, .7f}) {
            Q drift = multiply({0, std::sin(.9f / 2), 0, std::cos(.9f / 2)},
                               {std::sin(spin / 2), 0, 0, std::cos(spin / 2)});
            V target{std::cos(steer), std::sin(steer), 0};
            Q corrected = alignedAxle(drift, {1, 0, 0}, target);
            assert(length(rotate(corrected, {1, 0, 0}) - target) < 1e-5f);
        }
    Q reversed{0, 0, 1, 0};
    assert(length(rotate(alignedAxle(reversed, {1, 0, 0}, {1, 0, 0}), {1, 0, 0}) - V{1, 0, 0}) <
           1e-5f);
    puts("PASS axle alignment across wheel spin, steering and antiparallel poses");

    assert(invertedLandingImpact({0, 0, -4}, {0, 0, 0}, {0, 0, -.75f}, true));
    assert(!invertedLandingImpact({0, 0, -4}, {0, 0, 0}, {0, 0, 1}, true));
    assert(!invertedLandingImpact({0, 0, -4}, {0, 0, -4.16f}, {0, 0, -1}, true));
    assert(!invertedLandingImpact({0, 0, -4}, {0, 0, 0}, {0, 0, -1}, false));
    puts("PASS inverted native-impact detection excludes upright landings and gravity-only free "
         "fall");
    for (int hz : {30, 60, 120}) {
        float timing = 0, elapsed = 0;
        bool recovered = false;
        for (int frame = 0; frame < hz; ++frame) {
            elapsed += 1.f / hz;
            if (strandedInverted(timing, {}, {}, {0, 0, -1}, 1.f / hz)) {
                recovered = true;
                break;
            }
        }
        assert(recovered && elapsed >= .5f - .00001f && elapsed <= .5f + 1.f / hz + .00001f);
        assert(!strandedInverted(timing, {2, 0, 0}, {}, {0, 0, -1}, 1.f / hz) && timing == 0);
        float dwell = 0;
        for (int i = 0; i < hz * 2; ++i)
            strandedInverted(dwell, {0, 0, -.06f}, {}, {0, 0, -1}, 1.f / hz);
        assert(dwell >= 1);
        assert(!strandedInverted(dwell, {0, 0, -4}, {}, {0, 0, -1}, 1.f / hz));
        for (int i = 0; i < hz; ++i)
            assert(!strandedInverted(dwell, {0, 0, 5 - 9.81f * i / hz}, {}, {0, 0, -1}, 1.f / hz));
        dwell = 0;
        assert(!strandedInverted(dwell, {}, {2, 0, 0}, {0, 0, -1}, 1.f / hz));
    }
    puts("PASS stranded inverted recovery requires sustained rest and excludes a free-flight apex");
    for (float angle : {0.f, .08f, .2f}) {
        V n{0, -std::sin(angle), std::cos(angle)}, f{0, std::cos(angle), std::sin(angle)};
        V incoming = f * 13 - n * 6, stopped = n * .5f;
        V corrected = landingMomentum(incoming, stopped, n, n, true);
        assert(dot(corrected, f) > 2.99f && dot(corrected, f) < 3.01f &&
               std::abs(dot(corrected, n) - .5f) < 1e-5f);
        assert(length(corrected) < length(incoming));
        assert(length(landingMomentum(incoming, stopped, n, n, false) - stopped) < 1e-6f);
        V rolling = f * 12 + n * .5f;
        assert(length(landingMomentum(incoming, rolling, n, n, true) - rolling) < 1e-6f);
    }
    assert(length(landingMomentum({0, 13, -6}, {}, {0, -1, 0}, {0, 0, 1}, true)) == 0);
    assert(length(landingMomentum({0, 13, -6}, {}, {0, 0, 1}, {0, 0, -1}, true)) == 0);
    puts("PASS smooth landing tangent recovery conserves energy and excludes normal coasting, "
         "walls and inversion");
    assert(exitReaction(8.2f, 0) == ExitReaction::None);
    assert(exitReaction(8.4f, 0) == ExitReaction::Tumble);
    assert(exitReaction(20, 3) == ExitReaction::Drop);
    for (int hz : {30, 60, 120}) {
        ExitTracker exit;
        float dt = 1.f / hz;
        for (int i = 0; i < hz; ++i)
            exit.update(true, {0, 13, 0}, 2, false, dt);
        for (int i = 0; i < hz / 3; ++i)
            exit.update(true, {}, 2, false, dt);
        assert(exit.update(false, {}, 2, false, dt) == ExitReaction::Tumble);
        assert(exit.update(false, {}, 2, false, dt) == ExitReaction::None);
        exit = {};
        for (int i = 0; i < hz; ++i)
            exit.update(true, {0, 13, 0}, 2, false, dt);
        for (int i = 0; i < hz * 2; ++i)
            exit.update(true, {}, 2, false, dt);
        assert(exit.update(false, {}, 2, false, dt) == ExitReaction::None);
        exit = {};
        for (int i = 0; i < hz / 2; ++i)
            exit.update(true, {0, 13, -8}, 4 - i * dt * 8, true, dt);
        assert(exit.update(false, {}, 0, false, dt) == ExitReaction::Drop);
    }
    puts("PASS one-shot exit reactions, 30 km/h threshold, brief native exit braking, old speed "
         "expiry and drop precedence");

    for (float pitch : {-.7f, -.2f, 0.f, .4f, .9f}) {
        Q parent{std::sin(pitch / 2), 0, 0, std::cos(pitch / 2)};
        float previous = 0;
        for (float height : {-2.f, -.8f, -.5f, -.1f, .2f}) {
            float hinge = rearHingeForHeight(arm, parent, rotate(inverse(parent), {0, 0, 1}),
                                             height, previous);
            hinge = clampRearHinge(arm, parent, approach(previous, hinge, .001f));
            V rear =
                rotate(multiply(parent, {std::sin(hinge / 2), 0, 0, std::cos(hinge / 2)}), arm);
            float drop = std::atan2(-rear.z, -rear.y);
            assert(drop >= .0599f && drop <= .7001f);
            previous = hinge;
        }
    }
    puts("PASS rear swingarm chassis-space stops include native parent pitch");
}
