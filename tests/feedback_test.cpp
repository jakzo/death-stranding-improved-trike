#include "runtime/controls.hpp"
#include "support/simulation.hpp"
int main() {
    try {
        for (int mode : {1, 2})
            for (int hz : {30, 60, 120})
                for (float direction : {-1.f, 1.f}) {
                    Simulation stopped;
                    stopped.cfg = modeConfig(mode);
                    stopped.mxMode = true;
                    for (int frame = 0; frame < hz * 2; ++frame)
                        stopped.advance({}, 1.f / hz);
                    // Retain a filtered steering request to catch stale pivot commands.
                    stopped.state.steer = direction * .5f;
                    stopped.state.mxSteer = stopped.state.mxSteerFiltered = direction;
                    Input lightReverse;
                    lightReverse.throttle = -.0175f;
                    lightReverse.steer = direction;
                    stopped.advance(lightReverse, 1.f / hz);
                    check(std::abs(stopped.state.steer) < .001f,
                          "light held reverse permits stationary steering");
                    stopped.body.velocity = {};
                    V forward = stopped.body.axes.forward;
                    for (int frame = 0; frame < hz; ++frame) {
                        Input in;
                        in.brake = 1;
                        in.steer = direction;
                        stopped.advance(in, 1.f / hz);
                    }
                    check(dot(forward, stopped.body.axes.forward) > .999f,
                          "held brake permits stationary yaw");
                    check(std::abs(stopped.state.steer) < .001f,
                          "held brake retains stationary wheel steering");
                    for (int frame = 0; frame < hz; ++frame) {
                        Input in;
                        in.steer = direction;
                        stopped.advance(in, 1.f / hz);
                    }
                    check(dot(forward, stopped.body.axes.forward) < .8f,
                          "releasing brake fails to restore foot pivot");
                    Simulation reversing;
                    reversing.cfg = modeConfig(mode);
                    reversing.mxMode = true;
                    for (int frame = 0; frame < hz * 2; ++frame)
                        reversing.advance({}, 1.f / hz);
                    PedalState pedal;
                    for (int frame = 0; frame < hz * 2; ++frame) {
                        Input in;
                        in.brake = 1;
                        in.steer = direction;
                        reversing.advance(
                            pedals(pedal, in,
                                   dot(reversing.body.velocity, reversing.body.axes.forward),
                                   1.f / hz),
                            1.f / hz);
                    }
                    float yaw =
                        std::atan2(-reversing.body.axes.forward.x, reversing.body.axes.forward.y);
                    check(yaw * direction < -.3f,
                          "reverse steering fails to resume after leaving standstill");
                }
        std::cout
            << "PASS held brake disables standstill pivot, clears filtered steering, releases "
               "immediately and permits moving reverse turns in Improved/Fun at 30/60/120 Hz\n";
        for (int mode : {1, 2})
            for (int hz : {30, 60, 120}) {
                Simulation disabled;
                disabled.cfg = modeConfig(mode);
                disabled.mxMode = true;
                for (int frame = 0; frame < hz * 2; ++frame)
                    disabled.advance({}, 1.f / hz);
                disabled.body.velocity = {0, 6, 0};
                disabled.state.pitchIntent = disabled.state.havePitchTarget = true;
                disabled.state.pitchTarget = .7f;
                PedalState pedal;
                pedal.reverse = true;
                for (int frame = 0; frame < hz * 3; ++frame) {
                    Input raw;
                    raw.throttle = 1;
                    raw.lean = -1;
                    raw.boost = true;
                    if (vehicleDriveBlocked(frame == 0 ? 2 : 5, frame == 0 ? 1u << 24 : 0))
                        raw = controlTakeoverBrake(disabled.state, pedal);
                    disabled.advance(raw, 1.f / hz);
                    check(!pedal.reverse && !disabled.state.pitchIntent,
                          "vehicle disable retains reverse or stunt intent");
                }
                check(std::hypot(disabled.body.velocity.x, disabled.body.velocity.y) < .08f,
                      "EMP-state service brake fails to stop on flat ground");
                Input resume;
                resume.throttle = 1;
                disabled.advance(resume, 1.f / hz);
                check(!vehicleDriveBlocked(2, 0),
                      "restored running state keeps the automatic brake latched");
            }
        std::cout << "PASS electric pending-hit and disabled-state stops in Improved/Fun at "
                     "30/60/120 Hz; held throttle and stunt input cannot defeat braking\n";
        Config c = improvedConfig();
        Input brake;
        brake.brake = 1;
        for (int hz : {30, 60, 120}) {
            Simulation kicked;
            kicked.cfg = c;
            kicked.mxMode = true;
            for (int i = 0; i < 3; ++i)
                kicked.suspensionMounts[i].z = i == 2 ? -.362f : -.403f;
            float angle = 35 * pi / 180;
            Q q{std::sin(angle / 2), 0, 0, std::cos(angle / 2)};
            kicked.rotation = q;
            kicked.body.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}), rotate(q, {0, 0, 1})};
            kicked.body.com.z = wheels[2].radius + .9492f * std::sin(angle) +
                                .362f * std::cos(angle) + .015f * std::cos(angle);
            kicked.body.velocity = {0, 8, 0};
            kicked.body.angular = {6, 0, 0};
            kicked.state.lean = -1;
            kicked.state.pitchIntent = true;
            kicked.state.havePitchTarget = true;
            kicked.state.pitchTarget = angle;
            kicked.state.riderForeAft = -.45f;
            Input forward;
            forward.throttle = 1;
            forward.lean = riderStickLean(32767, 0, .25f);
            float peak = angle;
            for (int frame = 0; frame < hz * 2; ++frame) {
                forward.lean = mappedRiderLean(frame % 2 == 0, 32767, 0, 1, true);
                kicked.advance(forward, 1.f / hz);
                check(kicked.state.pitchError < 0,
                      "input fallback or old filtered backward lean overrides a forward command");
                float pitch = std::atan2(kicked.body.axes.forward.z, kicked.body.axes.up.z);
                peak = std::max(peak, pitch);
                if (kicked.body.axes.up.z < -.1f)
                    break;
            }
            std::cout << "left-forward kick recovery hz=" << hz << " peak=" << peak * 180 / pi
                      << " final="
                      << std::atan2(kicked.body.axes.forward.z, kicked.body.axes.up.z) * 180 / pi
                      << " up=" << kicked.body.axes.up.z << "\n";
            check(peak < pi / 2 && kicked.body.axes.up.z > .7f,
                  "forward left stick cannot recover a backward bounce kick");
        }
        for (int hz : {30, 60, 120})
            for (float speed : {.4f, 2.f, 5.f, 8.f}) {
                Body bike;
                bike.com = {0, 0, .8f};
                bike.velocity = {0, speed, 0};
                std::array<Contact, 3> front{};
                for (int i = 0; i < 2; ++i)
                    front[i] = {true, {mounts[i].x, mounts[i].y, 0}, {0, 0, 1}, {}, .05f, 1, false};
                State stale;
                stale.havePitchReference = stale.havePitchTarget = true;
                stale.pitchTarget = .7f;
                // Even an intentionally held nose-up target must not cancel a service stop
                // while only the front axle has load. Use the same poisoned target as before.
                stale.pitchIntent = true;
                Config old = c;
                old.minimumServiceBrake = 0;
                State previous = stale;
                auto before = step(old, previous, bike, brake, wheels, front, 1.f / hz, true);
                auto after = step(c, stale, bike, brake, wheels, front, 1.f / hz, true);
                check(after.velocity.y < speed - .003f,
                      "unloaded rear axle cancels the front service brake");
                if (speed >= 2)
                    check(after.velocity.y < before.velocity.y - .003f,
                          "brake floor does not repair the old pitch cancellation");
            }
        for (int hz : {30, 60, 120})
            for (float slope : {0.f, 12.f, 25.f}) {
                float angle = (slope + 30) * pi / 180;
                Q q{std::sin(angle / 2), 0, 0, std::cos(angle / 2)};
                Body bike;
                bike.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}), rotate(q, {0, 0, 1})};
                bike.com = {0, 0, 1};
                bike.velocity = {0, 8, 0};
                float a = slope * pi / 180;
                std::array<Contact, 3> rear{};
                rear[2] = {true, {0, -.95f, 0}, {0, -std::sin(a), std::cos(a)}, {}, .05f, 1, true};
                State accidental;
                Input gas;
                gas.throttle = 1;
                step(c, accidental, bike, gas, wheels, rear, 1.f / hz, true);
                check(!accidental.pitchIntent && accidental.pitchError < -.45f,
                      "bump wheelie latches an unrequested raised target");
                check(accidental.riderForeAft >= 0,
                      "neutral rider shifts backward to sustain an accidental wheelie");
                State deliberate;
                Input lean = gas;
                lean.lean = -1;
                step(c, deliberate, bike, lean, wheels, rear, 1.f / hz, true);
                step(c, deliberate, bike, gas, wheels, rear, 1.f / hz, true);
                check(deliberate.pitchIntent && std::abs(deliberate.pitchError) < 1e-5f,
                      "deliberate wheelie loses release-to-hold behavior");
                for (int i = 0; i < 2; ++i)
                    rear[i] = rear[2];
                step(c, deliberate, bike, gas, wheels, rear, 1.f / hz, true);
                check(!deliberate.pitchIntent,
                      "both axles landing retains a stale stunt intention");
            }
        for (int hz : {30, 60, 120}) {
            for (float slope : {0.f, 12.f}) {
                Simulation recovery(slope);
                recovery.cfg = c;
                recovery.mxMode = true;
                for (int i = 0; i < 3; ++i)
                    recovery.suspensionMounts[i].z = i == 2 ? -.362f : -.403f;
                float angle = (slope + 40) * pi / 180;
                Q q{std::sin(angle / 2), 0, 0, std::cos(angle / 2)};
                recovery.rotation = q;
                recovery.body.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}),
                                      rotate(q, {0, 0, 1})};
                V n{0, -std::sin(slope * pi / 180), std::cos(slope * pi / 180)};
                recovery.body.com.z =
                    ((wheels[2].radius + .015f) * dot(recovery.body.axes.up, n) -
                     dot(recovery.body.axes.world(recovery.suspensionMounts[2]), n)) /
                    n.z;
                recovery.body.velocity = rotate(
                    Q{std::sin(slope * pi / 360), 0, 0, std::cos(slope * pi / 360)}, {0, 8, 0});
                Input gas;
                gas.throttle = .3f;
                for (int frame = 0; frame < hz * 3; ++frame)
                    recovery.advance(gas, 1.f / hz);
                float pitch =
                    std::atan2(dot(recovery.body.axes.forward, n), dot(recovery.body.axes.up, n));
                std::cout << "neutral recovery hz=" << hz << " slope=" << slope
                          << " pitch=" << pitch * 180 / pi
                          << " speed=" << length(recovery.body.velocity) << "\n";
                check(!recovery.state.pitchIntent && std::abs(pitch) < .15f,
                      "uncommanded wheelie fails to return to flat/uphill ground");
            }
            Simulation sim;
            sim.cfg = c;
            sim.mxMode = true;
            for (int i = 0; i < 3; ++i)
                sim.suspensionMounts[i].z = i == 2 ? -.362f : -.403f;
            for (int i = 0; i < hz * 4; ++i)
                sim.advance({}, 1.f / hz);
            Input gas;
            gas.throttle = 1;
            sim.advance(gas, 1.f / hz);
            check(dot(sim.body.velocity, sim.body.axes.forward) > .02f,
                  "traction controlled launch has a delay");
            for (int frame = 0; frame < hz; ++frame) {
                sim.advance(gas, 1.f / hz);
                check(std::abs(sim.state.wheels[2].slipSpeed) < 1e-5f,
                      "grounded wheel retains independent burnout slip");
                check(std::abs(sim.state.wheels[2].omega * wheels[2].radius -
                               dot(sim.body.velocity, sim.body.axes.forward)) < .5f,
                      "visual wheel outruns the launch");
            }
        }
        for (int hz : {30, 60, 120})
            for (float slope : {-12.f, 0.f, 12.f}) {
                Simulation scene(slope);
                scene.cfg = c;
                scene.mxMode = true;
                for (int i = 0; i < 3; ++i)
                    scene.suspensionMounts[i].z = i == 2 ? -.362f : -.403f;
                for (int i = 0; i < hz * 4; ++i)
                    scene.advance({}, 1.f / hz);
                scene.body.velocity = scene.body.axes.forward * 8;
                scene.state.parked = false;
                scene.state.pitchIntent = scene.state.havePitchTarget =
                    scene.state.pitchControlActive = true;
                scene.state.pitchTarget = .8f;
                scene.state.lean = -1;
                PedalState pending;
                pending.reverse = true;
                pending.reverseHold = 1;
                for (int frame = 0; frame < hz * 5; ++frame)
                    scene.advance(scannerSceneBrake(scene.state, pending), 1.f / hz);
                check(length(scene.body.velocity) < .3f,
                      "scanner automatic brake does not stop the bike");
                V stopped = scene.body.com;
                for (int frame = 0; frame < hz * 2; ++frame)
                    scene.advance(scannerSceneBrake(scene.state, pending), 1.f / hz);
                check(length(scene.body.com - stopped) < .08f,
                      "scanner automatic brake rolls away at rest");
                check(!pending.reverse && !scene.state.pitchIntent,
                      "scanner scene retains a stunt/reverse intent");
                Input gas;
                gas.throttle = 1;
                scene.advance(pedals(pending, gas, 0, 1.f / hz), 1.f / hz);
                check(dot(scene.body.velocity, scene.body.axes.forward) > .01f,
                      "scanner scene leaves a drive lock after release");
            }
        std::cout << "PASS scanner stop/hold from 8 m/s on flat and +/-12 degree slopes, stale "
                     "stunt clearing and drive release at 30/60/120 Hz\n";
        std::cout << "PASS front-only service braking, accidental vs deliberate pitch holds, "
                     "ground-relative recovery and immediate rolling launch at 30/60/120 Hz\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << "\n";
        return 1;
    }
}
