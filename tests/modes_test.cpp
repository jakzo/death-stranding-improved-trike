#include "runtime/controls.hpp"
#include "support/simulation.hpp"
int main() {
    try {
        for (float lean : {-1.f, -.5f, 0.f, .5f, 1.f})
            for (float pitch : {-12.f, -3.4f, -.5f, 0.f, .5f, 3.4f, 12.f}) {
                Config improved = improvedConfig(), full = improved;
                full.contactPitchStrength = 1;
                Basis axes;
                V incoming{pitch, 4, -5};
                V before = contactAngularLimit(full, axes, incoming, lean),
                  after = contactAngularLimit(improved, axes, incoming, lean);
                float expected = std::abs(lean) > .03f ? before.x : (incoming.x + before.x) * .5f;
                check(std::abs(after.x - expected) < 1e-6f,
                      "Improved must soften neutral kicks and preserve active pitch correction");
                check(after.y == before.y && after.z == before.z,
                      "pitch strength changes roll or yaw damping");
                Config fun = funConfig(), oldFun = fun;
                oldFun.contactPitchStrength = 1;
                check(length(contactAngularLimit(fun, axes, incoming, lean) -
                             contactAngularLimit(oldFun, axes, incoming, lean)) < 1e-6f,
                      "Fun pitch bounce protection changed");
            }
        for (int mode : {1, 2}) {
            Config c = modeConfig(mode), off = c;
            off.contactPitchStrength = 0;
            State a, b;
            Body body;
            body.angular = {4, 0, 0};
            std::array<Contact, 3> air{};
            auto protectedAir = step(c, a, body, {}, wheels, air, 1.f / 60, true),
                 unprotectedAir = step(off, b, body, {}, wheels, air, 1.f / 60, true);
            check(length(protectedAir.angular - unprotectedAir.angular) < 1e-6f,
                  "ground pitch protection strength leaks into airborne control");
        }
        std::cout << "PASS half-strength neutral Improved pitch correction, full active-stick "
                     "protection, unchanged Fun/roll/yaw and airborne exclusion\n";
        for (float direction : {-1.f, 1.f}) {
            Config c = improvedConfig();
            V input{direction * 6, 0, 0};
            Basis axes;
            V countered = contactAngularLimit(c, axes, input, direction),
              commanded = contactAngularLimit(c, axes, input, -direction);
            check(std::abs(countered.x - direction * c.contactPitchRate) < 1e-6f,
                  "opposing stick expands the wrong-way pitch allowance");
            check(std::abs(commanded.x) > std::abs(countered.x),
                  "intentional pitch rate expansion was lost");
        }
        for (int mode : {1, 2})
            for (int hz : {30, 60, 120})
                for (float direction : {-1.f, 1.f})
                    for (float bank : {20.f, 30.f, 45.f, 60.f, 70.f})
                        for (float slope : {-35.f, 0.f, 35.f}) {
                            Config c = modeConfig(mode);
                            float a = direction * bank * pi / 180;
                            Q local{0, std::sin(a / 2), 0, std::cos(a / 2)},
                                world{std::sin(20 * pi / 360), 0, 0, std::cos(20 * pi / 360)},
                                terrain{0, std::sin(slope * pi / 360), 0,
                                        std::cos(slope * pi / 360)};
                            Basis axes{rotate(world, rotate(local, {1, 0, 0})),
                                       rotate(world, rotate(local, {0, 1, 0})),
                                       rotate(world, rotate(local, {0, 0, 1}))};
                            V n = rotate(terrain, {0, 0, 1});
                            float expected = clamp((60 - bank) / 30, 0, 1);
                            check(
                                std::abs(oppositeSteeringScale(axes, direction) - expected) < 2e-6f,
                                "opposite steering ramp is not gravity-relative 0/50/100 percent");
                            check(oppositeSteeringScale(axes, -direction) == 1,
                                  "bank restriction prevents same-direction steering");
                            Body b;
                            b.axes = axes;
                            b.com = {0, 0, 1};
                            b.velocity = axes.forward * 8;
                            std::array<Contact, 3> cts{};
                            for (int i = 0; i < 3; ++i)
                                cts[i] = {true, b.com + axes.world(mounts[i]), n, {}, .05f, 1,
                                          true};
                            Input turn;
                            turn.steer = direction;
                            if (dot(n, axes.up) > .12f) {
                                State limited, free;
                                Config unlocked = c;
                                unlocked.limitOppositeSteering = false;
                                for (int frame = 0; frame < hz; ++frame) {
                                    step(c, limited, b, turn, wheels, cts, 1.f / hz, true);
                                    step(unlocked, free, b, turn, wheels, cts, 1.f / hz, true);
                                }
                                check(std::abs(limited.steer - free.steer * expected) < 1e-5f,
                                      "filtered wheel angle bypasses the linear counter-turn ramp");
                            }
                            std::array<Contact, 3> air{};
                            State flying;
                            step(c, flying, b, turn, wheels, air, 1.f / hz, true);
                            check(std::abs(flying.steer) > .01f,
                                  "ground steering restriction leaks into the air");
                        }
        for (int mode : {1, 2})
            for (int hz : {30, 60, 120})
                for (float slope : {-40.f, -25.f, 25.f, 40.f}) {
                    Q terrain{0, std::sin(slope * pi / 360), 0, std::cos(slope * pi / 360)};
                    V n = rotate(terrain, {0, 0, 1});
                    Body upright;
                    upright.com = {0, 0, 1};
                    upright.velocity = {0, 8, 0};
                    std::array<Contact, 3> contacts{};
                    for (int i = 0; i < 3; ++i)
                        contacts[i] = {true, upright.com + mounts[i], n, {}, .05f, 1, true};
                    Input turn;
                    turn.steer = std::copysign(1.f, slope);
                    State limited, free;
                    Config c = modeConfig(mode), unlocked = c;
                    unlocked.limitOppositeSteering = false;
                    for (int i = 0; i < hz; ++i) {
                        step(c, limited, upright, turn, wheels, contacts, 1.f / hz, true);
                        step(unlocked, free, upright, turn, wheels, contacts, 1.f / hz, true);
                    }
                    check(std::abs(limited.steer - free.steer) < 1e-6f,
                          "side slope restricts steering on a gravity-upright bike");
                    // With one loaded tire through the COM there is no contact roll torque.
                    // A bike aligned to a side slope must still receive gravity-uprighting torque.
                    Body banked;
                    banked.com = {0, 0, 1};
                    banked.axes = {rotate(terrain, {1, 0, 0}), {0, 1, 0}, n};
                    std::array<Contact, 3> one{};
                    one[2] = {true, banked.com - n * .7f, n, {}, .05f, 1, true};
                    State balance;
                    auto result = step(c, balance, banked, {}, wheels, one, 1.f / hz, true);
                    float torque = dot(result.angular, banked.axes.forward);
                    check(torque * slope < 0 && std::abs(torque) > .01f,
                          "neutral balance follows terrain normal instead of gravity");
                    std::array<Contact, 3> air{};
                    State flatRef, slopeRef;
                    flatRef.havePitchReference = slopeRef.havePitchReference = true;
                    slopeRef.pitchGroundNormal = n;
                    auto flatAir = step(c, flatRef, banked, {}, wheels, air, 1.f / hz, true),
                         slopeAir = step(c, slopeRef, banked, {}, wheels, air, 1.f / hz, true);
                    check(std::abs(dot(flatAir.angular - slopeAir.angular, banked.axes.forward)) <
                              1e-6f,
                          "airborne roll recovery follows stale slope reference");
                }
        std::cout << "PASS side-slope upright steering and gravity recovery in Improved/Fun at "
                     "30/60/120 Hz\n";
        for (int hz : {30, 60, 120}) {
            Input lean;
            lean.lean = -1;
            Body a, b;
            State improved, fun;
            std::array<Contact, 3> air{};
            Config ci = improvedConfig(), cf = funConfig();
            for (int frame = 0; frame < hz * 2; ++frame) {
                auto i = step(ci, improved, a, lean, wheels, air, 1.f / hz, true),
                     f = step(cf, fun, b, lean, wheels, air, 1.f / hz, true);
                a.angular = i.angular;
                b.angular = f.angular;
                check(length(f.velocity) == 0, "Fun air pitch creates linear thrust");
            }
            check(std::abs(a.angular.x - pi) < .03f && std::abs(b.angular.x - 2 * pi) < .03f,
                  "Fun stick pitch does not reach doubled rate");
            check(std::abs(fun.pitchError) <= 2 * pi / hz + .0001f,
                  "Fun blocked target accumulates beyond one commanded step");
            float angle = 80 * pi / 180;
            Q q{std::sin(angle / 2), 0, 0, std::cos(angle / 2)};
            Body grounded;
            grounded.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}), rotate(q, {0, 0, 1})};
            grounded.com = {0, 0, 1};
            std::array<Contact, 3> rear{};
            rear[2] = {true, {0, -1, 0}, {0, 0, 1}, {}, .1f, 1, true};
            State assisted, unassisted;
            assisted.lean = unassisted.lean = -1;
            Config noAssist = cf;
            noAssist.groundPitchAssist = 0;
            auto on = step(cf, assisted, grounded, lean, wheels, rear, 1.f / hz, true),
                 off = step(noAssist, unassisted, grounded, lean, wheels, rear, 1.f / hz, true);
            check(on.angular.x > off.angular.x + .001f,
                  "Fun extra pitch force is missing on rear-wheel contact");
            check(length(on.velocity - off.velocity) < 1e-6f,
                  "Fun pitch assistance creates linear thrust");
            check(assisted.pitchTarget > angle && std::abs(assisted.pitchError - pi / hz) < 1e-5f,
                  "Fun has a hard ground angle cap or loses its half-rate taper");
            for (int mode : {1, 2})
                for (bool boost : {false, true}) {
                    Simulation run;
                    run.cfg = modeConfig(mode);
                    run.mxMode = true;
                    for (int i = 0; i < 3; ++i)
                        run.suspensionMounts[i].z = i == 2 ? -.362f : -.403f;
                    for (int i = 0; i < hz * 3; ++i)
                        run.advance({}, 1.f / hz);
                    Input gas;
                    gas.throttle = 1;
                    gas.boost = boost;
                    float peak = 0;
                    for (int i = 0; i < hz * 22; ++i) {
                        run.advance(gas, 1.f / hz);
                        peak = std::max(peak, length(run.body.velocity));
                        check(run.body.axes.up.z > .7f, "mode speed run overturns");
                    }
                    float cap = boost ? run.cfg.boostTopSpeed : run.cfg.topSpeed;
                    std::cout << "mode=" << mode << " hz=" << hz << " boost=" << boost
                              << " peak=" << peak << " cap=" << cap << "\n";
                    check(peak > cap - 1.5f && peak < cap + .4f,
                          "mode normal/boost governor failed");
                    PedalState pedal;
                    for (int i = 0; i < hz * 7; ++i)
                        run.advance(scannerSceneBrake(run.state, pedal), 1.f / hz);
                    check(length(run.body.velocity) < .3f,
                          "scanner service brake fails at mode top speed");
                }
        }
        for (int mode : {1, 2})
            for (int i = 0; i < 3; ++i) {
                Config c = modeConfig(mode);
                auto t = tireEnvelope(c, wheels[i].radius, wheels[2].radius, i);
                float scale = mode == 2 ? 1.5f : 1.f;
                check(std::abs(t.radius - scale * wheels[2].radius) < 1e-6f,
                      "mode tire contact size mismatch");
            }
        std::cout << "PASS three modes, gravity-relative counter-turn ramp, filtered wheel angles, "
                     "air freedom, faster grounded/air Fun pitch, uncapped tapered targets, "
                     "governors and scanner stops\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << "\n";
        return 1;
    }
}
