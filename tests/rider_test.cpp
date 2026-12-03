#include "support/simulation.hpp"
void integrateAir(Body &body, Q &q, Result r, float dt) {
    body.angular = r.angular;
    V xyz{q.x, q.y, q.z};
    V dq = (body.angular * q.w + cross(body.angular, xyz)) * (.5f * dt);
    float dw = -dot(body.angular, xyz) * .5f * dt;
    q = {q.x + dq.x, q.y + dq.y, q.z + dq.z, q.w + dw};
    float norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    q = {q.x / norm, q.y / norm, q.z / norm, q.w / norm};
    body.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}), rotate(q, {0, 0, 1})};
}
int main() {
    try {
        for (bool mx : {false, true})
            for (int hz : {30, 60, 120}) {

                for (float angle : {-.9f, .8f, pi}) {
                    Body air;
                    Q q{std::sin(angle / 2), 0, 0, std::cos(angle / 2)};
                    air.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}), rotate(q, {0, 0, 1})};
                    air.angular = {2, 0, 0};
                    State state;
                    std::array<Contact, 3> none{};
                    for (int frame = 0; frame < hz * 4; ++frame) {
                        auto r = step(Config{}, state, air, {}, wheels, none, 1.f / hz, mx);
                        check(length(r.velocity) == 0, "air pitch hold creates linear thrust");
                        integrateAir(air, q, r, 1.f / hz);
                    }
                    float pitch = std::atan2(air.axes.forward.z, air.axes.up.z);
                    check(std::abs(std::remainder(pitch - angle, 2 * pi)) < .03f &&
                              length(air.angular) < .15f,
                          "neutral air control did not return to its latched pitch");
                }
                // Same rear-only support and lift angle, with different rider commands.
                Body bike;
                bike.com = {0, 0, .8f};
                Q q{std::sin(.2f / 2), 0, 0, std::cos(.2f / 2)};
                bike.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}), rotate(q, {0, 0, 1})};
                bike.velocity = bike.axes.forward * 5;
                bike.angular = bike.axes.right * .7f;
                std::array<Contact, 3> rear{};
                rear[2] = {true, {0, -.95f, 0}, {0, 0, 1}, {}, .2f, 1, true};
                Input gas;
                gas.throttle = 1;
                State neutral, lift;
                lift.lean = -.5f;
                Input stunt = gas;
                stunt.lean = -.5f;
                auto held = step(Config{}, neutral, bike, gas, wheels, rear, 1.f / hz, mx),
                     raised = step(Config{}, lift, bike, stunt, wheels, rear, 1.f / hz, mx);
                check(dot(raised.velocity - held.velocity, bike.axes.forward) > .001f,
                      "stick deflection did not raise allowable drive at lift");
            }

        for (bool mx : {false, true})
            for (float lean : {0.f, -.15f, -.4f, -1.f}) {
                Simulation sim;
                sim.mxMode = mx;
                for (int i = 0; i < 180; ++i)
                    sim.advance({}, 1.f / 60);
                Input gas;
                gas.throttle = 1;
                gas.lean = lean;
                float maximum = -10;
                int lift = 0;
                for (int i = 0; i < 300; ++i) {
                    sim.advance(gas, 1.f / 60);
                    maximum =
                        std::max(maximum, std::atan2(sim.body.axes.forward.z, sim.body.axes.up.z));
                    if (sim.state.wheels[0].normalLoad + sim.state.wheels[1].normalLoad < 1)
                        ++lift;
                }
                std::cout << "wheelie mode=" << mx << " lean=" << lean << " maxPitch=" << maximum
                          << " liftFrames=" << lift << " speed=" << length(sim.body.velocity)
                          << "\n";
                if (lean == 0)
                    check(lift == 0, "neutral launch lifts the front axle");
            }
        for (bool mx : {false, true})
            for (float lean : {0.f, .15f, .4f, 1.f}) {
                Simulation sim;
                sim.mxMode = mx;
                for (int i = 0; i < 180; ++i)
                    sim.advance({}, 1.f / 60);
                sim.body.velocity = {0, 20, 0};
                sim.state.parked = false;
                Input brake;
                brake.brake = 1;
                brake.lean = lean;
                float minimum = 10;
                int lift = 0;
                for (int i = 0; i < 180; ++i) {
                    sim.advance(brake, 1.f / 60);
                    minimum =
                        std::min(minimum, std::atan2(sim.body.axes.forward.z, sim.body.axes.up.z));
                    if (sim.state.wheels[2].normalLoad < 1)
                        ++lift;
                }
                std::cout << "stoppie mode=" << mx << " lean=" << lean << " minPitch=" << minimum
                          << " liftFrames=" << lift << " speed=" << length(sim.body.velocity)
                          << "\n";
                if (lean == 0)
                    check(lift == 0, "neutral braking lifts the rear axle");
            }

        for (bool mx : {false, true})
            for (int hz : {30, 60, 120})
                for (float input : {-1.f, -.5f, -.25f, .25f, .5f, 1.f}) {
                    Body air;
                    Q orientation;
                    State state;
                    std::array<Contact, 3> none{};
                    Input stick;
                    stick.lean = input;
                    float angle = 0, peak = 0;
                    for (int frame = 0; frame < hz * 6; ++frame) {
                        auto r = step(Config{}, state, air, stick, wheels, none, 1.f / hz, mx);
                        integrateAir(air, orientation, r, 1.f / hz);
                        angle += dot(r.angular, air.axes.right) / hz;
                        peak = std::max(peak, std::abs(r.angular.x));
                    }
                    float target = -input * pi;
                    std::cout << "pitch rate mode=" << mx << " hz=" << hz << " input=" << input
                              << " rate=" << air.angular.x << " rotation=" << angle << "\n";
                    check(std::abs(air.angular.x - target) < .02f &&
                              peak <= std::abs(target) + .02f,
                          "stick pitch rate is nonlinear or exceeds its commanded limit");
                    check(angle * target > 0 && std::abs(angle) > 2 * pi * std::abs(input),
                          "partial stick stops at an angle instead of continuing rotation");
                }

        for (bool mx : {false, true})
            for (bool frontOnly : {false, true}) {
                Body bike;
                bike.com = {0, 0, .8f};
                bike.velocity = {0, 8, 0};
                bike.angular = {frontOnly ? -4.f : 4.f, 0, 0};
                std::array<Contact, 3> contact{};
                for (int i = 0; i < 3; ++i)
                    if ((i < 2) == frontOnly)
                        contact[i] = {true, {mounts[i].x, mounts[i].y, 0}, {0, 0, 1}, {}, .15f, 1,
                                      true};
                Input input;
                input.lean = frontOnly ? 1.f : -1.f;
                input.brake = frontOnly ? 1.f : 0;
                input.throttle = frontOnly ? 0 : 1.f;
                State limited, free;
                limited.lean = free.lean = input.lean;
                Config regulated, unregulated;
                unregulated.pitchRateLimit = 100;
                auto a = step(regulated, limited, bike, input, wheels, contact, 1.f / 60, mx),
                     b = step(unregulated, free, bike, input, wheels, contact, 1.f / 60, mx);
                if (frontOnly)
                    check(a.velocity.y > b.velocity.y && a.angular.x > b.angular.x,
                          "stoppie governor failed to release front braking above the full-stick "
                          "rate limit");
                else
                    check(a.velocity.y < b.velocity.y && a.angular.x < b.angular.x,
                          "wheelie governor failed to cut drive/apply rear braking above the "
                          "full-stick rate limit");
            }

        for (bool mx : {false, true})
            for (int hz : {30, 60, 120}) {
                State blocked;
                Body fixed;
                std::array<Contact, 3> none{};
                Input input;
                input.lean = -1;
                for (int frame = 0; frame < hz * 10; ++frame) {
                    step(Config{}, blocked, fixed, input, wheels, none, 1.f / hz, mx);
                    check(std::abs(blocked.pitchError) <= pi / hz + .0001f,
                          "blocked rotation winds the target beyond one commanded step");
                }
                step(Config{}, blocked, fixed, {}, wheels, none, 1.f / hz, mx);
                check(std::abs(blocked.pitchError) < 1e-6f,
                      "release retains the moving target's lead");
                // Hold a moving bike's measured release angle, not an earlier target.
                Body air;
                Q q;
                State state;
                for (int frame = 0; frame < hz; ++frame) {
                    auto r = step(Config{}, state, air, input, wheels, none, 1.f / hz, mx);
                    integrateAir(air, q, r, 1.f / hz);
                }
                float release = std::atan2(air.axes.forward.z, air.axes.up.z);
                for (int frame = 0; frame < hz * 4; ++frame) {
                    auto r = step(Config{}, state, air, {}, wheels, none, 1.f / hz, mx);
                    integrateAir(air, q, r, 1.f / hz);
                }
                float final = std::atan2(air.axes.forward.z, air.axes.up.z);
                check(std::abs(std::remainder(final - release, 2 * pi)) < .04f &&
                          length(air.angular) < .15f,
                      "release did not latch and recover the current rotation");
            }
        for (bool mx : {false, true}) {
            State reference;
            Body bike;
            bike.com = {0, 0, .8f};
            float slope = .25f;
            Q q{std::sin(slope / 2), 0, 0, std::cos(slope / 2)};
            bike.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}), rotate(q, {0, 0, 1})};
            std::array<Contact, 3> ground{};
            for (int i = 0; i < 3; ++i)
                ground[i] = {true,
                             {mounts[i].x, mounts[i].y, mounts[i].y * std::tan(slope)},
                             {0, -std::sin(slope), std::cos(slope)},
                             {},
                             .18f,
                             1,
                             true};
            step(Config{}, reference, bike, {}, wheels, ground, 1.f / 60, mx);
            V normal = reference.pitchGroundNormal;
            check(length(normal - V{0, -std::sin(slope), std::cos(slope)}) < 1e-4f,
                  "two-axle reference did not follow the measured slope");
            ground[0].hit = ground[1].hit = false;
            ground[0].point.z = ground[1].point.z = 20;
            Input lean;
            lean.lean = -.4f;
            step(Config{}, reference, bike, lean, wheels, ground, 1.f / 60, mx);
            check(length(reference.pitchGroundNormal - normal) < 1e-6f,
                  "unsupported front obstacle changed the wheelie reference");
        }

        for (bool mx : {false, true})
            for (int hz : {30, 60, 120})
                for (int wheel : {0, 1, 2})
                    for (float direction : {-1.f, 1.f})
                        for (float degrees : {30.f, 45.f, 52.5f, 60.f, 75.f}) {
                            Body bike;
                            float angle = direction * degrees * pi / 180;
                            Q q{std::sin(angle / 2), 0, 0, std::cos(angle / 2)};
                            bike.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}),
                                         rotate(q, {0, 0, 1})};
                            bike.com = {0, 0, .8f};
                            State state;
                            state.lean = -direction;
                            Input input;
                            input.lean = -direction;
                            std::array<Contact, 3> ground{};
                            ground[wheel] = {
                                true, {mounts[wheel].x, mounts[wheel].y, 0}, {0, 0, 1}, {}, .1f, 1,
                                true};
                            step(Config{}, state, bike, input, wheels, ground, 1.f / hz, mx);
                            float expected = degrees <= 45 ? 1.f : degrees < 60 ? .75f : .5f;
                            check(std::abs(state.pitchError * direction - pi / hz * expected) <
                                      1e-5f,
                                  "ground target speed taper is not linear from 45 to 60 degrees");
                            step(Config{}, state, bike, input, wheels, {}, 1.f / hz, mx);
                            check(std::abs(state.pitchError * direction - pi / hz) < 1e-5f,
                                  "ground speed taper persists in the air");
                            step(Config{}, state, bike, {}, wheels, ground, 1.f / hz, mx);
                            check(std::abs(state.pitchTarget - angle) < 1e-5f,
                                  "release above 60 degrees retains a removed target clamp");
                        }
        for (float slope : {-.3f, .3f}) {
            State state;
            Q ground{std::sin(slope / 2), 0, 0, std::cos(slope / 2)};
            state.havePitchReference = true;
            state.pitchGroundNormal = rotate(ground, {0, 0, 1});
            state.lean = -1;
            Body bike;
            float angle = slope + 60 * pi / 180;
            Q q{std::sin(angle / 2), 0, 0, std::cos(angle / 2)};
            bike.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}), rotate(q, {0, 0, 1})};
            std::array<Contact, 3> contact{};
            contact[2] = {true, {0, -1, 0}, state.pitchGroundNormal, {}, .1f, 1, true};
            Input input;
            input.lean = -1;
            step(Config{}, state, bike, input, wheels, contact, 1.f / 60, true);
            check(std::abs(state.pitchError - pi / 120) < 1e-5f,
                  "ground target taper does not use the stored flat reference");
        }
        std::cout
            << "PASS relative pitch targets, anti-windup, release hold and linear +/-180 deg/s "
               "response, neutral axle support, unlimited angle and frozen slope reference\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << "\n";
        return 1;
    }
}
