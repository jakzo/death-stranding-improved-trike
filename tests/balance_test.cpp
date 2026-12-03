#include "support/simulation.hpp"
int main() {
    try {
        for (int hz : {30, 60, 120}) {
            Config c = improvedConfig(), noBalance = c;
            noBalance.riderBalance = false;
            State assisted, unassisted;
            assisted.pitchIntent = unassisted.pitchIntent =
                true; // Rider deliberately initiated this held wheelie.
            Body bike;
            float angle = 40 * pi / 180;
            Q q{std::sin(angle / 2), 0, 0, std::cos(angle / 2)};
            bike.axes = {rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}), rotate(q, {0, 0, 1})};
            bike.com = -bike.axes.world({0, -.95f, -.72f});
            bike.velocity = {0, 13, 0};
            std::array<Contact, 3> contact{};
            contact[2] = {true, {0, 0, 0}, {0, 0, 1}, {}, -.015f, 1, true};
            Input gas;
            gas.throttle = 1;
            Result a, b;
            for (int frame = 0; frame < hz * 4; ++frame) {
                float previous = assisted.riderForeAft, oldHeight = assisted.riderHeight;
                a = step(c, assisted, bike, gas, wheels, contact, 1.f / hz, true);
                b = step(noBalance, unassisted, bike, gas, wheels, contact, 1.f / hz, true);
                check(std::abs(assisted.riderForeAft - previous) <= c.riderShiftSpeed / hz + 1e-6f,
                      "rider fore/aft movement exceeds its speed limit");
                check(std::abs(assisted.riderHeight - oldHeight) <=
                          c.riderVerticalSpeed / hz + 1e-6f,
                      "rider vertical movement exceeds its speed limit");
                check(assisted.riderForeAft >= -c.riderRear &&
                          assisted.riderForeAft <= c.riderForward &&
                          std::abs(assisted.riderHeight) <= c.riderVertical,
                      "rider exceeds its physical posture range");
                check(a.velocity.y <= bike.velocity.y + .001f,
                      "weight shift creates drive above the motor governor");
            }
            std::cout << "coasting wheelie hz=" << hz << " rider=" << assisted.riderForeAft << ","
                      << assisted.riderHeight << " pitch delta assisted=" << a.angular.x
                      << " unassisted=" << b.angular.x << "\n";
            check(assisted.riderForeAft < -.15f,
                  "held wheelie fails to retain rearward rider weight without stick input");
            check(std::abs(a.angular.x) < std::abs(b.angular.x) * .6f,
                  "rider balancing fails to reduce restoring pitch at governed speed");
            std::array<Contact, 3> none{};
            Body air;
            Input lean;
            lean.lean = -1;
            State moving;
            for (int i = 0; i < hz * 3; ++i) {
                auto r = step(c, moving, air, lean, wheels, none, 1.f / hz, true);
                check(length(r.velocity) == 0, "rider posture generates airborne linear thrust");
            }
        }

        for (int hz : {30, 60, 120}) {
            Simulation run;
            run.cfg = improvedConfig();
            run.mxMode = true;
            for (int i = 0; i < 3; ++i)
                run.suspensionMounts[i].z = i == 2 ? -.362f : -.403f;
            float angle = 55 * pi / 180;
            run.rotation = {std::sin(angle / 2), 0, 0, std::cos(angle / 2)};
            run.body.axes = {rotate(run.rotation, {1, 0, 0}), rotate(run.rotation, {0, 1, 0}),
                             rotate(run.rotation, {0, 0, 1})};
            run.body.com = {0, 0,
                            .34587f + .9492f * std::sin(angle) + .362f * std::cos(angle) +
                                .015f * std::cos(angle)};
            run.body.velocity = {0, 13, 0};
            run.state.pitchIntent = true;
            run.state.riderForeAft = -.45f;
            run.state.riderHeight = .1f;
            Input gas;
            gas.throttle = 1;
            for (int frame = 0; frame < hz * 6; ++frame) {
                run.advance(gas, 1.f / hz);
                float error =
                    std::abs(std::atan2(run.body.axes.forward.z, run.body.axes.up.z) - angle);
                if (error >= 3 * pi / 180)
                    std::cout << "held error hz=" << hz << " frame=" << frame << " pitch="
                              << std::atan2(run.body.axes.forward.z, run.body.axes.up.z) * 180 / pi
                              << " rider=" << run.state.riderForeAft
                              << " rate=" << run.body.angular.x
                              << " load=" << run.state.wheels[2].normalLoad << "\n";
                check(error < 3 * pi / 180, "governed wheelie falls away from its held pitch");
                check(length(run.body.velocity) < 13.5f,
                      "weight balancing bypasses the motor speed limit");
                if (frame == hz * 6 - 1)
                    std::cout << "governed hold hz=" << hz << " second=" << frame / hz << " pitch="
                              << std::atan2(run.body.axes.forward.z, run.body.axes.up.z) * 180 / pi
                              << " speed=" << length(run.body.velocity)
                              << " rider=" << run.state.riderForeAft
                              << " rate=" << run.body.angular.x
                              << " target=" << run.state.pitchTarget * 180 / pi << "\n";
            }
        }
        std::cout << "PASS mass-weighted rider posture, motion bounds and wheelie balance at the "
                     "motor speed cap\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << "\n";
        return 1;
    }
}
