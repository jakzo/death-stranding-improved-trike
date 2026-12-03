#include "support/simulation.hpp"
int main() {
    try {
        for (bool mx : {false, true}) {
            for (float direction : {-1.f, 1.f}) {
                Simulation sim;
                sim.mxMode = mx;
                for (int i = 0; i < 180; ++i)
                    sim.advance({}, 1.f / 60);
                V start = sim.body.com + sim.body.axes.world(mounts[2]);
                Input turn;
                turn.steer = direction;
                for (int i = 0; i < 90; ++i)
                    sim.advance(turn, 1.f / 60);
                float yaw = std::atan2(-sim.body.axes.forward.x, sim.body.axes.forward.y);
                std::cout << "stationary mode=" << mx << " direction=" << direction
                          << " yaw=" << yaw << " up=" << sim.body.axes.up.z << " drift="
                          << length(sim.body.com + sim.body.axes.world(mounts[2]) - start) << "\n";
                check(yaw * direction > .8f, "stationary steering failed to turn promptly");
                check(sim.body.axes.up.z > .98f, "stationary steering banks the bike");
                check(length(sim.body.com + sim.body.axes.world(mounts[2]) - start) < .5f,
                      "stationary steering launches the bike");
                for (int i = 0; i < 180; ++i)
                    sim.advance({}, 1.f / 60);
                check(std::abs(sim.body.angular.z) < .05f && sim.body.axes.up.z > .99f,
                      "released steering retains yaw or lean");
            }
            for (float direction : {-1.f, 1.f})
                for (float speed : {-.2f, -1.f, -2.f}) {
                    Simulation back;
                    back.mxMode = mx;
                    for (int i = 0; i < 180; ++i)
                        back.advance({}, 1.f / 60);
                    back.body.velocity = {0, speed, 0};
                    Input reverse;
                    reverse.throttle = -.35f;
                    reverse.steer = direction * .6f;
                    for (int i = 0; i < 60; ++i)
                        back.advance(reverse, 1.f / 60);
                    float yaw = std::atan2(-back.body.axes.forward.x, back.body.axes.forward.y);
                    std::cout << "reverse mode=" << mx << " speed=" << speed
                              << " steer=" << direction << " yaw=" << yaw << "\n";
                    check(yaw * direction < -.3f,
                          "reverse pivot cancels or opposes reverse wheel steering");
                }
            for (float direction : {-1.f, 1.f}) {
                State rider;
                Body airBody;
                Input riderInput;
                riderInput.lean = direction;
                std::array<Contact, 3> noGround{};
                float rotation = 0;
                for (int i = 0; i < 150; ++i) {
                    auto r =
                        step(Config{}, rider, airBody, riderInput, wheels, noGround, 1.f / 60, mx);
                    airBody.angular = r.angular;
                    rotation += r.angular.x / 60;
                    check(length(r.velocity) == 0, "air rider control adds thrust");
                }
                std::cout << "air mode=" << mx << " lean=" << direction << " angle=" << rotation
                          << "\n";
                check(rotation * direction < -2 * pi, "held air lean cannot complete a flip");
            }
            for (float bank : {-.35f, .35f}) {
                Simulation recovery;
                recovery.mxMode = mx;
                recovery.rotation = {0, std::sin(bank / 2), 0, std::cos(bank / 2)};
                for (int i = 0; i < 360; ++i)
                    recovery.advance({}, 1.f / 60);
                std::cout << "recovery mode=" << mx << " bank=" << bank
                          << " up=" << recovery.body.axes.up.z << "\n";
                check(recovery.body.axes.up.z > .99f,
                      "neutral input failed to recover a banked bike");
            }
            for (float speed : {2.f, 6.f, 12.f, 20.f}) {
                Simulation moving;
                moving.mxMode = mx;
                for (int i = 0; i < 180; ++i)
                    moving.advance({}, 1.f / 60);
                moving.body.velocity = {0, speed, 0};
                Input steer;
                steer.steer = .75f;
                steer.throttle = .2f;
                float previous = 0, totalYaw = 0;
                for (int i = 0; i < 90; ++i) {
                    moving.advance(steer, 1.f / 60);
                    float yaw = std::atan2(-moving.body.axes.forward.x, moving.body.axes.forward.y);
                    totalYaw += std::remainder(yaw - previous, 2 * pi);
                    previous = yaw;
                }
                std::cout << "moving mode=" << mx << " speed=" << speed << " yaw=" << totalYaw
                          << " up=" << moving.body.axes.up.z << "\n";
                check(totalYaw > .25f, "moving turn response too shallow");
                check(moving.body.axes.up.z > .65f, "turn caused excessive bank");
            }
        }
        std::cout << "PASS stationary pivot, released steering, neutral bank recovery, low/high "
                     "speed turning\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << "\n";
        return 1;
    }
}
