#include "support/simulation.hpp"
struct ImprovedSimulation : Simulation {
    ImprovedSimulation(float slope = 0) : Simulation(slope) {
        cfg = improvedConfig();
        mxMode = true;
        for (int i = 0; i < 3; ++i)
            suspensionMounts[i].z = i == 2 ? -.362f : -.403f;
    }
};
int main() {
    try {
        for (int hz : {30, 60, 120}) {
            ImprovedSimulation sim;
            for (int i = 0; i < hz * 4; ++i)
                sim.advance({}, 1.f / hz);
            std::cout << "improved settle hz=" << hz << " z=" << sim.body.com.z
                      << " speed=" << length(sim.body.velocity)
                      << " compression=" << sim.state.wheels[0].compression << ","
                      << sim.state.wheels[2].compression << "\n";
            check(sim.body.com.z > .55f && sim.body.com.z < .95f && length(sim.body.velocity) < .3f,
                  "improved suspension fails to settle under normal gravity");
        }
        ImprovedSimulation bump;
        Input gas;
        gas.throttle = 1;
        for (int i = 0; i < 600 && bump.body.com.y < 25; ++i)
            bump.advance(gas, 1.f / 60, .12f);
        std::cout << "improved bump travel=" << bump.body.com.y << " minSpeed=" << bump.minSpeed
                  << " maxZ=" << bump.maxZ << "\n";
        check(bump.body.com.y > 20 && bump.minSpeed > 2,
              "loaded suspension stalls at a small road bump");

        for (int hz : {30, 60, 120}) {
            ImprovedSimulation drop;
            drop.body.com.z += 1;
            for (int i = 0; i < hz * 5; ++i)
                drop.advance({}, 1.f / hz);
            check(drop.body.com.z > .55f && length(drop.body.velocity) < .3f &&
                      drop.body.axes.up.z > .98f,
                  "lower stance fails a neutral drop and landing");
            ImprovedSimulation cargo;
            float ratio = 370.f / cargo.cfg.mass;
            cargo.cfg.mass = 370;
            cargo.cfg.pitchInertia *= ratio;
            cargo.cfg.rollInertia *= ratio;
            cargo.cfg.yawInertia *= ratio;
            for (int i = 0; i < hz * 5; ++i)
                cargo.advance({}, 1.f / hz);
            check(cargo.body.com.z > .55f && length(cargo.body.velocity) < .3f,
                  "loaded stance cannot support heavy cargo");
        }
        ImprovedSimulation slope(12);
        for (int i = 0; i < 300; ++i)
            slope.advance({}, 1.f / 60);
        V parked = slope.body.com;
        for (int i = 0; i < 180; ++i)
            slope.advance({}, 1.f / 60);
        check(length(slope.body.com - parked) < .05f, "lower stance broke slope parking");
        for (int hz : {30, 60, 120}) {
            ImprovedSimulation idle;
            idle.suspensionMounts[0].y +=
                .003f; // Asymmetric contact loads must not create assisted yaw.
            for (int i = 0; i < hz * 6; ++i)
                idle.advance({}, 1.f / hz);
            V start = idle.body.com;
            float heading = std::atan2(idle.body.axes.forward.x, idle.body.axes.forward.y);
            for (int i = 0; i < hz * 8; ++i)
                idle.advance({}, 1.f / hz);
            float drift = std::remainder(
                std::atan2(idle.body.axes.forward.x, idle.body.axes.forward.y) - heading, 2 * pi);
            std::cout << "idle hz=" << hz << " yaw=" << drift
                      << " displacement=" << length(idle.body.com - start) << "\n";
            check(std::abs(drift) < .001f && length(idle.body.com - start) < .01f,
                  "neutral suspension accumulates idle yaw/drift");
            for (float degrees : {5.f, 12.f}) {
                ImprovedSimulation landing(degrees);
                landing.body.com.z += 1.2f;
                V tangent = rotate(landing.rotation, {0, 1, 0});
                landing.body.velocity = tangent * 13 + V{0, 0, -5};
                for (int i = 0; i < int(hz * .8f); ++i)
                    landing.advance({}, 1.f / hz);
                check(dot(landing.body.velocity, tangent) > 8,
                      "hard landing on a shallow incline loses forward momentum");
                check(landing.body.axes.up.z > .7f, "hard incline landing overturns the chassis");
            }
        }

        for (float speed : {13.f, 20.f}) {
            ImprovedSimulation turn;
            for (int i = 0; i < 180; ++i)
                turn.advance({}, 1.f / 60);
            turn.body.velocity = {0, speed, 0};
            Input steer;
            steer.steer = 1.f;
            steer.throttle = .2f;
            steer.boost = speed > 13;
            for (int i = 0; i < 180; ++i) {
                turn.advance(steer, 1.f / 60);
                check(turn.body.axes.up.z > .5f && turn.body.com.z > .5f,
                      "rider mass destabilizes moving turns");
            }
        }
        for (int hz : {30, 60, 120})
            for (int mode : {1, 2})
                for (float direction : {-1.f, 1.f})
                    for (float initial : {.2f, 1.f, 3.f}) {
                        ImprovedSimulation braking;
                        braking.cfg = modeConfig(mode);
                        for (int i = 0; i < hz * 3; ++i)
                            braking.advance({}, 1.f / hz);
                        braking.body.velocity = {0, initial, 0};
                        Input stop;
                        stop.brake = 1;
                        stop.steer = direction;
                        for (int i = 0; i < hz * 3; ++i)
                            braking.advance(stop, 1.f / hz);
                        V start = braking.body.com;
                        for (int i = 0; i < hz * 2; ++i)
                            braking.advance(stop, 1.f / hz);
                        float drift =
                            std::hypot(braking.body.com.x - start.x, braking.body.com.y - start.y);
                        std::cout << "turning brake hz=" << hz << " mode=" << mode
                                  << " initial=" << initial << " steer=" << direction
                                  << " drift=" << drift << " speed="
                                  << std::hypot(braking.body.velocity.x, braking.body.velocity.y)
                                  << "\n";
                        check(drift < .02f && std::hypot(braking.body.velocity.x,
                                                         braking.body.velocity.y) < .02f,
                              "held steering sustains low-speed motion against service brake");
                    }
        std::cout << "PASS production suspension sag, separate normal/boost governors, service "
                     "brakes and bump traversal\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << "\n";
        return 1;
    }
}
