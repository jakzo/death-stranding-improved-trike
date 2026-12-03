#include "runtime/controls.hpp"
#include "support/simulation.hpp"
struct TerrainSimulation : Simulation {
    TerrainSimulation(float slope = 0) : Simulation(slope) {
        cfg = improvedConfig();
        mxMode = true;
        for (int i = 0; i < 3; ++i)
            suspensionMounts[i].z = i == 2 ? -.362f : -.403f;
    }
};
int main() {
    try {
        Config cfg = improvedConfig();
        for (int i = 0; i < 3; ++i) {
            float actual = wheels[i].radius;
            auto tire = tireEnvelope(cfg, actual, wheels[2].radius, i);
            check(std::abs(tire.radius - wheels[2].radius) < 1e-6f,
                  "wrong shared virtual tire radius");
            check(std::abs(tire.shift + (i < 2 ? tire.radius : -tire.radius) -
                           (i < 2 ? actual : -actual)) < 1e-6f,
                  "outer front/rear tire edge moved");
            check(tireProbeOffset(tire, 0).z == 0,
                  "virtual tire changes bottom height on level ground");
        }
        for (int hz : {30, 60, 120})
            for (float height : {.03f, .06f, .12f})
                for (float speed : {8.f, 13.f, 20.f}) {
                    TerrainSimulation sim;
                    for (int i = 0; i < hz * 3; ++i)
                        sim.advance({}, 1.f / hz);
                    sim.body.com.y = 13;
                    sim.body.velocity = {0, speed, 0};
                    sim.state.parked = false;
                    sim.state.initialized = false;
                    float initialZ = sim.body.com.z;
                    for (int i = 0; i < hz * 2; ++i) {
                        sim.advance({}, 1.f / hz, height);
                        check(sim.body.axes.up.z > .7f, "small road bump overturns the trike");
                        check(sim.body.com.z < initialZ + .6f,
                              "small bump launches the trike excessively");
                        check(length(sim.body.angular) < 2.f,
                              "small road bump generates an excessive rotation kick");
                    }
                }
        for (int hz : {30, 60, 120})
            for (float slope : {-20.f, -12.f, 0.f, 12.f, 20.f}) {
                TerrainSimulation sim(slope);
                PedalState pedalsState;
                Input raw;
                raw.brake = 1;
                for (int i = 0; i < hz * 3; ++i)
                    sim.advance({}, 1.f / hz);
                sim.body.velocity = sim.body.axes.forward * .22f;
                bool stopped = false;
                for (int i = 0; i < hz * 2; ++i) {
                    float speed = dot(sim.body.velocity, sim.body.axes.forward);
                    auto input = pedals(pedalsState, raw, speed, 1.f / hz);
                    if (speed > .05f)
                        check(input.brake > .99f && input.throttle == 0,
                              "brake became reverse while still creeping forward");
                    if (std::abs(speed) < .05f)
                        stopped = true;
                    sim.advance(input, 1.f / hz);
                }
                check(stopped, "service brake never reaches rest before reverse");
            }
        State s;
        Body b;
        b.angular = {0, 8, 0};
        std::array<Contact, 3> air{};
        auto result = step(cfg, s, b, {}, wheels, air, 1.f / 120, true);
        check(result.angular.y > 7, "ground contact angular limit leaked into airborne rotation");
        for (float degrees : {-40.f, 40.f}) {
            TerrainSimulation steep(degrees);
            for (int i = 0; i < 180; ++i)
                steep.advance({}, 1.f / 60);
            check(length(steep.body.velocity) > .3f,
                  "residual parking correction creates an infinite slope lock");
        }
        TerrainSimulation slippery(20);
        slippery.cfg.grip = .1f;
        for (int i = 0; i < 180; ++i)
            slippery.advance({}, 1.f / 60);
        check(length(slippery.body.velocity) > .3f,
              "parking correction ignores the surface grip budget");
        std::cout << "PASS enlarged tire alignment, bump bounds, creep braking through real pedal "
                     "mapping and airborne freedom\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << "\n";
        return 1;
    }
}
