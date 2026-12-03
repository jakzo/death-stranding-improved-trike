#include "support/simulation.hpp"
int main() {
    try {
        for (int mode : {1, 2})
            for (int hz : {30, 60, 120})
                for (float slope : {-30.f, -15.f, 15.f, 30.f}) {
                    Simulation sim(slope);
                    sim.cfg = modeConfig(mode);
                    sim.mxMode = true;
                    for (int i = 0; i < 3; ++i)
                        sim.suspensionMounts[i].z = i == 2 ? -.362f : -.403f;
                    Q heading{0, 0, std::sin(pi / 4), std::cos(pi / 4)};
                    sim.rotation = {sim.rotation.x * heading.w, -sim.rotation.x * heading.z,
                                    sim.rotation.w * heading.z, sim.rotation.w * heading.w};
                    sim.body.velocity = rotate(sim.rotation, {0, 6, 0});
                    for (int i = 0; i < hz * 3; ++i)
                        sim.advance({}, 1.f / hz);
                    float roll = gravityRoll(sim.body.axes) * 180 / pi;
                    std::cout << "sidehill mode=" << mode << " hz=" << hz << " slope=" << slope
                              << " bank=" << roll << " up=" << sim.body.axes.up.z << "\n";
                    check(std::abs(roll) < 10,
                          "sidehill coasting did not recover gravity-upright balance");
                }
        std::cout << "PASS 24 sidehill coasting/recovery simulations\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << "\n";
        return 1;
    }
}
