#pragma once
#include "physics/physics.hpp"
#include <iostream>
#include <stdexcept>
#include <string>
using namespace trike;
inline void check(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}
inline const std::array<Wheel, 3> wheels{
    {{.30628f, .65f, false}, {.30628f, .65f, false}, {.34587f, .95f, true}}};
inline const std::array<V, 3> mounts{
    {{-.1985f, .7961f, -.25f}, {.1946f, .7961f, -.25f}, {0, -.9492f, -.21f}}};
struct Simulation {
    std::array<V, 3> suspensionMounts = mounts;
    Config cfg;
    State state;
    Body body;
    Q rotation;
    float minSpeed = 1e6f, maxZ{}, minZ = 1e6f, slope{};
    int airFrames{};
    bool mxMode{};
    Simulation(float degrees = 0) {
        slope = degrees * pi / 180;
        rotation = {std::sin(slope / 2), 0, 0, std::cos(slope / 2)};
        body.com = rotate(rotation, {0, 0, .80f});
    }
    void advance(Input input, float dt, float bump = 0) {
        body.axes = {rotate(rotation, {1, 0, 0}), rotate(rotation, {0, 1, 0}),
                     rotate(rotation, {0, 0, 1})};
        std::array<Contact, 3> cts{};
        for (int i = 0; i < 3; ++i) {
            V top = body.com + body.axes.world(suspensionMounts[i]);
            float best = 1e6f, bestSample = 0;
            V point{}, centerPoint{}, planeNormal{0, -std::sin(slope), std::cos(slope)},
                normal = planeNormal;
            // Circular tire envelope over a finite bump. Terrain queries supply contacts,
            // while the replacement controller supplies suspension and tire forces.
            int samples = cfg.virtualTireScale > 0 ? int(smoothTireSamples.size()) : 17;
            for (int j = 0; j < samples; ++j) {
                float t = cfg.virtualTireScale > 0 ? smoothTireSamples[j] : (j - 8) / 8.f * .95f,
                      r = wheels[i].radius;
                auto tire = tireEnvelope(cfg, r, wheels[2].radius, i);
                V p = top + body.axes.world(tireProbeOffset(tire, t));
                float ground = (p.y > 15 && p.y < 15.5f) ? bump : 0;
                float denominator = dot(body.axes.up, planeNormal);
                if (denominator < .2f)
                    continue;
                float ray = (dot(p, planeNormal) - ground * planeNormal.z) / denominator;
                float l = ray - r;
                if (t == 0)
                    centerPoint = p - body.axes.up * ray;
                if (l < best) {
                    best = l;
                    point = p - body.axes.up * ray;
                    bestSample = t;
                }
            }
            normal = cfg.virtualTireScale > 0
                         ? planeNormal
                         : rollingContactNormal(planeNormal, point, centerPoint, planeNormal,
                                                body.axes, bestSample, true);
            if (cfg.virtualTireScale > 0)
                point = top - body.axes.up * clamp(best, 0, wheelTravel(cfg, i)) -
                        unit(normal) * wheels[i].radius;
            cts[i] = {best <= wheelTravel(cfg, i), point, normal, {}, best, 1, true};
        }
        auto r = step(cfg, state, body, input, wheels, cts, dt, mxMode);
        body.velocity = r.velocity;
        body.angular = r.angular;
        body.velocity.z -= 9.81f * dt;
        body.com += body.velocity * dt;
        V qv{rotation.x, rotation.y, rotation.z};
        V dq = (body.angular * rotation.w + cross(body.angular, qv)) * (.5f * dt);
        float dw = -dot(body.angular, qv) * .5f * dt;
        rotation.x += dq.x;
        rotation.y += dq.y;
        rotation.z += dq.z;
        rotation.w += dw;
        float norm = std::sqrt(rotation.x * rotation.x + rotation.y * rotation.y +
                               rotation.z * rotation.z + rotation.w * rotation.w);
        rotation.x /= norm;
        rotation.y /= norm;
        rotation.z /= norm;
        rotation.w /= norm;
        check(std::isfinite(body.com.z) && std::isfinite(length(body.velocity)), "nonfinite state");
        minZ = std::min(minZ, body.com.z);
        maxZ = std::max(maxZ, body.com.z);
        if (!r.contacts)
            ++airFrames;
        if (body.com.y > 14 && body.com.y < 18)
            minSpeed = std::min(minSpeed, dot(body.velocity, body.axes.forward));
    }
};
