#include "physics/bridge.hpp"
#include <iostream>
#include <stdexcept>
using namespace trike;
using namespace trike::ds;
struct alignas(16) Memory {
    unsigned char entity[0xdb0]{}, controller[0x1f0]{}, vehicle[0x130]{}, data[0xc0]{},
        susp[0x40]{}, mounts[0x90]{}, wp[0x80]{}, info[0x240]{}, input[0x50]{}, source[0x40]{},
        body[0xb0]{}, motion[0x80]{}, world[0x500]{}, collider[0x240]{};
    float steering[4]{};
} m;
int queries = 0, commits = 0, refreshes = 0, visuals = 0, riderCaches = 0;
float queryDelta{};
void check(bool b, const char *s) {
    if (!b)
        throw std::runtime_error(s);
}
bool forceLeadingSample = false;
void query(void *c, float dt, void *v, Hit *out, void *w) {
    check(c == m.collider && v == m.vehicle && w == m.world, "query ABI arguments");
    queryDelta = dt;
    ++queries;
    for (int i = 0; i < 3; ++i) {
        V top = at<F4>(m.info, i * 0xc0 + 0x30).v();
        if (at<F4>(m.info, i * 0xc0 + 0x40).z > 0)
            continue;
        float radius = at<float>(m.wp, i * 0x28);
        out[i].body = 0;
        out[i].point.set({top.x, top.y, 0});
        out[i].normal.set({0, 0, 1});
        out[i].length = top.z - radius - (forceLeadingSample && top.y > .9f ? .2f : 0);
        out[i].friction = .5f;
    }
}
void apply(void *v, F4 *vel) {
    check(v == m.vehicle, "commit vehicle argument");
    check(std::isfinite(vel[0].y) && std::isfinite(vel[1].x), "invalid native velocities");
    ++commits;
    at<F4>(m.motion, 0x40) = vel[0];
}
void visual(void *v, float dt, Hit *h) {
    check(v == m.vehicle && dt > 0 && h[2].body == 0, "wheel visual ABI");
    ++visuals;
}
void refresh(void *c) {
    check(c == m.controller, "refresh controller argument");
    ++refreshes;
}
void riderCache(void *c) {
    check(c == m.controller, "rider cache controller argument");
    ++riderCaches;
    at<float>(m.input, 0x18) = 99;
}
int main() {
    try {
        at<void *>(m.controller, 0x28) = m.vehicle;
        at<void *>(m.vehicle, 0x30) = m.data;
        at<void *>(m.vehicle, 0x60) = m.susp;
        at<void *>(m.vehicle, 0x88) = m.info;
        at<void *>(m.vehicle, 0xe0) = m.input;
        at<void *>(m.vehicle, 0x70) = m.collider;
        at<void *>(m.vehicle, 0x110) = m.steering;
        at<void *>(m.data, 0xa0) = m.wp;
        at<unsigned char>(m.data, 0x30) = 3;
        at<void *>(m.susp, 0x18) = m.mounts;
        at<int>(m.susp, 0x20) = 3;
        at<void *>(m.entity, 0x528) = m.source;
        at<int>(m.entity, 0x63c) = 1;
        at<void *>(m.vehicle, 0x28) = m.world;
        at<unsigned>(m.vehicle, 0x20) = 0;
        at<void *>(m.world, 0x28) = m.body;
        at<unsigned>(m.world, 0x30) = 1;
        at<void *>(m.world, 0x158) = m.motion;
        at<unsigned>(m.world, 0x160) = 1;
        for (int i = 0; i < 3; ++i) {
            at<float>(m.mounts, i * 0x30 + 0x20) = .025f;
            at<F4>(m.mounts, i * 0x30)
                .set({i == 0   ? -.2f
                      : i == 1 ? .2f
                               : 0,
                      i < 2 ? .8f : -.95f, .3f});
            at<float>(m.wp, i * 0x28) = .3f;
        }
        at<F4>(m.body, 0).set({1, 0, 0});
        at<F4>(m.body, 0x10).set({0, 1, 0});
        at<F4>(m.body, 0x20).set({0, 0, 1});
        at<F4>(m.motion, 0).set({0, 0, .7f});
        at<Q>(m.motion, 0x10) = {};
        at<float>(m.input, 0x1c) = -1;
        Instance s;
        Config cfg;
        Api api{query, visual, apply, refresh, riderCache};
        check(prepare(s, m.entity, m.controller, cfg), "prepare failed");
        check(std::abs(at<float>(m.mounts, 8) - .33f) < 1e-5f,
              "suspension must extend below the chassis");
        void *body{}, *motion{};
        check(bodyPointers(m.vehicle, body, motion) && body == m.body && motion == m.motion,
              "body/motion mapping failed");
        queryContacts(s, api, cfg, m.body, m.world, true, 1.f / 60);
        check(queries == 5 && queryDelta > 0, "circular contact queries missing dt");
        auto out = solve(s, api, cfg, m.body, m.motion, {1, 1, 1}, 1.f / 60);
        check(commits == 1 && visuals == 1 && refreshes == 1, "native update chain incomplete");
        check(out.velocity.y > 0, "native forward input drove wrong direction");
        check(out.contacts == 3, "contacts not mapped");
        check(riderCaches == 1 && at<float>(m.input, 0x18) == 0,
              "native rider cache refresh corrupted steering input");
        at<float>(m.input, 0x18) = .4f;
        check(readInput(m.entity, m.vehicle).steer < 0, "right steering sign");
        at<float>(m.source, 0x2c) = 1;
        at<float>(m.source, 0xc) = .8f;
        at<float>(m.source, 0x10) = 0;
        at<float>(m.input, 0x1c) = 0;
        check(readInput(m.entity, m.vehicle).brake == 0, "idle game field became full brake");
        check(readInput(m.entity, m.vehicle).lean == 0, "steering became rider lean");
        at<float>(m.source, 0x10) = -.7f;
        check(readInput(m.entity, m.vehicle).lean < -.69f, "lean axis not read");
        at<F4>(m.body, 0x30).z = .35f;
        queryContacts(s, api, cfg, m.body, m.world, true, 1.f / 60);
        check(s.hits[0].body == 0xffffff && s.hits[2].body != 0xffffff,
              "rear droop failed to reach ground beyond front suspension travel");
        check(s.hits[2].length > cfg.travel && s.hits[2].length < cfg.rearTravel,
              "extended rear contact distance incorrect");
        Input neutral;
        auto droop = solve(s, api, cfg, m.body, m.motion, {1, 1, 1}, 1.f / 60, 0, &neutral);
        check(droop.normalLoad[2] > 0 && droop.normalLoad[0] == 0,
              "extended rear wheel did not transfer physical load");
        std::cout
            << "PASS rear suspension reaches and supports ground beyond the previous droop limit\n";
        forceLeadingSample = true;
        queryContacts(s, api, cfg, m.body, m.world, true, 1.f / 60);
        for (int i = 0; i < 3; ++i)
            if (s.hits[i].body != 0xffffff)
                check(s.hits[i].normal.z > .999f && std::abs(s.hits[i].normal.y) < 1e-6f,
                      "footprint fabricated a terrain slope");
        check(s.haveVisualCenters && std::isfinite(s.visualCenters[2].z),
              "render targets not published from physical query");
        forceLeadingSample = false;
        std::cout
            << "PASS footprint preserves terrain normals and publishes physical visual centers\n";
        forceLeadingSample = false;
        at<F4>(m.body, 0x30).z = 0;
        queryContacts(s, api, cfg, m.body, m.world, true, 1.f / 60);
        auto originalCenters = s.visualCenters;
        int previousQueries = queries;
        auto smooth = improvedConfig();
        queryContacts(s, api, smooth, m.body, m.world, true, 1.f / 60);
        check(queries - previousQueries == 9,
              "enlarged envelope did not use all nine native probes");
        for (int i = 0; i < 3; ++i) {
            check(at<float>(m.wp, i * 0x28) == .3f, "virtual collider mutated native wheel radius");
            check(length(s.visualCenters[i] - originalCenters[i]) < 1e-5f,
                  "virtual collider changed flat-ground visible axle height");
            check(s.hits[i].normal.z > .999f, "virtual envelope replaced native terrain normal");
        }
        std::cout << "PASS virtual tire native queries preserve physical radius, axle height and "
                     "terrain normals\n";
        s.physics.wheels[2].omega = 100;
        s.physics.parked = true;
        Input gas;
        gas.throttle = 1;
        auto mxResult = solve(s, api, cfg, m.body, m.motion, {1, 1, 1}, 1.f / 60, 0, &gas, true);
        check(s.backend == 1 && !s.physics.parked && std::isfinite(mxResult.velocity.y),
              "MX backend transition failed to reset wheel state");
        check(std::abs(s.physics.wheels[2].omega) < 90,
              "MX inherited stale spin on mode transition");
        auto rewriteResult =
            solve(s, api, cfg, m.body, m.motion, {1, 1, 1}, 1.f / 60, 0, &gas, false);
        check(s.backend == 0 && std::isfinite(rewriteResult.velocity.y),
              "return to Rewrite backend failed");
        std::cout << "PASS hot backend transitions reset transient state and preserve native "
                     "update chain\n";
        alignas(16) unsigned char manager[0x30]{}, records[0x90]{}, limits[2][0xb0]{};
        at<void *>(m.world, 0x478) = manager;
        at<void *>(manager, 0) = m.world;
        at<void *>(manager, 8) = records;
        at<unsigned>(manager, 0x10) = 2;
        for (int i = 0; i < 2; ++i) {
            auto *record = records + i * 0x48;
            at<unsigned>(record, 0) = s.bodyId;
            at<unsigned>(record, 4) = i + 100;
            at<void *>(record, 8) = limits[i];
            at<std::uintptr_t>(limits[i], 0) = 0x43587c0;
            at<unsigned short>(limits[i], 0x90) = 0x10;
            at<unsigned char>(limits[i], 0x92) = 1;
            at<unsigned char>(limits[i], 0x93) = 2;
            at<unsigned short>(limits[i], 0x94) = 2;
        }
        at<float>(limits[0], 0x9c) = .08726646f;
        at<float>(limits[1], 0x9c) = .78539753f;
        releaseAngularLimits(s, 0);
        check(at<unsigned char>(limits[0], 0x92) == 0 && at<unsigned char>(limits[1], 0x92) == 0,
              "native angular limits not released");
        check(at<float>(limits[0], 0x9c) == pi && at<float>(limits[1], 0x9c) == pi,
              "native cone maximum not widened");
        restoreAngularLimits(s);
        check(std::abs(at<float>(limits[0], 0x9c) - .08726646f) < 1e-6f &&
                  std::abs(at<float>(limits[1], 0x9c) - .78539753f) < 1e-6f,
              "native cone maximum not restored");
        check(at<unsigned char>(limits[0], 0x92) == 1 && at<unsigned char>(limits[1], 0x92) == 1,
              "native angular limits not restored");
        releaseAngularLimits(s, 0);
        at<unsigned>(records, 0) = 123456;
        restoreAngularLimits(s);
        check(at<unsigned char>(limits[0], 0x92) == 0 && at<unsigned char>(limits[1], 0x92) == 1,
              "restoration touched a recycled constraint record");
        std::cout
            << "PASS scoped native angular-limit release, restoration and recycled-record guard\n";
        restore(s);
        for (int i = 0; i < 3; ++i) {
            check(std::abs(at<float>(m.mounts, i * 0x30 + 8) - .3f) < 1e-6f,
                  "mount restore failed");
            check(at<float>(m.mounts, i * 0x30 + 0x20) == .025f, "travel restore failed");
        }
        std::cout << "PASS native record layout, five-argument queries, circular footprint, input "
                     "axes, force/visual/cache update, and restoration\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << "\n";
        return 1;
    }
}
