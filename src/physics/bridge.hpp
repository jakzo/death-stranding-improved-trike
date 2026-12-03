#pragma once
#include "physics.hpp"
#include <cstring>

namespace trike::ds {
template <class T> inline T &at(void *p, std::size_t offset) {
    return *reinterpret_cast<T *>(static_cast<unsigned char *>(p) + offset);
}
template <class T = void> inline T *ptr(void *p, std::size_t offset) {
    return at<T *>(p, offset);
}
struct alignas(16) F4 {
    float x{}, y{}, z{}, w{};
    V v() const {
        return {x, y, z};
    }
    void set(V a) {
        x = a.x;
        y = a.y;
        z = a.z;
    }
};
struct alignas(16) Hit {
    F4 point, normal;
    float friction{};
    std::uint32_t body = 0xffffff, shape{};
    float length{};
    std::uint64_t extra[2]{};
};
static_assert(sizeof(Hit) == 64);
struct Api {
    void (*query)(void *, float, void *, Hit *, void *);
    void (*wheelInfo)(void *, float, Hit *);
    void (*apply)(void *, F4 *);
    void (*refresh)(void *);
    void (*riderCache)(void *){};
};
struct Instance {
    struct AngularLimit {
        void *record{}, *data{};
        std::uint64_t bodies{};
        unsigned char enabled{};
        float maximum{};
    };
    std::array<AngularLimit, 8> angularLimits{};
    void *limitWorld{};
    bool limitsCaptured{};
    void *entity{};
    void *controller{};
    void *vehicle{};
    void *suspension{};
    State physics;
    int backend = -1;
    std::array<V, 3> originalMounts{};
    std::array<float, 3> originalTravel{};
    bool captured{}, adjusted{};
    float effect{}, elapsed{};
    V lastCOM{};
    bool haveLastCOM{};
    std::uint32_t bodyId{};
    std::array<Hit, 3> hits{};
    std::array<float, 3> normalLoad{};
    std::array<V, 3> visualCenters{};
    bool haveVisualCenters{}, havePoseAngle{};
    float poseAngle{};
    std::uint64_t poseTime{};
    V committedVelocity{};
    bool haveCommittedVelocity{};
    std::uint64_t crashTime{};
    float invertedDwell{}, landingGrace{}, landingAirTime{};
    V landingIncoming{};
};
inline void restoreAngularLimits(Instance &s) {
    if (s.limitWorld && s.vehicle && ptr(s.vehicle, 0x28) == s.limitWorld) {
        auto *manager = ptr(s.limitWorld, 0x478);
        auto *pool = manager ? ptr<unsigned char>(manager, 8) : nullptr;
        unsigned capacity = manager ? at<unsigned>(manager, 0x10) : 0;
        if (pool && capacity <= 65536)
            for (auto &limit : s.angularLimits)
                if (limit.record) {
                    auto address = reinterpret_cast<std::uintptr_t>(limit.record),
                         begin = reinterpret_cast<std::uintptr_t>(pool);
                    if (address >= begin && address - begin < std::size_t(capacity) * 0x48 &&
                        at<std::uint64_t>(limit.record, 0) == limit.bodies &&
                        ptr(limit.record, 8) == limit.data) {
                        at<unsigned char>(limit.data, 0x92) = limit.enabled;
                        at<float>(limit.data, 0x9c) = limit.maximum;
                    }
                }
    }
    s.angularLimits = {};
    s.limitsCaptured = false;
    s.limitWorld = nullptr;
}
inline void releaseAngularLimits(Instance &s, std::uintptr_t gameBase) {
    auto *world = ptr(s.vehicle, 0x28);
    auto *manager = ptr(world, 0x478);
    if (!manager || ptr(manager, 0) != world)
        return;
    auto *pool = ptr<unsigned char>(manager, 8);
    unsigned capacity = at<unsigned>(manager, 0x10);
    if (!pool || capacity > 65536)
        return;
    if (s.limitWorld && s.limitWorld != world)
        restoreAngularLimits(s);
    auto begin = reinterpret_cast<std::uintptr_t>(pool);
    if (s.limitsCaptured)
        for (auto &limit : s.angularLimits)
            if (limit.record) {
                auto address = reinterpret_cast<std::uintptr_t>(limit.record);
                if (address < begin || address - begin >= std::size_t(capacity) * 0x48) {
                    restoreAngularLimits(s);
                    break;
                }
            }
    if (!s.limitsCaptured) {
        s.limitWorld = world;
        unsigned count = 0;
        for (unsigned i = 0; i < capacity && count < s.angularLimits.size(); ++i) {
            auto *record = pool + i * 0x48;
            auto a = at<unsigned>(record, 0), b = at<unsigned>(record, 4);
            if (a != s.bodyId && b != s.bodyId)
                continue;
            auto *data = ptr(record, 8);
            if (!data)
                continue;
            // Inspected native cone-limit class and atom layout for this game build.
            if (at<std::uintptr_t>(data, 0) != gameBase + 0x43587c0 ||
                at<unsigned short>(data, 0x90) != 0x10 || at<unsigned char>(data, 0x93) != 2 ||
                at<unsigned short>(data, 0x94) != 2)
                continue;
            s.angularLimits[count++] = {record, data, at<std::uint64_t>(record, 0),
                                        at<unsigned char>(data, 0x92), at<float>(data, 0x9c)};
        }
        s.limitsCaptured = count != 0;
    }
    for (auto &limit : s.angularLimits)
        if (limit.record && at<std::uint64_t>(limit.record, 0) == limit.bodies &&
            ptr(limit.record, 8) == limit.data) {
            at<unsigned char>(limit.data, 0x92) = 0;
            at<float>(limit.data, 0x9c) = pi;
        }
}
inline void restore(Instance &s) {
    s.haveCommittedVelocity = false;
    s.invertedDwell = s.landingGrace = 0;
    restoreAngularLimits(s);
    if (!s.adjusted || !s.suspension)
        return;
    auto *w = ptr<unsigned char>(s.suspension, 0x18);
    for (int i = 0; i < 3; ++i) {
        at<F4>(w, i * 0x30).set(s.originalMounts[i]);
        at<float>(w, i * 0x30 + 0x20) = s.originalTravel[i];
    }
    s.adjusted = false;
    s.physics = {};
    s.haveVisualCenters = s.havePoseAngle = false;
}
inline bool bodyPointers(void *vehicle, void *&body, void *&motion) {
    auto *world = ptr(vehicle, 0x28);
    if (!world)
        return false;
    std::uint32_t id = at<std::uint32_t>(vehicle, 0x20), index = id & 0xffffff;
    if (index == 0xffffff || index >= at<std::uint32_t>(world, 0x30))
        return false;
    body = ptr<unsigned char>(world, 0x28) + std::size_t(index) * 0xb0;
    if (at<std::uint32_t>(body, 0x70) != id)
        return false;
    auto m = at<std::uint32_t>(body, 0x40);
    if (m >= at<std::uint32_t>(world, 0x160))
        return false;
    motion = ptr<unsigned char>(world, 0x158) + std::size_t(m) * 0x80;
    return true;
}
inline std::uint32_t crc32body(std::uint32_t value) {
    // The game uses CRC32Q over a zero-extended 64-bit body index, not CRC32D.
    std::uint64_t wide = value;
    std::uint32_t crc = 0;
    for (int i = 0; i < 8; ++i) {
        crc ^= (wide >> (i * 8)) & 255;
        for (int j = 0; j < 8; ++j)
            crc = (crc >> 1) ^ ((crc & 1) ? 0x82f63b78u : 0u);
    }
    return crc;
}
inline Body readBody(void *body, void *motion) {
    Body b;
    b.com = at<F4>(motion, 0).v();
    b.velocity = at<F4>(motion, 0x40).v();
    b.axes = {at<F4>(body, 0).v(), at<F4>(body, 0x10).v(), at<F4>(body, 0x20).v()};
    Q q = at<Q>(motion, 0x10);
    b.angular = rotate(q, at<F4>(motion, 0x50).v());
    return b;
}
inline bool prepare(Instance &s, void *entity, void *controller, const Config &cfg) {
    void *vehicle = ptr(controller, 0x28);
    if (!vehicle)
        return false;
    void *data = ptr(vehicle, 0x30);
    void *susp = ptr(vehicle, 0x60);
    if (!data || !susp || at<unsigned char>(data, 0x30) != 3 || at<int>(susp, 0x20) != 3)
        return false;
    if (s.vehicle != vehicle || s.suspension != susp ||
        s.bodyId != at<std::uint32_t>(vehicle, 0x20)) {
        s = {};
        s.entity = entity;
        s.controller = controller;
        s.vehicle = vehicle;
        s.suspension = susp;
        s.bodyId = at<std::uint32_t>(vehicle, 0x20);
    }
    auto *w = ptr<unsigned char>(susp, 0x18);
    if (!w)
        return false;
    if (!s.captured) {
        for (int i = 0; i < 3; ++i) {
            s.originalMounts[i] = at<F4>(w, i * 0x30).v();
            s.originalTravel[i] = at<float>(w, i * 0x30 + 0x20);
        }
        s.captured = true;
    }
    if (!s.adjusted) {
        // Most added travel must extend below the chassis. Raising the mounts by
        // half the travel leaves this bike resting on its belly at normal sag.
        for (int i = 0; i < 3; ++i) {
            V mount = s.originalMounts[i];
            mount.z += cfg.travel * .1f;
            at<F4>(w, i * 0x30).set(mount);
            at<float>(w, i * 0x30 + 0x20) = wheelTravel(cfg, i);
        }
        s.adjusted = true;
    }
    return true;
}
inline void geometry(void *vehicle, void *body, const Config &cfg, V offset = {}) {
    auto *infos = ptr<unsigned char>(vehicle, 0x88);
    auto *susp = ptr(vehicle, 0x60);
    auto *mounts = ptr<unsigned char>(susp, 0x18);
    auto *wheelParams = ptr<unsigned char>(ptr(vehicle, 0x30), 0xa0);
    Basis axes{at<F4>(body, 0).v(), at<F4>(body, 0x10).v(), at<F4>(body, 0x20).v()};
    V origin = at<F4>(body, 0x30).v();
    for (int i = 0; i < 3; ++i) {
        V p = origin + axes.world(at<F4>(mounts, i * 0x30).v()) + offset;
        float r = at<float>(wheelParams, i * 0x28);
        V dir = -axes.up;
        at<F4>(infos, i * 0xc0 + 0x30).set(p);
        at<F4>(infos, i * 0xc0 + 0x60).set(dir);
        at<F4>(infos, i * 0xc0 + 0x40).set(p + dir * (wheelTravel(cfg, i) + r));
    }
}
// Contact selection over the circular wheel footprint. This is a rolling tire
// envelope, so a leading tire arc can start lifting the chassis before its
// center reaches a step. All world intersections still come from Decima.
inline void queryContacts(Instance &s, const Api &a, const Config &cfg, void *body,
                          void *physicsWorld, bool footprint, float dt) {
    auto *v = s.vehicle;
    auto *data = ptr(v, 0x30);
    auto *wp = ptr<unsigned char>(data, 0xa0);
    auto *collide = ptr(v, 0x70);
    Basis axes{at<F4>(body, 0).v(), at<F4>(body, 0x10).v(), at<F4>(body, 0x20).v()};
    std::array<Hit, 3> best{};
    for (int i = 0; i < 3; ++i) {
        best[i].body = 0xffffff;
        best[i].length = wheelTravel(cfg, i);
    }
    std::array<Hit, 3> center{};
    std::array<float, 3> selectedSample{};
    const float legacySamples[] = {-.8f, -.45f, .45f, .8f, 0};
    int sampleCount = cfg.virtualTireScale > 0 ? int(smoothTireSamples.size()) : 5;
    for (int sampleIndex = 0; sampleIndex < sampleCount; ++sampleIndex) {
        float sample =
            cfg.virtualTireScale > 0 ? smoothTireSamples[sampleIndex] : legacySamples[sampleIndex];
        if (!footprint && sample != 0)
            continue;
        geometry(v, body, cfg);
        auto *info = ptr<unsigned char>(v, 0x88);
        for (int i = 0; i < 3; ++i) {
            auto tire = tireEnvelope(cfg, at<float>(wp, i * 0x28), at<float>(wp, 2 * 0x28), i);
            V shift = axes.world(tireProbeOffset(tire, sample));
            at<F4>(info, i * 0xc0 + 0x30).set(at<F4>(info, i * 0xc0 + 0x30).v() + shift);
            at<F4>(info, i * 0xc0 + 0x40).set(at<F4>(info, i * 0xc0 + 0x40).v() + shift);
        }
        alignas(16) std::array<Hit, 3> probe{};
        for (int i = 0; i < 3; ++i) {
            probe[i].body = 0xffffff;
            probe[i].length = wheelTravel(cfg, i);
        }
        a.query(collide, dt, v, probe.data(), physicsWorld);
        if (sample == 0)
            center = probe;
        for (int i = 0; i < 3; ++i) {
            auto h = probe[i];
            if (h.body == 0xffffff || !std::isfinite(h.length))
                continue;
            // The probe start already includes arc height, so no second correction.
            if (h.length < best[i].length || best[i].body == 0xffffff) {
                best[i] = h;
                selectedSample[i] = sample;
            }
        }
    }
    for (int i = 0; i < 3; ++i)
        if (best[i].body != 0xffffff && cfg.virtualTireScale <= 0)
            best[i].normal.set(rollingContactNormal(best[i].normal.v(), best[i].point.v(),
                                                    center[i].point.v(), center[i].normal.v(), axes,
                                                    selectedSample[i], center[i].body != 0xffffff));
    geometry(v, body, cfg);
    s.hits = best;
    auto *mounts = ptr<unsigned char>(ptr(v, 0x60), 0x18);
    for (int i = 0; i < 3; ++i)
        s.visualCenters[i] =
            at<F4>(mounts, i * 0x30).v() + V{0, 0, -clamp(best[i].length, 0, wheelTravel(cfg, i))};
    s.haveVisualCenters = true;
}
inline Input readInput(void *entity, void *vehicle) {
    Input in;
    void *native = ptr(vehicle, 0xe0);
    void *source = ptr(entity, 0x528);
    if (!native)
        return in;
    // Havok analog status stores steering X then longitudinal Y. Forward
    // acceleration is negative Y; positive X steers right in the game.
    in.throttle = clamp(-at<float>(native, 0x1c), -1, 1);
    in.steer = clamp(-at<float>(native, 0x18), -1, 1);
    if (source && at<int>(entity, 0x63c) != 0) {
        in.brake = clamp(at<float>(native, 0x1c), 0, 1);
        in.rearBrake = at<unsigned char>(source, 0x36) != 0;
        in.lean = clamp(at<float>(source, 0x10), -1, 1);
        in.boost = at<float>(source, 0x14) > 1.00001f;
    }
    return in;
}
inline Result solve(Instance &s, const Api &a, const Config &cfg, void *body, void *motion,
                    const std::array<int, 3> &materials, float dt, float keyboardLean = 0,
                    const Input *overrideInput = nullptr, bool mxMode = false) {
    if (s.backend != int(mxMode)) {
        s.physics = {};
        s.backend = int(mxMode);
    }
    Body b = readBody(body, motion);
    auto *vehicle = s.vehicle;
    auto *wp = ptr<unsigned char>(ptr(vehicle, 0x30), 0xa0);
    if (s.haveLastCOM && length(b.com - s.lastCOM) > 8) {
        s.physics = {};
    }
    s.lastCOM = b.com;
    s.haveLastCOM = true;
    std::array<Wheel, 3> wheels{};
    std::array<Contact, 3> contacts{};
    for (int i = 0; i < 3; ++i) {
        wheels[i] = {at<float>(wp, i * 0x28), i == 2 ? .95f : .65f, i == 2};
        auto &h = s.hits[i];
        float mu = 1;
        bool loose = true;
        switch (materials[i]) {
        case 2:
            mu = .55f;
            loose = false;
            break;
        case 3:
            mu = .95f;
            loose = false;
            break;
        case 4:
            mu = .65f;
            break;
        case 5:
            mu = .2f;
            break;
        case 6:
        case 14:
            mu = 1.1f;
            loose = false;
            break;
        case 7:
            mu = .18f;
            break;
        case 8:
        case 13:
            mu = .4f;
            break;
        case 9:
            mu = .55f;
            break;
        case 10:
            mu = .6f;
            break;
        case 12:
            mu = .12f;
            loose = false;
            break;
        }
        contacts[i] = {h.body != 0xffffff, h.point.v(), h.normal.v(), {}, h.length, mu, loose};
        if (cfg.virtualTireScale > 0 && h.body != 0xffffff) {
            // The larger envelope smooths terrain detection; suspension reactions
            // still enter through the real axle. Do not shorten the force wheelbase
            // simply because the virtual circle's centre is offset for edge alignment.
            V axle = at<F4>(body, 0x30).v() + b.axes.world(s.visualCenters[i]);
            contacts[i].point = axle - unit(h.normal.v()) * wheels[i].radius;
        }
    }
    auto in = overrideInput ? *overrideInput : readInput(s.entity, vehicle);
    in.lean = clamp(in.lean + keyboardLean, -1, 1);
    auto result = step(cfg, s.physics, b, in, wheels, contacts, dt, mxMode);
    alignas(16) F4 velocities[2];
    velocities[0].set(result.velocity);
    velocities[1].set(result.angular);
    a.apply(vehicle, velocities);
    auto *steer = ptr<float>(vehicle, 0x110);
    if (steer) {
        steer[0] = -s.physics.steer;
        steer[1] = -s.physics.steer;
        steer[2] = 0;
    }
    a.wheelInfo(vehicle, dt, s.hits.data());
    auto *info = ptr<unsigned char>(vehicle, 0x88);
    s.effect = 0;
    for (int i = 0; i < 3; ++i) {
        auto &w = s.physics.wheels[i];
        at<float>(info, i * 0xc0 + 0xa0) = w.omega;
        at<float>(info, i * 0xc0 + 0xa4) = w.omega - w.slipSpeed / wheels[i].radius;
        at<float>(info, i * 0xc0 + 0xa8) = w.angle;
        at<float>(info, i * 0xc0 + 0xb0) = w.sideSlip;
        s.normalLoad[i] = w.normalLoad;
        s.effect = std::max(s.effect, w.roost);
    }
    at<float>(s.controller, 0x14c) = s.physics.wheels[2].sideSlip;
    at<float>(s.controller, 0x150) = s.physics.wheels[2].slipSpeed;
    at<float>(s.controller, 0x154) = clamp(std::abs(s.physics.wheels[2].slipRatio), 0, 1);
    // Keep sound/animation caches current without invoking the stock force solver.
    a.refresh(s.controller);
    if (a.riderCache) {
        // The skipped native solver refreshed this bank-angle cache for rider IK.
        // Preserve input X: that routine also adds a high-speed steering assist.
        auto *native = ptr(vehicle, 0xe0);
        float input = at<float>(native, 0x18);
        a.riderCache(s.controller);
        at<float>(native, 0x18) = input;
    }
    s.elapsed += dt;
    return result;
}
} // namespace trike::ds
