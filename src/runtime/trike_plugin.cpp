#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <psapi.h>
#include <xinput.h>
#include "controls.hpp"
#include "extra_bindings.hpp"
#include "physics/bridge.hpp"
#include "physics/build_bindings.hpp"
#include "pose.hpp"
#include "sdk.hpp"
#include "version.hpp"
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <string>

using namespace trike;
namespace {
std::uintptr_t game{};
Config config = improvedConfig();
std::atomic<bool> enabled{true}, failed{false}, effects{true};
bool footprint = true;
std::atomic<int> physicsMode{1};
using RawPad = DWORD (*)(DWORD, XINPUT_STATE *);
RawPad readRawPad{};
using InputActive = void (*)(void *, int);
InputActive setInputActive{};
using InputUnregister = void (*)(void *);
InputUnregister unregisterInput{};
std::atomic<void *> mountedController{};
std::atomic<float> padLean{};
std::atomic<bool> padAvailable{};
std::atomic<short> padLeftY{}, padRightY{};
std::atomic<bool> cameraInputBlocked{true};
std::atomic<ULONGLONG> cameraInputSample{};
SRWLOCK stateLock = SRWLOCK_INIT;
ds::Instance instances[32]{};
ds::Api api{};
using SlipFn = void (*)(void *, float, unsigned char);
SlipFn slipEffect{};
const DSDevHostApi *host{};
thread_local SRWLOCK *heldBodyLock{};
thread_local bool heldExclusive{};
bool overrideExclusive{}, overridePedals{};
std::uint64_t overrideFrames{};
Input overrideInput{}, lastInput{};
ULONGLONG overrideEnd{};
V lastVelocity{}, lastPosition{}, testStart{};
float lastLean{}, maxSpeed{}, overrideSeconds{};
std::atomic<int> notification{2};
std::atomic<int> testReaction{};
std::atomic<ULONGLONG> testReactionAt{};
ExitTracker exitTrackers[32]{};
void *exitOwners[32]{};
int pendingRideFall{};
void *pendingFallBike{};
ULONGLONG pendingFallUntil{};
std::atomic<unsigned> fallRequests{};
std::atomic<int> lastFallKind{};
std::atomic<void *> pendingCrash{};
std::atomic<ULONGLONG> crashUntil{};
std::atomic<unsigned> crashRequests{};
HANDLE stopEvent{}, inputThread{};
float minLean{}, maxLean{}, peakThrottle{}, peakBrake{}, peakSteer{};
bool testPending{}, haveTest{};
PedalState pedalStates[32]{};
Input lastLogged{};
ULONGLONG lastInputLog{};
float signedSpeed{};
int releasedAngularLimits{};
int poseStage{}, poseFrames{};
float poseAngle{}, poseTarget{};
alignas(16) unsigned char checkpointPose[64]{};
void *checkpointEntity{};
int checkpointRequest{}, checkpointResets{};
void *hoverEntity{};
bool hoverActive{};
float hoverGravity{1};
ULONGLONG hoverUntil{};
bool speedPending{}, speedRiderPreset{};
float requestedSpeed{}, presetRiderY{}, presetRiderZ{};
ULONGLONG speedUntil{};
struct TraceSample {
    ULONGLONG time;
    float dt, rt, lt, throttle, brake, before, after, omega, rear, total;
    unsigned bodyFlags, entityFlags, park, hand;
    bool solved;
    float beforeZ, afterZ, beforePitch, afterPitch, tilt;
};
TraceSample trace[320]{};
unsigned traceNext{}, traceCount{};
bool tracing{};
void traceStep(void *entity, void *body, void *motion, ds::Instance *s, float dt, Input raw,
               Input input, float before, bool solved, float beforeZ = 0, float beforePitch = 0) {
    if (!tracing || ds::at<int>(entity, 0x63c) == 0)
        return;
    auto *source = ds::ptr(entity, 0x528);
    auto b = ds::readBody(body, motion);
    trace[traceNext] = {GetTickCount64(),
                        dt,
                        raw.throttle,
                        raw.brake,
                        input.throttle,
                        input.brake,
                        before,
                        dot(b.velocity, b.axes.forward),
                        s->physics.wheels[2].omega,
                        s->normalLoad[2],
                        s->normalLoad[0] + s->normalLoad[1] + s->normalLoad[2],
                        ds::at<unsigned>(body, 0x44),
                        ds::at<unsigned>(entity, 0x560),
                        source ? ds::at<unsigned char>(source, 0x34) : 0u,
                        source ? ds::at<unsigned char>(source, 0x36) : 0u,
                        solved,
                        beforeZ,
                        b.velocity.z,
                        beforePitch,
                        dot(b.angular, b.axes.right),
                        b.axes.forward.z};
    traceNext = (traceNext + 1) % 320;
    traceCount = std::min(traceCount + 1, 320u);
}
using PoseRegister = int (*)(void *, void (*)(void *, void *), void *);
using PoseUnregister = void (*)(void *);
PoseUnregister unregisterPose{}, unregisterConstraint{}, unregisterImpact{};
std::atomic<unsigned> removedPositionHolds{};
bool readable(void *, std::size_t);
bool controlTakeoverStopActive() {
    auto *ui = ds::ptr(reinterpret_cast<void *>(game + 0x54a3e30), 0);
    std::uint64_t sequences = readable(ui, 16) ? ds::at<std::uint64_t>(ui, 8) : 0;
    if (controlTakeoverActive(sequences, 0, 0))
        return true;
    auto *player = reinterpret_cast<void *(*)()>(game + 0x28c6390)();
    if (!readable(player, 0x50))
        return false;
    if (readable(player, 0x52fc) &&
        controlTakeoverActive(sequences, ds::at<unsigned>(player, 0x52f8), 0))
        return true;
    auto *entity = ds::ptr(player, 0x48);
    if (!readable(entity, 0x54d0))
        return false;
    auto *components = ds::ptr(entity, 0x54c8);
    if (!readable(components, 0x4c90))
        return false;
    auto *odradek = ds::ptr(components, 0x4c88);
    if (!readable(odradek, 0x501))
        return false;
    // DSOdradekEventInstance start/end at game+0x2a81820 / +0x2a818a0
    // set/clear this bit from DSOdradekEventResource::StopSimulation.
    return controlTakeoverActive(sequences, 0, ds::at<unsigned char>(odradek, 0x500));
}
Input mappedInput(void *entity, void *vehicle, bool grounded = false) {
    Input in = ds::readInput(entity, vehicle);
    if (ds::at<int>(entity, 0x63c) == 0 || ds::at<int>(entity, 0x4cc) != 2)
        return in;
    void *player = reinterpret_cast<void *(*)()>(game + 0x28c6390)();
    if (!readable(player, 0x5334))
        return in;
    void *state = ds::ptr(reinterpret_cast<void *>(game + 0x54a3e30), 0);
    if (state && (ds::at<std::uint64_t>(state, 8) & vehicleBlockedSequences))
        return {};
    auto blocked = ds::at<unsigned>(player, 0x52f8);
    in.throttle = (blocked & 0x2000) ? 0 : clamp(ds::at<float>(player, 0x2708), 0, 1);
    in.brake = (blocked & 0x4000) ? 0 : clamp(ds::at<float>(player, 0x270c), 0, 1);
    if (!(ds::at<unsigned char>(player, 0x5330) & 1)) {
        in.steer = clamp(-ds::at<float>(player, 0x2d2c), -1, 1);
        in.lean = mappedRiderLean(padAvailable, padLeftY.load(), padRightY.load(),
                                  ds::at<float>(player, 0x2d30), grounded);
    } else {
        in.steer = 0;
        in.lean = 0;
    }
    return in;
}
void log(const char *format, ...) {
    char text[2048];
    va_list args;
    va_start(args, format);
    vsnprintf_s(text, sizeof(text), _TRUNCATE, format, args);
    va_end(args);
    if (host)
        host->log(text);
}
bool readable(void *p, std::size_t n) {
    MEMORY_BASIC_INFORMATION m{};
    if (!p || !VirtualQuery(p, &m, sizeof(m)))
        return false;
    return m.State == MEM_COMMIT && !(m.Protect & (PAGE_GUARD | PAGE_NOACCESS)) &&
           reinterpret_cast<std::uintptr_t>(p) + n <=
               reinterpret_cast<std::uintptr_t>(m.BaseAddress) + m.RegionSize;
}
std::uint64_t hash(const unsigned char *p, std::size_t n) {
    std::uint64_t h = 14695981039346656037ull;
    for (std::size_t i = 0; i < n; ++i)
        h = (h ^ p[i]) * 1099511628211ull;
    return h;
}
void *address(std::uintptr_t rva) {
    return reinterpret_cast<void *>(game + rva);
}
void *findEntity(void *controller) {
    void *registry = ds::ptr(address(build::Registry), 0);
    if (!readable(registry, 48))
        return nullptr;
    auto *lock = reinterpret_cast<SRWLOCK *>(static_cast<unsigned char *>(registry) + 0x20);
    AcquireSRWLockShared(lock);
    void *found = nullptr;
    int count = ds::at<int>(registry, 0);
    auto **items = ds::ptr<void *>(registry, 8);
    if (count >= 0 && count <= 4096 && readable(items, std::size_t(count) * 8))
        for (int i = 0; i < count; ++i) {
            void *e = items[i];
            if (readable(e, 0xdb0) && ds::at<std::uintptr_t>(e, 0) == game + build::BikeVtable &&
                ds::ptr(e, 0x330) == controller) {
                found = e;
                break;
            }
        }
    ReleaseSRWLockShared(lock);
    return found;
}
ds::Instance *slot(void *controller, void *entity = nullptr) {
    ds::Instance *empty = nullptr;
    for (auto &s : instances) {
        if (s.controller == controller)
            return &s;
        if (!s.controller)
            empty = &s;
    }
    if (entity && !empty) {
        for (auto &s : instances)
            if (!findEntity(s.controller)) {
                s = {};
                empty = &s;
                break;
            }
    }
    if (entity && empty) {
        empty->entity = entity;
        empty->controller = controller;
        return empty;
    }
    return nullptr;
}
int materialType(void *vehicle, int index) {
    void *collider = ds::ptr(vehicle, 0x70);
    auto id = ds::at<std::uint16_t>(collider, 0x1c0 + index * 2);
    if (id >= 128)
        return 1;
    void *manager = ds::ptr(address(build::Materials), 0);
    if (!manager)
        return 1;
    void *table = ds::ptr(manager, 0x20);
    if (!table)
        return 1;
    void *r = ds::ptr(table, 0x20 + id * 8);
    return r ? ds::at<std::uint16_t>(r, 0x68) : 1;
}
// Returns true only when the replacement actually committed a physics step.
bool controllerBody(void *controller, float dt) {
    if (!(dt > 0 && dt <= .10f))
        return false;
    void *entity = findEntity(controller);
    if (!entity)
        return false;
    if (ds::at<int>(entity, 0x63c) != 0)
        mountedController = controller;
    else {
        void *expected = controller;
        mountedController.compare_exchange_strong(expected, nullptr);
    }
    auto *s = slot(controller, entity);
    if (!s)
        return false;
    auto index = s - instances;
    if (exitOwners[index] != entity) {
        exitOwners[index] = entity;
        exitTrackers[index] = {};
    }
    if (!enabled || failed)
        exitTrackers[index] = {};
    else {
        auto *player = reinterpret_cast<void *(*)()>(game + 0x28c6390)();
        auto *rider = readable(player, 0x50) ? ds::ptr(player, 0x48) : nullptr;
        bool riding = ds::at<int>(entity, 0x63c) != 0 && ds::at<int>(entity, 0x4cc) == 2 &&
                      readable(rider, 0x78) && ds::ptr(rider, 0x70) == entity;
        if (riding && pendingFallBike == entity)
            pendingRideFall = 0;
        auto reaction = exitTrackers[index].update(riding, s->committedVelocity,
                                                   float(ds::at<double>(entity, 0xd8)),
                                                   s->physics.airTime > .05f, dt);
        if (reaction != ExitReaction::None) {
            pendingRideFall = int(reaction);
            pendingFallBike = entity;
            pendingFallUntil = GetTickCount64() + 2500;
        }
    }
    void *vehicle = ds::ptr(controller, 0x28);
    if (hoverEntity == entity) {
        bool want =
            enabled && !failed && ds::at<int>(entity, 0x63c) != 0 && GetTickCount64() < hoverUntil;
        if (want != hoverActive) {
            auto *component = ds::ptr(entity, 0x340);
            auto setter = ds::at<std::uintptr_t>(ds::ptr(component, 0), 0x1b0);
            if (setter == game + 0x1cc10c0) {
                if (want) {
                    auto *world = ds::ptr(vehicle, 0x28);
                    auto *library = ds::ptr(world, 0xa30);
                    auto *properties = ds::ptr<unsigned char>(library, 0x30) +
                                       ds::at<unsigned short>(component, 0xdc) * 0x70;
                    hoverGravity = ds::at<float>(properties, 8);
                }
                reinterpret_cast<void (*)(void *, float)>(setter)(component,
                                                                  want ? 0.f : hoverGravity);
                hoverActive = want;
            }
        }
    }
    if (checkpointRequest && ((checkpointRequest == 1 && ds::at<int>(entity, 0x63c) != 0) ||
                              (checkpointRequest == 2 && checkpointEntity == entity))) {
        int action = checkpointRequest;
        checkpointRequest = 0;
        if (action == 1) {
            memcpy(checkpointPose, static_cast<unsigned char *>(entity) + 0xc8, 60);
            checkpointEntity = entity;
        } else if (action == 2 && checkpointEntity == entity) {
            void *component = ds::ptr(entity, 0x340);
            auto setter = ds::at<std::uintptr_t>(ds::ptr(component, 0), 0xb0);
            if (setter == game + 0x1cbd3b0) {
                reinterpret_cast<void (*)(void *, void *, int)>(setter)(component, checkpointPose,
                                                                        0);
                s->physics = {};
                s->haveLastCOM = false;
                s->havePoseAngle = false;
                s->haveCommittedVelocity = false;
                s->invertedDwell = s->landingGrace = 0;
                exitTrackers[s - instances] = {};
                pendingRideFall = 0;
                pendingCrash = nullptr;
                overrideSeconds = 0;
                ++checkpointResets;
                void *b{}, *m{};
                if (ds::bodyPointers(vehicle, b, m)) {
                    auto id = ds::at<unsigned>(vehicle, 0x20);
                    auto *lock = reinterpret_cast<SRWLOCK *>(
                        game + build::BodyLocks + ((ds::crc32body(id & 0xffffff) & 15) * 64));
                    AcquireSRWLockExclusive(lock);
                    alignas(16) ds::F4 zero[2]{};
                    api.apply(vehicle, zero);
                    ReleaseSRWLockExclusive(lock);
                }
            }
        }
    }

    if (!enabled || failed || ds::at<int>(entity, 0x63c) == 0 ||
        (ds::at<std::uint32_t>(entity, 0x560) & 0x8000000u)) {
        auto *v = ds::ptr(controller, 0x28);
        if (s->captured && s->vehicle == v && v && s->suspension == ds::ptr(v, 0x60) &&
            s->bodyId == ds::at<std::uint32_t>(v, 0x20))
            ds::restore(*s);
        else if (s->captured) {
            *s = {};
            s->entity = entity;
            s->controller = controller;
        }
        return false;
    }
    Config local = config;
    float cargo = std::max(0.f, ds::at<float>(entity, 0x588));
    local.mass += std::min(cargo, 300.f) * .4f;
    float massRatio = local.mass / config.mass;
    local.pitchInertia *= massRatio;
    local.rollInertia *= massRatio;
    local.yawInertia *= massRatio;
    if (!ds::prepare(*s, entity, controller, local))
        return false;
    vehicle = s->vehicle;
    auto *collider = ds::ptr(vehicle, 0x70);
    if (!collider)
        return false;

    // Only the collision-query class inspected for this build is supported.
    auto query = ds::at<std::uintptr_t>(ds::ptr(collider, 0), 0x20);
    if (query != game + build::functions[6].rva) {
        ds::restore(*s);
        return false;
    }
    void *body{}, *motion{};
    if (!ds::bodyPointers(vehicle, body, motion))
        return true;
    auto bodyId = ds::at<std::uint32_t>(vehicle, 0x20);
    auto *bodyLock = reinterpret_cast<SRWLOCK *>(game + build::BodyLocks +
                                                 ((ds::crc32body(bodyId & 0xffffff) & 15) * 64));
    alignas(16) unsigned char transform[0xb0];
    AcquireSRWLockShared(bodyLock);
    heldBodyLock = bodyLock;
    heldExclusive = false;
    memcpy(transform, body, sizeof(transform));
    ReleaseSRWLockShared(bodyLock);
    heldBodyLock = nullptr;
    // A sleeping dynamic body still belongs to this solver. Falling through to
    // stock physics here reintroduces its launch wheelspin and parking delay.
    if ((ds::at<unsigned char>(transform, 0x44) & 8) == 0) {
        auto raw = mappedInput(entity, vehicle);
        auto b = ds::readBody(body, motion);
        traceStep(entity, body, motion, s, dt, raw, {}, dot(b.velocity, b.axes.forward), false);
        if ((ds::at<unsigned char>(transform, 0x44) & 2) && ds::at<int>(entity, 0x63c) != 0 &&
            ds::at<int>(entity, 0x4cc) == 2) {
            reinterpret_cast<void (*)(unsigned)>(game + 0x1ca6e00)(bodyId);
            // Suspension must still support this frame. Skipping it on every native
            // sleep/wake cycle drops the chassis and creates a periodic yaw impulse.
            AcquireSRWLockShared(bodyLock);
            memcpy(transform, body, sizeof(transform));
            ReleaseSRWLockShared(bodyLock);
        } else
            return false;
    }
    void *worldManager = ds::ptr(address(build::PhysicsWorld), 0);
    if (!worldManager)
        return false;
    void *world = ds::ptr(worldManager, 0x20);
    if (!world)
        return false;
    ds::queryContacts(*s, api, local, transform, world, footprint, dt);
    std::array<int, 3> materials{materialType(vehicle, 0), materialType(vehicle, 1),
                                 materialType(vehicle, 2)};
    AcquireSRWLockExclusive(bodyLock);
    heldBodyLock = bodyLock;
    heldExclusive = true;
    ds::releaseAngularLimits(*s, game);
    releasedAngularLimits = 0;
    for (auto &limit : s->angularLimits)
        if (limit.record)
            ++releasedAngularLimits;
    if (speedPending && ds::at<int>(entity, 0x63c) != 0) {
        speedPending = false;
        if (GetTickCount64() < speedUntil) {
            auto b = ds::readBody(body, motion);
            V direction = b.axes.forward;
            if (speedRiderPreset)
                direction = unit(direction - V{0, 0, 1} * direction.z, direction);
            alignas(16) ds::F4 set[2]{};
            set[0].set(direction * requestedSpeed);
            api.apply(vehicle, set);
            s->physics = {};
            if (speedRiderPreset) {
                s->physics.riderForeAft = presetRiderY;
                s->physics.riderHeight = presetRiderZ;
            }
        }
    }
    float keyboardLean = ((GetAsyncKeyState(VK_PRIOR) & 0x8000) ? 1.f : 0.f) -
                         ((GetAsyncKeyState(VK_NEXT) & 0x8000) ? 1.f : 0.f);
    bool groundInput = false;
    for (int i = 0; i < 3; ++i)
        if (s->hits[i].body != 0xffffff && s->hits[i].length < wheelTravel(local, i) + .005f &&
            dot(s->hits[i].normal.v(), ds::at<ds::F4>(transform, 0x20).v()) > .12f)
            groundInput = true;
    lastInput = mappedInput(entity, vehicle, groundInput);
    auto traceRaw = lastInput;
    if (!overrideExclusive && (lastInput.throttle > .05f || lastInput.brake > .05f ||
                               std::abs(lastInput.steer) > .2f || std::abs(lastInput.lean) > .2f))
        overrideSeconds = 0;
    auto bodyState = ds::readBody(body, motion);
    signedSpeed = dot(bodyState.velocity, bodyState.axes.forward);
    bool continuous =
        s->haveCommittedVelocity && s->haveLastCOM && length(bodyState.com - s->lastCOM) < 4;
    if (!continuous)
        s->invertedDwell = s->landingGrace = 0;
    if (s->physics.airTime > .05f) {
        s->landingGrace = .12f;
        s->landingIncoming = s->committedVelocity;
        s->landingAirTime = s->physics.airTime;
    } else
        s->landingGrace = std::max(0.f, s->landingGrace - dt);
    bool invertedStuck = strandedInverted(s->invertedDwell, bodyState.velocity, bodyState.angular,
                                          bodyState.axes.up, dt);
    if (continuous &&
        (invertedStuck || invertedLandingImpact(s->committedVelocity, bodyState.velocity,
                                                bodyState.axes.up, s->landingGrace > 0)) &&
        GetTickCount64() - s->crashTime > 1500) {
        s->crashTime = GetTickCount64();
        crashUntil = s->crashTime + 500;
        pendingCrash = entity;
    }
    auto &pedalState = pedalStates[s - instances];
    bool activeOverride = overrideSeconds > 0 && GetTickCount64() < overrideEnd;
    if (!activeOverride || !overridePedals)
        lastInput = pedals(pedalState, lastInput, signedSpeed, dt);
    // Decima's standstill input sets an automatic parking lock. The replacement
    // owns braking and coasting, so keep that lock from cancelling tire impulses.
    if (ds::at<int>(entity, 0x63c) != 0) {
        auto *source = ds::ptr(entity, 0x528);
        if (source)
            ds::at<unsigned char>(source, 0x34) = 0;
    }
    if (activeOverride) {
        if (overridePedals) {
            traceRaw = overrideInput;
            lastInput = pedals(pedalState, overrideInput, signedSpeed, dt);
        } else
            lastInput = overrideInput;
        overrideSeconds -= dt;
        ++overrideFrames;
        pedalState.reverse = lastInput.throttle < -.03f;
        auto *n = ds::ptr(vehicle, 0xe0);
        ds::at<float>(n, 0x1c) = -lastInput.throttle + lastInput.brake;
        ds::at<unsigned char>(n, 0x20) = 0;
        auto *source = ds::ptr(entity, 0x528);
        if (source) {
            ds::at<float>(source, 8) = lastInput.throttle - lastInput.brake;
            ds::at<unsigned char>(source, 0x34) = 0;
        }
    }
    // Apply after pedal mapping and development replay so an automatic brake
    // cannot become reverse or inherit keyboard/controller stunt input.
    if (controlTakeoverStopActive() ||
        vehicleDriveBlocked(ds::at<int>(entity, 0x4cc), ds::at<unsigned>(entity, 0x564))) {
        lastInput = controlTakeoverBrake(s->physics, pedalState);
        keyboardLean = 0;
        overrideSeconds = 0;
        s->landingGrace = 0;
    }
    if (continuous && s->landingGrace > 0 && s->landingAirTime >= .12f && traceRaw.brake < .03f &&
        lastInput.brake < .03f && !lastInput.rearBrake) {
        V normal{};
        int count = 0;
        for (auto &hit : s->hits)
            if (hit.body != 0xffffff && hit.normal.z > .85f) {
                normal += hit.normal.v();
                ++count;
            }
        // Retain the last flight velocity: a tire can touch one frame before the
        // chassis collision, when the suspension has already reversed vertical speed.
        if (count) {
            V corrected = landingMomentum(s->landingIncoming, bodyState.velocity, normal,
                                          bodyState.axes.up, true);
            if (length(corrected - bodyState.velocity) > .01f) {
                alignas(16) ds::F4 set[2]{};
                set[0].set(corrected);
                set[1].set(
                    contactAngularLimit(local, bodyState.axes, bodyState.angular, lastInput.lean));
                api.apply(vehicle, set);
                s->landingGrace = 0;
                log("Preserved landing tangent speed %.2f -> %.2f", length(bodyState.velocity),
                    length(corrected));
            }
        }
    }
    minLean = std::min(minLean, lastInput.lean);
    maxLean = std::max(maxLean, lastInput.lean);
    peakThrottle = std::max(peakThrottle, lastInput.throttle);
    peakBrake = std::max(peakBrake, lastInput.brake);
    peakSteer = std::max(peakSteer, std::abs(lastInput.steer));
    ds::solve(*s, api, local, body, motion, materials, dt, keyboardLean, &lastInput, true);
    s->committedVelocity = ds::at<ds::F4>(motion, 0x40).v();
    s->haveCommittedVelocity = true;
    traceStep(entity, body, motion, s, dt, traceRaw, lastInput, signedSpeed, true,
              bodyState.velocity.z, dot(bodyState.angular, bodyState.axes.right));
    lastVelocity = ds::at<ds::F4>(motion, 0x40).v();
    lastPosition = ds::at<ds::F4>(body, 0x30).v();
    lastLean = s->physics.lean;
    maxSpeed = std::max(maxSpeed, length(lastVelocity));
    if (testPending) {
        testStart = lastPosition;
        testPending = false;
    }
    ReleaseSRWLockExclusive(bodyLock);
    heldBodyLock = nullptr;
    if (std::abs(lastInput.throttle - lastLogged.throttle) > .1f ||
        std::abs(lastInput.brake - lastLogged.brake) > .1f ||
        std::abs(lastInput.steer - lastLogged.steer) > .1f ||
        std::abs(lastInput.lean - lastLogged.lean) > .1f) {
        if (GetTickCount64() - lastInputLog > 100) {
            log("Input throttle=%.2f brake=%.2f steer=%.2f lean=%.2f reverse=%d speed=%.2f",
                lastInput.throttle, lastInput.brake, lastInput.steer, lastInput.lean,
                pedalState.reverse, signedSpeed);
            lastLogged = lastInput;
            lastInputLog = GetTickCount64();
        }
    }
    return true;
}
bool guardedController(void *controller, float dt) {
    __try {
        return controllerBody(controller, dt);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        if (heldBodyLock) {
            if (heldExclusive)
                ReleaseSRWLockExclusive(heldBodyLock);
            else
                ReleaseSRWLockShared(heldBodyLock);
            heldBodyLock = nullptr;
        }
        failed = true;
        enabled = false;
        log("Controller exception 0x%08lx. Replacement disabled; restart without the DLL if "
            "handling is abnormal.",
            GetExceptionCode());
        return true;
    }
}
void sampleCameraInputBlock() {
    // UI objects belong to the game thread and are destroyed during a normal
    // menu quit. The input worker must never dereference them concurrently.
    __try {
        auto *ui = ds::ptr(reinterpret_cast<void *>(game + 0x54a3e30), 0);
        cameraInputBlocked =
            !readable(ui, 16) || (ds::at<std::uint64_t>(ui, 8) & vehicleBlockedSequences) != 0;
        cameraInputSample = GetTickCount64();
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        cameraInputBlocked = true;
        cameraInputSample = 0;
    }
}
int controllerHook(void *, void *controller, float dt) {
    sampleCameraInputBlock();
    AcquireSRWLockExclusive(&stateLock);
    bool handled = guardedController(controller, dt);
    ReleaseSRWLockExclusive(&stateLock);
    return handled;
}
void emitEffects(void *entity, void *message) {
    if (!effects || failed)
        return;
    auto *controller = ds::ptr(entity, 0x330);
    auto *s = slot(controller);
    if (!s || !s->adjusted)
        return;
    auto *fx = static_cast<unsigned char *>(entity) + 0x758;
    if (ds::ptr(fx, 0x10) != entity || !ds::ptr(fx, 0x18) || !ds::ptr(fx, 0x20))
        return;
    float dt = ds::at<float>(message, 0x1c);
    if (!(dt > 0 && dt < .1f))
        return;
    float amount = enabled ? clamp(s->effect, 0, 1) : 0;
    // Reuse the game's material-reaction emitter so snow, soil, water and pavement
    // keep their own assets. Its intensity now follows computed tire slip/load.
    slipEffect(fx, amount > .025f ? dt * (.25f + amount * 3) : dt, amount > .025f ? 1 : 0);
}
void guardedEffects(void *entity, void *message) {
    __try {
        emitEffects(entity, message);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        effects = false;
        log("Effect bridge fault; custom effects disabled.");
    }
}
void notify(int value) {
    void *ui = ds::ptr(address(0x54a4c50), 0);
    if (!ui)
        return;
    void *hud = ds::ptr(ui, 0x48);
    if (!hud)
        return;
    void *clock = ds::ptr(address(0x54a3ba0), 0);
    if (!clock)
        return;
    int *str{};
    reinterpret_cast<void (*)(int **, const wchar_t *)>(game +
                                                        0x196b410)(&str, physicsModeMessage(value));
    auto *lock = reinterpret_cast<SRWLOCK *>(static_cast<unsigned char *>(hud) + 0xfd0);
    AcquireSRWLockExclusive(lock);
    unsigned states = 0xffff;
    using Queue = void (*)(void *, int **, unsigned, unsigned char, unsigned char, unsigned char,
                           float, unsigned, unsigned *);
    reinterpret_cast<Queue>(game + 0x35e4e50)(
        static_cast<unsigned char *>(hud) + 0x28, &str, 0x54524930 + value - 1, 0, 0, 0,
        static_cast<float>(ds::at<double>(clock, 0xd0)), 0, &states);
    ReleaseSRWLockExclusive(lock);
    // Queue owns a reference allocated by the game's string constructor.
    if (InterlockedDecrement(reinterpret_cast<volatile LONG *>(str)) == 0)
        reinterpret_cast<void (*)(void *)>(game + 0x1a25e10)(str);
    log("In-game info log: Trike physics %s", physicsModeName(value - 1));
}
void guardedNotify(int value) {
    __try {
        notify(value);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        log("Info log bridge fault %lx", GetExceptionCode());
    }
}
bool modelPose(void *pose, void *parents, int count, int bone, Q &q, V &p) {
    int chain[64], n = 0;
    for (int i = bone; i >= 0;) {
        if (i >= count || n >= 64)
            return false;
        chain[n++] = i;
        int next = ds::at<short>(parents, i * 16 + 8);
        if (next == i)
            break;
        i = next;
    }
    q = {};
    p = {};
    for (int j = n - 1; j >= 0; --j) {
        int i = chain[j];
        p += rotate(q, ds::at<ds::F4>(pose, i * 48 + 16).v());
        q = multiply(q, ds::at<Q>(pose, i * 48));
    }
    return true;
}
void rearPose(void *entity) {
    poseStage = 1;
    if (!enabled || failed)
        return;
    auto *s = slot(ds::ptr(entity, 0x330));
    if (!s || !s->adjusted)
        return;
    poseStage = 2;
    auto *sk = ds::ptr(entity, 0xb8);
    if (!sk)
        return;
    int buffer = ds::at<int>(sk, 0x250);
    if (buffer < 0 || buffer > 4)
        return;
    auto *pose = ds::ptr(sk, buffer * 0x70 + 0x1a0);
    auto *data = ds::ptr(sk, buffer * 0x70 + 0x190);
    if (!pose || !data)
        return;
    int count = ds::at<int>(data, 0x20);
    auto *parents = ds::ptr(data, 0x28);
    if (count < 4 || count > 512 || !parents)
        return;
    poseStage = 3;
    int wheel = ds::at<int>(entity, 0xcb8);
    if (wheel < 0 || wheel >= count)
        return;
    int hinge = ds::at<short>(parents, wheel * 16 + 8);
    if (hinge < 0 || hinge >= count)
        return;
    int parent = ds::at<short>(parents, hinge * 16 + 8);
    if (parent == 1 && ds::at<short>(parents, parent * 16 + 8) == 0) {
        // Native procedural banking adds a second lean on top of the physical
        // chassis and can retain its parking pose. Custom physics owns chassis roll.
        ds::at<Q>(pose, parent * 48) = withoutForwardTwist(ds::at<Q>(pose, parent * 48));
        auto translation = ds::at<ds::F4>(pose, parent * 48 + 16).v();
        translation.x = 0;
        ds::at<ds::F4>(pose, parent * 48 + 16).set(translation);
    }
    Q parentQ;
    V parentP;
    if (!modelPose(pose, parents, count, parent, parentQ, parentP))
        return;
    poseStage = 4;
    V pivot = parentP + rotate(parentQ, ds::at<ds::F4>(pose, hinge * 48 + 16).v());
    V arm = ds::at<ds::F4>(pose, wheel * 48 + 16).v();
    Basis actor{ds::at<V>(entity, 0xe0), ds::at<V>(entity, 0xec), ds::at<V>(entity, 0xf8)};
    V vertical = rotate(inverse(parentQ), actor.local({0, 0, 1}));
    double originZ = ds::at<double>(entity, 0xd8);

    if (!s->haveVisualCenters)
        return;
    V center = actor.world(s->visualCenters[2]);
    center.z += static_cast<float>(originZ);
    float height = s->visualCenters[2].z - actor.world(pivot).z;
    // World vertical in model coordinates is required on slopes. Use the same
    // sampled suspension center for physics and rendering, including no-hit droop.
    height = actor.world(s->visualCenters[2] - pivot).z;
    float previous = s->havePoseAngle ? s->poseAngle : 0;
    float target = rearHingeForHeight(arm, parentQ, vertical, height, previous);
    auto now = GetTickCount64();
    float dt = s->havePoseAngle ? clamp(float(now - s->poseTime) / 1000, 0, .05f) : 1.f / 60;
    float angle = clampRearHinge(arm, parentQ, approach(previous, target, dt * 2.5f));
    s->poseAngle = angle;
    s->havePoseAngle = true;
    s->poseTime = now;
    poseAngle = angle;
    poseTarget = center.z;
    poseStage = 5;
    ++poseFrames;
    if (std::isfinite(angle))
        ds::at<Q>(pose, hinge * 48) = {std::sin(angle * .5f), 0, 0, std::cos(angle * .5f)};
    // Visual joints never move the physical suspension mounts. The previous
    // feedback loop could fold the arm under the chassis and change tire grip.
    for (int i = 0; i < 2; ++i) {
        int front = ds::at<int>(entity, 0xcb0 + i * 4);
        if (front < 0 || front >= count)
            continue;
        int link = ds::at<short>(parents, front * 16 + 8);
        Q q;
        V p;
        if (link < 0 || link >= count || !modelPose(pose, parents, count, link, q, p))
            continue;
        V local = rotate(inverse(q), s->visualCenters[i] - p);
        if (std::isfinite(length(local)) && length(local) < 1.5f)
            ds::at<ds::F4>(pose, front * 48 + 16).set(local);
    }
    // Wheel spin is retained, but a stale native ground-fit rotation must not
    // tip the axle away from the physical steering plane during a jump.
    for (int i = 0; i < 3; ++i) {
        int bone = ds::at<int>(entity, 0xcb0 + i * 4);
        if (bone < 0 || bone >= count)
            continue;
        int link = ds::at<short>(parents, bone * 16 + 8);
        Q jointParent, orientation;
        V unused;
        if (link < 0 || !modelPose(pose, parents, count, link, jointParent, unused) ||
            !modelPose(pose, parents, count, bone, orientation, unused))
            continue;
        float steer = i < 2 ? s->physics.steer : 0;
        V axleDirection = i < 2 ? V{-std::cos(steer), -std::sin(steer), 0} : V{1, 0, 0};
        Q corrected = alignedAxle(orientation, i < 2 ? V{0, 1, 0} : V{1, 0, 0}, axleDirection);
        ds::at<Q>(pose, bone * 48) = multiply(inverse(jointParent), corrected);
    }
}
void guardedRearPose(void *entity) {
    __try {
        rearPose(entity);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        log("Rear pose bridge fault");
    }
}
void poseCallback(void *, void *entity) {
    AcquireSRWLockExclusive(&stateLock);
    guardedRearPose(entity);
    ReleaseSRWLockExclusive(&stateLock);
}
int improvedImpactFilter(void *, void *entity) {
    return enabled && !failed && readable(entity, 0x640) &&
           ds::at<std::uintptr_t>(entity, 0) == game + build::BikeVtable &&
           ds::at<int>(entity, 0x63c) != 0 && ds::at<int>(entity, 0x4cc) == 2;
}
int nativeConstraint(void *, void *entity) {
    if (!enabled || failed || ds::at<int>(entity, 0x63c) == 0 || ds::at<int>(entity, 0x4cc) != 2)
        return 0;
    // This native assist pins the chassis to entity+8f8 while the 630 timer is
    // running. Tire impulses cannot move or pitch a body whose pose is reset.
    auto &flags = ds::at<unsigned>(entity, 0x564);
    if ((flags & 0x80) || ds::at<float>(entity, 0x630) > 0)
        ++removedPositionHolds;
    flags &= ~0x80u;
    ds::at<float>(entity, 0x630) = 0;
    ds::at<float>(entity, 0x634) = 0;
    return 1;
}
void wakeVehicle(void *entity) {
    // Havok sleep does not necessarily set the entity's parking bit. The native
    // wake routine handles both and wakes the component even when that bit is off.
    if ((enabled && !failed && ds::at<int>(entity, 0x63c) != 0 &&
         ds::at<int>(entity, 0x4cc) == 2) ||
        (checkpointRequest == 2 && checkpointEntity == entity))
        reinterpret_cast<void (*)(void *, unsigned char)>(game + 0x34d3170)(entity, 1);
}
void guardedWakeVehicle(void *entity) {
    __try {
        wakeVehicle(entity);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        failed = true;
        enabled = false;
        notification = 1;
        log("Vehicle wake bridge fault");
    }
}
void guardedCrashRequest(void *entity) {
    __try {
        if (!enabled || failed || GetTickCount64() > crashUntil ||
            ds::at<int>(entity, 0x63c) == 0 || ds::at<int>(entity, 0x4cc) != 2)
            return;
        auto *system = ds::ptr(address(0x54a3be0), 0);
        if (!readable(system, 0x206d2))
            return;
        reinterpret_cast<void (*)()>(game + 0x2767500)();
        ++crashRequests;
        log("Requested native forced ride-off for inverted impact or stranded bike");
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        log("Native crash request fault");
    }
}
bool guardedRiderFall(int reaction, bool testing = false) {
    __try {
        if (!enabled || failed)
            return false;
        auto *ui = ds::ptr(address(0x54a3e30), 0);
        if (ui && (ds::at<std::uint64_t>(ui, 8) & 0x10420041441932ull))
            return false;
        auto *player = reinterpret_cast<void *(*)()>(game + 0x28c6390)();
        if (!readable(player, 0x54c0))
            return false;
        auto *rider = ds::ptr(player, 0x48);
        auto *table = ds::ptr(player, 0x5370);
        if (!readable(rider, 0x78) || ds::ptr(rider, 0x70) || !readable(table, 18 * 8))
            return false;
        auto *ride = ds::ptr(table, 11 * 8);
        if (!testing && (!readable(ride, 16) || (ds::at<unsigned char>(ride, 8) & 1)))
            return false;
        if (reaction == int(ExitReaction::Drop)) {
            auto *state = ds::ptr(table, 17 * 8);
            if (!readable(state, 0x400) || ds::at<std::uintptr_t>(state, 0) != game + 0x4486518 ||
                ds::ptr(state, 0x28) != player)
                return false;
            if (ds::at<unsigned char>(state, 8) & 1)
                return false;
            // EDSPlayerDamageReactionType::Down. This queues a reaction without
            // applying a damage event or changing health, pose or skeleton joints.
            reinterpret_cast<void (*)(void *, unsigned)>(game + 0x2972a00)(state, 8);
        } else if (reaction == int(ExitReaction::Tumble)) {
            auto *state = ds::ptr(table, 16 * 8);
            if (!readable(state, 0x680) || ds::at<std::uintptr_t>(state, 0) != game + 0x44861e8 ||
                ds::ptr(state, 0x28) != player)
                return false;
            if ((ds::at<unsigned char>(state, 8) & 1) || ds::at<unsigned char>(state, 0x520) > 0x10)
                return false;
            // Same pending tumble packet written by the native controller event 0x16.
            // Its normal consumer selects and cleans up the roll animation.
            ds::at<unsigned>(state, 0x524) = ds::at<unsigned>(player, 0x54b0);
            ds::at<std::uint64_t>(state, 0x528) =
                reinterpret_cast<std::uint64_t (*)()>(game + 0x27b9bc0)();
            ds::at<unsigned>(state, 0x570) = ds::at<unsigned>(address(0x4ff1f24), 0);
            ds::at<unsigned>(state, 0x574) = 0;
            ds::at<float>(state, 0x578) = -1.f;
            ds::at<unsigned char>(state, 0x520) = 0x10;
        } else
            return false;
        ++fallRequests;
        lastFallKind = reaction;
        log("Native rider reaction %d queued; prior state %d", reaction,
            ds::at<int>(player, 0x54b8));
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        log("Native rider reaction request fault");
    }
    return false;
}
void messageHook(void *, void *entity, void *message) {
    if (GetTickCount64() >= testReactionAt) {
        int reaction = testReaction.exchange(0);
        if (reaction)
            guardedRiderFall(reaction, true);
    }
    int reaction = 0;
    if (TryAcquireSRWLockExclusive(&stateLock)) {
        if (!enabled || failed || GetTickCount64() > pendingFallUntil)
            pendingRideFall = 0;
        else if (pendingRideFall && pendingFallBike == entity && ds::at<int>(entity, 0x63c) == 0)
            reaction = pendingRideFall;
        ReleaseSRWLockExclusive(&stateLock);
    }
    if (reaction && guardedRiderFall(reaction)) {
        AcquireSRWLockExclusive(&stateLock);
        if (pendingFallBike == entity && pendingRideFall == reaction)
            pendingRideFall = 0;
        ReleaseSRWLockExclusive(&stateLock);
    }
    void *expected = entity;
    if (pendingCrash.compare_exchange_strong(expected, nullptr))
        guardedCrashRequest(entity);
    if (ds::at<int>(entity, 0x63c) != 0) {
        int value = notification.exchange(0);
        if (value)
            guardedNotify(value);
    }
    guardedWakeVehicle(entity);
    if (TryAcquireSRWLockShared(&stateLock)) {
        guardedEffects(entity, message);
        ReleaseSRWLockShared(&stateLock);
    }
}

void restoreAll() {
    for (auto &s : instances)
        if (s.adjusted && findEntity(s.controller) == s.entity)
            ds::restore(s);
}
void selectPhysicsMode(int mode) {
    physicsMode = mode;
    config = modeConfig(mode);
    enabled = mode != 0;
    notification = mode + 1;
    if (!enabled)
        restoreAll();
}
DWORD WINAPI pollInput(void *) {
    HMODULE padLibrary = LoadLibraryExW(L"xinput1_4.dll", nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
    auto getPad = padLibrary ? reinterpret_cast<DWORD(WINAPI *)(DWORD, XINPUT_STATE *)>(
                                   GetProcAddress(padLibrary, "XInputGetState"))
                             : nullptr;
    bool held = false;
    while (WaitForSingleObject(stopEvent, 8) == WAIT_TIMEOUT) {
        SHORT state = GetAsyncKeyState(VK_F10);
        bool down = (state & 0x8000) != 0;
        DWORD activePid{};
        GetWindowThreadProcessId(GetForegroundWindow(), &activePid);
        bool available = false;
        bool blocked = cameraInputBlocked || GetTickCount64() - cameraInputSample.load() > 250;
        if (setInputActive)
            setInputActive(host->owner, enabled && !failed && mountedController.load() &&
                                            !blocked && activePid == GetCurrentProcessId());
        if ((readRawPad || getPad) && activePid == GetCurrentProcessId())
            for (DWORD index = 0; index < 4; ++index) {
                XINPUT_STATE pad{};
                if ((readRawPad ? readRawPad(index, &pad) : getPad(index, &pad)) == ERROR_SUCCESS) {
                    padLeftY = pad.Gamepad.sThumbLY;
                    padRightY = pad.Gamepad.sThumbRY;
                    padLean = riderStickLean(pad.Gamepad.sThumbLY, pad.Gamepad.sThumbRY);
                    available = true;
                    break;
                }
            }
        padAvailable = available;
        if (!available)
            padLean = 0;
        if ((down && !held || state & 1) && activePid == GetCurrentProcessId() && !failed) {
            AcquireSRWLockExclusive(&stateLock);
            selectPhysicsMode(nextPhysicsMode(physicsMode.load()));
            ReleaseSRWLockExclusive(&stateLock);
        }
        held = down;
    }
    padAvailable = false;
    if (padLibrary)
        FreeLibrary(padLibrary);
    return 0;
}
} // namespace
extern "C" __declspec(dllexport) int DSDevStart(const DSDevHostApi *h, const char *) {
    if (!h || h->abi != DSDEV_ABI || h->size < sizeof(DSDevHostApi) || h->size < sizeof(*h))
        return 0;
    host = h;
    game = h->gameBase;
    for (auto &f : extraBindings)
        if (hash(reinterpret_cast<unsigned char *>(game + f.rva), 32) != f.hash)
            return 0;
    for (int i = 2; i < 7; ++i) {
        auto &f = build::functions[i];
        if (hash(reinterpret_cast<unsigned char *>(game + f.rva), 32) != f.hash)
            return 0;
    }
    api.query = reinterpret_cast<decltype(api.query)>(game + build::functions[6].rva);
    api.apply = reinterpret_cast<decltype(api.apply)>(game + build::functions[2].rva);
    api.wheelInfo = reinterpret_cast<decltype(api.wheelInfo)>(game + build::functions[3].rva);
    api.refresh = reinterpret_cast<decltype(api.refresh)>(game + build::functions[4].rva);
    api.riderCache = reinterpret_cast<decltype(api.riderCache)>(game + 0x1cb7670);
    slipEffect = reinterpret_cast<SlipFn>(game + build::functions[5].rva);
    HMODULE modules[2048];
    DWORD bytes{};
    if (K32EnumProcessModules(GetCurrentProcess(), modules, sizeof(modules), &bytes))
        for (unsigned i = 0; i < bytes / sizeof(HMODULE) && i < 2048; ++i) {
            auto reg =
                reinterpret_cast<PoseRegister>(GetProcAddress(modules[i], "DSDevPoseRegister"));
            auto unreg =
                reinterpret_cast<PoseUnregister>(GetProcAddress(modules[i], "DSDevPoseUnregister"));
            if (reg && unreg && reg(host->owner, poseCallback, nullptr)) {
                unregisterPose = unreg;
                break;
            }
        }
    if (!unregisterPose) {
        log("Native pose dispatcher is required; load posehost first");
        return 0;
    }
    if (K32EnumProcessModules(GetCurrentProcess(), modules, sizeof(modules), &bytes))
        for (unsigned i = 0; i < bytes / sizeof(HMODULE) && i < 2048; ++i) {
            auto reg = reinterpret_cast<int (*)(void *, int (*)(void *, void *), void *)>(
                GetProcAddress(modules[i], "DSDevConstraintRegisterV2"));
            auto unreg = reinterpret_cast<PoseUnregister>(
                GetProcAddress(modules[i], "DSDevConstraintUnregisterV2"));
            if (reg && unreg && reg(host->owner, nativeConstraint, nullptr)) {
                unregisterConstraint = unreg;
                break;
            }
        }
    if (!unregisterConstraint) {
        log("Native constraint dispatcher is required; load constrainthost first");
        return 0;
    }

    if (K32EnumProcessModules(GetCurrentProcess(), modules, sizeof(modules), &bytes))
        for (unsigned i = 0; i < bytes / sizeof(HMODULE) && i < 2048; ++i) {
            auto reg = reinterpret_cast<int (*)(void *)>(
                GetProcAddress(modules[i], "DSDevInputRegisterV2"));
            auto raw = reinterpret_cast<RawPad>(GetProcAddress(modules[i], "DSDevInputReadRawV2"));
            auto active =
                reinterpret_cast<InputActive>(GetProcAddress(modules[i], "DSDevInputSetActiveV2"));
            auto unreg = reinterpret_cast<InputUnregister>(
                GetProcAddress(modules[i], "DSDevInputUnregisterV2"));
            if (reg && raw && active && unreg && reg(host->owner)) {
                readRawPad = raw;
                setInputActive = active;
                unregisterInput = unreg;
                break;
            }
        }
    if (!unregisterInput) {
        log("Rider input dispatcher required; load inputhost first");
        return 0;
    }
    if (K32EnumProcessModules(GetCurrentProcess(), modules, sizeof(modules), &bytes))
        for (unsigned i = 0; i < bytes / sizeof(HMODULE) && i < 2048; ++i) {
            auto reg = reinterpret_cast<int (*)(void *, int (*)(void *, void *), void *)>(
                GetProcAddress(modules[i], "DSDevImpactRegister"));
            auto unreg = reinterpret_cast<PoseUnregister>(
                GetProcAddress(modules[i], "DSDevImpactUnregister"));
            if (reg && unreg && reg(host->owner, improvedImpactFilter, nullptr)) {
                unregisterImpact = unreg;
                break;
            }
        }
    if (!unregisterImpact) {
        log("Impact feedback dispatcher required; load impacthost first");
        return 0;
    }
    if (!host->setCallbacks(host->owner, controllerHook, messageHook, nullptr))
        return 0;
    stopEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (!stopEvent)
        return 0;
    inputThread = CreateThread(nullptr, 0, pollInput, nullptr, 0, nullptr);
    if (!inputThread)
        return 0;
    log("TrikePhysics " TRIKE_BUILD_VERSION " started");
    return 1;
}
extern "C" __declspec(dllexport) int DSDevStop() {
    if (hoverActive && readable(hoverEntity, 0x348)) {
        auto *c = ds::ptr(hoverEntity, 0x340);
        if (readable(c, 8)) {
            auto f = ds::at<std::uintptr_t>(ds::ptr(c, 0), 0x1b0);
            if (f == game + 0x1cc10c0)
                reinterpret_cast<void (*)(void *, float)>(f)(c, hoverGravity);
        }
        hoverActive = false;
    }

    if (unregisterImpact && host) {
        unregisterImpact(host->owner);
        unregisterImpact = nullptr;
    }
    if (unregisterConstraint && host) {
        unregisterConstraint(host->owner);
        unregisterConstraint = nullptr;
    }
    if (unregisterPose && host) {
        unregisterPose(host->owner);
        unregisterPose = nullptr;
    }
    if (stopEvent)
        SetEvent(stopEvent);
    if (inputThread && WaitForSingleObject(inputThread, 5000) != WAIT_OBJECT_0)
        return 0;
    if (inputThread) {
        CloseHandle(inputThread);
        inputThread = nullptr;
    }
    if (stopEvent) {
        CloseHandle(stopEvent);
        stopEvent = nullptr;
    }
    if (unregisterInput && host) {
        unregisterInput(host->owner);
        unregisterInput = nullptr;
    }
    if (host)
        host->clearCallbacks(host->owner);
    AcquireSRWLockExclusive(&stateLock);
    enabled = false;
    restoreAll();
    ReleaseSRWLockExclusive(&stateLock);
    return 1;
}
extern "C" __declspec(dllexport) int DSDevCommand(const char *text, char *out, std::size_t size) {
    std::istringstream in(text);
    std::string cmd;
    in >> cmd;
    AcquireSRWLockExclusive(&stateLock);
    bool ok = true;
    if (cmd == "enable" || cmd == "mode") {
        int value = 1;
        if (!(in >> value) || value < 0 || value > 2)
            ok = false;
        else
            selectPhysicsMode(value);
    } else if (cmd == "testreaction") {
        int value = 0;
        float delay = 0;
        if (!(in >> value) || (value != 8 && value != 16))
            ok = false;
        else {
            in >> delay;
            testReactionAt = GetTickCount64() + ULONGLONG(clamp(delay, 0, 5) * 1000);
            testReaction = value;
        }
    } else if (cmd == "testhover") {
        float seconds{};
        if (!(in >> seconds) || !std::isfinite(seconds) || !checkpointEntity)
            ok = false;
        else {
            hoverEntity = checkpointEntity;
            hoverUntil = GetTickCount64() + ULONGLONG(clamp(seconds, 0, 3) * 1000);
        }
    } else if (cmd == "checkpoint") {
        checkpointRequest = 1;
    } else if (cmd == "checkpointfor") {
        std::uintptr_t target{};
        in >> std::hex >> target;
        bool found = false;
        auto *entity = reinterpret_cast<void *>(target);
        if (in && readable(entity, 0xdb0) &&
            ds::at<std::uintptr_t>(entity, 0) == game + build::BikeVtable) {
            auto *controller = ds::ptr(entity, 0x330);
            if (findEntity(controller) == entity && slot(controller, entity)) {
                checkpointEntity = entity;
                found = true;
            }
        }
        if (!found)
            ok = false;
    } else if (cmd == "testspeed") {
        float value{}, y{}, z{};
        if (!(in >> value) || !std::isfinite(value) || std::abs(value) > 22)
            ok = false;
        else {
            speedRiderPreset = bool(in >> y >> z) && std::isfinite(y) && std::isfinite(z);
            presetRiderY = clamp(y, -config.riderRear, config.riderForward);
            presetRiderZ = clamp(z, -config.riderVertical, config.riderVertical);
            requestedSpeed = value;
            speedUntil = GetTickCount64() + 250;
            speedPending = true;
        }
    } else if (cmd == "checkpointat") {
        double pos[3];
        float basis[9];
        for (auto &x : pos)
            in >> x;
        for (auto &x : basis)
            in >> x;
        if (!in)
            ok = false;
        else {
            memcpy(checkpointPose, pos, 24);
            memcpy(checkpointPose + 24, basis, 36);
            for (auto &s : instances)
                if (s.entity && ds::at<int>(s.entity, 0x63c) != 0) {
                    checkpointEntity = s.entity;
                    break;
                }
        }
    } else if (cmd == "reset") {
        if (checkpointEntity)
            checkpointRequest = 2;
        else
            ok = false;
    } else if (cmd == "instances") {
        std::ostringstream info;
        for (auto &s : instances)
            if (s.controller)
                info << "entity=" << s.entity << " controller=" << s.controller
                     << " body=" << std::hex << s.bodyId << std::dec
                     << " occupied=" << ds::at<int>(s.entity, 0x63c) << " time=" << s.elapsed
                     << " lean=" << s.physics.lean << "\n";
        auto listing = info.str();
        strncpy_s(out, size, listing.c_str(), _TRUNCATE);
        ReleaseSRWLockExclusive(&stateLock);
        return 1;
    } else if (cmd == "record") {
        traceNext = traceCount = 0;
        tracing = true;
    } else if (cmd == "trace") {
        tracing = false;
        std::ostringstream csv;
        csv << std::fixed << std::setprecision(4)
            << "ms,dt,rt,lt,drive,brake,before,after,omega,rearLoad,totalLoad,bodyFlags,"
               "entityFlags,park,hand,solved,vz0,vz1,pitch0,pitch1,tilt\n";
        unsigned first = (traceNext + 320 - traceCount) % 320;
        ULONGLONG start = traceCount ? trace[first].time : 0;
        for (unsigned i = 0; i < traceCount; ++i) {
            auto &t = trace[(first + i) % 320];
            csv << t.time - start << ',' << t.dt << ',' << t.rt << ',' << t.lt << ',' << t.throttle
                << ',' << t.brake << ',' << t.before << ',' << t.after << ',' << t.omega << ','
                << t.rear << ',' << t.total << ',' << t.bodyFlags << ',' << t.entityFlags << ','
                << t.park << ',' << t.hand << ',' << t.solved << ',' << t.beforeZ << ',' << t.afterZ
                << ',' << t.beforePitch << ',' << t.afterPitch << ',' << t.tilt << '\n';
        }
        auto r = csv.str();
        strncpy_s(out, size, r.c_str(), _TRUNCATE);
        ReleaseSRWLockExclusive(&stateLock);
        return 1;
    } else if (cmd == "input" || cmd == "replay" || cmd == "replay_pedals") {
        float seconds = 0;
        Input v{};
        in >> v.throttle >> v.brake >> v.steer >> v.lean >> seconds;
        int boost = 0;
        if (in >> boost)
            v.boost = boost != 0;
        maxSpeed = 0;
        testPending = true;
        haveTest = true;
        overrideInput = v;
        overrideSeconds = clamp(seconds, 0, 2);
        overrideExclusive = cmd != "input";
        overridePedals = cmd == "replay_pedals";
        overrideEnd = GetTickCount64() +
                      (overrideExclusive ? ULONGLONG((overrideSeconds + .25f) * 1000) : 15000);
    } else if (cmd == "tune") {
        std::string key;
        float v;
        in >> key >> v;
        if (key == "torque")
            config.torque = clamp(v, 100, 1200);
        else if (key == "power")
            config.power = clamp(v, 10000, 70000);
        else if (key == "topSpeed")
            config.topSpeed = clamp(v, 8, 40);
        else if (key == "boostTopSpeed")
            config.boostTopSpeed = clamp(v, 8, 40);
        else if (key == "cornering")
            config.corneringAcceleration = clamp(v, 4, 24);
        else if (key == "grip")
            config.grip = clamp(v, .1f, 3);
        else if (key == "parkForce")
            config.parkForce = clamp(v, 0, 4000);
        else if (key == "footprint")
            footprint = v != 0;
        else
            ok = false;
    } else if (cmd != "status")
        ok = false;
    std::ostringstream reply;
    reply << "mode=" << physicsMode << " enabled=" << enabled << " failed=" << failed
          << " throttle=" << lastInput.throttle << " brake=" << lastInput.brake
          << " steer=" << lastInput.steer << " leanInput=" << lastInput.lean << " lean=" << lastLean
          << " inputPeaks=" << peakThrottle << "," << peakBrake << "," << peakSteer
          << " leanRange=" << minLean << "," << maxLean << " speed=" << length(lastVelocity)
          << " maxSpeed=" << maxSpeed
          << " distance=" << (haveTest && !testPending ? length(lastPosition - testStart) : 0)
          << " velocity=" << lastVelocity.x << "," << lastVelocity.y << "," << lastVelocity.z
          << " position=" << lastPosition.x << "," << lastPosition.y << "," << lastPosition.z;
    for (auto &s : instances)
        if (s.adjusted)
            reply << " steps=" << s.elapsed << " load=" << s.normalLoad[0] << "," << s.normalLoad[1]
                  << "," << s.normalLoad[2] << " omega=" << s.physics.wheels[2].omega
                  << " parked=" << s.physics.parked
                  << " pitchTarget=" << s.physics.pitchTarget * 180 / pi
                  << " pitchError=" << s.physics.pitchError * 180 / pi
                  << " riderShift=" << s.physics.riderForeAft << "," << s.physics.riderHeight;
    reply << " virtualRadius=" << (.34587f * config.virtualTireScale) << " groundLeanDeadzone=0.25"
          << " fallRequests=" << fallRequests << " lastFall=" << lastFallKind
          << " crashRequests=" << crashRequests << " angularLimits=" << releasedAngularLimits
          << " pad=" << padAvailable << " padLean=" << padLean << " replayFrames=" << overrideFrames
          << " checkpoint=" << (checkpointEntity != nullptr) << " resets=" << checkpointResets
          << " removedHolds=" << removedPositionHolds << " rearPose=" << poseStage << ","
          << poseFrames << " hinge=" << poseAngle << " targetZ=" << poseTarget
          << " torque=" << config.torque << " power=" << config.power
          << " topSpeed=" << config.topSpeed << " boostTopSpeed=" << config.boostTopSpeed
          << " cornering=" << config.corneringAcceleration;
    auto r = reply.str();
    strncpy_s(out, size, r.c_str(), _TRUNCATE);
    ReleaseSRWLockExclusive(&stateLock);
    return ok;
}
