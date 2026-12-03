#pragma once
#include "mx_tuning.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace trike {
constexpr float pi = 3.14159265358979323846f;
struct V {
    float x{}, y{}, z{};
    V operator+(V b) const {
        return {x + b.x, y + b.y, z + b.z};
    }
    V operator-(V b) const {
        return {x - b.x, y - b.y, z - b.z};
    }
    V operator-() const {
        return {-x, -y, -z};
    }
    V operator*(float a) const {
        return {x * a, y * a, z * a};
    }
    V operator/(float a) const {
        return *this * (1 / a);
    }
    V &operator+=(V b) {
        return *this = *this + b;
    }
};
inline float dot(V a, V b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline V cross(V a, V b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(V a) {
    return std::sqrt(dot(a, a));
}
inline V unit(V a, V fallback = {0, 0, 1}) {
    float l = length(a);
    return l > 1e-6f ? a / l : fallback;
}
inline float clamp(float x, float a, float b) {
    return std::clamp(x, a, b);
}
inline float approach(float a, float b, float amount) {
    return a + clamp(b - a, -amount, amount);
}
struct Q {
    float x{}, y{}, z{}, w{1};
};
inline V rotate(Q q, V v) {
    V xyz{q.x, q.y, q.z};
    return v + cross(xyz, cross(xyz, v) + v * q.w) * 2;
}
struct Basis {
    V right{1, 0, 0}, forward{0, 1, 0}, up{0, 0, 1};
    V world(V v) const {
        return right * v.x + forward * v.y + up * v.z;
    }
    V local(V v) const {
        return {dot(v, right), dot(v, forward), dot(v, up)};
    }
};
inline V rollingContactNormal(V normal, V point, V centerPoint, V centerNormal, const Basis &axes,
                              float sample, bool centerHit) {
    // Smooth ground keeps its own normal. At a raised face separated from the
    // centre ray's plane, the tire touches a convex step edge rather than that
    // face's interior; its circular support normal supplies the climb impulse.
    if (centerHit && std::abs(sample) > .01f &&
        dot(point - centerPoint, unit(centerNormal)) > .02f &&
        dot(unit(normal), unit(centerNormal)) > .8f)
        return unit(axes.forward * (-sample) +
                    axes.up * std::sqrt(std::max(0.f, 1 - sample * sample)));
    return unit(normal);
}
struct Config {
    float mass = 250, travel = .30f, rearTravel = .50f, frontSpring = 6200, rearSpring = 4200;
    float compressionDamping = .72f, reboundDamping = .90f, grip = 1.60f;
    float torque = 900, power = 45000, boost = 1.25f, topSpeed = 22, boostTopSpeed = 22,
          drag = .42f, rolling = .012f;
    float pitchInertia = 115, rollInertia = 65, yawInertia = 125, balance = 0.7f;
    float steeringLow = .75f, steeringHigh = .16f, leanTravel = .32f, pitchRateLimit = pi;
    float parkForce = 1500, parkFriction = .65f;
    float corneringAcceleration = 20;
    float riderMass = 0, riderRestY = -.10f, riderRestZ = .45f;
    float riderRear = .55f, riderForward = .30f, riderVertical = .12f, riderShiftSpeed = .60f,
          riderVerticalSpeed = .25f;
    float riderBalanceGain = 4;
    bool riderBalance = true;
    float virtualTireScale = 0, contactPitchRate = 0, contactRollRate = 0, contactYawRate = 0;
    float contactPitchStrength = 1;
    bool directionalPitchControl = false;
    bool dampedBottomOut = false;
    bool requirePitchIntent = false, rollingWheelSpin = false;
    float minimumServiceBrake = 0;
    bool limitOppositeSteering = false;
    float pitchAssistScale = 1, groundPitchAssist = 0;
};
inline Config improvedConfig() {
    Config c;
    c.travel = .22f;
    c.rearTravel = .24f;
    c.frontSpring = 6000;
    c.rearSpring = 4500;
    c.topSpeed = 13;
    c.boostTopSpeed = 20;
    c.riderMass = 90;
    c.virtualTireScale = 1.f;
    c.dampedBottomOut = true;
    c.compressionDamping = .75f;
    c.reboundDamping = 1.f;
    c.contactPitchRate = 1.4f;
    c.contactRollRate = 2.f;
    c.contactYawRate = 3.f;
    c.contactPitchStrength = .5f;
    c.directionalPitchControl = true;
    c.requirePitchIntent = true;
    c.rollingWheelSpin = true;
    c.minimumServiceBrake = .10f;
    c.limitOppositeSteering = true;
    c.riderBalanceGain = 2;
    return c;
}
inline Config funConfig() {
    Config c = improvedConfig();
    c.virtualTireScale = 1.5f;
    c.topSpeed *= 2;
    c.boostTopSpeed *= 2;
    c.contactPitchStrength = 1.f;
    c.directionalPitchControl = false;
    c.pitchRateLimit *= 2;
    c.pitchAssistScale = 2.5f;
    c.groundPitchAssist = 12.f;
    return c;
}
inline Config modeConfig(int mode) {
    return mode == 2 ? funConfig() : improvedConfig();
}
struct Input {
    float throttle{}, brake{}, steer{}, lean{};
    bool boost{}, rearBrake{};
};
struct Body {
    V com{}, velocity{}, angular{};
    Basis axes{};
};
struct Contact {
    bool hit{};
    V point{}, normal{0, 0, 1}, surfaceVelocity{};
    float suspensionLength{}, mu{1};
    bool loose{};
};
struct Wheel {
    float radius = .30628f, inertia = .65f;
    bool driven{};
};
struct TireEnvelope {
    float radius{}, shift{};
};
inline TireEnvelope tireEnvelope(const Config &c, float radius, float rearRadius, int i) {
    float larger =
        c.virtualTireScale > 0 ? std::max(radius, rearRadius * c.virtualTireScale) : radius;
    return {larger, (i < 2 ? -1.f : 1.f) * (larger - radius)};
}
inline V tireProbeOffset(TireEnvelope tire, float sample) {
    // Ray starts include the circular arc height. Native queries can keep the
    // actual radius: their returned length is already the physical axle travel.
    return {0, tire.shift + sample * tire.radius,
            tire.radius * (1 - std::sqrt(std::max(0.f, 1 - sample * sample)))};
}
inline constexpr std::array<float, 9> smoothTireSamples{-.95f, -.75f, -.5f, -.25f, .25f,
                                                        .5f,   .75f,  .95f, 0};
inline V contactAngularLimit(const Config &c, const Basis &axes, V angular, float lean = 0) {
    V local = axes.local(angular);
    float pitchLimit = std::max(c.contactPitchRate, std::abs(lean) * c.pitchRateLimit + .35f);
    if (c.contactPitchRate > 0) {
        float lower = -pitchLimit, upper = pitchLimit;
        if (c.directionalPitchControl) {
            if (lean > .03f)
                upper = c.contactPitchRate;
            if (lean < -.03f)
                lower = -c.contactPitchRate;
        }
        float limited = clamp(local.x, lower, upper);
        // Softer bounce protection is for uncommanded terrain kicks. Retain the
        // original full guard while the rider is actively correcting pitch.
        float strength = std::abs(lean) > .03f ? 1.f : clamp(c.contactPitchStrength, 0, 1);
        local.x += (limited - local.x) * strength;
    }
    if (c.contactRollRate > 0)
        local.y = clamp(local.y, -c.contactRollRate, c.contactRollRate);
    if (c.contactYawRate > 0)
        local.z = clamp(local.z, -c.contactYawRate, c.contactYawRate);
    return axes.world(local);
}
inline float wheelTravel(const Config &c, int i) {
    return i == 2 ? c.rearTravel : c.travel;
}
// Bank is measured against gravity. Terrain normals belong to the tire and
// suspension solver, not the rider's definition of upright.
inline float gravityRoll(const Basis &axes) {
    return std::atan2(axes.right.z, axes.up.z);
}
inline float oppositeSteeringScale(const Basis &axes, float command) {
    float roll = gravityRoll(axes);
    if (roll * command >= 0)
        return 1;
    // 30 degrees above lying flat = 60 degrees of bank: no counter-turn.
    // 60 degrees above lying flat = 30 degrees of bank: full counter-turn.
    return clamp((pi / 3 - std::abs(roll)) / (pi / 6), 0, 1);
}
struct WheelState {
    float omega{}, angle{}, compression{}, normalLoad{}, slipSpeed{}, sideSlip{}, slipRatio{},
        roost{};
};
struct State {
    std::array<WheelState, 3> wheels{};
    float steer{}, lean{}, mxSteer{}, mxSteerFiltered{}, airTime{};
    bool initialized{}, parked{}, havePitchReference{};
    V pitchGroundNormal{0, 0, 1};
    float pitchTarget{}, pitchError{};
    bool havePitchTarget{}, pitchControlActive{}, pitchIntent{};
    float riderForeAft{}, riderHeight{};
    V supportForce{};
};
struct Result {
    V velocity{}, angular{};
    std::array<float, 3> normalLoad{}, roost{};
    int contacts{};
};

inline V inverseInertia(const Config &c, const Basis &b, V torque) {
    V a = b.local(torque);
    return b.world({a.x / c.pitchInertia, a.y / c.rollInertia, a.z / c.yawInertia});
}
inline float inverseEffectiveMass(const Config &c, const Basis &b, V r, V direction) {
    V arm = cross(r, direction);
    return 1 / c.mass + dot(arm, inverseInertia(c, b, arm));
}
// One controller step. Decima integrates position, gravity and chassis collisions.
// This function supplies all wheel/suspension/rider impulses; stock vehicle
// acceleration, jump trajectories and stabilization must not run alongside it.
inline Result step(const Config &c, State &s, Body body, const Input &rawInput,
                   const std::array<Wheel, 3> &wheels, const std::array<Contact, 3> &contacts,
                   float dt, bool mxMode = false) {
    Result out{body.velocity, body.angular};
    if (!(dt > 0 && dt <= .10f) || !std::isfinite(dt) || !(c.mass > 0))
        return out;
    Input in = rawInput;
    float speed = dot(body.velocity, body.axes.forward);
    float mph = std::abs(speed) * 2.2369363f;
    float driveInput =
        mxMode ? std::copysign(mx::evaluate(mx::ThrottleInputCurve, std::abs(in.throttle)),
                               in.throttle)
               : in.throttle;
    int supports = 0;
    for (int i = 0; i < 3; ++i)
        if (contacts[i].hit && contacts[i].suspensionLength < wheelTravel(c, i) + .005f &&
            dot(unit(contacts[i].normal), body.axes.up) > .12f)
            ++supports;
    V groundNormal{};
    for (int i = 0; i < 3; ++i) {
        auto &ct = contacts[i];
        if (ct.hit && dot(unit(ct.normal), body.axes.up) > .12f &&
            (!c.limitOppositeSteering || ct.suspensionLength < wheelTravel(c, i) + .005f))
            groundNormal += unit(ct.normal);
    }
    groundNormal = unit(groundNormal);
    bool bankLimited = c.limitOppositeSteering && supports > 0;
    if (bankLimited)
        in.steer *= oppositeSteeringScale(body.axes, in.steer);
    float sideSpeed = dot(body.velocity, body.axes.right);
    // LT is service brake before the reverse latch and negative throttle after
    // it. Suppress the foot pivot only at rest, using ground-relative planar
    // speed so a vertical bounce or bank does not change this decision.
    V planarVelocity = body.velocity - groundNormal * dot(body.velocity, groundNormal);
    bool serviceBraking = in.brake > .03f || in.rearBrake;
    bool stoppedBrake =
        supports > 0 && length(planarVelocity) < .10f && (serviceBraking || in.throttle < -.001f);
    if (stoppedBrake)
        in.steer = 0;
    if (c.parkForce <= 0 || std::abs(in.throttle) > .03f || supports == 0)
        s.parked = false;
    else if (supports >= 2 && std::hypot(speed, sideSpeed) < .55f)
        s.parked = true;
    bool parking = s.parked && std::abs(in.throttle) <= .03f;
    float steerLimit = c.steeringHigh + (c.steeringLow - c.steeringHigh) / (1 + speed * speed / 64);
    // Limit steering by attainable lateral acceleration, rather than keeping
    // nine degrees of steering even at highway speed.
    steerLimit = std::min(
        steerLimit, std::atan(1.75f * c.corneringAcceleration / std::max(speed * speed, 1.f)));
    s.steer = approach(s.steer, clamp(in.steer, -1, 1) * steerLimit, dt * 2.5f);
    if (bankLimited)
        s.steer = clamp(s.steer, -steerLimit * oppositeSteeringScale(body.axes, -1),
                        steerLimit * oppositeSteeringScale(body.axes, 1));
    if (mxMode) {
        // All Out uses a cubic input curve and a 20 ms steering filter. On the
        // trike, convert its motorcycle bank target to a geometric steering angle.
        float rawSteer = stoppedBrake ? 0 : clamp(rawInput.steer, -1, 1);
        float shaped = .7f * rawSteer + .3f * mx::evaluate(mx::SteerInputCurve, rawSteer);
        s.mxSteerFiltered += (shaped - s.mxSteerFiltered) * (1 - std::exp(-dt / .02f));
        s.mxSteer = s.mxSteerFiltered *
                    (bankLimited ? oppositeSteeringScale(body.axes, s.mxSteerFiltered) : 1.f);
        float roll = mx::evaluate(mx::BikeMaxRollCurve, mph) * pi / 180;
        float lateralAcceleration =
            std::min(c.corneringAcceleration, 2.2f * 9.81f * std::tan(roll));
        float bankSteer = std::atan(1.75f * lateralAcceleration / std::max(speed * speed, 1.f));
        float direct = c.steeringLow * mx::evaluate(mx::BikeSteerGainCurve, mph);
        float blend = clamp((std::abs(speed) - 2) / 4, 0, 1);
        s.steer = s.mxSteer * std::min(c.steeringLow, direct * (1 - blend) + bankSteer * blend);
    }
    if (stoppedBrake)
        s.steer = s.mxSteer = s.mxSteerFiltered = 0;
    s.lean = approach(s.lean, clamp(in.lean, -1, 1), dt * 3);
    auto supported = [&](int i) {
        return contacts[i].hit && contacts[i].suspensionLength < wheelTravel(c, i) &&
               dot(unit(contacts[i].normal), body.axes.up) > .12f && contacts[i].normal.z > .15f;
    };
    bool frontSupported = supported(0) || supported(1);
    bool rearSupported = supported(2);
    if (frontSupported && rearSupported) {
        V front{};
        int count = 0;
        for (int i = 0; i < 2; ++i)
            if (supported(i)) {
                front += contacts[i].point;
                ++count;
            }
        V line = front / float(count) - contacts[2].point;
        V right = unit(cross(body.axes.forward, V{0, 0, 1}), body.axes.right);
        if (length(line) > .3f) {
            s.pitchGroundNormal = unit(cross(right, unit(line)), groundNormal);
            s.havePitchReference = true;
        }
    }
    V pitchNormal = s.havePitchReference ? s.pitchGroundNormal : groundNormal;
    float pitch = std::atan2(dot(body.axes.forward, pitchNormal), dot(body.axes.up, pitchNormal));
    bool pitchActive = std::abs(in.lean) > .03f;
    if (pitchActive)
        s.pitchIntent = true;
    else if (frontSupported && rearSupported)
        s.pitchIntent = false;
    float pitchSpeedScale =
        supports > 0 ? 1 - .5f * clamp((std::abs(pitch) - pi / 4) / (pi / 12), 0, 1) : 1.f;
    if (pitchActive) {
        // A fresh target one commanded step ahead of the measured rotation.
        // Blocked motion never accumulates an unreachable angle target.
        // A reversed stick command must reverse the requested pitch immediately.
        // Rider posture still uses the separately rate-limited filtered lean.
        float command = c.directionalPitchControl ? in.lean : s.lean;
        s.pitchTarget =
            std::remainder(pitch - command * c.pitchRateLimit * dt * pitchSpeedScale, 2 * pi);
    } else if (c.requirePitchIntent && supports && !s.pitchIntent) {
        // A terrain kick is not a rider command. With no intentional wheelie,
        // recover to the supporting surface instead of latching the bump's angle.
        float groundPitch =
            std::atan2(dot(body.axes.forward, groundNormal), dot(body.axes.up, groundNormal));
        s.pitchTarget = std::remainder(pitch - groundPitch, 2 * pi);
    } else if (!s.havePitchTarget || s.pitchControlActive)
        s.pitchTarget = pitch;
    s.havePitchTarget = true;
    s.pitchControlActive = pitchActive;
    s.pitchError = std::remainder(s.pitchTarget - pitch, 2 * pi);
    float requestedPitchRate =
        clamp(s.pitchError / (pitchActive ? dt : .20f), -c.pitchRateLimit, c.pitchRateLimit);
    float riderFraction = clamp(c.riderMass / c.mass, 0, 1);
    if (riderFraction > 0) {
        float posture = s.lean * (s.lean < 0 ? c.riderRear : c.riderForward);
        float brace = clamp(in.brake, 0, 1) * (1 - std::max(0.f, s.lean));
        posture -= brace * .30f;
        float height = -c.riderVertical * brace;
        bool wheelie = rearSupported && !frontSupported, stoppie = frontSupported && !rearSupported;
        if (c.riderBalance && (wheelie || stoppie) &&
            (!c.requirePitchIntent || s.pitchIntent || stoppie)) {
            height = c.riderVertical * clamp((std::abs(pitch) - pi / 12) / (pi / 6), 0, 1);
            V force = s.supportForce;
            if (dot(force, pitchNormal) < c.mass * 9.81f * .2f)
                force = pitchNormal * (c.mass * 9.81f);
            V point = contacts[2].point;
            if (stoppie) {
                point = {};
                int count = 0;
                for (int i = 0; i < 2; ++i)
                    if (supported(i)) {
                        point += contacts[i].point;
                        ++count;
                    }
                point = point / float(count);
            }
            V baseCOM = body.com + body.axes.forward * (riderFraction * c.riderRestY) +
                        body.axes.up * (riderFraction * (c.riderRestZ + s.riderHeight));
            float leverage = riderFraction * dot(cross(body.axes.forward, force), body.axes.right);
            if (std::abs(leverage) > c.mass * 9.81f * riderFraction * .1f) {
                float desiredTorque =
                    c.pitchInertia *
                    clamp((requestedPitchRate - dot(body.angular, body.axes.right)) *
                              c.riderBalanceGain,
                          -5, 5);
                posture = (dot(cross(point - baseCOM, force), body.axes.right) - desiredTorque) /
                          leverage;
            }
        } else if (!supports && !pitchActive) {
            posture = s.riderForeAft;
            height = s.riderHeight;
        }
        s.riderForeAft = approach(s.riderForeAft, clamp(posture, -c.riderRear, c.riderForward),
                                  c.riderShiftSpeed * dt);
        s.riderHeight = approach(s.riderHeight, clamp(height, -c.riderVertical, c.riderVertical),
                                 c.riderVerticalSpeed * dt);
    }
    V riderCOM = body.com + body.axes.forward * (riderFraction * (c.riderRestY + s.riderForeAft)) +
                 body.axes.up * (riderFraction * (c.riderRestZ + s.riderHeight));
    V rearOffset = contacts[2].point - body.com;
    V rearVelocity = body.velocity + cross(body.angular, rearOffset);
    bool footPivot = !serviceBraking && parking && contacts[2].hit && supports >= 2 &&
                     std::abs(in.steer) > .01f &&
                     length(rearVelocity - groundNormal * dot(rearVelocity, groundNormal)) < .6f;
    if (!s.initialized) {
        for (int i = 0; i < 3; ++i)
            s.wheels[i].omega = speed / wheels[i].radius;
        s.initialized = true;
    }
    int substeps = std::max(1, int(std::ceil(dt * 240)));
    float h = dt / substeps;
    std::array<float, 3> prediction{};
    float parkReserve = 0;
    V supportImpulse{};
    for (int sub = 0; sub < substeps; ++sub) {
        V angularBefore = out.angular;
        float pitchRate = dot(out.angular, body.axes.right);
        // Stick deflection limits pitch speed, not angle. Motor/front brake effort
        // rolls off near the requested rate even at full stick and past vertical.
        float driveScale = clamp(1 + (requestedPitchRate - pitchRate) / .12f, 0, 1);
        float frontBrakeScale = clamp(1 + (pitchRate - requestedPitchRate) / .12f, 0, 1);
        float frontFraction = (s.wheels[0].normalLoad + s.wheels[1].normalLoad) / (c.mass * 9.81f);
        float rearFraction = s.wheels[2].normalLoad / (c.mass * 9.81f);
        driveScale = 1 - (1 - driveScale) * clamp((.40f - frontFraction) / .35f, 0, 1);
        frontBrakeScale = 1 - (1 - frontBrakeScale) * clamp((.40f - rearFraction) / .35f, 0, 1);
        // At walking pace a pitch transient must not disable the front service
        // brakes. Keep stoppie modulation at riding speed, fade it out near rest.
        if (c.dampedBottomOut)
            frontBrakeScale = 1 - (1 - frontBrakeScale) * clamp(std::abs(speed) / 2, 0, 1);
        // Pitch regulation may ease front braking, but must not remove the only
        // loaded service brake when the rear axle is off the ground.
        if (in.brake > .03f)
            frontBrakeScale = std::max(frontBrakeScale, c.minimumServiceBrake);
        float rearPitchBrake = 0;
        if (rearSupported && !frontSupported && speed > .25f &&
            pitchRate > requestedPitchRate + .04f) {
            float height = std::max(.3f, std::abs(dot(body.com - contacts[2].point, groundNormal)));
            rearPitchBrake = clamp((pitchRate - requestedPitchRate) * c.pitchInertia * 8 *
                                       wheels[2].radius / height,
                                   0, 850) *
                             clamp((.40f - frontFraction) / .35f, 0, 1);
        }

        float totalLoad = 0;
        for (auto &w : s.wheels)
            totalLoad += w.normalLoad;
        std::array<float, 3> parkShare{};
        for (int i = 0; i < 3; ++i)
            parkShare[i] = totalLoad > 1 ? s.wheels[i].normalLoad / totalLoad : 1.f / 3;
        for (int i = 0; i < 3; ++i) {
            auto &w = s.wheels[i];
            auto &wh = wheels[i];
            auto &ct = contacts[i];
            // Boost increases available power, while the launch torque ceiling keeps
            // the extra acceleration from flipping the chassis over its rear axle.
            float enginePower = c.power * (in.boost ? c.boost : 1.f);
            // Engine torque uses the existing DS motor envelope. The recovered MX
            // engine/clutch/gearbox has not been ported; do not call this a full port.
            float drive =
                wh.driven ? clamp(driveInput, -1, 1) *
                                std::min(c.torque,
                                         enginePower / std::max(mxMode ? std::abs(speed / wh.radius)
                                                                       : std::abs(w.omega),
                                                                25.f))
                          : 0;
            // Progressive motor governor: full acceleration below the final 2 m/s,
            // with no drive torque at the speed cap, including while boosting.
            V tangent =
                unit(body.axes.forward - groundNormal * dot(body.axes.forward, groundNormal),
                     body.axes.forward);
            float motorSpeed = supports ? dot(body.velocity, tangent) : speed;
            float speedLimit = in.boost ? c.boostTopSpeed : c.topSpeed;
            if (drive > 0)
                drive *= clamp((speedLimit - motorSpeed) / 2, 0, 1);
            // Reverse is a slow foot-assisted manoeuvre. Keep backing speed within
            // the cadence of the game's native pushing animation.
            if (speed < -1.8f && drive < 0)
                drive *= clamp(1 - (-speed - 1.8f) / .5f, 0, 1);
            if (supports && drive > 0)
                drive *= driveScale;
            float brake = clamp(in.brake, 0, 1) * (i < 2 ? 600.f : 850.f) +
                          (in.rearBrake && i == 2 ? 950.f : 0.f);
            if (mxMode) {
                // UE uses centimetres: its torque values convert to Nm by /10000.
                float sourceBrake = i < 2 ? mx::evaluate(mx::frontMaxBrakingTorque, mph)
                                          : mx::evaluate(mx::rearMaxBrakingTorque, mph);
                // Keep the source curve's speed dependence, normalized to the stronger
                // service brake already verified on DS slopes. Split front axle below.
                float shape = sourceBrake / (i < 2 ? 3000000.f : 2000000.f);
                brake = clamp(in.brake, 0, 1) * (i < 2 ? 600.f : 850.f) * shape +
                        (in.rearBrake && i == 2 ? 950.f : 0.f);
            }
            if (i == 2)
                brake = std::max(brake, rearPitchBrake);
            if (supports && i < 2)
                brake *= std::max(frontBrakeScale, .0001f);
            if (!mxMode) {
                w.omega += (drive - wh.inertia * .025f * w.omega) * h / wh.inertia;
                w.omega = approach(w.omega, 0, brake * h / wh.inertia);
            }
            float mxWheelTorque = drive;
            if (mxMode) {
                if (i == 2 && supports && !rearSupported)
                    brake *= std::max(frontBrakeScale, .0001f);
                float friction = (i < 2 ? mx::evaluate(mx::frontWheelFriction, mph) * .5f
                                        : mx::evaluate(mx::rearWheelFriction, mph)) /
                                 10000;
                mxWheelTorque -= clamp(w.omega * .1f, -1, 1) * (friction + brake);
            }
            w.normalLoad = 0;
            w.slipSpeed = 0;
            w.sideSlip = 0;
            w.slipRatio = 0;
            float roostTarget = 0;
            float omegaBefore = w.omega;
            float travel = wheelTravel(c, i);
            if (ct.hit && ct.suspensionLength < travel + .005f) {
                V n = unit(ct.normal);
                float alignment = dot(n, body.axes.up);
                // Walls are chassis contacts, not suspension supports.
                if (alignment > .12f) {
                    if (sub == 0)
                        ++out.contacts;
                    // The rider braces rearward under braking, keeping the stronger brake
                    // contact forces from tipping the bike over its front axle on descents.
                    float brakeShift = clamp(in.brake, 0, 1) * clamp(std::abs(speed) / 2, 0, 1) *
                                       .40f * (1 - std::max(0.f, s.lean));
                    float riderShift = s.lean * c.leanTravel;
                    V virtualCOM = riderFraction > 0
                                       ? riderCOM
                                       : body.com + body.axes.forward * (riderShift - brakeShift);
                    V r = ct.point - virtualCOM;
                    V relative = out.velocity + cross(out.angular, r) - ct.surfaceVelocity;
                    float vn = dot(relative, n);
                    float k = i < 2 ? c.frontSpring : c.rearSpring;
                    float im = inverseEffectiveMass(c, body.axes, r, n);
                    float effectiveMass = 1 / im;
                    float damper = 2 * std::sqrt(k * effectiveMass) *
                                   (vn < 0 ? c.compressionDamping : c.reboundDamping);
                    float x = clamp(travel - ct.suspensionLength - prediction[i], 0, travel + .15f);
                    float zeta = vn < 0 ? c.compressionDamping : c.reboundDamping;
                    if (mxMode) {
                        float fraction = clamp(x / travel, 0, 1);
                        // Preserve the trike's ride height. MX's curve shape and damping ratios
                        // survive, but its 175 kg, two-wheel geometry cannot be copied literally.
                        float spring = i < 2 ? mx::evaluate(mx::frontSpring, fraction)
                                             : mx::evaluate(mx::rearSpring, fraction);
                        float reference = i < 2 ? mx::evaluate(mx::frontSpring, .25f)
                                                : mx::evaluate(mx::rearSpring, .25f);
                        k *= spring / reference;
                        zeta =
                            vn < 0
                                ? (i < 2 ? mx::evaluate(mx::frontShockBounceDampingRatio, fraction)
                                         : mx::evaluate(mx::rearShockBounceDampingRatio, fraction))
                                : (i < 2
                                       ? mx::evaluate(mx::frontShockReboundDampingRatio, fraction)
                                       : mx::evaluate(mx::rearShockReboundDampingRatio, fraction));
                        damper = 2 * zeta * std::sqrt(k * effectiveMass);
                        if (!c.dampedBottomOut)
                            vn = clamp(vn, -50.f, i < 2 ? 2.f : 1.5f);
                    }
                    w.compression = x;
                    float normal = std::max(0.f, (k * x - damper * vn) /
                                                     (1 + damper * h * im + k * h * h * im));
                    // Progressive bottom-out spring, not a prescribed launch impulse.
                    if (x > travel * .9f)
                        normal += k * 4 * (x - travel * .9f);
                    if (c.dampedBottomOut) {
                        // The progressive stop is part of the spring, not a separate explicit
                        // launch force. Its tangent stiffness also determines critical damping.
                        float stiffness = k * (x > travel * .9f ? 5.f : 1.f);
                        float force = k * x + k * 4 * std::max(0.f, x - travel * .9f);
                        zeta = std::max(zeta, vn < 0 ? c.compressionDamping : c.reboundDamping);
                        damper = 2 * zeta * std::sqrt(stiffness * effectiveMass);
                        normal = std::max(0.f, (force - damper * vn) /
                                                   (1 + damper * h * im + stiffness * h * h * im));
                    }
                    normal = std::min(normal, c.mass * 9.81f * 5);
                    V normalImpulse = n * (normal * h);
                    supportImpulse += normalImpulse;
                    out.velocity += normalImpulse / c.mass;
                    out.angular += inverseInertia(c, body.axes, cross(r, normalImpulse));
                    prediction[i] +=
                        dot(out.velocity + cross(out.angular, r) - ct.surfaceVelocity, n) * h;
                    float angle = i < 2 ? s.steer : 0;
                    V f = body.axes.forward * std::cos(angle) - body.axes.right * std::sin(angle);
                    f = unit(f - n * dot(f, n), body.axes.forward);
                    V lateral = unit(cross(f, n), body.axes.right);
                    relative = out.velocity + cross(out.angular, r) - ct.surfaceVelocity;
                    // A stationary foot pivot permits rotational tire scrub. Keep linear
                    // traction and braking, but do not turn that scrub into chassis drift.
                    if (footPivot)
                        relative = relative - cross(groundNormal * dot(out.angular, groundNormal),
                                                    r - rearOffset);
                    float vx = dot(relative, f), vy = dot(relative, lateral),
                          slip = w.omega * wh.radius - vx;
                    // Static rolling contact transfers engine torque immediately. Grounded
                    // drive uses traction control; wheel spin no longer acts as a delayed
                    // intermediate stage between throttle and chassis acceleration.
                    float longitudinalMass = inverseEffectiveMass(c, body.axes, r, f);
                    float jx = wh.driven
                                   ? drive * h / wh.radius
                                   : slip / (longitudinalMass + wh.radius * wh.radius / wh.inertia);
                    if (brake > 0 || parking) {
                        // Decima applies gravity after this controller. Aim one frame ahead so
                        // a static tire cancels that gravity without a timestep-dependent creep.
                        float target = (parking || std::abs(vx) < .35f) ? 9.81f * f.z * dt : 0;
                        float stop = (target - vx) / longitudinalMass;
                        float pedal =
                            std::max(clamp(in.brake, 0, 1), (in.rearBrake && i == 2) ? 1.f : 0.f);
                        if (i == 2)
                            pedal = std::max(pedal, rearPitchBrake / 850.f);
                        // ABS replaces the rolling constraint while braking. Adding both would
                        // count a locked wheel twice and pitch the chassis over its front axle.
                        float budget = std::min(brake * h / wh.radius, normal * h * 1.05f * pedal);
                        // A finite parking brake, not a transform lock. It stays latched while
                        // sliding, releases on either drive direction, and obeys tire grip.
                        if (parking)
                            budget = std::max(
                                budget,
                                std::min(c.parkForce * parkShare[i], c.parkFriction * normal) * h);
                        jx = clamp(stop, -budget, budget);
                    }
                    float jy = -vy / inverseEffectiveMass(c, body.axes, r, lateral);
                    float mu = clamp(ct.mu * c.grip, .02f, 3.f);
                    float lateralMu = std::min(3.f, mu * 1.4f);
                    float limit = mu * normal * h,
                          lateralLimit = lateralMu * normal * h * (wh.driven ? 1.15f : 1.f);
                    // Retain lateral authority under power/braking. Excess drive torque is
                    // shed by traction control instead of spending all grip on wheelspin.
                    jy = clamp(jy, -lateralLimit, lateralLimit);
                    float longitudinalLimit =
                        limit *
                        std::sqrt(std::max(
                            0.f, 1 - jy * jy / std::max(lateralLimit * lateralLimit, 1e-12f)));
                    float requested = jx;
                    jx = clamp(jx, -longitudinalLimit, longitudinalLimit);
                    if (mxMode) {
                        // Native MX drive transfer is independent of visual spin. Its two tire
                        // directions have separate limits, followed by stiction constraints.
                        float loadScale = i < 2 ? mx::evaluate(mx::frontLoadForceScale, mph)
                                                : mx::evaluate(mx::rearLoadForceScale, mph);
                        float longitudinal =
                            i < 2 ? mx::evaluate(mx::frontLongitudinalFrictionCoefficient, mph)
                                  : mx::evaluate(mx::rearLongitudinalFrictionCoefficient, mph);
                        float capacity = std::min(normal * mu, c.mass * 9.81f * longitudinal) * h;
                        if (brake == 0 && !parking) {
                            float rollingTorque =
                                i < 2 ? mx::evaluate(mx::frontWheelFriction, mph) * .5f
                                      : mx::evaluate(mx::rearWheelFriction, mph);
                            float rollingForce =
                                std::copysign(rollingTorque / 10000 / wh.radius, vx);
                            float motorForce = (drive / wh.radius) * loadScale;
                            float stopImpulse = -vx / longitudinalMass;
                            float dragImpulse = clamp(stopImpulse, -std::abs(rollingForce) * h,
                                                      std::abs(rollingForce) * h);
                            jx = clamp(motorForce * h + dragImpulse, -capacity, capacity);
                        } else
                            jx = clamp(jx, -capacity, capacity);
                        float sideCoefficient =
                            i < 2 ? mx::evaluate(mx::frontLateralFrictionCoefficient, mph)
                                  : mx::evaluate(mx::rearLateralFrictionCoefficient, mph);
                        float viscous = -clamp(std::hypot(vx, vy) * .22369365f, 0, 1) *
                                        sideCoefficient * vy * h;
                        float stopSide = -vy / inverseEffectiveMass(c, body.axes, r, lateral);
                        // cf900 contributes the residual lateral no-slip constraint. This keeps
                        // viscous force from being the sole source of steering authority.
                        float residual = stopSide - viscous;
                        jy = clamp(viscous + residual, -normal * lateralMu * h,
                                   normal * lateralMu * h);
                        requested = (drive / wh.radius) * loadScale * h;
                    }
                    V impulse = f * jx + lateral * jy;
                    if (parking && c.dampedBottomOut) {
                        float capacity = std::min({c.parkForce * parkShare[i],
                                                   c.parkFriction * normal, mu * normal}) *
                                         h;
                        parkReserve += std::max(0.f, capacity - std::hypot(jx, jy));
                    }
                    supportImpulse += impulse;
                    out.velocity += impulse / c.mass;
                    out.angular += inverseInertia(c, body.axes, cross(r, impulse));
                    if (mxMode) {
                        float ratio =
                            clamp((vx - wh.radius * w.omega) / std::max(std::abs(vx), .3f), -1, 1);
                        float sideAngle = -std::atan2(vy, std::max(std::abs(vx), .3f));
                        float blend = clamp(
                            std::abs(sideAngle) / (i < 2 ? 30 * pi / 180 : 45 * pi / 180), 0, 1);
                        float straight =
                            i < 2 ? mx::evaluate(mx::frontSpinNoSideSlipFriction, std::abs(ratio))
                                  : mx::evaluate(mx::rearSpinNoSideSlipFriction, std::abs(ratio));
                        float sideways =
                            i < 2 ? mx::evaluate(mx::frontSpinSideSlipFriction, std::abs(ratio))
                                  : mx::evaluate(mx::rearSpinSideSlipFriction, std::abs(ratio));
                        float friction =
                            std::copysign(straight + (sideways - straight) * blend, ratio);
                        float inertia = .5f * (i < 2 ? 20.f : 40.f) * wh.radius * wh.radius;
                        float change = (friction * std::min(normal, c.mass * 9.81f) * wh.radius +
                                        mxWheelTorque) *
                                       h / inertia;
                        // Implicit equilibrium near rolling speed prevents explicit slip-curve
                        // chatter at low speed; the source's +/-200 rad/s cap is retained.
                        float target = vx / wh.radius;
                        if ((w.omega - target) * (w.omega + change - target) < 0)
                            w.omega = target;
                        else
                            w.omega = clamp(w.omega + change, -200, 200);
                        if (parking)
                            w.omega = 0;
                        slip = w.omega * wh.radius - vx;
                        if (c.rollingWheelSpin) {
                            // Traction control already transfers drive directly to the chassis.
                            // Do not run an independent spin-curve burnout on the visible wheel.
                            V arm = ct.point - body.com;
                            float rollingSpeed =
                                dot(out.velocity + cross(out.angular, arm) - ct.surfaceVelocity, f);
                            w.omega = parking ? 0 : rollingSpeed / wh.radius;
                            slip = 0;
                        }
                    } else if (wh.driven || brake > 0 || parking) {
                        float rollingSpeed =
                            dot(out.velocity + cross(out.angular, r) - ct.surfaceVelocity, f);
                        w.omega = parking ? 0 : rollingSpeed / wh.radius;
                        slip = parking ? -rollingSpeed
                                       : (std::abs(rollingSpeed) > .5f
                                              ? (requested - jx) / std::max(h * normal, .01f) * 3.f
                                              : 0);
                    } else
                        w.omega -= jx * wh.radius / wh.inertia;
                    float rolling =
                        std::min(std::abs(vx) / inverseEffectiveMass(c, body.axes, r, f),
                                 c.rolling * normal * h);
                    V rollingImpulse = f * (-std::copysign(rolling, vx));
                    out.velocity += rollingImpulse / c.mass;
                    supportImpulse += rollingImpulse;
                    out.angular += inverseInertia(c, body.axes, cross(r, rollingImpulse));
                    w.normalLoad = normal;
                    w.slipSpeed = slip;
                    w.sideSlip = vy;
                    w.slipRatio = slip / std::max(2.f, std::abs(vx));
                    if (ct.loose)
                        roostTarget = clamp((std::abs(slip) - .7f) / 10 + std::abs(vy) / 8, 0, 1) *
                                      clamp(normal / (c.mass * 9.81f * .3f), 0, 1);
                    out.normalLoad[i] = normal;
                }
            }
            if (mxMode && w.normalLoad == 0) {
                float inertia = .5f * (i < 2 ? 20.f : 40.f) * wh.radius * wh.radius;
                w.omega = clamp(w.omega + mxWheelTorque * h / inertia, -200, 200);
                // Airborne drive/brake reaction is bounded by wheel angular momentum.
                // A held brake cannot keep pitching a chassis after its wheel has stopped.
                out.angular +=
                    body.axes.right * ((w.omega - omegaBefore) * inertia / c.pitchInertia);
            }
            w.roost +=
                (roostTarget - w.roost) * (1 - std::exp(-h * (roostTarget > w.roost ? 12.f : 6.f)));
            w.angle = std::remainder(w.angle + w.omega * h, 2 * pi);
            out.roost[i] = w.roost;
        }
        float v = length(out.velocity);
        out.velocity += out.velocity * (-std::min(.1f, c.drag * v * h / c.mass));
        if (out.contacts > 0 && c.balance > 0) {
            float moving = clamp((std::abs(speed) - 1) / 4, 0, 1);
            float target =
                clamp(std::atan(speed * speed * std::tan(s.steer) / (1.75f * 9.81f)), -.55f, .55f) *
                moving;
            if (mxMode)
                target = clamp(s.mxSteer * mx::evaluate(mx::BikeMaxRollCurve, mph) * pi / 180,
                               -.55f, .55f) *
                         moving;
            float roll = gravityRoll(body.axes);
            float rate = dot(out.angular, body.axes.forward);
            // A gamepad rider balances the narrow trike into a turn. Compensate a
            // configurable fraction of contact-induced outward roll, then apply a
            // damped roll torque. Pitch, yaw and airborne rotation remain free.
            float contactRoll = dot(out.angular - angularBefore, body.axes.forward);
            float balanceAcceleration = clamp((roll - target) * 60 - rate * 14, -30, 30);
            out.angular +=
                body.axes.forward * ((balanceAcceleration * h - contactRoll) * c.balance);
            if (supports >= 2) {
                // Low-speed foot/shuffle assist preserves the game's stationary turning.
                // It applies bounded yaw acceleration, never a transform or forward force.
                // Shuffling the rear-anchored bike adds translation during a pivot.
                // Braking retains rolling wheel steering, but cannot power that shuffle.
                float pivot = (1 - clamp(std::abs(speed) / 4, 0, 1)) *
                              (1 - std::max(clamp(in.brake, 0, 1), in.rearBrake ? 1.f : 0.f));
                float direction = (speed < -.15f || in.throttle < -.03f) ? -1.f : 1.f;
                float desiredYaw = speed * std::tan(s.steer) / 1.75f +
                                   direction * clamp(in.steer, -1, 1) * 1.6f * pivot;
                V yawAxis = groundNormal;
                float yaw = dot(out.angular, yawAxis);
                float contactYaw = dot(out.angular - angularBefore, yawAxis);
                float authority = .9f + .1f * pivot;
                // Cancel contact yaw before measuring the assisted rate. Measuring it
                // first and then cancelling it again leaves a steady opposite yaw at rest.
                out.angular +=
                    yawAxis *
                    ((clamp((desiredYaw - (yaw - contactYaw * authority)) * 12, -8.f, 8.f) * h -
                      contactYaw) *
                     authority);
                if (footPivot) {
                    V desired = cross(yawAxis * dot(out.angular, yawAxis), -rearOffset);
                    V correction = desired - out.velocity;
                    correction = correction - yawAxis * dot(correction, yawAxis);
                    float size = length(correction);
                    out.velocity += correction * std::min(1.f, 8 * h / std::max(size, 1e-6f));
                }
            }
        }
    }
    // Track the relative pitch target through finite rider torque. Neutral
    // latches pitch at release; roll/yaw retain their separate stabilization.
    if (parking && c.dampedBottomOut && supports >= 2 &&
        (std::abs(in.steer) < .01f || serviceBraking)) {
        // Use only unused tire/parking friction to remove the residual translational
        // constraint error. This is a finite impulse, including gravity next frame;
        // a steep or slippery slope that spends its grip budget still slides.
        V predicted = out.velocity + V{0, 0, -9.81f * dt};
        V tangent = predicted - groundNormal * dot(predicted, groundNormal);
        float residual = length(tangent);
        if (residual < .35f) {
            V impulse = tangent * (-std::min(c.mass, parkReserve / std::max(residual, 1e-6f)));
            out.velocity += impulse / c.mass;
            supportImpulse += impulse;
        }
    }
    s.supportForce = supportImpulse / dt;
    s.airTime = out.contacts ? 0 : s.airTime + dt;
    if (out.contacts && c.groundPitchAssist > 0 && (pitchActive || s.pitchIntent)) {
        float rate = dot(out.angular, body.axes.right);
        float acceleration =
            clamp((requestedPitchRate - rate) * 6, -c.groundPitchAssist, c.groundPitchAssist);
        out.angular += body.axes.right * (acceleration * dt);
    }
    if (out.contacts)
        out.angular = contactAngularLimit(c, body.axes, out.angular, in.lean);
    if (!out.contacts) {
        float rate = dot(out.angular, body.axes.right);
        float acceleration =
            (mxMode ? std::max(7.f, mx::evaluate(mx::AirborneRiderFBAxisPitchTorque, s.airTime) /
                                        10000 / c.pitchInertia)
                    : 8.f) *
            c.pitchAssistScale;
        out.angular += body.axes.right *
                       (clamp((requestedPitchRate - rate) * 6, -acceleration, acceleration) * dt);
        if (!pitchActive) {
            V right = cross(body.axes.forward, V{0, 0, 1});
            float size = length(right);
            float rollError = 0;
            if (size > .1f) {
                right = right / size;
                if (std::cos(pitch) < 0)
                    right = -right;
                rollError = std::atan2(dot(cross(body.axes.right, right), body.axes.forward),
                                       dot(body.axes.right, right));
            }
            V nonPitch = out.angular - body.axes.right * dot(out.angular, body.axes.right);
            V correction = body.axes.forward * (rollError * 5) - nonPitch * 3;
            size = length(correction);
            out.angular += correction * (dt * std::min(1.f, 9 / std::max(size, 1e-6f)));
        }
    }
    return out;
}
} // namespace trike
