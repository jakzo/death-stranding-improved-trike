#pragma once
#include "physics/physics.hpp"
namespace trike {
inline Q multiply(Q a, Q b) {
    V av{a.x, a.y, a.z}, bv{b.x, b.y, b.z};
    V v = bv * a.w + av * b.w + cross(av, bv);
    return {v.x, v.y, v.z, a.w * b.w - dot(av, bv)};
}
inline Q inverse(Q q) {
    return {-q.x, -q.y, -q.z, q.w};
}
inline Q alignedAxle(Q orientation, V axle, V target) {
    V from = unit(rotate(orientation, axle)), to = unit(target);
    float cosine = clamp(dot(from, to), -1, 1);
    V axis = cross(from, to);
    Q correction{axis.x, axis.y, axis.z, 1 + cosine};
    if (cosine < -.99999f) {
        axis = unit(cross(from, std::abs(from.z) < .8f ? V{0, 0, 1} : V{0, 1, 0}));
        correction = {axis.x, axis.y, axis.z, 0};
    }
    float norm = std::sqrt(correction.x * correction.x + correction.y * correction.y +
                           correction.z * correction.z + correction.w * correction.w);
    if (!(norm > 1e-6f) || !std::isfinite(norm))
        return orientation;
    correction = {correction.x / norm, correction.y / norm, correction.z / norm,
                  correction.w / norm};
    return multiply(correction, orientation);
}
inline Q withoutForwardTwist(Q q) {
    float norm = std::hypot(q.y, q.w);
    if (norm < 1e-6f)
        return q;
    return multiply(q, inverse({0, q.y / norm, 0, q.w / norm}));
}
// Solve a one-axis swingarm for wheel height, preserving its length. Select
// the solution nearest the native hinge pose so it cannot flip over the pivot.
inline float hingeForHeight(V arm, V worldUpInParent, float height, float previous) {
    float a = worldUpInParent.y * arm.y + worldUpInParent.z * arm.z;
    float b = -worldUpInParent.y * arm.z + worldUpInParent.z * arm.y;
    float r = std::hypot(a, b);
    if (r < 1e-5f)
        return previous;
    float phase = std::atan2(b, a),
          delta = std::acos(clamp((height - worldUpInParent.x * arm.x) / r, -1, 1));
    float x = previous + std::remainder(phase + delta - previous, 2 * pi),
          y = previous + std::remainder(phase - delta - previous, 2 * pi);
    return std::abs(x - previous) < std::abs(y - previous) ? x : y;
}
// Hard mechanical limits remain valid even when a requested contact is beyond
// the arc, or an animation clip supplies a different quaternion branch.
inline float limitedHingeForHeight(V arm, V up, float height, float previous, float low = -.20f,
                                   float high = .70f) {
    previous = clamp(previous, low, high);
    if (!std::isfinite(height) || !std::isfinite(length(up)))
        return previous;
    float a = up.y * arm.y + up.z * arm.z, b = -up.y * arm.z + up.z * arm.y, r = std::hypot(a, b);
    if (r < 1e-5f)
        return previous;
    float phase = std::atan2(b, a), delta = std::acos(clamp((height - up.x * arm.x) / r, -1, 1));
    auto error = [&](float t) {
        return std::abs(up.x * arm.x + a * std::cos(t) + b * std::sin(t) - height);
    };
    float best = error(low) < error(high) ? low : high, bestError = error(best);
    for (float root : {phase + delta, phase - delta})
        for (int turn = -2; turn <= 2; ++turn) {
            float angle = root + turn * 2 * pi;
            if (angle < low || angle > high)
                continue;
            float e = error(angle);
            if (e < bestError - 1e-5f || (std::abs(e - bestError) < 1e-5f &&
                                          std::abs(angle - previous) < std::abs(best - previous))) {
                best = angle;
                bestError = e;
            }
        }
    return best;
}
inline std::array<float, 2> rearHingeStops(V arm, Q parent) {
    // Bound the actual arm in chassis space, including native parent pitch.
    // Local hinge limits alone allowed the parent animation to add more droop.
    V forward = rotate(parent, {0, 1, 0});
    float parentPitch = std::atan2(forward.z, forward.y);
    float rest = std::atan2(-arm.z, -arm.y);
    return {.06f - rest - parentPitch, .70f - rest - parentPitch};
}
inline float clampRearHinge(V arm, Q parent, float angle) {
    auto stops = rearHingeStops(arm, parent);
    return clamp(angle, stops[0], stops[1]);
}
inline float rearHingeForHeight(V arm, Q parent, V vertical, float height, float previous) {
    auto stops = rearHingeStops(arm, parent);
    return limitedHingeForHeight(arm, vertical, height, previous, stops[0], stops[1]);
}
} // namespace trike
