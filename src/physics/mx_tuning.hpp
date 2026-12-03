#pragma once
// Motorcycle tuning curves measured from MX vs ATV All Out, Steam build 6713487.
// Values are used by the independent force solver; no game code is distributed.
#include <cmath>
#include <cstddef>
namespace trike::mx {
struct Key {
    float time, value, arrive, leave;
    int interpolation;
};
template <std::size_t N> inline float evaluate(const Key (&k)[N], float x) {
    if (x <= k[0].time)
        return k[0].value;
    for (std::size_t i = 1; i < N; ++i)
        if (x < k[i].time) {
            auto &a = k[i - 1];
            auto &b = k[i];
            float span = b.time - a.time, t = (x - a.time) / span;
            if (a.interpolation == 1)
                return a.value;
            if (a.interpolation == 0)
                return a.value + (b.value - a.value) * t;
            float t2 = t * t, t3 = t2 * t;
            return (2 * t3 - 3 * t2 + 1) * a.value + (t3 - 2 * t2 + t) * span * a.leave +
                   (-2 * t3 + 3 * t2) * b.value + (t3 - t2) * span * b.arrive;
        }
    return k[N - 1].value;
}
inline constexpr Key frontLoadForceScale[] = {
    {0.0f, 1.0f, 0.0f, 0.0f, 0},
};
inline constexpr Key frontLongitudinalFrictionCoefficient[] = {
    {0.0f, 1.0f, 0.0f, 0.0f, 2},
    {25.0f, 1.0f, 0.0f, 0.0f, 0},
    {65.0f, 1.0f, 0.0f, 0.0f, 0},
};
inline constexpr Key frontLateralFrictionCoefficient[] = {
    {0.0f, 100.0f, 0.0f, 0.0f, 2},
};
inline constexpr Key frontSpinSideSlipFriction[] = {
    {0.0f, 0.0f, 10.8695354f, 10.8695631f, 2},
    {0.150000006f, 0.850000024f, 0.0f, 0.0f, 2},
};
inline constexpr Key frontSpinNoSideSlipFriction[] = {
    {0.0f, 0.0f, 18.3429165f, 11.1505089f, 2},
    {0.150000006f, 1.0f, 0.0f, 0.0f, 2},
};
inline constexpr Key frontMaxBrakingTorque[] = {
    {0.0f, 3000000.0f, 21428.5723f, 0.0f, 2},
    {15.0f, 4800000.0f, 0.0f, 0.0f, 2},
    {65.0f, 4252762.0f, -29009.2207f, -29009.2207f, 2},
    {110.0f, 3000000.0f, 0.0f, 0.0f, 0},
};
inline constexpr Key frontWheelFriction[] = {
    {-0.20399189f, 45000.0f, 0.0f, 0.0f, 2},
    {20.0f, 45000.0f, 0.0f, 0.0f, 2},
    {85.0f, 52000.0f, 138.194092f, 138.085403f, 2},
    {110.0f, 55000.0f, 0.0f, 1864.69104f, 2},
};
inline constexpr Key frontShockReboundDampingRatio[] = {
    {0.0f, 0.400000006f, 0.0f, 0.0f, 2},
};
inline constexpr Key frontShockBounceDampingRatio[] = {
    {0.0f, 0.300000012f, 0.0f, 0.0f, 0},
};
inline constexpr Key frontSpring[] = {
    {0.0f, 0.0799999982f, -0.0781970024f, -0.0781970024f, 2},
    {1.0f, 0.0399999991f, 0.0f, 0.0f, 2},
};
inline constexpr Key rearLoadForceScale[] = {
    {0.0f, 1.14999998f, 0.0f, 0.0f, 2},
    {25.0f, 1.25f, 0.000250000012f, 0.000250000012f, 2},
    {120.0f, 1.17999995f, -0.000493000029f, -0.000493000029f, 2},
};
inline constexpr Key rearLongitudinalFrictionCoefficient[] = {
    {0.0f, 1.0f, 0.0f, 0.0f, 2},
    {40.0f, 1.0f, 0.0f, 0.0f, 0},
};
inline constexpr Key rearLateralFrictionCoefficient[] = {
    {0.0f, 100.0f, 0.571428597f, 0.0f, 2},
    {20.0f, 100.0f, 0.0f, 0.0f, 0},
};
inline constexpr Key rearSpinSideSlipFriction[] = {
    {0.0f, 0.25f, 0.0f, 0.0f, 2},
    {0.150000006f, 1.25f, 13.9659863f, 13.9659863f, 2},
};
inline constexpr Key rearSpinNoSideSlipFriction[] = {
    {0.0f, 0.0f, 34.1254997f, 0.0f, 2},
    {0.150000006f, 1.0f, 0.0f, 0.0f, 2},
};
inline constexpr Key rearMaxBrakingTorque[] = {
    {0.0f, 2000000.0f, 21428.5723f, 0.0f, 2},
    {15.0f, 3800000.0f, 0.0f, 0.0f, 2},
    {65.0f, 3800000.0f, 0.0f, 0.0f, 2},
    {150.0f, 2000000.0f, 0.0f, 0.0f, 0},
};
inline constexpr Key rearWheelFriction[] = {
    {0.0f, 40000.0f, -226.955795f, -226.949463f, 2},
    {55.0f, 45000.0f, 230.0f, 230.0f, 2},
    {100.0f, 63000.0f, 0.0f, 4293.58984f, 2},
};
inline constexpr Key rearShockReboundDampingRatio[] = {
    {0.0f, 0.400000006f, 0.0f, 0.0f, 2},
    {0.25f, 0.400000006f, 0.0f, 0.0f, 2},
    {1.0f, 0.800000012f, 1.64394629f, -3.48432612f, 2},
};
inline constexpr Key rearShockBounceDampingRatio[] = {
    {0.0f, 0.360000014f, 0.0f, 0.0f, 0},
    {0.25f, 0.360000014f, 0.0f, 0.0f, 2},
    {1.0f, 0.5f, 0.429093003f, 1.37423098f, 2},
};
inline constexpr Key rearSpring[] = {
    {-3.93688679e-05f, 0.0599999987f, 0.0f, 0.0f, 2},
    {0.313974053f, 0.0499356613f, 0.0f, 0.0f, 2},
    {1.0f, 0.0799999982f, 0.0f, 0.104681604f, 2},
};
inline constexpr Key AirborneRiderFBAxisPitchTorque[] = {
    {0.100000001f, 5800000.0f, 0.0f, 0.0f, 2},
    {4.0f, 5000000.0f, -126582.273f, -126582.273f, 2},
    {8.0f, 4800000.0f, 0.0f, 0.0f, 2},
};
inline constexpr Key SteerInputCurve[] = {
    {-1.0f, -1.0f, 1.64345741f, 1.64345849f, 2},
    {0.0f, 0.0f, 0.0f, 0.0f, 2},
    {1.0f, 1.0f, 1.55936265f, 1.55936384f, 2},
};
inline constexpr Key ThrottleInputCurve[] = {
    {0.0f, 0.0f, 0.0f, 0.0f, 2},
    {0.5f, 0.400000006f, 0.425430328f, 0.425437868f, 2},
    {1.0f, 1.0f, 3.33320928f, 3.33321047f, 2},
};
inline constexpr Key RiderSteerGainCurve[] = {
    {0.0f, 0.100000001f, -0.00800199993f, 0.0f, 2},
    {12.0f, 0.200000003f, 0.0291719995f, 0.0291719995f, 2},
    {40.0f, 0.200000003f, -0.0139330002f, -0.0139330002f, 2},
    {65.0f, 0.0799999982f, 0.0f, 0.0f, 0},
};
inline constexpr Key RiderMaxRollCurve[] = {
    {0.0f, 6.0f, 0.00538600003f, 0.00539000006f, 2},
    {12.0f, 20.0f, 0.0f, 0.0f, 2},
    {45.0f, 20.0f, 0.0f, 0.0f, 2},
    {85.0f, 20.0f, 0.0f, 0.0f, 2},
};
inline constexpr Key BikeSteerGainCurve[] = {
    {0.0f, 0.25f, -0.0491769984f, 0.0f, 2},
    {12.0f, 0.649999976f, -0.0130028287f, -0.013002838f, 2},
    {30.0f, 0.449999988f, -0.00584491482f, -0.00584486686f, 2},
    {75.0f, 0.349999994f, 0.0f, 0.0f, 2},
};
inline constexpr Key BikeMaxRollCurve[] = {
    {0.0f, 2.0f, 0.0f, 0.0f, 2},
    {5.0f, 10.0f, 2.38122106f, 2.67131543f, 2},
    {45.0f, 42.0f, 0.0f, 0.0f, 2},
    {90.0f, 40.0f, 0.0f, 0.0f, 0},
};
} // namespace trike::mx
