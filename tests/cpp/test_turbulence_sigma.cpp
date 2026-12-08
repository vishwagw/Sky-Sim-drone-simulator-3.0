// Turbulence axis intensities (issue #53).
//
//   g++ -std=c++20 -Iinclude tests/cpp/test_turbulence_sigma.cpp -o /tmp/t && /tmp/t
//
// DrydenParams::intensity is sigma_w. Below 1000 ft AGL the horizontal axes (X, Z)
// are scaled by 1 / (0.177 + 0.000823*h)^0.4 (MIL-F-8785C, h in ft, clamped >= 10 ft).
// At 3 m (~10 ft) the X/Z std is ~1.96x the Y std; at 700 m (above 2000 ft) all three match.
//
// The Atmosphere RNG is seeded with a fixed constant, so the result is reproducible.
// n = 2M is needed: the time-correlated series makes the ratio noisy at smaller n
// (at 200k samples the Z ratio at 3 m measured 2.095, outside the tolerance).

#include <cstdint>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "aero/atmosphere.hpp"

using namespace dronesim;

// Returns {std_x, std_y, std_z} of the turbulent wind over n samples after warm-up.
static Vec3d axis_std(double alt, int n) {
    Atmosphere atm;
    atm.set_wind_global({0.0, 0.0, 0.0});
    atm.set_turbulence({1.0, 1.0});
    const double dt = 0.01;
    for (int i = 0; i < 2000; ++i) (void)atm.sample_wind(alt, dt);
    double s[3] = {0, 0, 0}, s2[3] = {0, 0, 0};
    for (int i = 0; i < n; ++i) {
        const Vec3d w = atm.sample_wind(alt, dt);
        const double v[3] = {w.x, w.y, w.z};
        for (int k = 0; k < 3; ++k) { s[k] += v[k]; s2[k] += v[k] * v[k]; }
    }
    Vec3d sd{};
    for (int k = 0; k < 3; ++k) {
        const double m = s[k] / n;
        const double var = s2[k] / n - m * m;
        (k == 0 ? sd.x : k == 1 ? sd.y : sd.z) = std::sqrt(var);
    }
    return sd;
}

int main() {
    const int n = 2000000;
    const Vec3d low = axis_std(3.0, n);
    const Vec3d high = axis_std(700.0, n);
    const double ratio_low_x = low.x / low.y;
    const double ratio_low_z = low.z / low.y;
    const double ratio_high_x = high.x / high.y;
    const double ratio_high_z = high.z / high.y;
    printf("3m: sx/sy=%.3f sz/sy=%.3f  700m: sx/sy=%.3f sz/sy=%.3f\n",
           ratio_low_x, ratio_low_z, ratio_high_x, ratio_high_z);

    const bool low_ok = std::fabs(ratio_low_x - 1.96) < 0.06 && std::fabs(ratio_low_z - 1.96) < 0.06;
    const bool high_ok = std::fabs(ratio_high_x - 1.0) < 0.03 && std::fabs(ratio_high_z - 1.0) < 0.03;
    if (!low_ok || !high_ok) {
        printf("FAIL: horizontal/vertical intensity ratio off (expected ~1.96 at 3m, ~1.0 at 700m)\n");
        return 1;
    }
    printf("PASS: horizontal gusts scaled near the ground, equal at 700m\n");
    return 0;
}
