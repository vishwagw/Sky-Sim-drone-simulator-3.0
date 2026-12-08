// Turbulence scale lengths follow MIL-F-8785C across altitude bands (issue #70).
//
//   c++ -std=c++20 -O2 -Wall -Wextra -Werror -I include tests/cpp/test_turbulence_scale_bands.cpp -o test_bands && ./test_bands
//
// The Dryden filter for the x axis is a first-order process with
//   state_{t+1} = phi * state_t + noise,   phi = exp(-dt * V_ref / L)
// so the lag-1 autocorrelation gives L = -dt * V_ref / ln(phi), with V_ref = 10 m/s.
//
// Expected scale length L (MIL-F-8785C):
//   - below 1000 ft: L ~ h (about 305 m at 1000 ft)
//   - 1000 ft .. 2000 ft: linear interpolation from 304.8 m to 533.4 m
//   - above 2000 ft: 533.4 m (1750 ft)
// So L must be continuous across 1000 ft and about 533 m at 2500 ft.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include "aero/atmosphere.hpp"

using namespace dronesim;

// Estimates the x-axis scale length at a constant altitude (m) from the lag-1
// autocorrelation of the x-axis turbulence state.
static double estimate_scale_length(double alt_m, int n) {
    Atmosphere atm;
    atm.set_wind_global({0.0, 0.0, 0.0});
    atm.set_turbulence({1.0}); // default scale_length (high-altitude value)
    const double dt = 1.0;
    const double V_ref = 10.0;
    for (int i = 0; i < 2000; ++i) (void)atm.sample_wind(alt_m, dt);

    double num = 0.0, den = 0.0;
    double prev = atm.sample_wind(alt_m, dt).x;
    for (int i = 0; i < n; ++i) {
        const double cur = atm.sample_wind(alt_m, dt).x;
        num += prev * cur;
        den += prev * prev;
        prev = cur;
    }
    const double phi = num / den;
    return -dt * V_ref / std::log(phi);
}

int main() {
    const int n = 2000000;
    const double ft = 0.3048;
    const double L_1000ft = 1000.0 * ft;      // 304.8 m
    const double L_high = 1750.0 * ft;        // 533.4 m

    const double L_999 = estimate_scale_length(999.0 * ft, n);
    const double L_1001 = estimate_scale_length(1001.0 * ft, n);
    const double L_2500 = estimate_scale_length(2500.0 * ft, n);
    printf("L: 999ft=%.1f m  1001ft=%.1f m  2500ft=%.1f m\n", L_999, L_1001, L_2500);

    const bool ok_999 = std::fabs(L_999 - L_1000ft) / L_1000ft < 0.05;
    const bool ok_1001 = std::fabs(L_1001 - L_1000ft) / L_1000ft < 0.05;
    const bool ok_2500 = std::fabs(L_2500 - L_high) / L_high < 0.05;
    if (!ok_999 || !ok_1001) {
        printf("FAIL: scale length jump at 1000 ft: 999 ft=%.1f m, 1001 ft=%.1f m (expected %.1f m)\n",
               L_999, L_1001, L_1000ft);
        return 1;
    }
    if (!ok_2500) {
        printf("FAIL: scale length at 2500 ft=%.1f m (expected %.1f m)\n", L_2500, L_high);
        return 1;
    }
    printf("PASS: scale length continuous at 1000 ft and %.1f m above 2000 ft\n", L_high);
    return 0;
}
