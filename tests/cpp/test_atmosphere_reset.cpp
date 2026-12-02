#include "aero/atmosphere.hpp"

#include <cstdio>

int main() {
    using dronesim::Atmosphere;

    Atmosphere reused;
    reused.set_turbulence({1.0, 200.0});
    for (int i = 0; i < 7; ++i) {
        (void)reused.sample_wind(5.0, 0.01);
    }

    reused.reset_turbulence();

    Atmosphere fresh;
    fresh.set_turbulence({1.0, 200.0});

    for (int i = 0; i < 1000; ++i) {
        const auto w_reused = reused.sample_wind(5.0, 0.01);
        const auto w_fresh  = fresh.sample_wind(5.0, 0.01);
        if (w_reused.x != w_fresh.x || w_reused.y != w_fresh.y || w_reused.z != w_fresh.z) {
            std::fprintf(
                stderr,
                "FAIL at step %d: reused=(%.17g, %.17g, %.17g) fresh=(%.17g, %.17g, %.17g)\n",
                i, w_reused.x, w_reused.y, w_reused.z, w_fresh.x, w_fresh.y, w_fresh.z);
            return 1;
        }
    }

    std::printf("test_atmosphere_reset: OK\n");
    return 0;
}