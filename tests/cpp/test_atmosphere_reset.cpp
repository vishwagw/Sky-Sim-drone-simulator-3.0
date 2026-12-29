#include "aero/atmosphere.hpp"

#include <cstdio>
#include <vector>

namespace {

using dronesim::Atmosphere;
using dronesim::Vec3d;

// Gust sequence from a fresh Atmosphere reset with the given seed.
std::vector<Vec3d> seeded_sequence(uint64_t seed, int steps) {
    Atmosphere atm;
    atm.set_turbulence({1.0, 200.0});
    atm.reset_turbulence(seed);
    std::vector<Vec3d> out;
    out.reserve(steps);
    for (int i = 0; i < steps; ++i) {
        out.push_back(atm.sample_wind(5.0, 0.01));
    }
    return out;
}

bool same(const std::vector<Vec3d>& a, const std::vector<Vec3d>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i].x != b[i].x || a[i].y != b[i].y || a[i].z != b[i].z) return false;
    }
    return true;
}

} // namespace

int main() {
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

    // Seeded resets: different seeds must give different gusts, the same seed identical gusts.
    const auto s1 = seeded_sequence(1, 500);
    const auto s2 = seeded_sequence(2, 500);
    if (same(s1, s2)) {
        std::fprintf(stderr, "FAIL: seeds 1 and 2 produced identical sample_wind() sequences\n");
        return 1;
    }
    if (!same(s1, seeded_sequence(1, 500))) {
        std::fprintf(stderr, "FAIL: seed 1 is not reproducible across fresh instances\n");
        return 1;
    }

    std::printf("test_atmosphere_reset: OK\n");
    return 0;
}
