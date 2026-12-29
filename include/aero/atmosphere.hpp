#pragma once
#include "core/math_types.hpp"
#include <cstdint>

namespace dronesim {

// -------------------------------------------------------------------------
// ISA (International Standard Atmosphere) — troposphere only
// -------------------------------------------------------------------------
struct AtmosphericState {
    double pressure{101325.0};    // Pa
    double temperature{288.15};   // K
    double density{1.225};        // kg/m³
    double speed_of_sound{340.3}; // m/s
    double dynamic_viscosity{1.789e-5}; // Pa·s
};

class Atmosphere {
public:
    // ISA sea-level constants
    static constexpr double SEA_LEVEL_P   = 101325.0;  // Pa
    static constexpr double SEA_LEVEL_T   = 288.15;    // K
    static constexpr double SEA_LEVEL_RHO = 1.225;     // kg/m³
    static constexpr double LAPSE_RATE    = 0.0065;    // K/m
    static constexpr double R_SPECIFIC    = 287.058;   // J/(kg·K)
    static constexpr double GAMMA         = 1.4;
    static constexpr double G0            = 9.80665;   // m/s²

    // Custom sea-level offset (e.g. simulate high-altitude airfield)
    void set_sea_level_offset(double altitude_m) noexcept { _offset_m = altitude_m; }

    // -----------------------------------------------------------------------
    // Primary ISA query — all quantities from altitude
    // -----------------------------------------------------------------------
    [[nodiscard]] AtmosphericState at_altitude(double alt_m) const noexcept {
        alt_m += _offset_m;
        alt_m = std::max(alt_m, 0.0);

        const double T = SEA_LEVEL_T - LAPSE_RATE * alt_m;
        const double ratio = T / SEA_LEVEL_T;
        const double exp   = G0 / (R_SPECIFIC * LAPSE_RATE);

        AtmosphericState s;
        s.temperature = T;
        s.pressure    = SEA_LEVEL_P * std::pow(ratio, exp);
        s.density     = s.pressure / (R_SPECIFIC * T);
        s.speed_of_sound = std::sqrt(GAMMA * R_SPECIFIC * T);
        // Sutherland's law for dynamic viscosity
        const double S = 110.4; // Sutherland constant K
        s.dynamic_viscosity = 1.716e-5 * std::pow(T/273.15, 1.5) * (273.15+S)/(T+S);
        return s;
    }

    // -----------------------------------------------------------------------
    // Dryden continuous turbulence model (MIL-HDBK-1797)
    // Must be called every physics tick; integrates internal state with dt
    // -----------------------------------------------------------------------
    struct DrydenParams {
        // Vertical turbulence intensity σw (m/s). Below 1000 ft AGL the horizontal
        // intensities are scaled up per MIL-F-8785C (σu = σv = σw / (0.177 + 0.000823·h)^0.4,
        // h in ft), so horizontal gusts are stronger near the ground for the same setting.
        double intensity{0.1};
        // High-altitude turbulence scale length L (m), used at or above 2000 ft.
        // Default 533.4 m = 1750 ft (MIL-F-8785C). Below 1000 ft the low-altitude
        // MIL-F-8785C formulas apply; between 1000 and 2000 ft each of Lu, Lv, Lw is
        // linearly interpolated from 304.8 m (1000 ft) to this value.
        double scale_length{533.4};
    };

    void set_turbulence(DrydenParams p) noexcept { _turb = p; }
    void set_wind_global(Vec3d w)       noexcept { _wind_global = w; }

    // Put the turbulence back to its just-constructed state: filter state,
    // RNG seed and the cached second Box-Muller sample. The default seed keeps
    // the original sequence; any other seed is passed through splitmix64 so that
    // nearby seeds (1, 2, 3, ...) do not give correlated gust sequences.
    void reset_turbulence(uint64_t seed = kDefaultSeed) noexcept {
        _turb_state = {};
        _lcg_state  = (seed == kDefaultSeed) ? kDefaultSeed : splitmix64(seed);
        _spare      = 0.0;
        _has_spare  = false;
    }

    // Returns total wind vector (steady + turbulent) in world frame
    [[nodiscard]] Vec3d sample_wind(double alt_m, double dt) noexcept {
        if (_turb.intensity < 1e-9) return _wind_global;

        // Low-altitude scale lengths (MIL-F-8785C, h < 1000 ft). The formulas use
        // feet, so h is converted to ft and back; h is height above ground, clamped to
        // >= 10 ft. Between 1000 and 2000 ft the scale lengths are interpolated from the
        // 1000 ft value (304.8 m) to scale_length; at or above 2000 ft scale_length is used.
        constexpr double M_PER_FT = 0.3048;
        const double h_ft = std::max(alt_m / M_PER_FT, 10.0);
        double Lu, Lv, Lw;
        // Intensities (MIL-F-8785C): σw = intensity; below 1000 ft the horizontal
        // intensities are σu = σv = σw / (0.177 + 0.000823·h)^0.4 (h in ft).
        double sigma_u = _turb.intensity, sigma_v = sigma_u, sigma_w = sigma_u;
        if (h_ft < 1000.0) {
            Lw = h_ft * M_PER_FT;
            Lu = Lv = h_ft / std::pow(0.177 + 0.000823 * h_ft, 1.2) * M_PER_FT;
            sigma_u = sigma_v = _turb.intensity / std::pow(0.177 + 0.000823 * h_ft, 0.4);
        } else {
            const double f = std::min((h_ft - 1000.0) / 1000.0, 1.0); // 0 at 1000 ft, 1 at 2000 ft
            Lu = Lv = Lw = 1000.0 * M_PER_FT + f * (_turb.scale_length - 1000.0 * M_PER_FT);
        }

        // First-order Dryden filter: dx = -x/τ·dt + σ·√(2/τ)·n(0,1)
        // τ = L / V_ref  (use nominal 10 m/s reference)
        const double V_ref = 10.0;
        auto step = [&](double& state, double L, double sigma) -> double {
            double tau = L / V_ref;
            double decay = std::exp(-dt / tau);
            double noise = _rng_next() * sigma * std::sqrt(2.0 / tau) * std::sqrt(dt);
            state = state * decay + noise;
            return state;
        };

        // World frame is Y-up (include/core/frames.hpp): Y is vertical, Z is north.
        // Vertical gusts take the short height scale Lw and σw; north-south gusts take Lv.
        step(_turb_state.x, Lu, sigma_u);
        step(_turb_state.y, Lw, sigma_w);
        step(_turb_state.z, Lv, sigma_v);

        return _wind_global + _turb_state;
    }

    [[nodiscard]] Vec3d wind_global() const noexcept { return _wind_global; }

    [[nodiscard]] const Vec3d& turb_state() const noexcept { return _turb_state; }

private:
    double  _offset_m{0.0};
    Vec3d   _wind_global{};
    Vec3d   _turb_state{};
    DrydenParams _turb{};

    // Deterministic Gaussian noise generator (polar Box-Muller) driven by 64-bit LCG
    static constexpr uint64_t kDefaultSeed = 0xDEADBEEFCAFEBABEULL;
    uint64_t _lcg_state{kDefaultSeed};
    double   _spare{0.0};
    bool     _has_spare{false};

    static constexpr uint64_t splitmix64(uint64_t x) noexcept {
        x += 0x9E3779B97F4A7C15ULL;
        x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
        x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
        return x ^ (x >> 31);
    }

    double _uniform() noexcept {
        _lcg_state = _lcg_state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(_lcg_state >> 11) / (1ULL << 53);
    }

    // Standard Gaussian sample N(0, 1) using Marsaglia polar Box-Muller method
    double _rng_next() noexcept {
        if (_has_spare) {
            _has_spare = false;
            return _spare;
        }
        double u, v, s;
        do {
            u = 2.0 * _uniform() - 1.0;
            v = 2.0 * _uniform() - 1.0;
            s = u * u + v * v;
        } while (s >= 1.0 || s == 0.0);
        double m = std::sqrt(-2.0 * std::log(s) / s);
        _spare = v * m;
        _has_spare = true;
        return u * m;
    }
};

} // namespace dronesim
