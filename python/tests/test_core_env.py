"""Tests for the in-process Gymnasium environment backed by the C++ core."""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env, check_reset_seed_determinism

from skysim import core_env


class _FakeCore:
    """Minimal stand-in for the C API, used to test Python-side env logic offline."""

    def __init__(self):
        self.start = np.zeros(3)
        self.wind = np.zeros(3)
        self.attitude = np.zeros(4)
        self.t = 0
        self.armed = False
        self.destroyed = False

    def skysim_create(self):
        return 1

    def skysim_destroy(self, handle):
        self.destroyed = True

    def skysim_reset(self, handle, x, y, z):
        self.start = np.array([x, y, z], dtype=np.float64)
        self.t = 0

    def skysim_arm(self, handle, armed):
        self.armed = bool(armed)

    def skysim_set_attitude(self, handle, roll, pitch, yaw, collective):
        self.attitude = np.array([roll, pitch, yaw, collective], dtype=np.float64)

    def skysim_set_wind(self, handle, wx, wy, wz):
        self.wind = np.array([wx, wy, wz], dtype=np.float64)

    def skysim_set_turbulence(self, handle, intensity, scale_length):
        self.turbulence = float(intensity)

    def skysim_seed_turbulence(self, handle, seed):
        self.turbulence_seed = int(seed)

    def skysim_step_n(self, handle, dt, n):
        self.t += 1

    def skysim_get_obs(self, handle, buf):
        obs = np.zeros(12, dtype=np.float64)
        obs[0:3] = self.start
        obs[3:6] = self.wind
        obs[6:10] = self.attitude
        obs[10] = self.t
        for i, value in enumerate(obs):
            buf[i] = float(value)


@pytest.fixture
def fake_core(monkeypatch):
    core = _FakeCore()
    monkeypatch.setattr(core_env, "load_core", lambda path=None: core)
    return core


def _make_env():
    return core_env.SkySimCoreHoverEnv(lib_path="fake")


def test_reset_seeds_gymnasium_rng(fake_core):
    """A seeded reset must initialise Gymnasium's own RNG, not a private one."""
    env = _make_env()
    try:
        check_reset_seed_determinism(env)
    finally:
        env.close()


def test_core_env_passes_gymnasium_checker(fake_core):
    """The env must satisfy Gymnasium's full API contract."""
    env = _make_env()
    try:
        check_env(env, skip_render_check=True)
    finally:
        env.close()


def test_same_seed_repeat_gives_same_observation(fake_core):
    """Repeating reset(seed=1) must reproduce the same initial observation."""
    env = _make_env()
    try:
        first, _ = env.reset(seed=1)
        second, _ = env.reset(seed=1)
        np.testing.assert_array_equal(first, second)
    finally:
        env.close()


def test_use_after_close_raises_runtime_error(fake_core):
    """reset()/step() after close() must raise, not pass a freed handle to C++."""
    env = _make_env()
    env.reset(seed=0)
    env.close()
    env.close()  # closing twice must stay safe
    with pytest.raises(RuntimeError, match="closed"):
        env.step(np.zeros(4))
    with pytest.raises(RuntimeError, match="closed"):
        env.reset(seed=0)


@pytest.fixture(scope="session")
def compiled_core_lib(tmp_path_factory):
    """Build libskysim_core once per session; skip if no usable C++ compiler."""
    compiler = shutil.which("g++") or shutil.which("c++")
    if not compiler:
        pytest.skip("no usable C++ compiler on PATH")

    tmp_path = tmp_path_factory.mktemp("skysim-core")
    repo_root = Path(__file__).resolve().parents[2]
    library = tmp_path / "libskysim_core.so"
    command = [
        compiler,
        "-std=c++20",
        "-O3",
        "-shared",
        "-fPIC",
        "-I",
        str(repo_root / "include"),
        "-I",
        str(repo_root / "web" / "core"),
        str(repo_root / "web" / "core" / "drone_core.cpp"),
        str(repo_root / "web" / "core" / "capi.cpp"),
        "-o",
        str(library),
    ]
    result = subprocess.run(command, check=False, capture_output=True, text=True)
    if result.returncode != 0:
        detail = result.stderr.strip().splitlines()
        msg = "core build failed: " + (detail[-1] if detail else "unknown error")
        if os.environ.get("CI"):
            pytest.fail(msg)
        pytest.skip(msg)
    return library


@pytest.mark.xfail(
    strict=True,
    reason="needs #38 (DroneCore::reset leaks state)",
)
def test_check_env_against_compiled_core(compiled_core_lib):
    """check_env must pass against the real compiled core once #38 lands."""
    env = core_env.SkySimCoreHoverEnv(lib_path=str(compiled_core_lib))
    try:
        check_env(env, skip_render_check=True)
    finally:
        env.close()


def _rollout(lib_path, seed, turbulence, steps=40):
    """Hover-step from a fixed start with zero actions, in a fresh core per run."""
    env = core_env.SkySimCoreHoverEnv(lib_path=lib_path, max_wind=0.0, turbulence=turbulence)
    try:
        env.reset(seed=seed)
        # Same initial state for every run, so only seeded disturbances can differ.
        env.lib.skysim_reset(env.h, 0.0, 3.0, 0.0)
        env.lib.skysim_arm(env.h, 1)
        return np.array([env.step(np.zeros(4))[0] for _ in range(steps)])
    finally:
        env.close()


def _turbulent_trajectory(lib_path, seed, steps=200):
    """Fresh env, reset with ``seed``, then hover at zero action with no steady wind.

    The body start is forced to the same point for every seed, so any difference
    between trajectories can only come from the turbulence.
    """
    env = core_env.SkySimCoreHoverEnv(lib_path=str(lib_path), max_wind=0.0)
    try:
        env.reset(seed=seed)
        env.lib.skysim_reset(env.h, 0.0, 2.0, 0.0)
        env.lib.skysim_arm(env.h, 1)
        zero = np.zeros(4)
        return np.array([env.step(zero)[0] for _ in range(steps)])
    finally:
        env.close()


def test_turbulence_zero_and_no_wind_is_seed_independent(compiled_core_lib):
    """With turbulence=0 and no wind, the seed must not change the observations."""
    lib = str(compiled_core_lib)
    np.testing.assert_array_equal(
        _rollout(lib, seed=1, turbulence=0.0), _rollout(lib, seed=2, turbulence=0.0)
    )


def test_turbulence_changes_observations(compiled_core_lib):
    """Turning turbulence on must change the observations relative to turbulence=0."""
    lib = str(compiled_core_lib)
    assert not np.array_equal(
        _rollout(lib, seed=1, turbulence=0.0), _rollout(lib, seed=1, turbulence=0.5)
    )


def test_turbulence_follows_gymnasium_seed(compiled_core_lib):
    """Different episode seeds must give different gusts; the same seed must repeat."""
    seed1 = _turbulent_trajectory(compiled_core_lib, 1)
    seed2 = _turbulent_trajectory(compiled_core_lib, 2)
    assert not np.array_equal(seed1, seed2), (
        "seeds 1 and 2 produced identical turbulent trajectories"
    )
    np.testing.assert_array_equal(seed1, _turbulent_trajectory(compiled_core_lib, 1))
