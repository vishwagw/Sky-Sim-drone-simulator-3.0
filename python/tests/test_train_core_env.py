"""CLI checks for the in-process core training example (no SB3 or compiled core needed)."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "examples" / "train_core_env.py"


def _run(*args):
    return subprocess.run(
        [sys.executable, str(SCRIPT), *args],
        capture_output=True,
        text=True,
        timeout=60,
    )


def test_missing_core_library_exits_1_with_build_hint(tmp_path):
    missing = tmp_path / "libskysim_core.so"
    proc = _run("--lib", str(missing))
    output = proc.stdout + proc.stderr
    assert proc.returncode == 1, output
    assert "Core library not found" in output, output
    assert "g++ -std=c++20" in output, output


def test_help_exits_0():
    proc = _run("--help")
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "--timesteps" in proc.stdout
