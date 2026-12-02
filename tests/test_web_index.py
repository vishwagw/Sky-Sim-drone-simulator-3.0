# Part of SkySim — see repository LICENSE (non-commercial).
"""Regression checks for web/index.html: HiDPI pixel ratio and frame-rate-independent chase camera."""

import os
import re

PAGE = os.path.join(os.path.dirname(__file__), "..", "web", "index.html")


def _source():
    with open(PAGE, encoding="utf-8") as f:
        return f.read()


def test_renderer_uses_capped_device_pixel_ratio():
    src = _source()
    renderer_at = src.index("new THREE.WebGLRenderer(")
    m = re.search(r"renderer\.setPixelRatio\(\s*Math\.min\(\s*window\.devicePixelRatio\s*,\s*2\s*\)\s*\)", src)
    assert m, "renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2)) is never called"
    assert m.start() > renderer_at, "setPixelRatio must be called after the renderer is created"


def test_pixel_ratio_follows_dpr_changes():
    src = _source()
    m = re.search(r"function\s+resize\s*\(\s*\)\s*\{(.*?)\n\}", src, re.S)
    assert m, "function resize() is missing"
    body = m.group(1)
    ratio_at = body.find("renderer.setPixelRatio(")
    assert ratio_at != -1, "resize() does not call renderer.setPixelRatio, so the ratio is only set at load"
    assert ratio_at < body.find("renderer.setSize("), "setPixelRatio must be called in resize() before renderer.setSize"
    assert re.search(r"matchMedia\(\s*`\(resolution:\s*\$\{devicePixelRatio\}dppx\)`\s*\)", src), \
        "no matchMedia resolution query watches for DPR changes"
    assert re.search(r"addEventListener\(\s*\"change\"\s*,\s*\(\)\s*=>\s*\{\s*resize\(\);\s*watchDpr\(\);\s*\}\s*,\s*\{\s*once:\s*true\s*\}\s*\)", src), \
        "DPR change listener does not call resize() and re-arm watchDpr()"


def test_camera_smoothing_uses_frame_time():
    src = _source()
    assert re.search(r"const\s+frameDt\s*=\s*Math\.min\(\s*now\s*-\s*last\s*,\s*0\.1\s*\)\s*;", src), \
        "frame time (now - last, capped at 0.1 s) is not measured before last is updated"
    assert re.search(r"const\s+k\s*=\s*1\s*-\s*Math\.pow\(\s*1\s*-\s*0\.08\s*,\s*frameDt\s*\*\s*60\s*\)\s*;", src), \
        "camera smoothing is not frame-rate independent (fixed lerp factor 0.08 per frame)"
    assert "camera.position.lerp(camPos, k);" in src, \
        "camera does not lerp with the frame-rate-independent factor k"


if __name__ == "__main__":
    test_renderer_uses_capped_device_pixel_ratio()
    test_camera_smoothing_uses_frame_time()
    print("web/index.html regression checks passed")
