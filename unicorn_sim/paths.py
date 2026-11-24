"""Where unicorn-sim (repo `sim`) finds its assets and the racing stack. No machine-specific path is hard-coded.

Assets (the car and sensor USDs, the Mid-360 scan pattern, the hall twin USD, textures, object assets; archive
``sim-assets-<version>.tar.zst``):
  1. ``$RACING_SIM_ASSETS`` if set,
  2. else ``assets:`` in ``$XDG_CONFIG_HOME/racing-sim/config.yaml`` (``~/.config/racing-sim/config.yaml``;
     ``scripts/fetch_assets.sh`` writes it),
  3. else ``~/.local/share/racing-sim/assets``.
The racing stack (a built checkout of ``unicorn-racing/racestack``): ``$RACESTACK`` (old name ``$UNICORN_RS`` also read) or
``racestack:`` in the same config file.
"""
from __future__ import annotations

import os

PACKAGE_DIR = os.path.dirname(os.path.abspath(__file__))
PARAMS_DIR = os.path.join(PACKAGE_DIR, "params")
ASSETS_VERSION = "0.1.1-beta"
DEFAULT_ASSETS = os.path.expanduser("~/.local/share/racing-sim/assets")


def config_file() -> str:
    base = os.environ.get("XDG_CONFIG_HOME") or os.path.expanduser("~/.config")
    return os.path.join(base, "racing-sim", "config.yaml")


def _config() -> dict:
    p = config_file()
    if not os.path.isfile(p):
        return {}
    out = {}
    with open(p) as f:              # "key: value" lines only (no yaml dependency before Kit starts)
        for line in f:
            line = line.split("#", 1)[0].strip()
            if ":" in line:
                k, v = line.split(":", 1)
                out[k.strip()] = os.path.expanduser(v.strip().strip("'\""))
    return out


def assets_root() -> str:
    return os.environ.get("RACING_SIM_ASSETS") or _config().get("assets") or DEFAULT_ASSETS


def racestack() -> str:
    return os.environ.get("RACESTACK") or os.environ.get("UNICORN_RS") or _config().get("racestack") or ""


def hall_usd(name: str = "hall_v2") -> str:
    return os.path.join(assets_root(), name, f"{name}_flat.usda")


def hall_layout_json(name: str = "hall_v2") -> str:
    return os.path.join(assets_root(), name, f"{name}_layout.json")


def hall_raycast_npz(name: str = "hall_v2") -> str:
    return os.path.join(assets_root(), name, f"{name}_flat_raycast.npz")


def car_dir() -> str:
    """Car assets: ``car/vehicles/UNICORN/UNICORN_5.usd`` references ``car/chassis/SRX/SRC_dw.usd`` and ``car/devices/...``."""
    return os.path.join(assets_root(), "car")


def car_usd(name: str = "UNICORN_5") -> str:
    """``UNICORN_5`` (SRC_dw chassis + sensor visuals) or ``SRC_simple`` (the light slider chassis, no sensor visuals)."""
    if name == "SRC_simple":
        return os.path.join(car_dir(), "chassis", "SRX", "SRC_simple.usd")
    return os.path.join(car_dir(), "vehicles", "UNICORN", f"{name}.usd")


def mid360_pattern_csv() -> str:
    """Recorded Livox Mid-360 scan pattern (one row per ray: time, azimuth, zenith)."""
    return os.path.join(car_dir(), "devices", "mid360", "patterns", "mid360-real-centr.csv")


def params_file(name: str = "vehicle_params_v2.yaml") -> str:
    return os.path.join(PARAMS_DIR, name)


def require(path: str, what: str) -> str:
    if not os.path.exists(path):
        raise FileNotFoundError(
            f"{what} not found: {path}\n  assets root = {assets_root()} (RACING_SIM_ASSETS or {config_file()}).\n"
            "  Get the assets with: racing-sim fetch-assets <folder with sim-assets-*.tar.zst>")
    return path
