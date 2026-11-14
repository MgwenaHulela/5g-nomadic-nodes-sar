#!/usr/bin/env python3
"""Prepare a world and UAV model for PX4 flight (SAR_UAV=px4).

    python3 worlds/make_px4_world.py <world.sdf> <out_dir>

Writes into <out_dir> (start_full_stack.sh uses /tmp/sar_px4):
  <world>.sdf        the world WITHOUT its static `sar_uav` include (the
                     teleported x500_base at 40 m). PX4 attaches to a model by
                     name, so a static twin would feed it frozen sensors while
                     its motor commands drove the real drone (seen 13 Nov:
                     armed, never lifted). Plus Gazebo's wind (below).
  models/x500_sar/   PX4's x500 with <enable_wind> on its body, via a copy
  models/x500_base_sar/   of x500_base (PX4's own models have none, so wind
                     would pass straight through them). Spawn x500_sar as
                     `sar_uav`.
The world keeps its <world name>, so every topic stays the same.

Wind (gz-sim-wind-effects-system), from the environment:
  SAR_WIND_MS        mean speed, m/s (default 5.0 [VERIFY] against the real
                     site's climatology once upgrade 5 picks it)
  SAR_WIND_FROM_DEG  direction it blows FROM, degrees clockwise from north
                     (default 270 = westerly)
  SAR_WIND_GUST      gust amplitude as a fraction of the mean (default 0.3)
  SAR_WIND_FORCE_SCALE  Gazebo's force_approximation_scaling_factor
                     (default 0.15). The wind system pushes roughly
                     scale * mass * relative wind speed: at 1.0 a ~2 kg x500
                     in 5 m/s wind got ~10 N sideways, half its weight, and
                     tipped over at takeoff in the full stack (14 Nov). Real
                     drag 1/2 rho Cd A v^2 (rho 1.2, Cd ~1, A ~0.1 m^2) is
                     ~1.5 N at 5 m/s, i.e. a scale of ~0.15 [VERIFY].
SAR_WIND_MS=0 leaves wind out entirely.
"""
import math
import os
import re
import shutil
import sys
from pathlib import Path

PX4_MODELS = Path(os.environ.get("PX4_DIR", Path.home() / "PX4-Autopilot")) \
    / "Tools/simulation/gz/models"


def strip_static_uav(sdf):
    new, n = re.subn(r"\s*<include>\s*<name>sar_uav</name>.*?</include>", "", sdf,
                     count=1, flags=re.S)
    if n != 1:
        print("note: no static sar_uav include found (nothing to strip)")
    return new


def wind_block(ms, from_deg, gust, scale):
    # ENU world: wind blowing FROM `from_deg` (compass) moves TOWARD from+180.
    to = math.radians((from_deg + 180.0) % 360.0)
    vx, vy = ms * math.sin(to), ms * math.cos(to)          # east, north
    plugin = f"""
    <plugin filename="gz-sim-wind-effects-system" name="gz::sim::systems::WindEffects">
      <force_approximation_scaling_factor>{scale:.3f}</force_approximation_scaling_factor>
      <horizontal>
        <magnitude>
          <time_for_rise>10</time_for_rise>
          <sin><amplitude_percent>{gust:.3f}</amplitude_percent><period>12</period></sin>
          <noise type="gaussian"><mean>0</mean><stddev>{0.1 * gust:.4f}</stddev></noise>
        </magnitude>
        <direction>
          <time_for_rise>30</time_for_rise>
          <sin><amplitude>10</amplitude><period>40</period></sin>
          <noise type="gaussian"><mean>0</mean><stddev>0.03</stddev></noise>
        </direction>
      </horizontal>
      <vertical>
        <noise type="gaussian"><mean>0</mean><stddev>0.1</stddev></noise>
      </vertical>
    </plugin>
    <wind><linear_velocity>{vx:.3f} {vy:.3f} 0</linear_velocity></wind>
"""
    return plugin


def add_enable_wind(sdf):
    """<enable_wind>true</enable_wind> on the BODY (base_link) only. With it
    on the four rotor links too, Gazebo pushed each propeller separately and
    flipped the drone at takeoff in 5 m/s wind (13 Nov); wind loading on a
    quadcopter acts mainly on the airframe."""
    return re.sub(r"(<link name=\"base_link\">)", r"\1\n      <enable_wind>true</enable_wind>", sdf)


def make_models(out):
    base_src, x500_src = PX4_MODELS / "x500_base", PX4_MODELS / "x500"
    base_dst, x500_dst = out / "models/x500_base_sar", out / "models/x500_sar"
    for src, dst in ((base_src, base_dst), (x500_src, x500_dst)):
        if dst.exists():
            shutil.rmtree(dst)
        shutil.copytree(src, dst)
    b = (base_dst / "model.sdf").read_text()
    b = re.sub(r'<model name="x500_base">', '<model name="x500_base_sar">', b)
    b = add_enable_wind(b)
    (base_dst / "model.sdf").write_text(b)
    x = (x500_dst / "model.sdf").read_text()
    x = x.replace("model://x500_base</uri>", "model://x500_base_sar</uri>")
    x = re.sub(r'<model name="x500">', '<model name="x500_sar">', x)
    (x500_dst / "model.sdf").write_text(x)
    for d in (base_dst, x500_dst):
        cfg = d / "model.config"
        if cfg.exists():
            cfg.write_text(re.sub(r"<name>[^<]*</name>", f"<name>{d.name}</name>",
                                  cfg.read_text(), count=1))
    n = b.count("<enable_wind>")
    return n


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    world, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    sdf = strip_static_uav(world.read_text())
    ms = float(os.environ.get("SAR_WIND_MS", "5.0"))
    if ms > 0:
        blk = wind_block(ms, float(os.environ.get("SAR_WIND_FROM_DEG", "270")),
                         float(os.environ.get("SAR_WIND_GUST", "0.3")),
                         float(os.environ.get("SAR_WIND_FORCE_SCALE", "0.15")))
        sdf, n = re.subn(r"(</world>)", blk + r"  \1", sdf, count=1)
        assert n == 1, "no </world>"
    dst = out / world.name
    dst.write_text(sdf)
    links = make_models(out)
    print(f"px4 world -> {dst} (wind {ms:g} m/s); x500_sar with enable_wind on {links} links "
          f"-> {out / 'models'}")


if __name__ == "__main__":
    main()
