"""Generate a Gazebo world and drone model for flying SwarmNet on PX4 + Gazebo.

    python -m swarmnet.sim.gz_world out/gz            # world, model, texture, reference map

Writes, under the output directory:

  * ``models/swarmnet_terrain/``: a flat ground plane textured with SwarmNet's
    procedural terrain (fields, woods, a lake), 1 m per pixel, centred on the
    PX4 home position;
  * ``models/swarmnet_x500_down/``: PX4's x500 quadrotor with a small camera
    looking straight down (on a gimbal-like fixed mount; the bridge corrects
    for the remaining tilt);
  * ``worlds/swarmnet.sdf``: sun, terrain, physics;
  * ``reference.json``: the drone's on-board reference map - the same terrain
    seen in another season (gain, offset, per-pixel differences), as the
    swarm simulator uses, so map-matching faces real appearance changes.

Standard library only (PNG written with zlib).
"""

from __future__ import annotations

import argparse
import json
import random
import struct
import sys
import zlib
from pathlib import Path

SIZE_M = 800          # terrain is SIZE_M x SIZE_M metres
RES_M = 1.0           # metres per texture pixel
CAMERA_PX = 48        # downward camera resolution (square)
CAMERA_HFOV = 1.2     # rad: ~55 m footprint at 40 m height
LAKE = (150.0, -250.0, 330.0, -60.0)  # x0, y0, x1, y1 in metres (east, north) from the centre


def _value_noise(n: int, cell: int, rng: random.Random) -> list[list[float]]:
    g = n // cell + 2
    grid = [[rng.random() for _ in range(g)] for _ in range(g)]
    out = []
    for r in range(n):
        fr, ir = (r / cell) % 1.0, r // cell
        fr = fr * fr * (3 - 2 * fr)
        g0, g1, row = grid[ir], grid[ir + 1], []
        for c in range(n):
            fc, ic = (c / cell) % 1.0, c // cell
            fc = fc * fc * (3 - 2 * fc)
            a = g0[ic] + (g0[ic + 1] - g0[ic]) * fc
            b = g1[ic] + (g1[ic + 1] - g1[ic]) * fc
            row.append(a + (b - a) * fr)
        out.append(row)
    return out


def terrain(seed: int = 7) -> list[list[float]]:
    """Brightness 0..1, row 0 = south edge, column 0 = west edge."""
    n = int(SIZE_M / RES_M)
    rng = random.Random(seed)
    octaves = [(_value_noise(n, cell, rng), w) for cell, w in ((64, 0.5), (16, 0.3), (5, 0.2))]
    img = [[sum(o[r][c] * w for o, w in octaves) for c in range(n)] for r in range(n)]
    x0, y0, x1, y1 = LAKE
    half = SIZE_M / 2
    for r in range(n):
        y = r * RES_M - half
        for c in range(n):
            x = c * RES_M - half
            if x0 <= x <= x1 and y0 <= y <= y1:
                img[r][c] = 0.3 + 0.01 * rng.random()  # water: flat, faint ripples
    return img


def write_png(path: Path, img: list[list[float]]) -> None:
    """8-bit greyscale PNG; PNG row 0 is the *top* (north) edge."""
    path.write_bytes(png_bytes(img))


def png_bytes(img: list[list[float]]) -> bytes:
    """``img`` (row 0 = south, values 0..1) as an 8-bit greyscale PNG with north at the top."""
    h, w = len(img), len(img[0])
    rows = (bytes(min(255, max(0, int(v * 255 + 0.5))) for v in img[h - 1 - r]) for r in range(h))
    raw = b"".join(b"\0" + row for row in rows)

    def chunk(kind: bytes, data: bytes) -> bytes:
        crc = struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)
        return struct.pack(">I", len(data)) + kind + data + crc

    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))
    return png


TERRAIN_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="swarmnet_terrain">
    <static>true</static>
    <link name="ground">
      <collision name="collision">
        <geometry><plane><normal>0 0 1</normal><size>{size} {size}</size></plane></geometry>
      </collision>
      <visual name="visual">
        <geometry><plane><normal>0 0 1</normal><size>{size} {size}</size></plane></geometry>
        <material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>
          <pbr><metal>
            <albedo_map>materials/textures/terrain.png</albedo_map>
            <roughness>1.0</roughness><metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""

MODEL_SDF = """<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <model name="swarmnet_x500_down">
    <include merge="true"><uri>x500</uri></include>
    <link name="down_cam_link">
      <pose relative_to="base_link">0 0 -0.05 0 1.5708 0</pose>
      <inertial><mass>0.02</mass>
        <inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <sensor name="down_cam" type="camera">
        <camera>
          <horizontal_fov>{hfov}</horizontal_fov>
          <image><width>{px}</width><height>{px}</height><format>L8</format></image>
          <clip><near>0.1</near><far>1000</far></clip>
        </camera>
        <always_on>1</always_on>
        <update_rate>2</update_rate>
        <topic>swarmnet/down_cam</topic>
      </sensor>
    </link>
    <joint name="down_cam_joint" type="fixed">
      <parent>base_link</parent><child>down_cam_link</child>
    </joint>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>swarmnet_odom</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <odom_publish_frequency>20</odom_publish_frequency>
      <odom_topic>swarmnet/odometry</odom_topic>
      <dimensions>3</dimensions>
    </plugin>
  </model>
</sdf>
"""

MODEL_CONFIG = """<?xml version="1.0"?>
<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>
<description>{desc}</description></model>
"""

WORLD_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="swarmnet">
    <physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene><ambient>0.7 0.7 0.7 1</ambient><grid>false</grid><shadows>false</shadows></scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 100 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 0.2 -1</direction>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971</latitude_deg><longitude_deg>8.546164</longitude_deg><elevation>0</elevation>
    </spherical_coordinates>
    <include><uri>model://swarmnet_terrain</uri></include>
  </world>
</sdf>
"""


def generate(out: Path, seed: int = 7) -> dict:
    img = terrain(seed)
    tex_dir = out / "models" / "swarmnet_terrain" / "materials" / "textures"
    tex_dir.mkdir(parents=True, exist_ok=True)
    write_png(tex_dir / "terrain.png", img)
    (out / "models" / "swarmnet_terrain" / "model.sdf").write_text(TERRAIN_SDF.format(size=SIZE_M),
                                                                   encoding="utf-8")
    (out / "models" / "swarmnet_terrain" / "model.config").write_text(
        MODEL_CONFIG.format(name="swarmnet_terrain", desc="SwarmNet procedural terrain"), encoding="utf-8")
    mdir = out / "models" / "swarmnet_x500_down"
    mdir.mkdir(parents=True, exist_ok=True)
    (mdir / "model.sdf").write_text(MODEL_SDF.format(hfov=CAMERA_HFOV, px=CAMERA_PX), encoding="utf-8")
    (mdir / "model.config").write_text(MODEL_CONFIG.format(name="swarmnet_x500_down",
                                                           desc="x500 with a downward camera"),
                                       encoding="utf-8")
    (out / "worlds").mkdir(parents=True, exist_ok=True)
    (out / "worlds" / "swarmnet.sdf").write_text(WORLD_SDF, encoding="utf-8")
    season = random.Random(seed * 101 + 9)  # the reference map: another season, other light
    ref = [[round(0.85 * v + 0.08 + season.gauss(0, 0.02), 4) for v in row] for row in img]
    meta = {"origin": [-SIZE_M / 2, -SIZE_M / 2], "res_m": RES_M, "camera_px": CAMERA_PX,
            "camera_hfov": CAMERA_HFOV, "lake": LAKE, "data": ref}
    (out / "reference.json").write_text(json.dumps(meta, separators=(",", ":")), encoding="utf-8")
    return meta


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", type=Path, nargs="?", default=Path("out/gz"))
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args(argv)
    generate(a.out, a.seed)
    print(f"wrote world, models and reference map under {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

