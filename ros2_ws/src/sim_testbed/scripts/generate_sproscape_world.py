#!/usr/bin/env python3
"""Procedural Fine-Chunk Minecraft-Style Voxel Martian Sproscape Generator for Gazebo Harmonic.

Generates a single-model undulating voxel landscape (1.5 m chunks quantized in 0.35 m
stepped elevation strata, multi-octave hills, rimmed craters, basalt boulders, surface
pebbles for downward optical flow, and elevated cone/drop-ring shelves) plus
synchronized WGS-84 mission YAML for ISDC 2027.
"""

import argparse
import math
import os
import random
import xml.etree.ElementTree as ET
from typing import Dict, List, Tuple

import yaml

HOME_LAT_DEG = 12.8231000
HOME_LON_DEG = 77.5102000
EARTH_RADIUS_M = 6378137.0

# Minecraft-style Martian biome RGBA palette (ambient/diffuse pairs)
BIOME_PALETTE: List[Tuple[str, Tuple[float, float, float]]] = [
    ("rust_regolith", (0.62, 0.31, 0.19)),
    ("burnt_terracotta", (0.50, 0.24, 0.15)),
    ("ochre_sand", (0.72, 0.44, 0.25)),
    ("dark_basalt", (0.28, 0.22, 0.20)),
    ("red_sandstone", (0.68, 0.36, 0.20)),
]


def enu_to_wgs84(
    east_m: float,
    north_m: float,
    home_lat: float = HOME_LAT_DEG,
    home_lon: float = HOME_LON_DEG,
) -> Tuple[float, float]:
    lat = home_lat + math.degrees(north_m / EARTH_RADIUS_M)
    lon = home_lon + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(home_lat))))
    return round(lat, 7), round(lon, 7)


def _fbm_2d(x: float, y: float, seed: int) -> float:
    """Multi-octave deterministic 2D terrain noise normalized near [-1, 1]."""
    o1 = math.sin(x * 0.11 + seed * 0.7) * math.cos(y * 0.11 - seed * 0.4)
    o2 = 0.55 * math.sin((x * 0.23 - y * 0.19) + seed * 1.3)
    o3 = 0.30 * math.cos((x * 0.41 + y * 0.37) - seed * 2.1)
    return (o1 + o2 + o3) / 1.85


def _raw_terrain_height(
    x: float,
    y: float,
    seed: int,
    craters: List[Tuple[float, float, float, float]],
) -> float:
    """Continuous terrain height (m) with rolling hills, crater bowls + rims, and home apron."""
    n = _fbm_2d(x, y, seed)
    # Push positive half into multi-level hills & terraces (0.0 .. ~2.6 m)
    hills = max(0.0, (n + 0.35) * 1.85)
    # Add occasional steeper stepped ridge band
    ridge = max(0.0, math.sin(x * 0.14 - y * 0.10 + seed * 0.5)) ** 2 * 1.15
    h = hills + ridge

    # Carve rimmed Martian craters
    for cx, cy, rad, rim_h in craters:
        d = math.hypot(x - cx, y - cy)
        if d < rad:
            bowl = 1.0 - (d / rad) ** 2
            h *= max(0.08, 1.0 - 0.90 * bowl)
        rim_d = d - rad
        h += rim_h * math.exp(-(rim_d * rim_d) / 3.2)

    # Keep takeoff apron around Home Pad (0, 0) flat
    d_home = math.hypot(x, y)
    home_blend = max(0.0, min(1.0, (d_home - 2.2) / 3.2))
    h *= home_blend
    return min(2.80, max(0.0, h))


def _box_visual(
    name: str,
    x: float,
    y: float,
    z: float,
    sx: float,
    sy: float,
    sz: float,
    rgb: Tuple[float, float, float],
) -> str:
    r, g, b = rgb
    ar, ag, ab = r * 0.85, g * 0.85, b * 0.85
    return (
        f'        <visual name="{name}">\n'
        f'          <pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose>\n'
        f'          <geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry>\n'
        f'          <material><ambient>{ar:.2f} {ag:.2f} {ab:.2f} 1</ambient>'
        f'<diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>\n'
        f'        </visual>'
    )


def _box_collision(name: str, x: float, y: float, z: float, sx: float, sy: float, sz: float) -> str:
    return (
        f'        <collision name="{name}">\n'
        f'          <pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose>\n'
        f'          <geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry>\n'
        f'        </collision>'
    )


def generate_minecraft_world(
    seed: int = 42,
    out_sdf: str = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "worlds", "sproscape_minecraft.sdf"),
    out_yaml: str = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))), "configs", "isdc_minecraft_mission.yaml"),
    grid_half_span_m: int = 24,
    tile_size_m: float = 1.5,
) -> Dict[str, object]:
    """Generate a fine-chunk Gazebo Harmonic voxel SDF world and synchronized ROS 2 mission YAML."""
    rng = random.Random(seed)
    step_h = 0.35

    craters = [
        (rng.uniform(-12.0, -5.0), rng.uniform(-14.0, -6.0), 4.2, 0.95),
        (rng.uniform(4.0, 11.0), rng.uniform(2.0, 9.0), 3.6, 0.85),
    ]

    # Pick 3 Science Zones + Site 4 Crater Ring inside safe interior margins
    quadrants = [
        (rng.uniform(7.5, 16.5), rng.uniform(7.5, 16.5), 10.0),
        (rng.uniform(-18.0, -8.5), rng.uniform(8.0, 17.5), 15.0),
        (rng.uniform(9.5, 18.0), rng.uniform(-4.5, 5.5), 20.0),
    ]
    deploy_xy = (rng.uniform(7.5, 15.5), rng.uniform(-16.5, -7.5))

    def quant_z(h: float) -> float:
        return round(round(h / step_h) * step_h, 2)

    # Give each science zone & drop ring a distinct quantized elevation shelf (flat 3x3 m apron around it)
    zone_forced_z = [
        quant_z(_raw_terrain_height(quadrants[0][0], quadrants[0][1], seed, craters)),
        quant_z(max(1.05, _raw_terrain_height(quadrants[1][0], quadrants[1][1], seed, craters))),
        quant_z(max(2.10, _raw_terrain_height(quadrants[2][0], quadrants[2][1], seed, craters))),
    ]
    deploy_z = quant_z(min(0.70, _raw_terrain_height(deploy_xy[0], deploy_xy[1], seed, craters)))

    site_shelves: List[Tuple[float, float, float, float]] = [
        (0.0, 0.0, 2.2, 0.0),
        (quadrants[0][0], quadrants[0][1], 1.65, zone_forced_z[0]),
        (quadrants[1][0], quadrants[1][1], 1.65, zone_forced_z[1]),
        (quadrants[2][0], quadrants[2][1], 1.65, zone_forced_z[2]),
        (deploy_xy[0], deploy_xy[1], 1.65, deploy_z),
    ]

    def cell_height(gx: float, gy: float) -> float:
        for sx, sy, sr, sz in site_shelves:
            if math.hypot(gx - sx, gy - sy) <= sr:
                return sz
        return quant_z(_raw_terrain_height(gx, gy, seed, craters))

    visuals: List[str] = []
    collisions: List[str] = []
    blk_idx = 0

    half_cells = int(round(grid_half_span_m / tile_size_m))
    coords = [round(i * tile_size_m, 2) for i in range(-half_cells, half_cells + 1)]
    border_lim = grid_half_span_m - tile_size_m * 0.75

    for gx in coords:
        for gy in coords:
            if abs(gx) < 1.6 and abs(gy) < 1.6:
                continue  # Leave Home Pad clean at origin
            is_border = abs(gx) >= border_lim or abs(gy) >= border_lim
            h_col = cell_height(gx, gy)
            if is_border:
                h_col = round(2.45 + (rng.choice((1, 2, 3)) * 0.70), 2)

            checker = (int(round(gx / tile_size_m)) + int(round(gy / tile_size_m))) & 1
            if is_border or h_col >= 2.10:
                base_rgb = BIOME_PALETTE[3][1] if checker else BIOME_PALETTE[1][1]
            elif h_col >= 1.05:
                base_rgb = BIOME_PALETTE[2][1] if checker else BIOME_PALETTE[4][1]
            elif h_col >= 0.35:
                base_rgb = BIOME_PALETTE[4][1] if checker else BIOME_PALETTE[0][1]
            else:
                base_rgb = BIOME_PALETTE[0][1] if checker else BIOME_PALETTE[1][1]

            jitter = rng.uniform(-0.03, 0.03)
            col_rgb = tuple(max(0.08, min(0.95, c + jitter)) for c in base_rgb)

            if h_col <= 0.05:
                # Flat base tile (plane handles ground collision, zero redundant collision box)
                visuals.append(_box_visual(
                    f"tile_{blk_idx}", gx, gy, 0.008,
                    tile_size_m * 0.98, tile_size_m * 0.98, 0.016, col_rgb
                ))
            else:
                # Solid merged voxel column from z=0 up to h_col
                visuals.append(_box_visual(
                    f"col_{blk_idx}", gx, gy, h_col * 0.5,
                    tile_size_m * 0.98, tile_size_m * 0.98, h_col, col_rgb
                ))
                collisions.append(_box_collision(
                    f"col_c_{blk_idx}", gx, gy, h_col * 0.5,
                    tile_size_m * 0.98, tile_size_m * 0.98, h_col
                ))
                # Scatter small non-colliding texture pebbles on top for realistic downward optical flow
                if not is_border and rng.random() < 0.22:
                    px = gx + rng.uniform(-0.35, 0.35)
                    py = gy + rng.uniform(-0.35, 0.35)
                    ps = rng.uniform(0.22, 0.42)
                    visuals.append(_box_visual(
                        f"peb_{blk_idx}", px, py, h_col + 0.03,
                        ps, ps * 0.85, 0.06, BIOME_PALETTE[3][1]
                    ))
            blk_idx += 1

    cone_models = []
    zones_with_z = []
    for idx, (zx, zy, z_alt_ft) in enumerate(quadrants, start=1):
        cz = zone_forced_z[idx - 1]
        zones_with_z.append((zx, zy, z_alt_ft, cz))
        cone_models.append(
            f"""    <model name="zone{idx}_orange_cone">
      <static>true</static>
      <pose>{zx:.2f} {zy:.2f} {cz + 0.115:.3f} 0 0 0</pose>
      <link name="cone_link">
        <visual name="base">
          <pose>0 0 -0.10 0 0 0</pose>
          <geometry><box><size>0.28 0.28 0.03</size></box></geometry>
          <material><ambient>0.95 0.38 0.02 1</ambient><diffuse>0.98 0.42 0.04 1</diffuse></material>
        </visual>
        <visual name="cone_body">
          <geometry><cylinder><radius>0.095</radius><length>0.23</length></cylinder></geometry>
          <material><ambient>0.98 0.38 0.02 1</ambient><diffuse>1.0 0.45 0.05 1</diffuse></material>
        </visual>
      </link>
    </model>"""
        )

    sdf_xml = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <!-- Procedural Fine-Chunk Minecraft-Style Martian Sproscape (seed={seed}, tile={tile_size_m}m) -->
  <world name="sproscape_mars">
    <physics name="1ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>

    <scene>
      <ambient>0.74 0.52 0.40 1</ambient>
      <background>0.78 0.50 0.36 1</background>
      <shadows>false</shadows>
    </scene>

    <light type="directional" name="mars_sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 28 0.32 -0.38 0</pose>
      <diffuse>0.98 0.90 0.80 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.38 0.28 -0.88</direction>
    </light>

    <model name="sproscape_ground">
      <static>true</static>
      <link name="ground_link">
        <collision name="ground_col">
          <geometry><plane><normal>0 0 1</normal><size>90 90</size></plane></geometry>
        </collision>
        <visual name="base_plane">
          <geometry><plane><normal>0 0 1</normal><size>90 90</size></plane></geometry>
          <material><ambient>0.52 0.26 0.16 1</ambient><diffuse>0.58 0.29 0.18 1</diffuse></material>
        </visual>
      </link>
    </model>

    <model name="minecraft_voxel_terrain">
      <static>true</static>
      <link name="voxels">
{os.linesep.join(visuals)}
{os.linesep.join(collisions)}
      </link>
    </model>

    <model name="home_pad">
      <static>true</static>
      <pose>0 0 0.02 0 0 0</pose>
      <link name="pad_link">
        <visual name="pad_vis">
          <geometry><box><size>1.4 1.4 0.04</size></box></geometry>
          <material><ambient>0.18 0.20 0.22 1</ambient><diffuse>0.22 0.25 0.28 1</diffuse></material>
        </visual>
        <visual name="pad_h_cross">
          <pose>0 0 0.022 0 0 0</pose>
          <geometry><box><size>0.12 0.55 0.005</size></box></geometry>
          <material><ambient>0.95 0.85 0.1 1</ambient><diffuse>0.95 0.85 0.1 1</diffuse></material>
        </visual>
        <visual name="pad_h_left">
          <pose>0 0.24 0.022 0 0 0</pose>
          <geometry><box><size>0.55 0.10 0.005</size></box></geometry>
          <material><ambient>0.95 0.85 0.1 1</ambient><diffuse>0.95 0.85 0.1 1</diffuse></material>
        </visual>
        <visual name="pad_h_right">
          <pose>0 -0.24 0.022 0 0 0</pose>
          <geometry><box><size>0.55 0.10 0.005</size></box></geometry>
          <material><ambient>0.95 0.85 0.1 1</ambient><diffuse>0.95 0.85 0.1 1</diffuse></material>
        </visual>
      </link>
    </model>

{os.linesep.join(cone_models)}

    <model name="site4_drop_ring">
      <static>true</static>
      <pose>{deploy_xy[0]:.2f} {deploy_xy[1]:.2f} {deploy_z + 0.018:.3f} 0 0 0</pose>
      <link name="ring_link">
        <visual name="outer_ring">
          <geometry><cylinder><radius>0.30</radius><length>0.03</length></cylinder></geometry>
          <material><ambient>0.95 0.96 0.98 1</ambient><diffuse>0.98 0.98 1.0 1</diffuse></material>
        </visual>
        <visual name="inner_crater">
          <pose>0 0 0.005 0 0 0</pose>
          <geometry><cylinder><radius>0.15</radius><length>0.032</length></cylinder></geometry>
          <material><ambient>0.25 0.14 0.10 1</ambient><diffuse>0.30 0.16 0.12 1</diffuse></material>
        </visual>
      </link>
    </model>

    <include>
      <uri>model://isdc_drone</uri>
      <pose>0 0 0.16 0 0 0</pose>
    </include>
  </world>
</sdf>
"""

    os.makedirs(os.path.dirname(out_sdf), exist_ok=True)
    with open(out_sdf, "w", encoding="utf-8") as sf:
        sf.write(sdf_xml)

    ET.fromstring(sdf_xml)

    zone_wgs = [enu_to_wgs84(zx, zy) for zx, zy, _ in quadrants]
    deploy_lat, deploy_lon = enu_to_wgs84(deploy_xy[0], deploy_xy[1])

    mission_cfg = {
        "/**": {
            "ros__parameters": {
                "auto_execute": False,
                "require_offboard_confirmation": True,
                "fence_limit_ft": 25.0,
                "max_auto_agl_ft": 23.0,
                "altitude_warn_ft": 22.0,
                "sample_alt_tolerance_ft": 1.5,
                "min_samples_per_zone": 2,
                "home_lat_deg": HOME_LAT_DEG,
                "home_lon_deg": HOME_LON_DEG,
                "zone_lats_deg": [z[0] for z in zone_wgs],
                "zone_lons_deg": [z[1] for z in zone_wgs],
                "zone_target_agl_ft": [z[2] for z in quadrants],
                "deploy_lat_deg": deploy_lat,
                "deploy_lon_deg": deploy_lon,
                "deploy_hover_agl_ft": 6.5,
                "deploy_land_to_place": False,
                "ring_align_tolerance_m": 0.12,
                "dropper_offset_x_m": 0.0,
                "dropper_offset_y_m": 0.0,
                "servo_channel": 9,
                "servo_open_pwm": 1900.0,
                "servo_close_pwm": 1100.0,
                "gcs_host": "auto",
                "gcs_mavlink_port": 14550,
                "gcs_cam1_port": 5600,
                "gcs_cam2_port": 5601,
                "evidence_dir": "/home/vedan/isdc_2027/evidence_out",
            }
        }
    }

    os.makedirs(os.path.dirname(out_yaml), exist_ok=True)
    with open(out_yaml, "w", encoding="utf-8") as yf:
        yf.write(f"# Synchronized Fine-Chunk Minecraft Sproscape Mission (seed={seed}, tile={tile_size_m}m)\n")
        yaml.safe_dump(mission_cfg, yf, sort_keys=False)

    return {
        "seed": seed,
        "tile_size_m": tile_size_m,
        "out_sdf": out_sdf,
        "out_yaml": out_yaml,
        "voxel_visuals": len(visuals),
        "voxel_collisions": len(collisions),
        "zones_xy_z": zones_with_z,
        "deploy_xy_z": (deploy_xy[0], deploy_xy[1], deploy_z),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate fine-chunk Minecraft Martian Sproscape SDF & YAML")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic random seed")
    parser.add_argument("--tile-size", type=float, default=1.5, help="Voxel block width (m)")
    parser.add_argument("--half-span", type=int, default=24, help="Arena half-span (m)")
    parser.add_argument(
        "--out-sdf",
        default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "worlds", "sproscape_minecraft.sdf"),
    )
    parser.add_argument(
        "--out-yaml",
        default=os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))), "configs", "isdc_minecraft_mission.yaml"),
    )
    args = parser.parse_args()
    info = generate_minecraft_world(
        seed=args.seed,
        out_sdf=args.out_sdf,
        out_yaml=args.out_yaml,
        grid_half_span_m=args.half_span,
        tile_size_m=args.tile_size,
    )
    print(
        f"Generated Minecraft Sproscape seed={info['seed']} tile={info['tile_size_m']}m: "
        f"{info['voxel_visuals']} visuals, {info['voxel_collisions']} collisions, "
        f"zones={info['zones_xy_z']}, drop_ring={info['deploy_xy_z']}"
    )


if __name__ == "__main__":
    main()
