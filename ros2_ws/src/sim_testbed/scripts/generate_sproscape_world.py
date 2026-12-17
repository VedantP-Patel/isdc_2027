#!/usr/bin/env python3
"""Procedural Minecraft-Style Voxel Martian Sproscape Generator for Gazebo Harmonic.

Generates a single-model voxel landscape (textured biome surface tiles, stepped sandstone mesas,
basalt pillars, and crater rim blocks) plus synchronized WGS-84 waypoints YAML for ISDC 2027.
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


def enu_to_wgs84(east_m: float, north_m: float, home_lat: float = HOME_LAT_DEG, home_lon: float = HOME_LON_DEG) -> Tuple[float, float]:
    lat = home_lat + math.degrees(north_m / EARTH_RADIUS_M)
    lon = home_lon + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(home_lat))))
    return round(lat, 7), round(lon, 7)


def _value_noise_2d(x: float, y: float, seed: int) -> float:
    """Deterministic coarse biome noise without external dependencies."""
    return (
        math.sin(x * 0.13 + seed * 0.7) * math.cos(y * 0.13 - seed * 0.4)
        + 0.5 * math.sin((x + y) * 0.27 + seed * 1.3)
    ) / 1.5


def _box_visual(name: str, x: float, y: float, z: float, sx: float, sy: float, sz: float, rgb: Tuple[float, float, float]) -> str:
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
    grid_half_span_m: int = 27,
    tile_size_m: float = 3.0,
) -> Dict[str, object]:
    """Generate a valid Gazebo Harmonic voxel SDF world and synchronized ROS 2 mission YAML."""
    rng = random.Random(seed)

    # Pick 3 Science Zones + Site 4 Crater Ring in distinct quadrants with safe clearance from home
    quadrants = [
        (rng.uniform(8.0, 18.0), rng.uniform(8.0, 18.0), 10.0),
        (rng.uniform(-20.0, -9.0), rng.uniform(9.0, 20.0), 15.0),
        (rng.uniform(11.0, 21.0), rng.uniform(-5.0, 6.0), 20.0),
    ]
    deploy_xy = (rng.uniform(8.0, 17.0), rng.uniform(-18.0, -8.0))

    protected_pts: List[Tuple[float, float, float]] = [(0.0, 0.0, 5.0)]
    for zx, zy, _ in quadrants:
        protected_pts.append((zx, zy, 3.2))
    protected_pts.append((deploy_xy[0], deploy_xy[1], 3.5))

    def min_clear_dist(x: float, y: float) -> float:
        return min(math.hypot(x - px, y - py) - r for px, py, r in protected_pts)

    visuals: List[str] = []
    collisions: List[str] = []
    blk_idx = 0

    coords = [i * tile_size_m for i in range(-int(grid_half_span_m // tile_size_m), int(grid_half_span_m // tile_size_m) + 1)]
    for gx in coords:
        for gy in coords:
            if abs(gx) < 2.0 and abs(gy) < 2.0:
                continue  # Leave Home Pad clean at origin
            nval = _value_noise_2d(gx, gy, seed)
            checker = (int(round(gx / tile_size_m)) + int(round(gy / tile_size_m))) & 1
            if nval > 0.35:
                rgb = BIOME_PALETTE[2][1] if checker else BIOME_PALETTE[4][1]
            elif nval < -0.35:
                rgb = BIOME_PALETTE[3][1] if checker else BIOME_PALETTE[1][1]
            else:
                rgb = BIOME_PALETTE[0][1] if checker else BIOME_PALETTE[1][1]

            # Slight RGB jitter per block for classic Minecraft surface variation
            jitter = rng.uniform(-0.03, 0.03)
            tile_rgb = tuple(max(0.08, min(0.95, c + jitter)) for c in rgb)
            visuals.append(_box_visual(f"tile_{blk_idx}", gx, gy, 0.008, tile_size_m * 0.98, tile_size_m * 0.98, 0.016, tile_rgb))
            blk_idx += 1

            clear = min_clear_dist(gx, gy)
            # Outer perimeter Canyon Wall (2m..4m voxel cliffs along arena border)
            is_border = abs(gx) >= grid_half_span_m - 1.5 or abs(gy) >= grid_half_span_m - 1.5
            if is_border:
                layers = rng.choice((1, 2, 3))
                for layer in range(layers):
                    h = 1.4
                    z_c = 0.7 + layer * h
                    w = tile_size_m * (0.96 - layer * 0.06)
                    visuals.append(_box_visual(f"cliff_{blk_idx}_{layer}", gx, gy, z_c, w, w, h, BIOME_PALETTE[1 + (layer % 2)][1]))
                    collisions.append(_box_collision(f"cliff_col_{blk_idx}_{layer}", gx, gy, z_c, w, w, h))
            elif clear > 1.2:
                # Interior Minecraft stepped plateaus & basalt outcrops (< 2.6m so flight at 10-20ft clears safely)
                roll = rng.random()
                if roll < 0.14:
                    # Low 0.35m stepped sandstone plateau (safe terrain relief for downward optical flow AGL!)
                    visuals.append(_box_visual(f"step_{blk_idx}", gx, gy, 0.175, tile_size_m * 0.92, tile_size_m * 0.92, 0.35, BIOME_PALETTE[4][1]))
                    collisions.append(_box_collision(f"step_col_{blk_idx}", gx, gy, 0.175, tile_size_m * 0.92, tile_size_m * 0.92, 0.35))
                elif roll < 0.21 and clear > 3.0:
                    # 2-block-tall Minecraft basalt boulder pillar (away from waypoints)
                    visuals.append(_box_visual(f"blk1_{blk_idx}", gx, gy, 0.60, 1.5, 1.5, 1.2, BIOME_PALETTE[3][1]))
                    collisions.append(_box_collision(f"blk1_col_{blk_idx}", gx, gy, 0.60, 1.5, 1.5, 1.2))
                    if rng.random() < 0.55:
                        visuals.append(_box_visual(f"blk2_{blk_idx}", gx, gy, 1.60, 1.1, 1.1, 0.8, BIOME_PALETTE[2][1]))
                        collisions.append(_box_collision(f"blk2_col_{blk_idx}", gx, gy, 1.60, 1.1, 1.1, 0.8))

    cone_models = []
    for idx, (zx, zy, _) in enumerate(quadrants, start=1):
        cone_models.append(
            f"""    <model name="zone{idx}_orange_cone">
      <static>true</static>
      <pose>{zx:.2f} {zy:.2f} 0.115 0 0 0</pose>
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
  <!-- Procedural Minecraft-Style Martian Sproscape (seed={seed}) -->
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
      <pose>{deploy_xy[0]:.2f} {deploy_xy[1]:.2f} 0.025 0 0 0</pose>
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

    # Validate XML structure before finishing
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
        yf.write(f"# Synchronized Minecraft Sproscape Mission (seed={seed})\n")
        yaml.safe_dump(mission_cfg, yf, sort_keys=False)

    return {
        "seed": seed,
        "out_sdf": out_sdf,
        "out_yaml": out_yaml,
        "voxel_visuals": len(visuals),
        "voxel_collisions": len(collisions),
        "zones_xy": quadrants,
        "deploy_xy": deploy_xy,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate Minecraft-style Martian Sproscape SDF & YAML")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic random seed")
    parser.add_argument(
        "--out-sdf",
        default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "worlds", "sproscape_minecraft.sdf"),
    )
    parser.add_argument(
        "--out-yaml",
        default=os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))), "configs", "isdc_minecraft_mission.yaml"),
    )
    args = parser.parse_args()
    info = generate_minecraft_world(seed=args.seed, out_sdf=args.out_sdf, out_yaml=args.out_yaml)
    print(
        f"Generated Minecraft Sproscape seed={info['seed']}: "
        f"{info['voxel_visuals']} visuals, {info['voxel_collisions']} collisions -> {info['out_sdf']}"
    )


if __name__ == "__main__":
    main()
