#!/usr/bin/env python3
"""Procedural Martian Sproscape World Generator for Gazebo Harmonic.

Supports two terrain styles:
- organic (default): Continuous non-square triangulated .stl terrain mesh with valleys below
  home_z, rolling hills, asymmetric craters, tilted boulders, and non-square arena polygon.
- voxel: Fine-chunk (1.5 m) Minecraft-style stepped elevation blocks.
"""

import argparse
import math
import os
import random
import struct
import xml.etree.ElementTree as ET
from typing import Dict, List, Tuple

import yaml

HOME_LAT_DEG = 12.8231000
HOME_LON_DEG = 77.5102000
EARTH_RADIUS_M = 6378137.0

BIOME_PALETTE: List[Tuple[str, Tuple[float, float, float]]] = [
    ("rust_regolith", (0.62, 0.31, 0.19)),
    ("burnt_terracotta", (0.50, 0.24, 0.15)),
    ("ochre_sand", (0.72, 0.44, 0.25)),
    ("dark_basalt", (0.28, 0.22, 0.20)),
    ("red_sandstone", (0.68, 0.36, 0.20)),
]

NON_SQUARE_POLYGON_XY: List[Tuple[float, float]] = [
    (-18.0, -6.0),
    (18.0, -10.0),
    (21.0, 10.0),
    (2.0, 20.0),
    (-19.0, 14.0),
]


def enu_to_wgs84(
    east_m: float, north_m: float, home_lat: float = HOME_LAT_DEG, home_lon: float = HOME_LON_DEG
) -> Tuple[float, float]:
    lat = home_lat + math.degrees(north_m / EARTH_RADIUS_M)
    lon = home_lon + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(home_lat))))
    return round(lat, 7), round(lon, 7)


def point_in_polygon(x: float, y: float, poly: List[Tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def _fbm_2d(x: float, y: float, seed: int) -> float:
    o1 = math.sin(x * 0.11 + seed * 0.7) * math.cos(y * 0.11 - seed * 0.4)
    o2 = 0.55 * math.sin((x * 0.23 - y * 0.19) + seed * 1.3)
    o3 = 0.30 * math.cos((x * 0.41 + y * 0.37) - seed * 2.1)
    return (o1 + o2 + o3) / 1.85


def _organic_height(
    x: float,
    y: float,
    seed: int,
    home_z: float,
    craters: List[Tuple[float, float, float, float]],
    poly: List[Tuple[float, float]],
) -> float:
    """Continuous sloped heightfield: valleys dip below home_z down to 0m, hills & ridge rise above."""
    n = _fbm_2d(x, y, seed)
    # Valley-to-hill modulation centered around home_z
    h = home_z + n * 1.35 + 0.45 * math.sin(x * 0.13 - y * 0.09 + seed)

    # Asymmetric elliptical craters
    for cx, cy, rad, rim_h in craters:
        dx = (x - cx) * 1.15
        dy = (y - cy) * 0.88
        d = math.hypot(dx, dy)
        if d < rad:
            bowl = 1.0 - (d / rad) ** 2
            h -= 1.25 * bowl
        rim_d = d - rad
        h += rim_h * math.exp(-(rim_d * rim_d) / 3.0)

    # Smooth non-square canyon rim outside polygon boundary
    if not point_in_polygon(x, y, poly):
        # Distance to polygon centroid modulated organically
        ang = math.atan2(y, x)
        wobble = 1.0 + 0.25 * math.sin(3.0 * ang + seed)
        h += min(3.2, 1.4 * wobble)

    # Smooth flat launch apron around Home Pad (0, 0) at home_z
    d_home = math.hypot(x, y)
    blend = max(0.0, min(1.0, (d_home - 2.3) / 3.0))
    h = home_z * (1.0 - blend) + h * blend
    return max(0.05, min(home_z + 3.4, h))


def _write_binary_stl(path: str, verts: List[List[Tuple[float, float, float]]]) -> int:
    """Write a triangulated grid of (x, y, z) vertices to binary STL."""
    rows = len(verts)
    cols = len(verts[0])
    tris: List[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]] = []

    def add_tri(a: Tuple[float, float, float], b: Tuple[float, float, float], c: Tuple[float, float, float]) -> None:
        tris.append((a, b, c))

    for r in range(rows - 1):
        for c in range(cols - 1):
            v00 = verts[r][c]
            v10 = verts[r + 1][c]
            v01 = verts[r][c + 1]
            v11 = verts[r + 1][c + 1]
            # CCW winding viewed from +Z so normals point upward
            add_tri(v00, v11, v10)
            add_tri(v00, v01, v11)

    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(b"ISDC 2027 Organic Martian Sproscape Mesh".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
            nx = uy * vz - uz * vy
            ny = uz * vx - ux * vz
            nz = ux * vy - uy * vx
            nl = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
            f.write(struct.pack(
                "<12fH",
                nx / nl, ny / nl, nz / nl,
                a[0], a[1], a[2],
                b[0], b[1], b[2],
                c[0], c[1], c[2],
                0,
            ))
    return len(tris)


def _cone_sdf(idx: int, x: float, y: float, z_surf: float) -> str:
    return f"""    <model name="zone{idx}_orange_cone">
      <static>true</static>
      <pose>{x:.2f} {y:.2f} {z_surf + 0.115:.3f} 0 0 0</pose>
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


def _home_pad_sdf(home_z: float) -> str:
    return f"""    <model name="home_pad">
      <static>true</static>
      <pose>0 0 {home_z + 0.02:.3f} 0 0 0</pose>
      <link name="pad_link">
        <collision name="pad_col">
          <geometry><box><size>1.6 1.6 0.04</size></box></geometry>
        </collision>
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
    </model>"""


def _write_mission_yaml(
    out_yaml: str,
    seed: int,
    style: str,
    quadrants: List[Tuple[float, float, float]],
    deploy_xy: Tuple[float, float],
    polygon_xy: List[Tuple[float, float]],
) -> None:
    zone_wgs = [enu_to_wgs84(zx, zy) for zx, zy, _ in quadrants]
    deploy_lat, deploy_lon = enu_to_wgs84(deploy_xy[0], deploy_xy[1])
    flat_poly = [round(v, 2) for pt in polygon_xy for v in pt]

    mission_cfg = {
        "/**": {
            "ros__parameters": {
                "auto_execute": False,
                "require_offboard_confirmation": True,
                "fence_limit_ft": 25.0,
                "max_auto_agl_ft": 23.0,
                "altitude_warn_ft": 22.0,
                "home_lat_deg": HOME_LAT_DEG,
                "home_lon_deg": HOME_LON_DEG,
                "zone_lats_deg": [z[0] for z in zone_wgs],
                "zone_lons_deg": [z[1] for z in zone_wgs],
                "zone_target_agl_ft": [z[2] for z in quadrants],
                "deploy_lat_deg": deploy_lat,
                "deploy_lon_deg": deploy_lon,
                "deploy_hover_agl_ft": 6.5,
                "search_polygon_xy": flat_poly,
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
        yf.write(f"# Synchronized {style} Sproscape Mission (seed={seed})\n")
        yaml.safe_dump(mission_cfg, yf, sort_keys=False)


def generate_organic_world(seed: int, home_z: float, out_sdf: str, out_yaml: str) -> Dict[str, object]:
    rng = random.Random(seed)
    poly = NON_SQUARE_POLYGON_XY
    craters = [
        (rng.uniform(-11.0, -4.0), rng.uniform(2.0, 9.0), 4.2, 0.85),
        (rng.uniform(5.0, 12.0), rng.uniform(-3.0, 5.0), 3.6, 0.75),
    ]

    span = 26.0
    n_grid = 65
    step = (2.0 * span) / (n_grid - 1)
    verts: List[List[Tuple[float, float, float]]] = []
    for r in range(n_grid):
        y = -span + r * step
        row = []
        for c in range(n_grid):
            x = -span + c * step
            z = _organic_height(x, y, seed, home_z, craters, poly)
            row.append((x, y, z))
        verts.append(row)

    mesh_rel = "meshes/sproscape_terrain.stl"
    mesh_abs = os.path.join(os.path.dirname(out_sdf), mesh_rel)
    tri_count = _write_binary_stl(mesh_abs, verts)

    # Pick 3 zones & drop ring strictly inside the non-square polygon
    quadrants = [
        (11.5, 9.5, 10.0),
        (-12.5, 7.5, 15.0),
        (13.0, -3.5, 20.0),
    ]
    deploy_xy = (6.5, -6.2)

    cones_xml = "\n".join(
        _cone_sdf(i + 1, zx, zy, _organic_height(zx, zy, seed, home_z, craters, poly))
        for i, (zx, zy, _) in enumerate(quadrants)
    )
    ring_z = _organic_height(deploy_xy[0], deploy_xy[1], seed, home_z, craters, poly)

    # Scattered tilted rocks/pillars + surface pebbles for rich texture & obstacle avoidance
    rocks_xml = []
    for idx in range(75):
        rx = rng.uniform(-17.0, 18.0)
        ry = rng.uniform(-8.0, 17.0)
        if math.hypot(rx, ry) < 3.0 or any(math.hypot(rx - qx, ry - qy) < 2.4 for qx, qy, _ in quadrants) or math.hypot(rx - deploy_xy[0], ry - deploy_xy[1]) < 2.4:
            continue
        rz = _organic_height(rx, ry, seed, home_z, craters, poly)
        yaw = rng.uniform(0.0, 3.14)
        pitch = rng.uniform(-0.22, 0.22)
        roll = rng.uniform(-0.22, 0.22)
        sx = rng.uniform(0.35, 1.1)
        sy = rng.uniform(0.35, 1.1)
        sz = rng.uniform(0.25, 2.1 if idx < 10 else 0.55)
        rgb = BIOME_PALETTE[3 if idx % 3 == 0 else 4][1]
        col_tag = (
            f'<collision name="rc_{idx}"><geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry></collision>'
            if sz > 0.7 else ""
        )
        rocks_xml.append(
            f'      <link name="rock_{idx}">\n'
            f'        <pose>{rx:.2f} {ry:.2f} {rz + sz * 0.35:.2f} {roll:.2f} {pitch:.2f} {yaw:.2f}</pose>\n'
            f'        {col_tag}\n'
            f'        <visual name="rv_{idx}"><geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry>'
            f'<material><ambient>{rgb[0]*0.85:.2f} {rgb[1]*0.85:.2f} {rgb[2]*0.85:.2f} 1</ambient>'
            f'<diffuse>{rgb[0]:.2f} {rgb[1]:.2f} {rgb[2]:.2f} 1</diffuse></material></visual>\n'
            f'      </link>'
        )

    sdf_xml = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <!-- Organic Non-Square Martian Sproscape (seed={seed}, home_z={home_z:.2f}m, {tri_count} tris) -->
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

    <model name="organic_mars_terrain">
      <static>true</static>
      <link name="terrain_link">
        <collision name="terrain_col">
          <geometry><mesh><uri>{mesh_rel}</uri></mesh></geometry>
        </collision>
        <visual name="terrain_vis">
          <geometry><mesh><uri>{mesh_rel}</uri></mesh></geometry>
          <material>
            <ambient>0.55 0.28 0.17 1</ambient>
            <diffuse>0.64 0.33 0.20 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <model name="tilted_mars_rocks">
      <static>true</static>
{os.linesep.join(rocks_xml)}
    </model>

{_home_pad_sdf(home_z)}

{cones_xml}

    <model name="site4_drop_ring">
      <static>true</static>
      <pose>{deploy_xy[0]:.2f} {deploy_xy[1]:.2f} {ring_z + 0.018:.3f} 0 0 0</pose>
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
      <pose>0 0 {home_z + 0.18:.3f} 0 0 0</pose>
    </include>
  </world>
</sdf>
"""
    os.makedirs(os.path.dirname(out_sdf), exist_ok=True)
    with open(out_sdf, "w", encoding="utf-8") as sf:
        sf.write(sdf_xml)
    ET.fromstring(sdf_xml)

    _write_mission_yaml(out_yaml, seed, "organic", quadrants, deploy_xy, poly)
    return {
        "style": "organic",
        "seed": seed,
        "home_z": home_z,
        "triangles": tri_count,
        "rocks": len(rocks_xml),
        "out_sdf": out_sdf,
        "out_yaml": out_yaml,
    }


def _quantize_voxel_z(z: float, step_z: float = 0.20) -> float:
    return round(round(z / step_z) * step_z, 2)


def generate_voxel_world(
    seed: int, home_z: float, chunk_m: float, out_sdf: str, out_yaml: str
) -> Dict[str, object]:
    """Generate a fine-chunk (default 0.75 m) greedy-merged Minecraft-style Martian world."""
    rng = random.Random(seed)
    poly = NON_SQUARE_POLYGON_XY
    craters = [
        (rng.uniform(-11.0, -4.0), rng.uniform(2.0, 9.0), 4.2, 0.85),
        (rng.uniform(5.0, 12.0), rng.uniform(-3.0, 5.0), 3.6, 0.75),
    ]

    half_span = 24.0
    n_cells = max(8, int(round((2.0 * half_span) / chunk_m)))
    actual_chunk = (2.0 * half_span) / n_cells
    base_floor_z = max(0.0, home_z - 1.6)

    grid: List[List[Tuple[float, int]]] = []
    for r in range(n_cells):
        cy = -half_span + (r + 0.5) * actual_chunk
        row: List[Tuple[float, int]] = []
        for c in range(n_cells):
            cx = -half_span + (c + 0.5) * actual_chunk
            raw_z = _organic_height(cx, cy, seed, home_z, craters, poly)
            qz = _quantize_voxel_z(raw_z, 0.20)
            rel = qz - home_z
            if rel < -0.25:
                biome = 1  # valley silt
            elif rel > 0.75:
                biome = 4  # basalt ridge
            elif ((r * 7 + c * 13 + seed) % 17) == 0:
                biome = 3  # dark pebble patch
            elif ((r // 2 + c // 2) % 2) == 0:
                biome = 0  # terracotta regolith
            else:
                biome = 2  # warm ochre dust
            row.append((qz, biome))
        grid.append(row)

    # 2D greedy rectangle merging across identical (z_quant, biome) cells
    visited = [[False] * n_cells for _ in range(n_cells)]
    blocks_xml: List[str] = []
    for r in range(n_cells):
        for c in range(n_cells):
            if visited[r][c]:
                continue
            qz, biome = grid[r][c]
            w = 1
            while c + w < n_cells and not visited[r][c + w] and grid[r][c + w] == (qz, biome):
                w += 1
            h = 1
            while r + h < n_cells:
                if all(not visited[r + h][c + k] and grid[r + h][c + k] == (qz, biome) for k in range(w)):
                    h += 1
                else:
                    break
            for rr in range(r, r + h):
                for cc in range(c, c + w):
                    visited[rr][cc] = True

            sx = w * actual_chunk
            sy = h * actual_chunk
            sz = max(0.20, qz - base_floor_z)
            cx = -half_span + (c + w * 0.5) * actual_chunk
            cy = -half_span + (r + h * 0.5) * actual_chunk
            cz = base_floor_z + sz * 0.5
            rgb = BIOME_PALETTE[biome][1]
            idx = len(blocks_xml)
            blocks_xml.append(
                f'        <collision name="vc_{idx}"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>'
                f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>\n'
                f'        <visual name="vv_{idx}"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>'
                f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
                f'<material><ambient>{rgb[0]*0.88:.2f} {rgb[1]*0.88:.2f} {rgb[2]*0.88:.2f} 1</ambient>'
                f'<diffuse>{rgb[0]:.2f} {rgb[1]:.2f} {rgb[2]:.2f} 1</diffuse></material></visual>'
            )

    quadrants = [
        (11.5, 9.5, 10.0),
        (-12.5, 7.5, 15.0),
        (13.0, -3.5, 20.0),
    ]
    deploy_xy = (6.5, -6.2)
    cones_xml = "\n".join(
        _cone_sdf(i + 1, zx, zy, _quantize_voxel_z(_organic_height(zx, zy, seed, home_z, craters, poly), 0.20))
        for i, (zx, zy, _) in enumerate(quadrants)
    )
    ring_z = _quantize_voxel_z(_organic_height(deploy_xy[0], deploy_xy[1], seed, home_z, craters, poly), 0.20)
    pad_z = _quantize_voxel_z(home_z, 0.20)

    sdf_xml = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <!-- Fine-Chunk Greedy-Merged Voxel Sproscape (seed={seed}, chunk={actual_chunk:.2f}m, home_z={pad_z:.2f}m, blocks={len(blocks_xml)}) -->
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

    <model name="minecraft_voxel_terrain">
      <static>true</static>
      <link name="terrain_link">
{os.linesep.join(blocks_xml)}
      </link>
    </model>

{_home_pad_sdf(pad_z)}

{cones_xml}

    <model name="site4_drop_ring">
      <static>true</static>
      <pose>{deploy_xy[0]:.2f} {deploy_xy[1]:.2f} {ring_z + 0.018:.3f} 0 0 0</pose>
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
      <pose>0 0 {pad_z + 0.18:.3f} 0 0 0</pose>
    </include>
  </world>
</sdf>
"""
    os.makedirs(os.path.dirname(out_sdf), exist_ok=True)
    with open(out_sdf, "w", encoding="utf-8") as sf:
        sf.write(sdf_xml)
    ET.fromstring(sdf_xml)

    _write_mission_yaml(out_yaml, seed, "voxel", quadrants, deploy_xy, poly)
    return {
        "style": "voxel",
        "seed": seed,
        "home_z": pad_z,
        "chunk_m": round(actual_chunk, 2),
        "blocks": len(blocks_xml),
        "out_sdf": out_sdf,
        "out_yaml": out_yaml,
    }


def main() -> None:
    worlds_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "worlds")
    configs_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))),
        "configs",
    )
    parser = argparse.ArgumentParser(description="Generate Martian Sproscape Gazebo world & mission YAML")
    parser.add_argument("--style", choices=["organic", "voxel"], default="organic")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--home-z", type=float, default=1.5, help="Non-zero launchpad elevation (m)")
    parser.add_argument("--chunk-size", type=float, default=0.75, help="Voxel chunk size in meters (voxel style)")
    parser.add_argument("--out-sdf", default="")
    parser.add_argument("--out-yaml", default="")
    args = parser.parse_args()

    if args.style == "voxel":
        out_sdf = args.out_sdf or os.path.join(worlds_dir, "sproscape_minecraft.sdf")
        out_yaml = args.out_yaml or os.path.join(configs_dir, "isdc_minecraft_mission.yaml")
        info = generate_voxel_world(args.seed, args.home_z, args.chunk_size, out_sdf, out_yaml)
        print(
            f"Generated voxel Sproscape seed={info['seed']} home_z={info['home_z']}m: "
            f"chunk={info['chunk_m']}m, {info['blocks']} merged blocks -> {info['out_sdf']}"
        )
    else:
        out_sdf = args.out_sdf or os.path.join(worlds_dir, "sproscape_organic.sdf")
        out_yaml = args.out_yaml or os.path.join(configs_dir, "isdc_organic_mission.yaml")
        info = generate_organic_world(args.seed, args.home_z, out_sdf, out_yaml)
        print(
            f"Generated {info['style']} Sproscape seed={info['seed']} home_z={info['home_z']}m: "
            f"{info['triangles']} mesh tris, {info['rocks']} tilted rocks -> {info['out_sdf']}"
        )


if __name__ == "__main__":
    main()
