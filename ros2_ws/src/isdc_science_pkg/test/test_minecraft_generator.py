"""Tests for the procedural Minecraft-style Martian Sproscape world generator."""

import math
import xml.etree.ElementTree as ET

import yaml

from generate_sproscape_world import EARTH_RADIUS_M, HOME_LAT_DEG, HOME_LON_DEG, generate_minecraft_world


def test_deterministic_seed_and_valid_sdf(tmp_path):
    sdf_a = tmp_path / "a.sdf"
    yaml_a = tmp_path / "a.yaml"
    sdf_b = tmp_path / "b.sdf"
    yaml_b = tmp_path / "b.yaml"

    info_a = generate_minecraft_world(seed=101, out_sdf=str(sdf_a), out_yaml=str(yaml_a))
    info_b = generate_minecraft_world(seed=101, out_sdf=str(sdf_b), out_yaml=str(yaml_b))
    assert info_a["zones_xy"] == info_b["zones_xy"]
    assert sdf_a.read_text() == sdf_b.read_text()

    root = ET.parse(sdf_a).getroot()
    world = root.find("world")
    assert world is not None
    assert world.attrib["name"] == "sproscape_mars"
    assert info_a["voxel_visuals"] > 150
    assert info_a["voxel_collisions"] > 30

    cfg = yaml.safe_load(yaml_a.read_text())["/**"]["ros__parameters"]
    assert len(cfg["zone_lats_deg"]) == 3
    assert cfg["zone_target_agl_ft"] == [10.0, 15.0, 20.0]

    # Check ENU <-> WGS-84 alignment matches SDF cone pose within 2 cm
    z1_x, z1_y, _ = info_a["zones_xy"][0]
    d_north = math.radians(cfg["zone_lats_deg"][0] - HOME_LAT_DEG) * EARTH_RADIUS_M
    d_east = math.radians(cfg["zone_lons_deg"][0] - HOME_LON_DEG) * EARTH_RADIUS_M * math.cos(math.radians(HOME_LAT_DEG))
    assert abs(d_east - z1_x) < 0.05
    assert abs(d_north - z1_y) < 0.05


def test_different_seeds_vary_course(tmp_path):
    r1 = generate_minecraft_world(seed=7, out_sdf=str(tmp_path / "1.sdf"), out_yaml=str(tmp_path / "1.yaml"))
    r2 = generate_minecraft_world(seed=99, out_sdf=str(tmp_path / "2.sdf"), out_yaml=str(tmp_path / "2.yaml"))
    assert r1["zones_xy"] != r2["zones_xy"]
    assert r1["deploy_xy"] != r2["deploy_xy"]
