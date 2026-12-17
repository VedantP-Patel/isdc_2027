"""Unit tests for ISDC 2027 post-flight science exporter and battery voltage math."""

import json
import os

import cv2
import numpy as np

from battery import BatteryMonitor
from mission_exporter import export_isdc_presentation_summary


def test_exports_html_md_json_and_vicinity_map(tmp_path):
    still_path = tmp_path / "zone1.png"
    cv2.imwrite(str(still_path), np.zeros((120, 160, 3), dtype=np.uint8))

    bookmarks = [
        {
            "label": "zone_1_10ft",
            "frame_id": 12,
            "altitude_ft": 10.1,
            "gps_lat": 12.8232081,
            "gps_lon": 77.5102921,
            "esp_temp_c": 29.4,
            "esp_pressure_hpa": 912.5,
            "esp_humidity_pct": 44.0,
            "image_path": str(still_path),
        },
        {
            "label": "zone_2_15ft",
            "frame_id": 48,
            "altitude_ft": 15.0,
            "gps_lat": 12.8232622,
            "gps_lon": 77.5100158,
            "esp_temp_c": 29.1,
            "esp_pressure_hpa": 912.0,
            "esp_humidity_pct": 45.0,
        },
    ]
    flight_log = [
        {
            "frame_id": 48,
            "timestamp": "2027-02-15T10:00:00Z",
            "altitude_ft": 15.0,
            "candidates": [
                {
                    "label": "orange_cone",
                    "conf": 0.94,
                    "gps_estimate": [12.8232622, 77.5100158],
                    "operator_status": "AUTO_CONFIRMED",
                }
            ],
        }
    ]

    res = export_isdc_presentation_summary(
        flight_log=flight_log,
        bookmarks=bookmarks,
        total_frames=200,
        max_altitude_ft=20.4,
        output_dir=str(tmp_path),
        mission_name="ISDC_Test_Flight",
    )

    assert os.path.exists(res["json_path"])
    assert os.path.exists(res["md_path"])
    assert os.path.exists(res["html_path"])
    assert os.path.exists(res["vicinity_map_path"])

    data = json.loads(open(res["json_path"], encoding="utf-8").read())
    assert data["altitude_ceiling_compliant"] is True
    assert len(data["science_mars_comparison"]) == 2
    assert data["science_mars_comparison"][0]["pressure_ratio_earth_to_mars"] > 140.0

    html_txt = open(res["html_path"], encoding="utf-8").read()
    assert "NASA Mars Reference" in html_txt
    assert "zone_1_10ft" in html_txt
    assert "PASS" in html_txt


def test_battery_monitor_lipo_4s():
    mon = BatteryMonitor(configured_cells=4)
    st_ok = mon.evaluate(voltage_v=16.0, remaining_pct=85)
    assert st_ok.cells == 4
    assert st_ok.per_cell_v == 4.0
    assert st_ok.state == "OK"

    st_rtl = mon.evaluate(voltage_v=13.7, remaining_pct=18)
    assert st_rtl.state == "RTL"

    st_disc = mon.evaluate(voltage_v=0.0, remaining_pct=None)
    assert st_disc.state == "UNKNOWN"
