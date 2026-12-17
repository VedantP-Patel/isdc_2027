"""ISDC 2027 Post-Flight Science & Evidence Exporter (JSON + Markdown + HTML + 50m Vicinity PNG)."""

import html
import json
import math
import os
from typing import Any, Dict, List, Optional

import cv2
import numpy as np

MARS_ATMOSPHERE_BASELINE: Dict[str, Any] = {
    "surface_pressure_hpa_mean": 6.1,
    "mean_temperature_c": -63.0,
    "air_density_kg_m3_mean": 0.020,
    "gravity_m_s2": 3.721,
    "composition": "95.3% CO2, 2.6% N2, 1.9% Ar",
}


def compute_dew_point_c(temp_c: float, rh_pct: float) -> float:
    rh = max(1.0, min(100.0, float(rh_pct)))
    gamma = math.log(rh / 100.0) + (17.625 * float(temp_c)) / (243.04 + float(temp_c))
    return (243.04 * gamma) / (17.625 - gamma)


def compute_air_density_kg_m3(temp_c: float, pressure_hpa: float) -> float:
    return (max(10.0, float(pressure_hpa) * 100.0)) / (287.05 * max(50.0, float(temp_c) + 273.15))


def build_mars_comparison_rows(bookmarks: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    rows: List[Dict[str, Any]] = []
    for bm in bookmarks:
        t_c = bm.get("esp_temp_c")
        p_hpa = bm.get("esp_pressure_hpa")
        if t_c is None or p_hpa is None:
            continue
        rh = bm.get("esp_humidity_pct", 40.0)
        rho = compute_air_density_kg_m3(float(t_c), float(p_hpa))
        dew = compute_dew_point_c(float(t_c), float(rh))
        rows.append({
            "bookmark": bm.get("label", "zone"),
            "altitude_ft": round(float(bm.get("altitude_ft", 0.0)), 2),
            "gps_wgs84": [bm.get("gps_lat"), bm.get("gps_lon")],
            "earth_temp_c": round(float(t_c), 2),
            "earth_pressure_hpa": round(float(p_hpa), 2),
            "earth_humidity_pct": round(float(rh), 1),
            "earth_dew_point_c": round(dew, 2),
            "earth_air_density_kg_m3": round(rho, 4),
            "pressure_ratio_earth_to_mars": round(float(p_hpa) / MARS_ATMOSPHERE_BASELINE["surface_pressure_hpa_mean"], 1),
            "density_ratio_earth_to_mars": round(rho / MARS_ATMOSPHERE_BASELINE["air_density_kg_m3_mean"], 1),
        })
    return rows


def render_vicinity_map(
    confirmed_targets: List[Dict[str, Any]],
    origin_lat: float,
    origin_lon: float,
    out_path: str,
    radius_m: float = 50.0,
) -> Optional[str]:
    """Render a clean 640x640 top-down 50m vicinity radar PNG with plotted targets."""
    size = 640
    img = np.full((size, size, 3), (24, 28, 36), dtype=np.uint8)
    cx, cy = size // 2, size // 2
    px_per_m = (size * 0.44) / max(5.0, radius_m)

    for ring_m in (10, 20, 30, 40, 50):
        r = int(ring_m * px_per_m)
        cv2.circle(img, (cx, cy), r, (55, 65, 82), 1)
        cv2.putText(img, f"{ring_m}m", (cx + 4, cy - r + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (130, 145, 165), 1)
    cv2.line(img, (0, cy), (size, cy), (45, 52, 66), 1)
    cv2.line(img, (cx, 0), (cx, size), (45, 52, 66), 1)
    cv2.drawMarker(img, (cx, cy), (0, 220, 160), cv2.MARKER_TRIANGLE_UP, 14, 2)
    cv2.putText(img, f"HOME ({origin_lat:.5f}, {origin_lon:.5f})", (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 235, 245), 1)

    cos_lat = math.cos(math.radians(origin_lat))
    for t in confirmed_targets:
        gps = t.get("gps_wgs84")
        if not gps or gps[0] is None or gps[1] is None:
            continue
        dx_m = math.radians(float(gps[1]) - origin_lon) * 6378137.0 * cos_lat
        dy_m = math.radians(float(gps[0]) - origin_lat) * 6378137.0
        px = int(cx + dx_m * px_per_m)
        py = int(cy - dy_m * px_per_m)
        if 8 <= px < size - 8 and 8 <= py < size - 8:
            color = (0, 140, 255) if "cone" in str(t.get("label", "")).lower() else (255, 210, 60)
            cv2.circle(img, (px, py), 8, color, -1)
            cv2.putText(img, str(t.get("label", "target")), (px + 10, py + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (240, 240, 240), 1)

    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    if cv2.imwrite(out_path, img):
        return out_path
    return None


def _render_html_report(summary: Dict[str, Any], html_path: str) -> None:
    ceiling_pass = summary["altitude_ceiling_compliant"]
    badge_bg = "#136f45" if ceiling_pass else "#991b1b"
    badge_txt = "PASS (&le; 25.0 ft AGL)" if ceiling_pass else "CEILING EXCEEDED (> 25.0 ft)"

    mars_rows_html = []
    for r in summary["science_mars_comparison"]:
        gps = r["gps_wgs84"]
        gps_str = f"{gps[0]:.6f}, {gps[1]:.6f}" if gps[0] is not None else "N/A"
        mars_rows_html.append(
            f"<tr><td>{html.escape(str(r['bookmark']))}</td><td>{r['altitude_ft']} ft</td>"
            f"<td>{html.escape(gps_str)}</td><td>{r['earth_temp_c']} &deg;C</td>"
            f"<td>{r['earth_pressure_hpa']} hPa</td><td>{r['earth_humidity_pct']}%</td>"
            f"<td>{r['earth_dew_point_c']} &deg;C</td><td>{r['earth_air_density_kg_m3']}</td>"
            f"<td>{r['pressure_ratio_earth_to_mars']}x / {r['density_ratio_earth_to_mars']}x</td></tr>"
        )
    if not mars_rows_html:
        mars_rows_html.append('<tr><td colspan="9"><em>No valid BME280 readings recorded.</em></td></tr>')

    stills_html = []
    for bm in summary["bookmarks"]:
        img_path = bm.get("image_path") or ""
        rel_src = os.path.basename(img_path) if img_path else ""
        if img_path and os.path.exists(img_path):
            stills_html.append(
                f'<div class="card"><img src="{html.escape(img_path)}" alt="{html.escape(str(bm.get("label")))}">'
                f'<div class="cap"><strong>{html.escape(str(bm.get("label")))}</strong> | Alt {bm.get("altitude_ft", 0)} ft | {html.escape(rel_src)}</div></div>'
            )

    doc = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<title>{html.escape(summary["mission_name"])} - ISDC 2027 Evidence Report</title>
<style>
body{{font-family:system-ui,-apple-system,sans-serif;background:#0d1117;color:#e6edf3;margin:28px auto;max-width:1120px;line-height:1.5}}
.badge{{display:inline-block;padding:4px 12px;border-radius:99px;background:{badge_bg};color:#fff;font-weight:700}}
table{{width:100%;border-collapse:collapse;margin:14px 0 24px}}
th,td{{border:1px solid #30363d;padding:8px 10px;text-align:left;font-size:14px}}
th{{background:#161b22;color:#79c0ff}}
.grid{{display:grid;grid-template-columns:repeat(auto-fill,minmax(260px,1fr));gap:14px}}
.card{{background:#161b22;border:1px solid #30363d;border-radius:8px;overflow:hidden}}
.card img{{width:100%;height:180px;object-fit:cover;display:block}}
.cap{{padding:8px 10px;font-size:13px;color:#8b949e}}
</style></head><body>
<h1>{html.escape(summary["mission_name"])} &mdash; 15-Min ISDC 2027 Science Report</h1>
<p><span class="badge">{badge_txt}</span> &nbsp; Max Altitude: <strong>{summary["max_altitude_ft"]} ft AGL</strong> &nbsp;|&nbsp;
Bookmarks: <strong>{summary["bookmarks_count"]}</strong> &nbsp;|&nbsp;
Confirmed Targets: <strong>{summary["confirmed_targets_count"]}</strong></p>

<h2>1. Earth Atmosphere vs. NASA Mars Baseline</h2>
<p>NASA Mars Reference: <strong>{MARS_ATMOSPHERE_BASELINE['surface_pressure_hpa_mean']} hPa</strong>,
<strong>{MARS_ATMOSPHERE_BASELINE['mean_temperature_c']} &deg;C</strong>,
<strong>{MARS_ATMOSPHERE_BASELINE['air_density_kg_m3_mean']} kg/m&sup3;</strong> ({html.escape(MARS_ATMOSPHERE_BASELINE['composition'])}).</p>
<table><thead><tr><th>Zone / Event</th><th>AGL</th><th>GPS (WGS-84)</th><th>Temp</th><th>Pressure</th><th>RH</th><th>Dew Point</th><th>Density (kg/m&sup3;)</th><th>Earth / Mars (P / &rho;)</th></tr></thead>
<tbody>{"".join(mars_rows_html)}</tbody></table>

<h2>2. High-Resolution Onboard Evidence Stills</h2>
<div class="grid">{"".join(stills_html) if stills_html else "<p><em>No still images attached.</em></p>"}</div>
</body></html>
"""
    with open(html_path, "w", encoding="utf-8") as hf:
        hf.write(doc)


def export_isdc_presentation_summary(
    flight_log: List[Dict[str, Any]],
    bookmarks: List[Dict[str, Any]],
    total_frames: int,
    max_altitude_ft: float,
    output_dir: str,
    mission_name: str = "ISDC_2027_Mission",
    rescan_results: Optional[List[Dict[str, Any]]] = None,
) -> Dict[str, str]:
    """Export JSON + Markdown + HTML + 50m Vicinity Map inside the 15-min post-mission window."""
    os.makedirs(output_dir, exist_ok=True)
    mars_rows = build_mars_comparison_rows(bookmarks)

    confirmed_targets: List[Dict[str, Any]] = []
    for entry in flight_log:
        for cand in entry.get("candidates", []):
            if cand.get("operator_status") in ("PILOT_CONFIRMED", "AUTO_CONFIRMED"):
                confirmed_targets.append({
                    "frame_id": entry.get("frame_id"),
                    "timestamp": entry.get("timestamp"),
                    "altitude_ft": entry.get("altitude_ft"),
                    "label": cand.get("label"),
                    "conf": cand.get("conf"),
                    "gps_wgs84": cand.get("gps_estimate"),
                    "status": cand.get("operator_status"),
                })

    origin_lat = next((t["gps_wgs84"][0] for t in confirmed_targets if t.get("gps_wgs84") and t["gps_wgs84"][0] is not None), None)
    origin_lon = next((t["gps_wgs84"][1] for t in confirmed_targets if t.get("gps_wgs84") and t["gps_wgs84"][1] is not None), None)
    if origin_lat is None and bookmarks:
        origin_lat = next((b.get("gps_lat") for b in bookmarks if b.get("gps_lat") is not None), None)
        origin_lon = next((b.get("gps_lon") for b in bookmarks if b.get("gps_lon") is not None), None)

    vicinity_map_path: Optional[str] = None
    if origin_lat is not None and origin_lon is not None:
        map_out = os.path.join(output_dir, f"{mission_name}_vicinity_50m_map.png")
        vicinity_map_path = render_vicinity_map(confirmed_targets, float(origin_lat), float(origin_lon), map_out)

    summary_payload = {
        "mission_name": mission_name,
        "total_frames_processed": total_frames,
        "max_altitude_ft": round(max_altitude_ft, 2),
        "altitude_ceiling_compliant": max_altitude_ft <= 25.0,
        "bookmarks_count": len(bookmarks),
        "confirmed_targets_count": len(confirmed_targets),
        "mars_baseline": MARS_ATMOSPHERE_BASELINE,
        "science_mars_comparison": mars_rows,
        "vicinity_map_path": vicinity_map_path,
        "post_flight_rescan": rescan_results or [],
        "bookmarks": bookmarks,
        "confirmed_targets": confirmed_targets,
        "flight_log_tail": flight_log,
    }

    json_path = os.path.join(output_dir, f"{mission_name}_presentation_data.json")
    md_path = os.path.join(output_dir, f"{mission_name}_presentation_summary.md")
    html_path = os.path.join(output_dir, f"{mission_name}_presentation_summary.html")

    with open(json_path, "w", encoding="utf-8") as jf:
        json.dump(summary_payload, jf, indent=2)
    _render_html_report(summary_payload, html_path)

    lines = [
        f"# {mission_name} - 15-Minute Post-Flight Presentation Summary",
        "",
        f"- **Frames Processed:** {total_frames}",
        f"- **Max Recorded Altitude:** {max_altitude_ft:.2f} ft AGL (Ceiling 25.0 ft: "
        f"{'PASS' if max_altitude_ft <= 25.0 else 'EXCEEDED'})",
        f"- **Bookmarked Events:** {len(bookmarks)}",
        f"- **Confirmed Targets:** {len(confirmed_targets)}",
        f"- **HTML Evidence Report:** `{html_path}`",
        "",
        "## 1. Science Mission: Atmospheric Data, Derived Physics & Martian Comparison",
        f"- **NASA Mars Baseline:** {MARS_ATMOSPHERE_BASELINE['surface_pressure_hpa_mean']} hPa mean pressure, "
        f"{MARS_ATMOSPHERE_BASELINE['mean_temperature_c']} C mean temp, "
        f"{MARS_ATMOSPHERE_BASELINE['air_density_kg_m3_mean']} kg/m^3 density, "
        f"{MARS_ATMOSPHERE_BASELINE['composition']}",
        "",
    ]

    if mars_rows:
        lines.extend([
            "| Bookmark | Alt (ft) | GPS (WGS 84) | Temp (C) | Press (hPa) | RH (%) | Dew Pt (C) | Air Density (kg/m^3) | Ratio Earth/Mars (P / rho) |",
            "|---|---|---|---|---|---|---|---|---|",
        ])
        for r in mars_rows:
            gps = r["gps_wgs84"]
            gps_str = f"{gps[0]}, {gps[1]}" if gps[0] is not None else "N/A"
            lines.append(
                f"| {r['bookmark']} | {r['altitude_ft']} | {gps_str} | "
                f"{r['earth_temp_c']} | {r['earth_pressure_hpa']} | {r['earth_humidity_pct']} | "
                f"{r['earth_dew_point_c']} | {r['earth_air_density_kg_m3']} | "
                f"{r['pressure_ratio_earth_to_mars']}x / {r['density_ratio_earth_to_mars']}x |"
            )
    else:
        lines.append("_No BME280 atmospheric sensor readings attached to bookmarks during this run._")

    lines.extend(["", "## 2. 50m Vicinity Radar & Evidence Stills"])
    if vicinity_map_path:
        lines.append(f"- **50m Vicinity Radar Map:** `{vicinity_map_path}`")
    for bm in bookmarks:
        gps_str = f"{bm.get('gps_lat')}, {bm.get('gps_lon')}" if bm.get("gps_lat") is not None else "N/A"
        lines.append(f"- `{bm.get('label')}` | Alt `{bm.get('altitude_ft')} ft` | GPS `{gps_str}` | Still `{bm.get('image_path', 'N/A')}`")

    with open(md_path, "w", encoding="utf-8") as mf:
        mf.write("\n".join(lines) + "\n")

    return {
        "json_path": json_path,
        "md_path": md_path,
        "html_path": html_path,
        "vicinity_map_path": vicinity_map_path or "",
    }
