//! Geographic screen projections, survey/corridor/orbit/facade generators, and QGC export.

use crate::{map_tiles, WaypointItem};
use eframe::egui;

pub(crate) fn latlon_to_screen(
    lat: f64,
    lon: f64,
    center_lat: f64,
    center_lon: f64,
    zoom: u8,
    rect: egui::Rect,
) -> egui::Pos2 {
    let (cx, cy) = map_tiles::lat_lon_to_tile_frac(center_lat, center_lon, zoom);
    let (px, py) = map_tiles::lat_lon_to_tile_frac(lat, lon, zoom);
    egui::pos2(
        rect.center().x + ((px - cx) * 256.0) as f32,
        rect.center().y + ((py - cy) * 256.0) as f32,
    )
}

pub(crate) fn screen_to_latlon(
    pos: egui::Pos2,
    center_lat: f64,
    center_lon: f64,
    zoom: u8,
    rect: egui::Rect,
) -> (f64, f64) {
    let (cx, cy) = map_tiles::lat_lon_to_tile_frac(center_lat, center_lon, zoom);
    let tx = cx + ((pos.x - rect.center().x) as f64) / 256.0;
    let ty = cy + ((pos.y - rect.center().y) as f64) / 256.0;
    let n = (1u32 << zoom) as f64;
    let lon = tx / n * 360.0 - 180.0;
    let lat_rad = (std::f64::consts::PI * (1.0 - 2.0 * ty / n)).sinh().atan();
    (lat_rad.to_degrees(), lon)
}

pub(crate) fn offset_latlon_m(lat: f64, lon: f64, north_m: f64, east_m: f64) -> (f64, f64) {
    let dlat = north_m / 111_111.0;
    let dlon = east_m / (111_111.0 * lat.to_radians().cos().abs().max(0.1));
    (lat + dlat, lon + dlon)
}

pub fn haversine_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let r = 6_371_000.0_f64;
    let dlat = (lat2 - lat1).to_radians();
    let dlon = (lon2 - lon1).to_radians();
    let a = (dlat * 0.5).sin().powi(2)
        + lat1.to_radians().cos() * lat2.to_radians().cos() * (dlon * 0.5).sin().powi(2);
    2.0 * r * a.sqrt().atan2((1.0 - a).sqrt())
}

pub fn generate_survey_grid(
    center_lat: f64,
    center_lon: f64,
    half_size_m: f64,
    spacing_m: f32,
    alt_m: f32,
    angle_deg: f32,
    crosshatch: bool,
) -> Vec<WaypointItem> {
    let sp = spacing_m.max(4.0) as f64;
    let mut wps = Vec::new();
    let mut seq = 1u16;
    let mut pass_angles = vec![angle_deg as f64];
    if crosshatch {
        pass_angles.push((angle_deg + 90.0) as f64);
    }
    for ang in pass_angles {
        let rad = ang.to_radians();
        let (ca, sa) = (rad.cos(), rad.sin());
        let lines = ((2.0 * half_size_m) / sp).floor() as i32 + 1;
        for i in 0..lines {
            let x = -half_size_m + (i as f64) * sp;
            let (y0, y1) = if i % 2 == 0 {
                (-half_size_m, half_size_m)
            } else {
                (half_size_m, -half_size_m)
            };
            for y in [y0, y1] {
                let east = x * ca - y * sa;
                let north = x * sa + y * ca;
                let (lat, lon) = offset_latlon_m(center_lat, center_lon, north, east);
                wps.push(WaypointItem {
                    seq,
                    lat,
                    lon,
                    alt_m,
                });
                seq += 1;
            }
        }
    }
    wps
}

pub fn generate_corridor_scan(
    center_lat: f64,
    center_lon: f64,
    length_m: f64,
    half_width_m: f64,
    alt_m: f32,
) -> Vec<WaypointItem> {
    let mut wps = Vec::new();
    let pts = [
        (-length_m * 0.5, -half_width_m),
        (length_m * 0.5, -half_width_m),
        (length_m * 0.5, half_width_m),
        (-length_m * 0.5, half_width_m),
    ];
    for (i, (east, north)) in pts.iter().enumerate() {
        let (lat, lon) = offset_latlon_m(center_lat, center_lon, *north, *east);
        wps.push(WaypointItem {
            seq: (i + 1) as u16,
            lat,
            lon,
            alt_m,
        });
    }
    wps
}

/// Orbit / Circle Pattern (QGC + DJI POI style).
pub fn generate_orbit_pattern(
    center_lat: f64,
    center_lon: f64,
    radius_m: f64,
    alt_m: f32,
    steps: usize,
) -> Vec<WaypointItem> {
    let n = steps.clamp(6, 36);
    (0..=n)
        .map(|i| {
            let ang = (i as f64 / n as f64) * std::f64::consts::TAU;
            let (lat, lon) = offset_latlon_m(
                center_lat,
                center_lon,
                ang.cos() * radius_m,
                ang.sin() * radius_m,
            );
            WaypointItem {
                seq: (i + 1) as u16,
                lat,
                lon,
                alt_m,
            }
        })
        .collect()
}

/// Multi-Tier Facade / Structure Scan (Skydio 3D Scan / DJI Terra style).
pub fn generate_facade_scan(
    center_lat: f64,
    center_lon: f64,
    width_m: f64,
    min_alt_m: f32,
    max_alt_m: f32,
    tiers: usize,
) -> Vec<WaypointItem> {
    let t_cnt = tiers.clamp(2, 6);
    let mut wps = Vec::new();
    let mut seq = 1u16;
    for t in 0..t_cnt {
        let frac = t as f32 / (t_cnt - 1).max(1) as f32;
        let alt = min_alt_m + (max_alt_m - min_alt_m) * frac;
        let (e0, e1) = if t % 2 == 0 {
            (-width_m * 0.5, width_m * 0.5)
        } else {
            (width_m * 0.5, -width_m * 0.5)
        };
        for east in [e0, e1] {
            let (lat, lon) = offset_latlon_m(center_lat, center_lon, 15.0, east);
            wps.push(WaypointItem {
                seq,
                lat,
                lon,
                alt_m: alt,
            });
            seq += 1;
        }
    }
    wps
}

/// Ground Sample Distance (cm/pixel) for a 1/1.3" or standard 6.4mm sensor at `alt_m`.
pub fn compute_gsd_cm_px(alt_m: f32) -> f32 {
    (alt_m.max(1.0) * 0.028).max(0.1)
}

/// Projects live 4-corner camera ground footprint `(lat, lon)` onto the map from `(agl_m, yaw_rad)`.
pub fn compute_camera_footprint(lat: f64, lon: f64, agl_m: f32, yaw_rad: f32) -> [(f64, f64); 4] {
    let half_w = (agl_m.max(2.0) * 0.65) as f64;
    let half_h = (agl_m.max(2.0) * 0.42) as f64;
    let corners = [
        (-half_w, half_h),
        (half_w, half_h),
        (half_w, -half_h),
        (-half_w, -half_h),
    ];
    let (cy, sy) = ((yaw_rad as f64).cos(), (yaw_rad as f64).sin());
    let mut out = [(lat, lon); 4];
    for (i, &(x, y)) in corners.iter().enumerate() {
        let east = x * cy + y * sy;
        let north = -x * sy + y * cy;
        out[i] = offset_latlon_m(lat, lon, north, east);
    }
    out
}

pub fn export_qgc_wpl_110(home_lat: f64, home_lon: f64, wps: &[WaypointItem]) -> String {
    let mut out = String::from("QGC WPL 110\n");
    out.push_str(&format!(
        "0\t1\t0\t16\t0\t0\t0\t0\t{home_lat:.7}\t{home_lon:.7}\t0.00\t1\n"
    ));
    for (idx, wp) in wps.iter().enumerate() {
        out.push_str(&format!(
            "{}\t0\t3\t16\t0\t0\t0\t0\t{:.7}\t{:.7}\t{:.2}\t1\n",
            idx + 1,
            wp.lat,
            wp.lon,
            wp.alt_m
        ));
    }
    out
}

pub fn export_qgc_plan_json(
    home_lat: f64,
    home_lon: f64,
    wps: &[WaypointItem],
    fence: &[(f64, f64)],
    rally: &[(f64, f64)],
) -> String {
    let items: Vec<serde_json::Value> = wps
        .iter()
        .enumerate()
        .map(|(i, w)| {
            serde_json::json!({
                "AMSLAltAboveTerrain": null,
                "Altitude": w.alt_m,
                "AltitudeMode": 1,
                "autoContinue": true,
                "command": 16,
                "doJumpId": i + 1,
                "frame": 3,
                "params": [0, 0, 0, null, w.lat, w.lon, w.alt_m],
                "type": "SimpleItem"
            })
        })
        .collect();
    let fence_poly: Vec<Vec<f64>> = fence.iter().map(|&(la, lo)| vec![la, lo]).collect();
    let rally_pts: Vec<Vec<f64>> = rally.iter().map(|&(la, lo)| vec![la, lo, 25.0]).collect();
    serde_json::to_string_pretty(&serde_json::json!({
        "fileType": "Plan",
        "groundStation": "ISDC-GCS",
        "version": 1,
        "mission": {
            "cruiseSpeed": 12,
            "hoverSpeed": 5,
            "plannedHomePosition": [home_lat, home_lon, 0],
            "items": items
        },
        "geoFence": {
            "circles": [],
            "polygons": if fence_poly.is_empty() { vec![] } else { vec![serde_json::json!({ "inclusion": true, "polygon": fence_poly, "version": 1 })] },
            "version": 2
        },
        "rallyPoints": {
            "points": rally_pts,
            "version": 2
        }
    }))
    .unwrap_or_default()
}
