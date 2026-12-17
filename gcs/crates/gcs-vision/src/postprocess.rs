//! Post-flight processing: Solar Before/After cleanliness diff & NASA Mars comparison pack.

use crate::recorder::BookmarkRecord;
use serde::Serialize;

pub const MARS_MEAN_TEMP_C: f32 = -63.0;
pub const MARS_MEAN_PRESSURE_HPA: f32 = 6.1;
pub const MARS_AIR_DENSITY_KG_M3: f32 = 0.020;

pub fn compute_dew_point_c(temp_c: f32, rh_pct: f32) -> f32 {
    let rh = rh_pct.clamp(1.0, 100.0);
    let (a, b) = (17.625_f32, 243.04_f32);
    let gamma = (rh / 100.0).ln() + (a * temp_c) / (b + temp_c);
    (b * gamma) / (a - gamma)
}

pub fn compute_air_density_kg_m3(temp_c: f32, pressure_hpa: f32) -> f32 {
    let t_k = (temp_c + 273.15).max(50.0);
    let p_pa = (pressure_hpa * 100.0).max(10.0);
    p_pa / (287.05 * t_k)
}

/// Compute solar panel dust-removal improvement % between Before & After grayscale luma arrays.
pub fn compute_solar_cleanliness_pct(before_luma: &[u8], after_luma: &[u8]) -> f32 {
    if before_luma.is_empty() || before_luma.len() != after_luma.len() {
        return 0.0;
    }
    let mean_before: f32 =
        before_luma.iter().map(|&v| v as f32).sum::<f32>() / before_luma.len() as f32;
    let mean_after: f32 =
        after_luma.iter().map(|&v| v as f32).sum::<f32>() / after_luma.len() as f32;
    ((mean_after - mean_before) / mean_before.max(1.0) * 100.0).clamp(0.0, 100.0)
}

#[derive(Serialize)]
pub struct MarsComparisonRow {
    pub bookmark: String,
    pub earth_temp_c: f32,
    pub mars_mean_temp_c: f32,
    pub earth_pressure_hpa: f32,
    pub mars_mean_pressure_hpa: f32,
    pub dew_point_c: f32,
    pub air_density_kg_m3: f32,
}

pub fn build_mars_report(bookmarks: &[BookmarkRecord]) -> Vec<MarsComparisonRow> {
    bookmarks
        .iter()
        .filter_map(|b| {
            let t = b.esp_temp_c?;
            let p = b.esp_pressure_hpa?;
            let rh = b.esp_humidity_pct.unwrap_or(40.0);
            Some(MarsComparisonRow {
                bookmark: b.label.clone(),
                earth_temp_c: t,
                mars_mean_temp_c: MARS_MEAN_TEMP_C,
                earth_pressure_hpa: p,
                mars_mean_pressure_hpa: MARS_MEAN_PRESSURE_HPA,
                dew_point_c: compute_dew_point_c(t, rh),
                air_density_kg_m3: compute_air_density_kg_m3(t, p),
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solar_cleanliness_and_mars_physics() {
        let before = vec![80u8; 64];
        let after = vec![120u8; 64];
        let pct = compute_solar_cleanliness_pct(&before, &after);
        assert!((pct - 50.0).abs() < 0.01);
        let rho = compute_air_density_kg_m3(29.4, 912.5);
        assert!(rho > 1.0 && rho < 1.2);
    }
}
