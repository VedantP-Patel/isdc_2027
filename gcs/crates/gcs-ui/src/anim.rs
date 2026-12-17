//! `dt`-independent critically-damped spring physics & progressive warning modulation.

#[derive(Clone, Debug)]
pub struct SpringF32 {
    pub value: f32,
    pub velocity: f32,
    pub target: f32,
}

impl SpringF32 {
    pub fn new(initial: f32) -> Self {
        Self {
            value: initial,
            velocity: 0.0,
            target: initial,
        }
    }

    /// Critically-damped spring step (`omega` rad/s), smooth at 30, 60, 120, or 144 Hz.
    pub fn step(&mut self, target: f32, dt: f32, omega: f32, reduced_motion: bool) -> f32 {
        self.target = target;
        if reduced_motion || dt <= 0.0 {
            self.value = target;
            self.velocity = 0.0;
            return self.value;
        }
        let dt_clamped = dt.min(0.05);
        let x = self.value - target;
        let exp = (-omega * dt_clamped).exp();
        let temp = (self.velocity + omega * x) * dt_clamped;
        self.velocity = (self.velocity - omega * temp) * exp;
        self.value = target + (x + temp) * exp;
        self.value
    }
}

/// Compute physics-based drift & wind-compensated drop reticle offset (meters):
/// dr = v_gnd * sqrt(2h/g) - k_drag * v_wind * (h/g)
pub fn compute_drop_reticle_offset_m(
    agl_ft: f32,
    vx_mps: f32,
    vy_mps: f32,
    wind_vx_mps: f32,
    wind_vy_mps: f32,
    k_drag: f32,
) -> [f32; 2] {
    let h_m = (agl_ft * 0.3048).max(0.2);
    let g = 9.80665_f32;
    let fall_time = (2.0 * h_m / g).sqrt();
    let wind_term = k_drag * (h_m / g);
    let dx = vx_mps * fall_time - wind_vx_mps * wind_term;
    let dy = vy_mps * fall_time - wind_vy_mps * wind_term;
    [dx, dy]
}

/// Smooth 2 Hz edge-pulse intensity in 0.0..=1.0 for critical warnings.
pub fn warning_pulse(time_sec: f32, freq_hz: f32) -> f32 {
    0.5 + 0.5 * (time_sec * freq_hz * std::f32::consts::TAU).sin()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spring_converges_without_overshoot() {
        let mut s = SpringF32::new(0.0);
        for _ in 0..120 {
            s.step(10.0, 1.0 / 144.0, 18.0, false);
        }
        assert!((s.value - 10.0).abs() < 0.01);
        assert!(s.value <= 10.01);
    }

    #[test]
    fn drop_reticle_math_matches_freefall_equation() {
        let [dx, dy] = compute_drop_reticle_offset_m(16.404, 2.0, 0.0, 0.0, 0.0, 0.25);
        // h = 5.0 m -> sqrt(10/9.80665) ~ 1.01s -> dx ~ 2.02 m
        assert!((dx - 2.02).abs() < 0.05);
        assert!(dy.abs() < 1e-5);
    }
}
