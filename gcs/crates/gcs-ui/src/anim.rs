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

/// Compute CCIP physics-based drift & wind-compensated drop impact offset (meters in input axes):
/// dr = (v_gnd + k_drag * v_wind) * sqrt(2h/g)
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
    let dx = (vx_mps + k_drag * wind_vx_mps) * fall_time;
    let dy = (vy_mps + k_drag * wind_vy_mps) * fall_time;
    [dx, dy]
}

/// Rotate ENU `(East, North)` velocity and wind flow vectors into drone body `(right, forward)`
/// using MAVLink `yaw_rad` (`0=N, +pi/2=E`), returning HUD screen-space meter offsets
/// (`+right` -> +X screen, `+forward` -> -Y screen since HUD screen +Y points down).
pub fn compute_body_drop_reticle_offset_m(
    agl_ft: f32,
    yaw_rad: f32,
    vx_east_mps: f32,
    vy_north_mps: f32,
    wind_vx_east_mps: f32,
    wind_vy_north_mps: f32,
    k_drag: f32,
) -> [f32; 2] {
    let (sy, cy) = yaw_rad.sin_cos();
    let v_right = vx_east_mps * cy - vy_north_mps * sy;
    let v_fwd = vx_east_mps * sy + vy_north_mps * cy;
    let w_right = wind_vx_east_mps * cy - wind_vy_north_mps * sy;
    let w_fwd = wind_vx_east_mps * sy + wind_vy_north_mps * cy;
    let [dx_right, dy_fwd] =
        compute_drop_reticle_offset_m(agl_ft, v_right, v_fwd, w_right, w_fwd, k_drag);
    [dx_right, -dy_fwd]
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
        let [dx, dy] = compute_drop_reticle_offset_m(16.404, 2.0, 0.0, 2.0, 0.0, 0.25);
        // h = 5.0 m -> sqrt(10/9.80665) ~ 1.01s -> (2.0 + 0.25*2.0) * 1.01 ~ 2.525 m
        assert!((dx - 2.525).abs() < 0.05);
        assert!(dy.abs() < 1e-5);
    }

    #[test]
    fn body_drop_reticle_rotates_enu_by_heading() {
        // Heading East (yaw = +pi/2), flying East (+2 m/s), Eastward tailwind (+2 m/s) -> shifts forward (-Y screen), zero sideways
        let [sx, sy] = compute_body_drop_reticle_offset_m(
            16.404,
            std::f32::consts::FRAC_PI_2,
            2.0,
            0.0,
            2.0,
            0.0,
            0.25,
        );
        assert!(sx.abs() < 1e-4);
        assert!((sy + 2.525).abs() < 0.05);
    }
}
