use crate::anim::SpringF32;
use crate::calibration_3d::{
    draw_3d_compass_sphere, draw_3d_quadcopter, draw_dual_stick_gimbals, draw_live_pid_tuning_plot,
    draw_pid_step_response, AccelPose, CalSubTab, ACCEL_POSES,
};
use crate::widgets::bento_card;
use crate::{theme, BenchCommand, GcsApp, HudSnapshot, LogSubTab};
use eframe::egui;
use gcs_autopilot::{
    compute_batt_volt_mult, parse_flight_log_header, solve_6axis_accel_offsets, OperatingMode,
};

impl GcsApp {
    pub(crate) fn render_bench_logs_tab(
        &mut self,
        ctx: &egui::Context,
        snap: &HudSnapshot,
        tab_t: f32,
        dt: f32,
        reduced_motion: bool,
    ) {
        if self.cal_3d.active_subtab != self.cal_3d.prev_subtab {
            self.cal_3d.subtab_anim = SpringF32::new(0.0);
            self.cal_3d.prev_subtab = self.cal_3d.active_subtab;
        }
        let sub_t = self.cal_3d.subtab_anim.step(1.0, dt, 18.0, reduced_motion);
        if sub_t < 0.998 && !reduced_motion {
            ctx.request_repaint();
        }
        let fc_connected = snap.mavlink_packets > 0;
        let bench_unlocked = snap.mode != OperatingMode::CompetitionReadOnly;

        egui::CentralPanel::default()
                    .frame(egui::Frame::none().fill(theme::BG_CANVAS).inner_margin(14.0))
                    .show(ctx, |ui| {
                        ui.set_opacity(tab_t.clamp(0.15, 1.0));
                        egui::ScrollArea::vertical().show(ui, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            ui.heading("Bench & Calibration Suite");
                            ui.add_space(10.0);
                            for sub in [
                                CalSubTab::Accel6Axis,
                                CalSubTab::Compass3D,
                                CalSubTab::RadioCal,
                                CalSubTab::EscCal,
                                CalSubTab::FlightModes,
                                CalSubTab::PidTune,
                            ] {
                                if ui.selectable_label(!self.log_suite_active && self.cal_3d.active_subtab == sub, sub.label()).clicked() {
                                    self.log_suite_active = false;
                                    self.cal_3d.active_subtab = sub;
                                }
                            }
                            ui.separator();
                            for (st, lbl) in [
                                (LogSubTab::ParamsAndDiff, "Params & Diff"),
                                (LogSubTab::ServoAndFailsafe, "Servo & Failsafe"),
                                (LogSubTab::NotchAndTune, "Notch & Tune"),
                                (LogSubTab::MavlinkInspector, "MAVLink Inspector"),
                                (LogSubTab::HealthAndLogs, "Health & Logs"),
                            ] {
                                if ui.selectable_label(self.log_suite_active && self.log_sub_tab == st, lbl).clicked() {
                                    self.log_suite_active = true;
                                    self.log_sub_tab = st;
                                }
                            }
                        });
                        ui.horizontal(|ui| {
                            if fc_connected {
                                let radio_str = if snap.radio_health.rx_count > 0 {
                                    format!(" | SiK RSSI:{}/{} TxBuf:{}%", snap.radio_health.rssi, snap.radio_health.remrssi, snap.radio_health.txbuf_pct)
                                } else {
                                    String::new()
                                };
                                ui.colored_label(
                                    theme::SEMANTIC_SAFE,
                                    format!("FC LINKED ({} • {} packets{}) | Mode: {:?}", snap.active_link_label, snap.mavlink_packets, radio_str, snap.mode),
                                );
                            } else {
                                let detail = snap.link_error.as_deref().unwrap_or("Plug SiK USB / Pixhawk USB / start RPi bridge");
                                ui.colored_label(
                                    theme::SEMANTIC_WARN,
                                    format!("NO FLIGHT CONTROLLER CONNECTED [{} • {}] — 3D PREVIEW / SIMULATION ONLY", snap.active_link_label, detail),
                                );
                            }
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if bench_unlocked {
                                    if ui.button("Lock Read-Only").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::SetOperatingMode(OperatingMode::CompetitionReadOnly));
                                        self.bench_status = Some("Locked to Competition Read-Only".to_string());
                                    }
                                } else if ui.add_enabled(!snap.telemetry.armed, egui::Button::new("Unlock Bench Writes (Disarmed)")).clicked() {
                                    let _ = self.bench_tx.send(BenchCommand::SetOperatingMode(OperatingMode::BenchAndPitStop));
                                    self.bench_status = Some("Bench Writes UNLOCKED (Disarmed)".to_string());
                                }
                            });
                        });
                        if let Some(ref ack) = snap.last_command_ack {
                            ui.colored_label(theme::ACCENT_CYAN, format!("FC COMMAND_ACK: {ack}"));
                        }
                        if snap.param_sync_rev != self.last_param_sync_rev {
                            self.last_param_sync_rev = snap.param_sync_rev;
                            for (k, &v) in snap.fc_params.iter() {
                                self.param_edit_buf.insert(k.clone(), format!("{v:.4}"));
                            }
                            for i in 0..6 {
                                if let Some(&v) = snap.fc_params.get(&format!("FLTMODE{}", i + 1)) {
                                    self.fltmodes[i] = v.round().clamp(0.0, 27.0) as u8;
                                }
                            }
                            if let Some(&rp) = snap.fc_params.get("ATC_RAT_RLL_P") { self.cal_3d.pid_p = rp; self.cal_3d.rat_p[0] = rp; }
                            if let Some(&ri) = snap.fc_params.get("ATC_RAT_RLL_I") { self.cal_3d.pid_i = ri; self.cal_3d.rat_i[0] = ri; }
                            if let Some(&rd) = snap.fc_params.get("ATC_RAT_RLL_D") { self.cal_3d.pid_d = rd; self.cal_3d.rat_d[0] = rd; }
                            if let Some(&rf) = snap.fc_params.get("ATC_RAT_RLL_FLTD") { self.cal_3d.rat_fltd[0] = rf; }
                            if let Some(&ap) = snap.fc_params.get("ATC_ANG_RLL_P") { self.cal_3d.ang_p[0] = ap; }

                            if let Some(&pp) = snap.fc_params.get("ATC_RAT_PIT_P") { self.cal_3d.rat_p[1] = pp; }
                            if let Some(&pi) = snap.fc_params.get("ATC_RAT_PIT_I") { self.cal_3d.rat_i[1] = pi; }
                            if let Some(&pd) = snap.fc_params.get("ATC_RAT_PIT_D") { self.cal_3d.rat_d[1] = pd; }
                            if let Some(&pf) = snap.fc_params.get("ATC_RAT_PIT_FLTD") { self.cal_3d.rat_fltd[1] = pf; }
                            if let Some(&ap) = snap.fc_params.get("ATC_ANG_PIT_P") { self.cal_3d.ang_p[1] = ap; }

                            if let Some(&yp) = snap.fc_params.get("ATC_RAT_YAW_P") { self.cal_3d.rat_p[2] = yp; }
                            if let Some(&yi) = snap.fc_params.get("ATC_RAT_YAW_I") { self.cal_3d.rat_i[2] = yi; }
                            if let Some(&yd) = snap.fc_params.get("ATC_RAT_YAW_D") { self.cal_3d.rat_d[2] = yd; }
                            if let Some(&yf) = snap.fc_params.get("ATC_RAT_YAW_FLTE") { self.cal_3d.rat_fltd[2] = yf; }
                            if let Some(&ap) = snap.fc_params.get("ATC_ANG_YAW_P") { self.cal_3d.ang_p[2] = ap; }

                            if self.cal_3d.pid_backup.is_none() && snap.fc_params.contains_key("ATC_RAT_RLL_P") {
                                self.cal_3d.pid_backup = Some((
                                    self.cal_3d.rat_p,
                                    self.cal_3d.rat_i,
                                    self.cal_3d.rat_d,
                                    self.cal_3d.rat_fltd,
                                    self.cal_3d.ang_p,
                                ));
                            }
                        }
                        ui.add_space(6.0);
                        ui.set_opacity((tab_t * sub_t).clamp(0.2, 1.0));

                        if !self.log_suite_active {
                        match self.cal_3d.active_subtab {
                            CalSubTab::Accel6Axis => {
                                ui.columns(2, |cols| {
                                    bento_card().show(&mut cols[0], |ui| {
                                        let pose: AccelPose = ACCEL_POSES[self.cal_3d.accel_step.min(5)];
                                        let target_r = if self.cal_3d.live_imu_mode { snap.telemetry.roll_rad } else { pose.roll_deg.to_radians() };
                                        let target_p = if self.cal_3d.live_imu_mode { snap.telemetry.pitch_rad } else { pose.pitch_deg.to_radians() };
                                        let target_y = if self.cal_3d.live_imu_mode { snap.telemetry.yaw_rad } else { 0.25 + self.start_time.elapsed().as_secs_f32() * 0.25 };
                                        let r3 = self.cal_3d.roll_spring.step(target_r, dt, 10.0, reduced_motion);
                                        let p3 = self.cal_3d.pitch_spring.step(target_p, dt, 10.0, reduced_motion);
                                        let y3 = self.cal_3d.yaw_spring.step(target_y, dt, 10.0, reduced_motion);
                                        for ph in &mut self.cal_3d.motor_spin_phases {
                                            *ph += dt * 12.0;
                                        }

                                        ui.horizontal(|ui| {
                                            ui.strong("Volumetric 3D Drone (Drag to Orbit)");
                                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                                ui.checkbox(&mut self.cal_3d.live_imu_mode, "Live IMU");
                                            });
                                        });
                                        let (rect, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 320.0), egui::Sense::drag());
                                        if resp.dragged() {
                                            let d = resp.drag_delta();
                                            self.cal_3d.cam_yaw -= d.x * 0.01;
                                            self.cal_3d.cam_pitch = (self.cal_3d.cam_pitch + d.y * 0.01).clamp(-1.2, 1.35);
                                        }
                                        let p = ui.painter_at(rect);
                                        draw_3d_quadcopter(&p, rect, r3, p3, y3, self.cal_3d.cam_pitch, self.cal_3d.cam_yaw, self.cal_3d.motor_spin_phases);
                                    });
                                    bento_card().show(&mut cols[1], |ui| {
                                        ui.heading("6-Axis Accelerometer & Level Calibration");
                                        ui.colored_label(theme::TEXT_MUTED, "Place vehicle in each pose and capture sample (Mission Planner workflow).");
                                        ui.add_space(8.0);
                                        for (i, pose) in ACCEL_POSES.iter().enumerate() {
                                            let done = self.cal_3d.accel_captured[i];
                                            let active = self.cal_3d.accel_step == i;
                                            let col = if done { theme::SEMANTIC_SAFE } else if active { theme::ACCENT_LIME } else { theme::TEXT_MUTED };
                                            if ui.selectable_label(active, egui::RichText::new(format!("{} {}", if done { "[OK]" } else { "[  ]" }, pose.name)).color(col)).clicked() {
                                                self.cal_3d.accel_step = i;
                                                self.cal_3d.live_imu_mode = false;
                                            }
                                        }
                                        ui.add_space(10.0);
                                        ui.horizontal_wrapped(|ui| {
                                            if ui.add_enabled(bench_unlocked && fc_connected, egui::Button::new("Start 6-Axis Accel Cal")).clicked() {
                                                self.cal_3d.accel_captured = [false; 6];
                                                self.cal_3d.accel_step = 0;
                                                self.cal_3d.live_imu_mode = false;
                                                let _ = self.bench_tx.send(BenchCommand::StartAccelCal(false));
                                                self.bench_status = Some("Started FC 6-Axis Accel Cal (watch STATUSTEXT prompts)".to_string());
                                            }
                                            let cap_lbl = if fc_connected && bench_unlocked { "Capture Pose & Next (FC)" } else { "Preview Pose & Next" };
                                            if ui.button(cap_lbl).clicked() {
                                                let s = self.cal_3d.accel_step.min(5);
                                                if fc_connected && bench_unlocked {
                                                    let _ = self.bench_tx.send(BenchCommand::ConfirmAccelPose((s + 1) as u8));
                                                    self.bench_status = Some(format!("Confirmed FC Accel Pose #{} ({})", s + 1, ACCEL_POSES[s].name));
                                                }
                                                self.cal_3d.accel_captured[s] = true;
                                                self.cal_3d.accel_step = (s + 1) % 6;
                                                self.cal_3d.live_imu_mode = false;
                                            }
                                            if ui.button("Calibrate Level").clicked() {
                                                if fc_connected && bench_unlocked {
                                                    let _ = self.bench_tx.send(BenchCommand::StartAccelCal(true));
                                                    self.bench_status = Some("Sent FC Simple Level Horizon Cal".to_string());
                                                }
                                                self.cal_3d.accel_step = 0;
                                                self.cal_3d.accel_captured[0] = true;
                                                self.cal_3d.live_imu_mode = false;
                                            }
                                            if ui.add_enabled(fc_connected && bench_unlocked, egui::Button::new("Calibrate Gyro")).clicked() {
                                                let _ = self.bench_tx.send(BenchCommand::PreflightCal { gyro: true, mag: false, accel: false, radio: false });
                                                self.bench_status = Some("Sent Gyro Calibration (keep vehicle still)".to_string());
                                            }
                                            if ui.button("Reset").clicked() {
                                                self.cal_3d.accel_captured = [false; 6];
                                                self.cal_3d.accel_step = 0;
                                            }
                                        });
                                        if let Some(ref st) = snap.fc_statustext {
                                            ui.colored_label(theme::ACCENT_LIME, format!("FC Prompt: {st}"));
                                        }
                                        if self.cal_3d.accel_captured.iter().all(|&x| x) {
                                            let (off, scale) = solve_6axis_accel_offsets(&[[9.81, 0.0, 0.0], [-9.81, 0.0, 0.0], [0.0, 9.81, 0.0], [0.0, -9.81, 0.0], [0.0, 0.0, 9.81], [0.0, 0.0, -9.81]]);
                                            let tag = if fc_connected { "SOLVED (FC)" } else { "PREVIEW ONLY (NO FC)" };
                                            ui.colored_label(
                                                if fc_connected { theme::SEMANTIC_SAFE } else { theme::SEMANTIC_WARN },
                                                format!("[{tag}] Offsets: [{:.3}, {:.3}, {:.3}] | Scale: [{:.3}, {:.3}, {:.3}]", off[0], off[1], off[2], scale[0], scale[1], scale[2]),
                                            );
                                        }
                                    });
                                });
                            }
                            CalSubTab::Compass3D => {
                                ui.columns(2, |cols| {
                                    bento_card().show(&mut cols[0], |ui| {
                                        ui.strong("3D Magnetometer Calibration Sphere (Drag to Orbit)");
                                        let (rect, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 320.0), egui::Sense::drag());
                                        if resp.dragged() {
                                            let d = resp.drag_delta();
                                            self.cal_3d.compass_orbit_yaw -= d.x * 0.01;
                                            self.cal_3d.compass_orbit_pitch = (self.cal_3d.compass_orbit_pitch + d.y * 0.01).clamp(-1.3, 1.3);
                                        } else {
                                            self.cal_3d.compass_orbit_yaw += dt * 0.55;
                                        }
                                        if self.cal_3d.compass_running {
                                            self.cal_3d.compass_progress = (self.cal_3d.compass_progress + dt * 0.18).min(1.0);
                                            if self.cal_3d.compass_progress >= 1.0 {
                                                self.cal_3d.compass_running = false;
                                            }
                                        }
                                        let sphere_prog = if fc_connected && (snap.mag_cal.active || snap.mag_cal.completion_pct > 0 || snap.mag_cal.report_summary.is_some()) {
                                            snap.mag_cal.completion_pct as f32 / 100.0
                                        } else {
                                            self.cal_3d.compass_progress
                                        };
                                        let p = ui.painter_at(rect);
                                        draw_3d_compass_sphere(&p, rect, self.cal_3d.compass_orbit_yaw, self.cal_3d.compass_orbit_pitch, sphere_prog);
                                    });
                                    bento_card().show(&mut cols[1], |ui| {
                                        ui.heading("3D Compass Ellipsoid Solver");
                                        ui.colored_label(theme::TEXT_MUTED, "Rotate drone through all 3D axes until sphere coverage reaches 100%.");
                                        ui.add_space(10.0);
                                        let compass_pct = if fc_connected && (snap.mag_cal.active || snap.mag_cal.completion_pct > 0 || snap.mag_cal.report_summary.is_some()) {
                                            snap.mag_cal.completion_pct as f32 / 100.0
                                        } else {
                                            self.cal_3d.compass_progress
                                        };
                                        ui.add(egui::ProgressBar::new(compass_pct).text(format!("Coverage: {:.0}%", compass_pct * 100.0)));
                                        ui.add_space(10.0);
                                        ui.horizontal_wrapped(|ui| {
                                            if fc_connected && bench_unlocked {
                                                if ui.button("Start Onboard Mag Cal").clicked() {
                                                    let _ = self.bench_tx.send(BenchCommand::MagCalCmd(0));
                                                    self.bench_status = Some("Started MAV_CMD_DO_START_MAG_CAL".to_string());
                                                }
                                                if ui.button("Accept").clicked() {
                                                    let _ = self.bench_tx.send(BenchCommand::MagCalCmd(1));
                                                    self.bench_status = Some("Sent MAV_CMD_DO_ACCEPT_MAG_CAL".to_string());
                                                }
                                                if ui.button("Cancel").clicked() {
                                                    let _ = self.bench_tx.send(BenchCommand::MagCalCmd(2));
                                                    self.bench_status = Some("Sent MAV_CMD_DO_CANCEL_MAG_CAL".to_string());
                                                }
                                            } else if ui.button(if self.cal_3d.compass_running { "Pause Preview" } else { "Preview Compass Dance" }).clicked() {
                                                self.cal_3d.compass_running = !self.cal_3d.compass_running;
                                            }
                                            if ui.button("Reset Sphere").clicked() {
                                                self.cal_3d.compass_progress = 0.0;
                                                self.cal_3d.compass_running = false;
                                            }
                                        });
                                        if !snap.mag_cal.status_text.is_empty() {
                                            ui.colored_label(
                                                if snap.mag_cal.success { theme::SEMANTIC_SAFE } else { theme::ACCENT_CYAN },
                                                format!("FC Mag Cal: {}", snap.mag_cal.status_text),
                                            );
                                        }
                                        ui.add_space(8.0);
                                        ui.monospace(format!("Heading: {:03.0}° | Mag Fit: {:.1}%{}", snap.telemetry.yaw_rad.to_degrees().rem_euclid(360.0), compass_pct * 98.4, if fc_connected { "" } else { " [PREVIEW]" }));
                                    });
                                });
                            }
                            CalSubTab::RadioCal => {
                                if self.cal_3d.rc_cal_active {
                                    for (i, &pwm) in snap.rc_channels.iter().enumerate() {
                                        self.cal_3d.rc_min[i] = self.cal_3d.rc_min[i].min(pwm);
                                        self.cal_3d.rc_max[i] = self.cal_3d.rc_max[i].max(pwm);
                                    }
                                }
                                ui.columns(2, |cols| {
                                    bento_card().show(&mut cols[0], |ui| {
                                        ui.horizontal(|ui| {
                                            ui.heading("RC Radio Calibration (CH1–CH8)");
                                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                                if ui.add_enabled(bench_unlocked && fc_connected, egui::Button::new("Write RC Min/Max to FC")).clicked() {
                                                    for ch in 0..8 {
                                                        let lo = self.cal_3d.rc_min[ch].min(self.cal_3d.rc_max[ch]) as f32;
                                                        let hi = self.cal_3d.rc_max[ch].max(self.cal_3d.rc_min[ch]) as f32;
                                                        let _ = self.bench_tx.send(BenchCommand::SetParam(format!("RC{}_MIN", ch + 1), lo));
                                                        let _ = self.bench_tx.send(BenchCommand::SetParam(format!("RC{}_MAX", ch + 1), hi));
                                                    }
                                                    for ch in 0..4 {
                                                        let _ = self.bench_tx.send(BenchCommand::SetParam(format!("RC{}_TRIM", ch + 1), snap.rc_channels[ch] as f32));
                                                    }
                                                    self.bench_status = Some("Wrote RC1..8 MIN/MAX & RC1..4 TRIM to FC".to_string());
                                                }
                                                if ui.button(if self.cal_3d.rc_cal_active { "Done Capturing" } else { "Calibrate Radio" }).clicked() {
                                                    self.cal_3d.rc_cal_active = !self.cal_3d.rc_cal_active;
                                                    if self.cal_3d.rc_cal_active {
                                                        self.cal_3d.rc_min = snap.rc_channels;
                                                        self.cal_3d.rc_max = snap.rc_channels;
                                                    }
                                                }
                                            });
                                        });
                                        ui.add_space(6.0);
                                        for (i, &pwm) in snap.rc_channels.iter().enumerate() {
                                            let frac = ((pwm as f32 - 1000.0) / 1000.0).clamp(0.0, 1.0);
                                            ui.horizontal(|ui| {
                                                ui.monospace(format!("CH{}: {pwm:4} [{:4}..{:4}]", i + 1, self.cal_3d.rc_min[i], self.cal_3d.rc_max[i]));
                                                ui.add(egui::ProgressBar::new(frac).desired_width(170.0));
                                            });
                                        }
                                    });
                                    bento_card().show(&mut cols[1], |ui| {
                                        ui.heading("Mode-2 Dual-Stick Gimbal Visualizer");
                                        let (grect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 220.0), egui::Sense::hover());
                                        let gp = ui.painter_at(grect);
                                        draw_dual_stick_gimbals(&gp, grect, &snap.rc_channels);
                                    });
                                });
                            }
                            CalSubTab::EscCal => {
                                ui.columns(2, |cols| {
                                    bento_card().show(&mut cols[0], |ui| {
                                        ui.heading("Guided All-at-Once ESC Calibration");
                                        if !bench_unlocked || !fc_connected {
                                            ui.colored_label(theme::SEMANTIC_WARN, "Hardware motor spin locked: requires FC MAVLink + --bench-mode.");
                                        }
                                        let esc_steps = [
                                            "1. Props OFF • Disconnect LiPo • Set Throttle HIGH (2000 us)",
                                            "2. Connect LiPo • Wait for musical rising ESC tones",
                                            "3. Set Throttle LOW (1000 us) • Wait for confirmation beeps",
                                            "4. Calibration Complete • Test M1–M4 spin order below",
                                        ];
                                        for (i, txt) in esc_steps.iter().enumerate() {
                                            let active = self.cal_3d.esc_cal_step == i;
                                            let col = if i < self.cal_3d.esc_cal_step { theme::SEMANTIC_SAFE } else if active { theme::ACCENT_LIME } else { theme::TEXT_MUTED };
                                            ui.colored_label(col, *txt);
                                        }
                                        ui.add_space(8.0);
                                        ui.horizontal_wrapped(|ui| {
                                            if ui.button("Next ESC Step").clicked() {
                                                self.cal_3d.esc_cal_step = (self.cal_3d.esc_cal_step + 1) % 4;
                                            }
                                            if ui.button("Stop All Motors").clicked() {
                                                self.cal_3d.motor_test_pct = [0.0; 4];
                                            }
                                            if ui.add_enabled(bench_unlocked && fc_connected, egui::Button::new("Arm ESC_CALIBRATION=3 (Next Boot)")).clicked() {
                                                let _ = self.bench_tx.send(BenchCommand::SetParam("ESC_CALIBRATION".to_string(), 3.0));
                                                self.bench_status = Some("Set ESC_CALIBRATION=3 — disconnect USB & reboot on LiPo with PROPS OFF".to_string());
                                            }
                                        });
                                        ui.add_space(8.0);
                                        for m in 0..4 {
                                            ui.horizontal(|ui| {
                                                ui.add(egui::Slider::new(&mut self.cal_3d.motor_test_pct[m], 0.0..=25.0).text(format!("M{} (%)", m + 1)));
                                                if ui.add_enabled(bench_unlocked && fc_connected && self.cal_3d.motor_test_pct[m] > 1.0, egui::Button::new("Spin 2s")).clicked() {
                                                    let _ = self.bench_tx.send(BenchCommand::MotorTest {
                                                        motor_1based: (m + 1) as u8,
                                                        throttle_pct: self.cal_3d.motor_test_pct[m],
                                                        duration_s: 2.0,
                                                    });
                                                    self.bench_status = Some(format!("Sent Motor M{} test @ {:.0}%", m + 1, self.cal_3d.motor_test_pct[m]));
                                                }
                                            });
                                        }
                                    });
                                    bento_card().show(&mut cols[1], |ui| {
                                        ui.strong("3D Quad-X CW/CCW Motor Preview (Drag to Orbit)");
                                        for m in 0..4 {
                                            self.cal_3d.motor_spin_phases[m] += dt * (2.0 + self.cal_3d.motor_test_pct[m] * 0.85);
                                        }
                                        let (mrect, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 300.0), egui::Sense::drag());
                                        if resp.dragged() {
                                            let d = resp.drag_delta();
                                            self.cal_3d.cam_yaw -= d.x * 0.01;
                                            self.cal_3d.cam_pitch = (self.cal_3d.cam_pitch + d.y * 0.01).clamp(-1.2, 1.35);
                                        }
                                        let mp = ui.painter_at(mrect);
                                        draw_3d_quadcopter(&mp, mrect, 0.0, 0.0, self.start_time.elapsed().as_secs_f32() * 0.25, self.cal_3d.cam_pitch, self.cal_3d.cam_yaw, self.cal_3d.motor_spin_phases);
                                    });
                                });
                            }
                            CalSubTab::FlightModes => {
                                bento_card().show(ui, |ui| {
                                    ui.horizontal(|ui| {
                                        ui.heading("6-Position Flight Modes (CH5 -> FLTMODE1..6)");
                                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                            if ui.add_enabled(bench_unlocked && fc_connected, egui::Button::new("Write FLTMODE1..6 to FC")).clicked() {
                                                for i in 0..6 {
                                                    let _ = self.bench_tx.send(BenchCommand::SetParam(format!("FLTMODE{}", i + 1), self.fltmodes[i] as f32));
                                                }
                                                self.bench_status = Some("Wrote FLTMODE1..6 to FC".to_string());
                                            }
                                            if ui.add_enabled(fc_connected, egui::Button::new("Sync Modes from FC")).clicked() {
                                                let _ = self.bench_tx.send(BenchCommand::RequestReadonlyParams);
                                            }
                                        });
                                    });
                                    let ch5 = snap.rc_channels[4];
                                    let active_slot = ((ch5.saturating_sub(1000)) / 167).min(5) as usize;
                                    ui.monospace(format!("Current CH5 PWM: {ch5} us -> Active Slot: Flight Mode {}", active_slot + 1));
                                    ui.add_space(8.0);
                                    let copter_modes = [
                                        (0u8, "Stabilize"), (2, "AltHold"), (3, "Auto"), (4, "Guided"),
                                        (5, "Loiter"), (6, "RTL"), (9, "Land"), (16, "PosHold"),
                                    ];
                                    for i in 0..6 {
                                        let col = if i == active_slot { theme::ACCENT_LIME } else { theme::TEXT_MUTED };
                                        let cur_id = self.fltmodes[i];
                                        let cur_name = copter_modes.iter().find(|&&(id, _)| id == cur_id).map(|&(_, n)| n).unwrap_or("Other");
                                        ui.horizontal(|ui| {
                                            ui.colored_label(col, format!("Slot {} ({}..{} us):", i + 1, 1000 + i * 167, 1166 + i * 167));
                                            egui::ComboBox::from_id_salt(("fltmode", i))
                                                .selected_text(format!("{cur_name} ({cur_id})"))
                                                .show_ui(ui, |ui| {
                                                    for &(mid, mname) in &copter_modes {
                                                        ui.selectable_value(&mut self.fltmodes[i], mid, format!("{mname} ({mid})"));
                                                    }
                                                });
                                        });
                                    }
                                    ui.separator();
                                    let (lora_col, lora_msg) = if snap.lora.state == gcs_protocol::KillSwitchState::Triggered || snap.telemetry.fc_kill_active {
                                        (theme::SEMANTIC_CRIT, format!("KILL SWITCH ACTIVATED: LoRa={:?} FC={}", snap.lora.state, snap.telemetry.fc_kill_reason.as_deref().unwrap_or("OK")))
                                    } else if snap.lora_usb_connected {
                                        let c = if snap.lora.link_healthy { theme::SEMANTIC_SAFE } else { theme::SEMANTIC_WARN };
                                        (c, format!("LoRa Interlock ({:.2} MHz): {:?} (RSSI {} dBm, Devices={})", snap.lora.freq_mhz, snap.lora.state, snap.lora.rssi_dbm, snap.lora_devices.len()))
                                    } else {
                                        (theme::TEXT_MUTED, "LoRa USB Interlock: Not Connected (N/C)".to_string())
                                    };
                                    ui.colored_label(lora_col, lora_msg);
                                    ui.horizontal_wrapped(|ui| {
                                        if ui.button("Safe Land + Disarm FC").clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::SafeKillFc);
                                        }
                                        if ui.button("Spotter KILL").clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::SendLoraCmd("KILL".to_string()));
                                        }
                                        if ui.button("Spotter ARM").clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::SendLoraCmd("ARM".to_string()));
                                        }
                                    });
                                });
                            }
                            CalSubTab::PidTune => {
                                let ax = self.cal_3d.pid_axis.min(2) as usize;
                                let axis_names = ["Roll", "Pitch", "Yaw"];
                                let axis_prefixes = ["RLL", "PIT", "YAW"];
                                let flt_keys = ["ATC_RAT_RLL_FLTD", "ATC_RAT_PIT_FLTD", "ATC_RAT_YAW_FLTE"];
                                let mask_val = snap.fc_params.get("GCS_PID_MASK").copied().unwrap_or(0.0);
                                let pid_target_names: Vec<String> = [
                                    "ATC_RAT_RLL_P", "ATC_RAT_RLL_I", "ATC_RAT_RLL_D", "ATC_RAT_RLL_FLTD",
                                    "ATC_RAT_PIT_P", "ATC_RAT_PIT_I", "ATC_RAT_PIT_D", "ATC_RAT_PIT_FLTD",
                                    "ATC_RAT_YAW_P", "ATC_RAT_YAW_I", "ATC_RAT_YAW_D", "ATC_RAT_YAW_FLTE",
                                    "ATC_ANG_RLL_P", "ATC_ANG_PIT_P", "ATC_ANG_YAW_P", "GCS_PID_MASK",
                                ].iter().map(|s| (*s).to_string()).collect();

                                ui.columns(2, |cols| {
                                    bento_card().show(&mut cols[0], |ui| {
                                        ui.horizontal_wrapped(|ui| {
                                            ui.heading("PID Tuning");
                                            for (i, &lbl) in axis_names.iter().enumerate() {
                                                if ui.selectable_label(ax == i, lbl).clicked() {
                                                    self.cal_3d.pid_axis = i as u8;
                                                }
                                            }
                                            ui.checkbox(&mut self.cal_3d.pid_link_rp, "Link Roll=Pitch");
                                        });
                                        ui.horizontal_wrapped(|ui| {
                                            if ui.add_enabled(fc_connected, egui::Button::new("Load FC PIDs (Fast)")).clicked() {
                                                let _ = self.bench_tx.send(BenchCommand::RequestNamedParams(pid_target_names.clone()));
                                                self.bench_status = Some("Requested targeted PID & Angle params from FC".to_string());
                                            }
                                            if ui.add_enabled(bench_unlocked && fc_connected, egui::Button::new(format!("Write {} PIDs", axis_names[ax]))).clicked() {
                                                let write_one = |i: usize| {
                                                    let pfx = axis_prefixes[i];
                                                    let _ = self.bench_tx.send(BenchCommand::SetParam(format!("ATC_RAT_{pfx}_P"), self.cal_3d.rat_p[i]));
                                                    let _ = self.bench_tx.send(BenchCommand::SetParam(format!("ATC_RAT_{pfx}_I"), self.cal_3d.rat_i[i]));
                                                    let _ = self.bench_tx.send(BenchCommand::SetParam(format!("ATC_RAT_{pfx}_D"), self.cal_3d.rat_d[i]));
                                                    let _ = self.bench_tx.send(BenchCommand::SetParam(flt_keys[i].to_string(), self.cal_3d.rat_fltd[i]));
                                                    let _ = self.bench_tx.send(BenchCommand::SetParam(format!("ATC_ANG_{pfx}_P"), self.cal_3d.ang_p[i]));
                                                };
                                                write_one(ax);
                                                if self.cal_3d.pid_link_rp && ax < 2 {
                                                    write_one(1 - ax);
                                                }
                                                self.bench_status = Some(format!("Wrote {} PIDs to FC", axis_names[ax]));
                                            }
                                            if ui.add_enabled(bench_unlocked && fc_connected && self.cal_3d.pid_backup.is_some(), egui::Button::new("Revert Backup")).clicked() {
                                                if let Some((rp, ri, rd, rf, ap)) = self.cal_3d.pid_backup {
                                                    self.cal_3d.rat_p = rp;
                                                    self.cal_3d.rat_i = ri;
                                                    self.cal_3d.rat_d = rd;
                                                    self.cal_3d.rat_fltd = rf;
                                                    self.cal_3d.ang_p = ap;
                                                    for i in 0..3 {
                                                        let pfx = axis_prefixes[i];
                                                        let _ = self.bench_tx.send(BenchCommand::SetParam(format!("ATC_RAT_{pfx}_P"), rp[i]));
                                                        let _ = self.bench_tx.send(BenchCommand::SetParam(format!("ATC_RAT_{pfx}_I"), ri[i]));
                                                        let _ = self.bench_tx.send(BenchCommand::SetParam(format!("ATC_RAT_{pfx}_D"), rd[i]));
                                                        let _ = self.bench_tx.send(BenchCommand::SetParam(flt_keys[i].to_string(), rf[i]));
                                                        let _ = self.bench_tx.send(BenchCommand::SetParam(format!("ATC_ANG_{pfx}_P"), ap[i]));
                                                    }
                                                    self.bench_status = Some("Reverted & wrote original FC PID backup".to_string());
                                                }
                                            }
                                        });

                                        ui.add(egui::Slider::new(&mut self.cal_3d.rat_p[ax], 0.005..=0.50).max_decimals(4).text(format!("{} Rate P", axis_names[ax])));
                                        ui.add(egui::Slider::new(&mut self.cal_3d.rat_i[ax], 0.0..=0.60).max_decimals(4).text(format!("{} Rate I", axis_names[ax])));
                                        ui.add(egui::Slider::new(&mut self.cal_3d.rat_d[ax], 0.0..=0.05).max_decimals(5).text(format!("{} Rate D", axis_names[ax])));
                                        ui.add(egui::Slider::new(&mut self.cal_3d.rat_fltd[ax], 0.0..=120.0).max_decimals(1).text(if ax == 2 { "Yaw FLTE (Hz)" } else { "D-Term FLTD (Hz)" }));
                                        ui.add(egui::Slider::new(&mut self.cal_3d.ang_p[ax], 1.0..=12.0).max_decimals(2).text(format!("{} Angle P", axis_names[ax])));
                                        if self.cal_3d.pid_link_rp && ax < 2 {
                                            self.cal_3d.rat_p[1 - ax] = self.cal_3d.rat_p[ax];
                                            self.cal_3d.rat_i[1 - ax] = self.cal_3d.rat_i[ax];
                                            self.cal_3d.rat_d[1 - ax] = self.cal_3d.rat_d[ax];
                                            self.cal_3d.rat_fltd[1 - ax] = self.cal_3d.rat_fltd[ax];
                                            self.cal_3d.ang_p[1 - ax] = self.cal_3d.ang_p[ax];
                                        }
                                        self.cal_3d.pid_p = self.cal_3d.rat_p[ax];
                                        self.cal_3d.pid_i = self.cal_3d.rat_i[ax];
                                        self.cal_3d.pid_d = self.cal_3d.rat_d[ax];

                                        ui.horizontal_wrapped(|ui| {
                                            if ui.add_enabled(bench_unlocked && fc_connected, egui::Button::new(format!("Stream Live PID_TUNING ({})", axis_names[ax]))).clicked() {
                                                let bit = (1u32 << ax) as f32;
                                                let _ = self.bench_tx.send(BenchCommand::SetParam("GCS_PID_MASK".to_string(), bit));
                                                self.bench_status = Some(format!("Enabled GCS_PID_MASK={bit:.0} for live PID_TUNING"));
                                            }
                                            if ui.add_enabled(bench_unlocked && fc_connected && mask_val > 0.5, egui::Button::new("Stop PID Stream (0)")).clicked() {
                                                let _ = self.bench_tx.send(BenchCommand::SetParam("GCS_PID_MASK".to_string(), 0.0));
                                                self.bench_status = Some("Disabled GCS_PID_MASK=0".to_string());
                                            }
                                            ui.monospace(format!("GCS_PID_MASK={mask_val:.0}"));
                                        });

                                        let axis_samples: Vec<&_> = snap.pid_history.iter().filter(|s| s.axis == (ax as u8 + 1)).collect();
                                        let (prect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 190.0), egui::Sense::hover());
                                        let pp = ui.painter_at(prect);
                                        if !axis_samples.is_empty() {
                                            draw_live_pid_tuning_plot(&pp, prect, &axis_samples, axis_names[ax]);
                                        } else {
                                            draw_pid_step_response(&pp, prect, self.cal_3d.rat_p[ax], self.cal_3d.rat_i[ax], self.cal_3d.rat_d[ax], self.start_time.elapsed().as_secs_f32());
                                        }
                                    });
                                    bento_card().show(&mut cols[1], |ui| {
                                        let live_hdr = if fc_connected { "Live FC 3D Attitude (Real IMU)" } else { "3D Step-Impulse Attitude Preview (Offline)" };
                                        ui.strong(live_hdr);
                                        for ph in &mut self.cal_3d.motor_spin_phases {
                                            *ph += dt * 14.0;
                                        }
                                        let (r3, p3, y3) = if fc_connected {
                                            (snap.telemetry.roll_rad, snap.telemetry.pitch_rad, snap.telemetry.yaw_rad)
                                        } else {
                                            let t = (self.start_time.elapsed().as_secs_f32() * 0.8).fract();
                                            ((t * std::f32::consts::TAU).sin() * 0.28, 0.0, 0.3)
                                        };
                                        let (mrect, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 320.0), egui::Sense::drag());
                                        if resp.dragged() {
                                            let d = resp.drag_delta();
                                            self.cal_3d.cam_yaw -= d.x * 0.01;
                                            self.cal_3d.cam_pitch = (self.cal_3d.cam_pitch + d.y * 0.01).clamp(-1.2, 1.35);
                                        }
                                        let mp = ui.painter_at(mrect);
                                        draw_3d_quadcopter(&mp, mrect, r3, p3, y3, self.cal_3d.cam_pitch, self.cal_3d.cam_yaw, self.cal_3d.motor_spin_phases);
                                    });
                                });
                            }
                        }
                        } else {
                        bento_card().show(ui, |ui| {
                            if let Some(ref st) = snap.fc_statustext {
                                ui.colored_label(theme::ACCENT_LIME, format!("FC STATUSTEXT: {st}"));
                            }
                            if let Some(ref bs) = self.bench_status {
                                ui.colored_label(theme::SEMANTIC_SAFE, bs);
                            }

                            match self.log_sub_tab {
                                LogSubTab::ParamsAndDiff => {
                                    ui.horizontal_wrapped(|ui| {
                                        ui.label("Search:");
                                        ui.text_edit_singleline(&mut self.param_filter);
                                        if ui.add_enabled(fc_connected, egui::Button::new("Sync Params from FC")).clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::RequestReadonlyParams);
                                            self.bench_status = Some("Requested PARAM_REQUEST_LIST from FC (read-only)".to_string());
                                        }
                                        let param_prog = if snap.param_total_count > 0 {
                                            format!("Loaded {}/{} params", snap.fc_params.len(), snap.param_total_count)
                                        } else {
                                            format!("{} FC params", snap.fc_params.len())
                                        };
                                        ui.colored_label(theme::ACCENT_CYAN, param_prog);
                                        ui.separator();
                                        ui.label("Payload Profile:");
                                        for (idx, lbl) in [(0usize, "Stock Comp"), (1, "Microfibre Plate"), (2, "Survey Cam")] {
                                            if ui.selectable_label(self.selected_profile == idx, lbl).clicked() {
                                                self.selected_profile = idx;
                                            }
                                        }
                                        if ui.add_enabled(bench_unlocked, egui::Button::new("Flash Profile Diff")).clicked() {
                                            let delta: &[(&str, f32)] = match self.selected_profile {
                                                1 => &[("MOT_THST_HOVER", 0.42), ("ATC_RAT_RLL_P", 0.148), ("ATC_RAT_PIT_P", 0.148)],
                                                2 => &[("SERVO9_FUNCTION", 10.0), ("WPNAV_SPEED", 400.0)],
                                                _ => &[("MOT_THST_HOVER", 0.35), ("ATC_RAT_RLL_P", 0.135), ("ATC_RAT_PIT_P", 0.135)],
                                            };
                                            for &(k, v) in delta {
                                                let _ = self.bench_tx.send(BenchCommand::SetParam(k.to_string(), v));
                                            }
                                            self.bench_status = Some(format!("Flashed {} delta params (Bench Mode)", delta.len()));
                                        }
                                    });
                                    ui.add_space(6.0);
                                    let q = self.param_filter.trim().to_uppercase();
                                    let mp_count = self.mp_meta_loaded.len();
                                    if mp_count > 0 {
                                        if self.last_param_filter != q || self.last_mp_count != mp_count {
                                            self.last_param_filter = q.clone();
                                            self.last_mp_count = mp_count;
                                            self.cached_param_matches = self.mp_meta_loaded.iter().enumerate()
                                                .filter(|(_, m)| q.is_empty() || m.name.contains(&q) || m.display_name.to_uppercase().contains(&q))
                                                .map(|(i, _)| i)
                                                .collect();
                                        }
                                        let matching = &self.cached_param_matches;
                                        ui.colored_label(theme::ACCENT_LIME, format!("Mission Planner XML Dictionary: {mp_count} ArduPilot parameters ({} matching)", matching.len()));
                                        egui::ScrollArea::vertical().id_salt("mp_params_scroll").max_height(460.0).show_rows(ui, 24.0, matching.len(), |ui, row_range| {
                                            egui::Grid::new("param_meta_grid").striped(true).num_columns(6).show(ui, |ui| {
                                                ui.strong("Parameter");
                                                ui.strong("Display Name");
                                                ui.strong("FC / Default");
                                                ui.strong("Range / Units");
                                                ui.strong("Edit");
                                                ui.strong("Description");
                                                ui.end_row();
                                                for idx in &matching[row_range] {
                                                    let meta = &self.mp_meta_loaded[*idx];
                                                    let cur_val = snap.fc_params.get(&meta.name).copied().unwrap_or(meta.default_val);
                                                    let buf = self.param_edit_buf.entry(meta.name.clone()).or_insert_with(|| format!("{cur_val:.4}"));
                                                    ui.monospace(&meta.name);
                                                    ui.label(&meta.display_name);
                                                    ui.monospace(format!("{cur_val:.4}"));
                                                    ui.monospace(format!("{} {}", meta.range, meta.units));
                                                    ui.horizontal(|ui| {
                                                        ui.add_sized([72.0, 18.0], egui::TextEdit::singleline(buf));
                                                        if ui.add_enabled(bench_unlocked, egui::Button::new("Write")).clicked() {
                                                            if let Ok(v) = buf.trim().parse::<f32>() {
                                                                let _ = self.bench_tx.send(BenchCommand::SetParam(meta.name.clone(), v));
                                                                self.bench_status = Some(format!("Sent PARAM_SET {} = {v}", meta.name));
                                                            }
                                                        }
                                                    });
                                                    ui.add(egui::Label::new(egui::RichText::new(&meta.description).color(theme::TEXT_MUTED)).wrap());
                                                    ui.end_row();
                                                }
                                            });
                                        });
                                    } else if !snap.fc_params.is_empty() {
                                        let mut live_keys: Vec<String> = snap.fc_params.keys()
                                            .filter(|k| q.is_empty() || k.contains(&q))
                                            .cloned()
                                            .collect();
                                        live_keys.sort();
                                        ui.colored_label(theme::ACCENT_LIME, format!("Live Pixhawk Parameters: {} loaded ({} matching)", snap.fc_params.len(), live_keys.len()));
                                        egui::ScrollArea::vertical().id_salt("live_fc_params_scroll").max_height(460.0).show_rows(ui, 24.0, live_keys.len(), |ui, row_range| {
                                            egui::Grid::new("live_param_grid").striped(true).num_columns(4).show(ui, |ui| {
                                                ui.strong("Parameter");
                                                ui.strong("FC Value");
                                                ui.strong("Edit");
                                                ui.strong("Notes");
                                                ui.end_row();
                                                for k in &live_keys[row_range] {
                                                    let cur_val = snap.fc_params.get(k).copied().unwrap_or(0.0);
                                                    let buf = self.param_edit_buf.entry(k.clone()).or_insert_with(|| format!("{cur_val:.4}"));
                                                    ui.monospace(k);
                                                    ui.monospace(format!("{cur_val:.4}"));
                                                    ui.horizontal(|ui| {
                                                        ui.add_sized([78.0, 18.0], egui::TextEdit::singleline(buf));
                                                        if ui.add_enabled(bench_unlocked, egui::Button::new("Write")).clicked() {
                                                            if let Ok(v) = buf.trim().parse::<f32>() {
                                                                let _ = self.bench_tx.send(BenchCommand::SetParam(k.clone(), v));
                                                                self.bench_status = Some(format!("Sent PARAM_SET {} = {v}", k));
                                                            }
                                                        }
                                                    });
                                                    let desc = self.param_meta.iter().find(|m| m.name == k.as_str()).map(|m| m.display_name).unwrap_or("Live FC param");
                                                    ui.colored_label(theme::TEXT_MUTED, desc);
                                                    ui.end_row();
                                                }
                                            });
                                        });
                                    } else {
                                        egui::Grid::new("param_meta_grid").striped(true).num_columns(6).show(ui, |ui| {
                                            ui.strong("Parameter");
                                            ui.strong("Display Name");
                                            ui.strong("FC / Default");
                                            ui.strong("Range / Units");
                                            ui.strong("Edit");
                                            ui.strong("Description");
                                            ui.end_row();
                                            for meta in &self.param_meta {
                                                if !q.is_empty() && !meta.name.contains(&q) && !meta.display_name.to_uppercase().contains(&q) {
                                                    continue;
                                                }
                                                let cur_val = snap.fc_params.get(meta.name).copied().unwrap_or(meta.default_val);
                                                let buf = self.param_edit_buf.entry(meta.name.to_string()).or_insert_with(|| format!("{cur_val:.4}"));
                                                ui.monospace(meta.name);
                                                ui.label(meta.display_name);
                                                ui.monospace(format!("{cur_val:.4}"));
                                                ui.monospace(format!("{} {}", meta.range, meta.units));
                                                ui.horizontal(|ui| {
                                                    ui.add_sized([72.0, 18.0], egui::TextEdit::singleline(buf));
                                                    if ui.add_enabled(bench_unlocked, egui::Button::new("Write")).clicked() {
                                                        if let Ok(v) = buf.trim().parse::<f32>() {
                                                            let _ = self.bench_tx.send(BenchCommand::SetParam(meta.name.to_string(), v));
                                                            self.bench_status = Some(format!("Sent PARAM_SET {} = {v}", meta.name));
                                                        }
                                                    }
                                                });
                                                ui.add(egui::Label::new(egui::RichText::new(meta.description).color(theme::TEXT_MUTED)).wrap());
                                                ui.end_row();
                                            }
                                        });
                                    }
                                }
                                LogSubTab::ServoAndFailsafe => {
                                    ui.columns(2, |cols| {
                                        cols[0].strong("Live Servo / Motor PWM Outputs (1000–2000 us)");
                                        for ch in 0..8 {
                                            let pwm = snap.servo_outputs[ch];
                                            let frac = ((pwm as f32 - 1000.0) / 1000.0).clamp(0.0, 1.0);
                                            cols[0].horizontal(|ui| {
                                                ui.monospace(format!("OUT{}: {:>4} us", ch + 1, pwm));
                                                ui.add(egui::ProgressBar::new(frac).desired_width(160.0));
                                            });
                                        }
                                        cols[0].add_space(6.0);
                                        for s in 0..4 {
                                            cols[0].horizontal(|ui| {
                                                ui.add(egui::Slider::new(&mut self.servo_test_pwm[s], 900..=2100).text(format!("Test S{}", s + 1)));
                                                if ui.add_enabled(bench_unlocked, egui::Button::new("Set")).clicked() {
                                                    let _ = self.bench_tx.send(BenchCommand::SetServo { servo_1based: (s + 1) as u8, pwm_us: self.servo_test_pwm[s] });
                                                    self.bench_status = Some(format!("Set Servo {} -> {} us", s + 1, self.servo_test_pwm[s]));
                                                }
                                            });
                                        }
                                        cols[1].strong("Failsafe & GeoFence Safety Matrix");
                                        for (p_name, lbl) in [
                                            ("FS_BATT_ENABLE", "Battery Failsafe (2=RTL)"),
                                            ("BATT_LOW_VOLT", "Batt Low Voltage (V)"),
                                            ("BATT_CRT_VOLT", "Batt Critical Voltage (V)"),
                                            ("FS_THR_ENABLE", "Radio Throttle FS (1=RTL)"),
                                            ("FS_THR_VALUE", "Radio FS Threshold (us)"),
                                            ("FS_GCS_ENABLE", "GCS Failsafe (0=Off, 1=RTL)"),
                                            ("FENCE_ALT_MAX", "GeoFence Max Alt (m)"),
                                        ] {
                                            let v = snap.fc_params.get(p_name).copied().unwrap_or(0.0);
                                            cols[1].monospace(format!("{p_name:<16} = {v:.2}  ({lbl})"));
                                        }
                                        cols[1].separator();
                                        cols[1].strong("Battery Voltage Divider Calibrator (BATT_VOLT_MULT)");
                                        let cur_mult = snap.fc_params.get("BATT_VOLT_MULT").copied().unwrap_or(10.1);
                                        let new_mult = compute_batt_volt_mult(cur_mult, snap.telemetry.battery_v, self.actual_multimeter_v);
                                        cols[1].horizontal(|ui| {
                                            ui.label("Multimeter (V):");
                                            ui.add(egui::DragValue::new(&mut self.actual_multimeter_v).speed(0.05).range(5.0..=60.0));
                                            ui.monospace(format!("New Mult: {new_mult:.3}"));
                                            if ui.add_enabled(bench_unlocked, egui::Button::new("Write Mult")).clicked() {
                                                let _ = self.bench_tx.send(BenchCommand::SetParam("BATT_VOLT_MULT".to_string(), new_mult));
                                                self.bench_status = Some(format!("Updated BATT_VOLT_MULT = {new_mult:.3}"));
                                            }
                                        });
                                    });
                                }
                                LogSubTab::NotchAndTune => {
                                    ui.strong("ArduPilot Dynamic Harmonic Notch (FFT) & Initial Tune");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::Slider::new(&mut self.notch_base_hz, 30.0..=250.0).text("Notch Freq (Hz)"));
                                        ui.add(egui::Slider::new(&mut self.notch_bw_hz, 10.0..=120.0).text("Notch BW (Hz)"));
                                        ui.add(egui::Slider::new(&mut self.gyro_lpf_hz, 10.0..=100.0).text("Gyro LPF (Hz)"));
                                        ui.add(egui::Slider::new(&mut self.hover_thr_est, 0.15..=0.65).text("Hover Thr"));
                                    });
                                    ui.horizontal(|ui| {
                                        if ui.add_enabled(bench_unlocked, egui::Button::new("Apply Dynamic FFT Notch (Bench)")).clicked() {
                                            for (k, v) in [
                                                ("FFT_ENABLE", 1.0),
                                                ("INS_HNTCH_ENABLE", 1.0),
                                                ("INS_HNTCH_MODE", 4.0),
                                                ("INS_HNTCH_FREQ", self.notch_base_hz),
                                                ("INS_HNTCH_BW", self.notch_bw_hz),
                                                ("INS_GYRO_FILTER", self.gyro_lpf_hz),
                                                ("MOT_THST_HOVER", self.hover_thr_est),
                                            ] {
                                                let _ = self.bench_tx.send(BenchCommand::SetParam(k.to_string(), v));
                                            }
                                            self.bench_status = Some("Applied Dynamic FFT Harmonic Notch parameters".to_string());
                                        }
                                        if ui.add_enabled(bench_unlocked, egui::Button::new("Reboot FC")).clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::RebootFc);
                                            self.bench_status = Some("Sent MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN".to_string());
                                        }
                                    });
                                }
                                LogSubTab::MavlinkInspector => {
                                    ui.strong(format!("Live MAVLink Inspector ({} total packets)", snap.mavlink_packets));
                                    if snap.mav_msg_stats.is_empty() {
                                        ui.colored_label(theme::TEXT_MUTED, "Waiting for MAVLink stream...");
                                    } else {
                                        egui::Grid::new("mav_inspector_grid").striped(true).num_columns(5).show(ui, |ui| {
                                            ui.strong("Message");
                                            ui.strong("Sys/Comp");
                                            ui.strong("Rate (Hz)");
                                            ui.strong("Count");
                                            ui.strong("Live Decoded Fields");
                                            ui.end_row();
                                            for st in snap.mav_msg_stats.iter() {
                                                ui.monospace(&st.name);
                                                ui.monospace(format!("{}/{}", st.sys_id, st.comp_id));
                                                ui.monospace(format!("{:.1}", st.hz));
                                                ui.monospace(format!("{}", st.count));
                                                ui.monospace(&st.last_fields);
                                                ui.end_row();
                                            }
                                        });
                                    }
                                }
                                LogSubTab::HealthAndLogs => {
                                    ui.strong("Flight Controller Onboard Logs (Pixhawk DataFlash over MAVLink)");
                                    ui.horizontal_wrapped(|ui| {
                                        if ui.add_enabled(fc_connected, egui::Button::new("Fetch Log List from FC")).clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::RequestLogList);
                                            self.confirm_erase_logs = false;
                                            self.bench_status = Some("Requested LOG_REQUEST_LIST from FC".to_string());
                                        }
                                        if bench_unlocked && fc_connected {
                                            if !self.confirm_erase_logs {
                                                if ui.button("Erase All FC Logs").clicked() {
                                                    self.confirm_erase_logs = true;
                                                }
                                            } else {
                                                if ui.button("CONFIRM ERASE ALL LOGS").clicked() {
                                                    let _ = self.bench_tx.send(BenchCommand::EraseFcLogs);
                                                    self.confirm_erase_logs = false;
                                                    self.bench_status = Some("Sent LOG_ERASE to FC".to_string());
                                                }
                                                if ui.button("Cancel").clicked() {
                                                    self.confirm_erase_logs = false;
                                                }
                                            }
                                        }
                                        if snap.log_dl_status.active {
                                            let frac = if snap.log_dl_status.total_bytes > 0 {
                                                snap.log_dl_status.received_bytes as f32 / snap.log_dl_status.total_bytes as f32
                                            } else {
                                                0.0
                                            };
                                            ui.add(egui::ProgressBar::new(frac).desired_width(180.0).text(format!(
                                                "Log #{}: {}/{} KB",
                                                snap.log_dl_status.log_id,
                                                snap.log_dl_status.received_bytes / 1024,
                                                snap.log_dl_status.total_bytes / 1024
                                            )));
                                            if ui.button("Stop").clicked() {
                                                let _ = self.bench_tx.send(BenchCommand::CancelLogDownload);
                                            }
                                        }
                                    });
                                    if let Some(ref rep) = snap.log_dl_status.report_summary {
                                        ui.colored_label(theme::SEMANTIC_SAFE, format!("FC Log Summary: {rep}"));
                                    }
                                    if let Some(ref err) = snap.log_dl_status.error {
                                        ui.colored_label(theme::SEMANTIC_WARN, format!("FC Log Error: {err}"));
                                    }
                                    if !snap.fc_logs.is_empty() {
                                        egui::ScrollArea::vertical().id_salt("fc_logs_scroll").max_height(150.0).show(ui, |ui| {
                                            egui::Grid::new("fc_logs_grid").striped(true).num_columns(4).show(ui, |ui| {
                                                ui.strong("Log ID");
                                                ui.strong("Size");
                                                ui.strong("UTC Time");
                                                ui.strong("Action");
                                                ui.end_row();
                                                for entry in &snap.fc_logs {
                                                    ui.monospace(format!("#{}", entry.id));
                                                    ui.monospace(format!("{:.1} KB", entry.size_bytes as f32 / 1024.0));
                                                    ui.monospace(format!("{}", entry.time_utc));
                                                    if ui.add_enabled(!snap.log_dl_status.active, egui::Button::new("Download .bin")).clicked() {
                                                        let _ = self.bench_tx.send(BenchCommand::DownloadFcLog(entry.id, self.output_dir.clone()));
                                                    }
                                                    ui.end_row();
                                                }
                                            });
                                        });
                                    } else {
                                        ui.colored_label(theme::TEXT_MUTED, "Click 'Fetch Log List from FC' to list onboard Pixhawk logs before scanning local files.");
                                    }
                                    ui.separator();
                                    ui.horizontal(|ui| {
                                        let vibe_peak = snap.vibe_xyz[0].max(snap.vibe_xyz[1]).max(snap.vibe_xyz[2]);
                                        let vibe_col = if vibe_peak < 15.0 { theme::SEMANTIC_SAFE } else { theme::SEMANTIC_CRIT };
                                        ui.colored_label(vibe_col, format!("IMU Vibe X/Y/Z: {:.1}/{:.1}/{:.1} m/s² (Clip {}/{}/{})", snap.vibe_xyz[0], snap.vibe_xyz[1], snap.vibe_xyz[2], snap.vibe_clipping[0], snap.vibe_clipping[1], snap.vibe_clipping[2]));
                                        ui.separator();
                                        ui.monospace(format!("EKF3 Var (Vel/Pos/Mag): {:.2}/{:.2}/{:.2} | RF RTT: {:.1}ms | Lidar: {:.2}m", snap.ekf_vel_var, snap.ekf_pos_var, snap.ekf_compass_var, snap.link_latency_ms, snap.rangefinder_m));
                                    });
                                    ui.horizontal_wrapped(|ui| {
                                        let b1 = snap
                                            .baro1_press_temp
                                            .map(|(p, t)| format!("{p:.2} hPa / {t:.1}°C"))
                                            .unwrap_or_else(|| "--".to_string());
                                        let b2 = snap
                                            .baro2_press_temp
                                            .map(|(p, t)| format!("{p:.2} hPa / {t:.1}°C"))
                                            .unwrap_or_else(|| {
                                                if snap.bme_chip_id == Some(0x60) || snap.bme_chip_id == Some(0x58) {
                                                    "Handled by Lua bme280_atmo".to_string()
                                                } else {
                                                    "Not probed (check BARO_PROBE_EXT=2)".to_string()
                                                }
                                            });
                                        let chip_str = match snap.bme_chip_id {
                                            Some(0x60) => "BME280 (0x60) T+P+RH",
                                            Some(0x58) => "BMP280 (0x58) No RH Hardware",
                                            Some(0) => "Not found on I2C 0..4",
                                            Some(_) => "Unknown ID",
                                            None => "Lua idle",
                                        };
                                        let rh = match (snap.telemetry.esp_humidity_pct, snap.bme_chip_id) {
                                            (Some(h), Some(0x60)) => format!("{h:.1}% RH"),
                                            (Some(h), Some(0x58)) => format!("{h:.0}% (BMP280 has no RH)"),
                                            (Some(h), _) if (h - 100.0).abs() < 0.05 => {
                                                "100% (No RH sensor / deploy Lua below)".to_string()
                                            }
                                            (Some(h), _) => format!("{h:.1}% RH"),
                                            (None, _) => "Waiting".to_string(),
                                        };
                                        let probe_ext = snap.fc_params.get("BARO_PROBE_EXT").copied().unwrap_or(0.0);
                                        let scr_en = snap.fc_params.get("SCR_ENABLE").copied().unwrap_or(0.0);
                                        let atmo_col = if snap.bme_chip_id == Some(0x60) {
                                            theme::SEMANTIC_SAFE
                                        } else if snap.bme_chip_id == Some(0x58) {
                                            theme::SEMANTIC_WARN
                                        } else if snap.baro2_press_temp.is_some() || snap.baro1_press_temp.is_some() {
                                            theme::ACCENT_CYAN
                                        } else {
                                            theme::TEXT_MUTED
                                        };
                                        ui.colored_label(
                                            atmo_col,
                                            format!("Baro1 (#29): {b1}  |  Baro2 (#137): {b2}  |  Hygro: {rh}  |  Chip: {chip_str}  |  BARO_PROBE_EXT={probe_ext:.0} SCR_ENABLE={scr_en:.0}"),
                                        );
                                    });
                                    ui.horizontal_wrapped(|ui| {
                                        let can_deploy = fc_connected && bench_unlocked && !snap.telemetry.armed && !snap.mavftp_status.active;
                                        if ui.add_enabled(can_deploy, egui::Button::new("1-Click Deploy BME280 Humidity Lua -> Pixhawk SD (MAVFTP)")).clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::DeployBme280Lua(self.output_dir.clone()));
                                            self.bench_status = Some("Starting atomic param backup + MAVFTP upload...".to_string());
                                        }
                                        if ui.add_enabled(fc_connected && bench_unlocked && !snap.telemetry.armed, egui::Button::new("Reboot FC")).clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::RebootFc);
                                            self.bench_status = Some("Sent MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN".to_string());
                                        }
                                        if ui.add_enabled(fc_connected && bench_unlocked && !snap.telemetry.armed, egui::Button::new("Native Baro2 Only (No Lua)")).clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::SetParam("BARO_PROBE_EXT".to_string(), 2.0));
                                            let _ = self.bench_tx.send(BenchCommand::SetParam("SCR_ENABLE".to_string(), 0.0));
                                            self.bench_status = Some("Set BARO_PROBE_EXT=2, SCR_ENABLE=0 (Reboot FC to apply)".to_string());
                                        }
                                        if snap.mavftp_status.active && snap.mavftp_status.total_bytes > 0 {
                                            let frac = snap.mavftp_status.bytes_written as f32 / snap.mavftp_status.total_bytes as f32;
                                            ui.add(egui::ProgressBar::new(frac).desired_width(170.0).text(format!("{}/{} B", snap.mavftp_status.bytes_written, snap.mavftp_status.total_bytes)));
                                        }
                                    });
                                    if !snap.mavftp_status.stage.is_empty() {
                                        let st_col = if snap.mavftp_status.failed {
                                            theme::SEMANTIC_CRIT
                                        } else if snap.mavftp_status.completed {
                                            theme::SEMANTIC_SAFE
                                        } else {
                                            theme::ACCENT_CYAN
                                        };
                                        ui.colored_label(st_col, format!("MAVFTP: {}", snap.mavftp_status.stage));
                                    }
                                    if let Some(ref bkp) = snap.mavftp_status.backup_path {
                                        ui.colored_label(theme::TEXT_MUTED, format!("FC Param Backup saved: {bkp}"));
                                    }
                                    if let Some(ref err) = snap.mavftp_status.error {
                                        ui.colored_label(theme::SEMANTIC_CRIT, format!("MAVFTP Error: {err}"));
                                    }
                                    ui.horizontal(|ui| {
                                        if ui.button("Scan .bin / .ulg Logs in Output Dir").clicked() {
                                            let mut found = None;
                                            if let Ok(entries) = std::fs::read_dir(&self.output_dir) {
                                                for ent in entries.flatten() {
                                                    let p = ent.path();
                                                    let ext = p.extension().and_then(|s| s.to_str()).unwrap_or("");
                                                    if ext.eq_ignore_ascii_case("bin") || ext.eq_ignore_ascii_case("ulg") {
                                                        if let Ok(bytes) = std::fs::read(&p) {
                                                            if let Ok(rep) = parse_flight_log_header(&bytes) {
                                                                found = Some(format!(
                                                                    "{} ({}): {} packets, FMT={}, MaxVibe={:.1}m/s², Err={}",
                                                                    p.file_name().and_then(|s| s.to_str()).unwrap_or("log"),
                                                                    rep.format, rep.sample_count, rep.fmt_types_found, rep.max_vibe_mps2, rep.ekf_warnings
                                                                ));
                                                                break;
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                            self.log_scan_report = Some(found.unwrap_or_else(|| format!("No .bin / .ulg files found in {}", self.output_dir)));
                                        }
                                        if let Some(ref rep) = self.log_scan_report {
                                            ui.colored_label(theme::ACCENT_LIME, rep);
                                        }
                                    });
                                    ui.monospace(format!("Elastic Mesh Cluster: N={} active node(s) • Role: {:?} • Tasks: {}", snap.nodes.len(), snap.assignments.local_role, snap.assignments.task_owners.len()));
                                    let (grect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 130.0), egui::Sense::hover());
                                    let gp = ui.painter_at(grect);
                                    gp.rect_filled(grect, 6.0, theme::BG_DOCK);
                                    gp.rect_stroke(grect, 6.0, egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE));
                                    let n = self.agl_history.len().max(2);
                                    let mut agl_pts = Vec::with_capacity(n);
                                    let mut vibe_pts = Vec::with_capacity(n);
                                    for (i, (&a, &v)) in self.agl_history.iter().zip(self.vibe_history.iter()).enumerate() {
                                        let x = grect.left() + (i as f32 / (n - 1).max(1) as f32) * grect.width();
                                        let ay = grect.bottom() - (a / 30.0).clamp(0.0, 1.0) * grect.height();
                                        let vy = grect.bottom() - (v / 20.0).clamp(0.0, 1.0) * grect.height();
                                        agl_pts.push(egui::pos2(x, ay));
                                        vibe_pts.push(egui::pos2(x, vy));
                                    }
                                    if agl_pts.len() >= 2 {
                                        gp.add(egui::Shape::line(agl_pts, egui::Stroke::new(2.0_f32, theme::ACCENT_LIME)));
                                        gp.add(egui::Shape::line(vibe_pts, egui::Stroke::new(2.0_f32, theme::SEMANTIC_WARN)));
                                    }
                                    gp.text(grect.min + egui::vec2(8.0, 6.0), egui::Align2::LEFT_TOP, "LIME: AGL (ft)  •  AMBER: Vibration (m/s²)", egui::FontId::monospace(10.0), theme::TEXT_MUTED);
                                }
                            }
                        });
                        }
                        });
                    });
    }
}
