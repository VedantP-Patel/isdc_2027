//! Layer 2: Dynamic Capability Scoring & Deterministic Workload Auction (`gcs-scheduler`)
//!
//! - Probes GPU tier, VRAM, panel refresh Hz, and Win32 `GetSystemPowerStatus`
//!   (AC vs. Battery vs. Windows Battery Saver).
//! - Supports 3-way `PowerProfile` (`Auto`, `CompetitionMax`, `Eco`).
//! - Runs a deterministic zero-consensus auction every 500 ms across N >= 1 nodes.

use gcs_protocol::{GpuTier, NodeCapabilityBeacon, PowerProfile, WorkloadTask};
use std::collections::HashMap;

#[derive(Clone, Debug)]
pub struct SystemPowerState {
    pub ac_power: bool,
    pub battery_pct: u8,
    pub battery_saver: bool,
}

impl Default for SystemPowerState {
    fn default() -> Self {
        Self {
            ac_power: true,
            battery_pct: 100,
            battery_saver: false,
        }
    }
}

/// Query real-time AC power, battery percentage, and Windows Battery Saver state.
pub fn query_system_power() -> SystemPowerState {
    #[cfg(windows)]
    {
        use windows_sys::Win32::System::Power::{GetSystemPowerStatus, SYSTEM_POWER_STATUS};
        let mut status: SYSTEM_POWER_STATUS = unsafe { core::mem::zeroed() };
        let ok = unsafe { GetSystemPowerStatus(&mut status) };
        if ok != 0 {
            return SystemPowerState {
                ac_power: status.ACLineStatus == 1,
                battery_pct: if status.BatteryLifePercent <= 100 {
                    status.BatteryLifePercent
                } else {
                    100
                },
                battery_saver: status.SystemStatusFlag == 1,
            };
        }
    }
    SystemPowerState::default()
}

/// Query the active Windows display refresh rate (e.g. 60 Hz or 144 Hz).
pub fn query_display_refresh_hz() -> u16 {
    #[cfg(windows)]
    {
        use windows_sys::Win32::Graphics::Gdi::{
            EnumDisplaySettingsW, DEVMODEW, ENUM_CURRENT_SETTINGS,
        };
        let mut dm: DEVMODEW = unsafe { core::mem::zeroed() };
        dm.dmSize = core::mem::size_of::<DEVMODEW>() as u16;
        let ok = unsafe { EnumDisplaySettingsW(core::ptr::null(), ENUM_CURRENT_SETTINGS, &mut dm) };
        if ok != 0 && dm.dmDisplayFrequency >= 24 && dm.dmDisplayFrequency <= 500 {
            return dm.dmDisplayFrequency as u16;
        }
    }
    60
}

/// Compute effective capability score for a node on a specific task.
pub fn score_node_for_task(node: &NodeCapabilityBeacon, task: WorkloadTask) -> f32 {
    let base_gpu: f32 = match node.gpu_tier {
        GpuTier::TensorRT => 100.0,
        GpuTier::Cuda => 75.0,
        GpuTier::DirectML => 48.0,
        GpuTier::MIGraphX => 42.0,
        GpuTier::Cpu => 12.0,
    };

    let vram_bonus = (node.free_vram_mb as f32 / 1024.0).min(16.0) * 2.5;
    let load_penalty = (node.gpu_util_pct as f32 * 0.25) + (node.cpu_util_pct as f32 * 0.15);

    // Power multiplier respecting the 3-way CompetitionMax / Auto / Eco override
    let power_mult = match node.power_profile {
        PowerProfile::CompetitionMax => 1.0,
        PowerProfile::Eco => 0.15,
        PowerProfile::Auto => {
            if node.battery_saver || node.battery_pct < 20 {
                0.15
            } else if !node.ac_power {
                0.50
            } else {
                1.0
            }
        }
    };

    let role_affinity = match task {
        WorkloadTask::HudRender | WorkloadTask::TtsAudioOut => {
            if node.is_pilot_pinned {
                10_000.0
            } else {
                1.0
            }
        }
        WorkloadTask::Cam1FpvAi => {
            if node.is_pilot_pinned {
                15.0
            } else {
                20.0
            }
        }
        WorkloadTask::Cam2NadirAiAndReticle => {
            // Strongly prefer non-pilot secondary GPU when N >= 2 so Pilot stays zero-latency
            if !node.is_pilot_pinned && base_gpu >= 40.0 {
                60.0
            } else {
                5.0
            }
        }
        WorkloadTask::SuperResAndFrameGen => {
            if node.gpu_tier >= GpuTier::Cuda {
                30.0
            } else {
                5.0
            }
        }
        WorkloadTask::TerrainMap3D => {
            if !node.is_pilot_pinned {
                60.0
            } else {
                5.0
            }
        }
        WorkloadTask::LogAnomalyAndPostProcess => {
            // iGPU / tertiary node excels at offloading log plotting & TTS/export
            if !node.is_pilot_pinned && node.gpu_tier <= GpuTier::DirectML {
                32.0
            } else if !node.is_pilot_pinned {
                18.0
            } else {
                4.0
            }
        }
    };

    ((base_gpu + vram_bonus - load_penalty).max(1.0) * power_mult) + role_affinity
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum MeshTopologyRole {
    SoloUnified,
    PilotPrimary,
    CoPilotInspection,
    SquadronDiagnostics,
}

impl MeshTopologyRole {
    pub fn label(self) -> &'static str {
        match self {
            MeshTopologyRole::SoloUnified => "SOLO (N=1)",
            MeshTopologyRole::PilotPrimary => "PILOT HUD",
            MeshTopologyRole::CoPilotInspection => "CO-PILOT AI/MAP",
            MeshTopologyRole::SquadronDiagnostics => "SQUADRON LOGS",
        }
    }
}

#[derive(Clone, Debug)]
pub struct AssignmentTable {
    pub node_count: usize,
    pub task_owners: HashMap<WorkloadTask, u64>,
    pub local_role: MeshTopologyRole,
}

const ALL_TASKS: [WorkloadTask; 7] = [
    WorkloadTask::HudRender,
    WorkloadTask::TtsAudioOut,
    WorkloadTask::Cam1FpvAi,
    WorkloadTask::Cam2NadirAiAndReticle,
    WorkloadTask::SuperResAndFrameGen,
    WorkloadTask::TerrainMap3D,
    WorkloadTask::LogAnomalyAndPostProcess,
];

/// Pure deterministic auction: every node independently produces the identical table.
pub fn compute_assignments(nodes: &[NodeCapabilityBeacon], local_node_id: u64) -> AssignmentTable {
    let mut sorted = nodes.to_vec();
    sorted.sort_by_key(|n| n.node_id);

    let mut task_owners = HashMap::new();
    for task in ALL_TASKS {
        if task.is_pinned() {
            task_owners.insert(task, local_node_id);
            continue;
        }
        let winner = sorted
            .iter()
            .max_by(|a, b| {
                let sa = score_node_for_task(a, task);
                let sb = score_node_for_task(b, task);
                sa.total_cmp(&sb).then_with(|| b.node_id.cmp(&a.node_id))
            })
            .map(|n| n.node_id)
            .unwrap_or(local_node_id);
        task_owners.insert(task, winner);
    }

    let node_count = sorted.len().max(1);
    let local_role = if node_count == 1 {
        MeshTopologyRole::SoloUnified
    } else if sorted
        .iter()
        .any(|n| n.node_id == local_node_id && n.is_pilot_pinned)
    {
        MeshTopologyRole::PilotPrimary
    } else if task_owners.get(&WorkloadTask::Cam2NadirAiAndReticle) == Some(&local_node_id) {
        MeshTopologyRole::CoPilotInspection
    } else {
        MeshTopologyRole::SquadronDiagnostics
    };

    AssignmentTable {
        node_count,
        task_owners,
        local_role,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mk_node(id: u64, tier: GpuTier, pilot: bool, profile: PowerProfile) -> NodeCapabilityBeacon {
        NodeCapabilityBeacon {
            node_id: id,
            hostname: format!("node-{id}"),
            gpu_tier: tier,
            gpu_name: tier.label().to_string(),
            free_vram_mb: 6144,
            gpu_util_pct: 15,
            cpu_util_pct: 12,
            ac_power: true,
            battery_pct: 90,
            battery_saver: false,
            power_profile: profile,
            panel_hz: 144,
            has_lora_usb: pilot,
            has_bench_hid: false,
            is_pilot_pinned: pilot,
            active_links: vec!["APIPA 169.254.1.1".to_string()],
        }
    }

    #[test]
    fn n1_solo_owns_everything() {
        let a = mk_node(1, GpuTier::TensorRT, true, PowerProfile::CompetitionMax);
        let table = compute_assignments(&[a], 1);
        assert_eq!(table.node_count, 1);
        assert_eq!(table.local_role, MeshTopologyRole::SoloUnified);
        for task in ALL_TASKS {
            assert_eq!(table.task_owners.get(&task), Some(&1));
        }
    }

    #[test]
    fn n2_offloads_cam2_and_map_to_copilot_and_falls_back_on_disconnect() {
        let pilot = mk_node(1, GpuTier::TensorRT, true, PowerProfile::CompetitionMax);
        let copilot = mk_node(2, GpuTier::Cuda, false, PowerProfile::CompetitionMax);

        let table_n2 = compute_assignments(&[pilot.clone(), copilot], 1);
        assert_eq!(table_n2.node_count, 2);
        assert_eq!(table_n2.task_owners.get(&WorkloadTask::HudRender), Some(&1));
        assert_eq!(
            table_n2
                .task_owners
                .get(&WorkloadTask::Cam2NadirAiAndReticle),
            Some(&2)
        );
        assert_eq!(
            table_n2.task_owners.get(&WorkloadTask::TerrainMap3D),
            Some(&2)
        );

        // Simulate hot-leave of node 2 -> node 1 absorbs immediately
        let table_fallback = compute_assignments(&[pilot], 1);
        assert_eq!(
            table_fallback
                .task_owners
                .get(&WorkloadTask::Cam2NadirAiAndReticle),
            Some(&1)
        );
    }

    #[test]
    fn battery_saver_sheds_tasks_unless_competition_max_override() {
        let mut node_a = mk_node(1, GpuTier::TensorRT, true, PowerProfile::Auto);
        node_a.ac_power = false;
        node_a.battery_saver = true;
        let node_b = mk_node(2, GpuTier::DirectML, false, PowerProfile::Auto);

        let table = compute_assignments(&[node_a.clone(), node_b], 1);
        assert_eq!(table.task_owners.get(&WorkloadTask::Cam1FpvAi), Some(&2));

        // With CompetitionMax override on battery, node_a retains full 1.0x score
        node_a.power_profile = PowerProfile::CompetitionMax;
        assert!(score_node_for_task(&node_a, WorkloadTask::SuperResAndFrameGen) > 100.0);
    }
}
