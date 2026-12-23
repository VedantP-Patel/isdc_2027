//! ArduPilot / PX4 parameter XML metadata and built-in core catalog.

/// Owned parameter metadata entry (populated from Mission Planner XML or built-in core table).
#[derive(Clone, Debug)]
pub struct ParamMetaItem {
    pub name: String,
    pub display_name: String,
    pub description: String,
    pub range: String,
    pub units: String,
    pub values: String,
    pub bitmask: String,
    pub default_val: f32,
}

fn extract_xml_tag(block: &str, tag: &str) -> String {
    let open = format!("<{tag}>");
    let close = format!("</{tag}>");
    if let Some(s) = block.find(&open) {
        let rest = &block[s + open.len()..];
        if let Some(e) = rest.find(&close) {
            return rest[..e].trim().to_string();
        }
    }
    String::new()
}

/// Fast zero-dependency parser for Mission Planner's `ParameterMetaDataBackup.xml`.
pub fn load_mp_param_metadata_from_xml(xml: &str) -> Vec<ParamMetaItem> {
    let mut out = Vec::new();
    let section = if let Some(s) = xml.find("<ArduCopter2>") {
        let rest = &xml[s + 13..];
        if let Some(e) = rest.find("</ArduCopter2>") {
            &rest[..e]
        } else {
            rest
        }
    } else {
        xml
    };

    let mut pos = 0usize;
    while let Some(rel_start) = section[pos..].find('<') {
        let tag_start = pos + rel_start;
        let after = &section[tag_start + 1..];
        if after.starts_with('/') || after.starts_with('?') || after.starts_with('!') {
            pos = tag_start + 1;
            continue;
        }
        let Some(tag_end_rel) = after.find('>') else {
            break;
        };
        let tag_name = after[..tag_end_rel].trim();
        if tag_name.contains(' ')
            || tag_name.is_empty()
            || matches!(
                tag_name,
                "DisplayName"
                    | "Description"
                    | "Range"
                    | "Units"
                    | "Values"
                    | "Bitmask"
                    | "User"
                    | "Increment"
                    | "RebootRequired"
            )
        {
            pos = tag_start + 1 + tag_end_rel;
            continue;
        }
        let close_tag = format!("</{tag_name}>");
        let body_start = tag_start + 1 + tag_end_rel;
        if let Some(close_rel) = section[body_start..].find(&close_tag) {
            let block = &section[body_start..body_start + close_rel];
            let display_name = extract_xml_tag(block, "DisplayName");
            if !display_name.is_empty() {
                out.push(ParamMetaItem {
                    name: tag_name.to_string(),
                    display_name,
                    description: extract_xml_tag(block, "Description"),
                    range: extract_xml_tag(block, "Range"),
                    units: extract_xml_tag(block, "Units"),
                    values: extract_xml_tag(block, "Values"),
                    bitmask: extract_xml_tag(block, "Bitmask"),
                    default_val: 0.0,
                });
            }
            pos = body_start + close_rel + close_tag.len();
        } else {
            pos = body_start;
        }
    }
    out
}

/// Loads installed Mission Planner `ParameterMetaDataBackup.xml` if available, else returns core dictionary.
pub fn load_installed_mp_metadata() -> Vec<ParamMetaItem> {
    let mp_path =
        std::path::Path::new(r"C:\Program Files (x86)\Mission Planner\ParameterMetaDataBackup.xml");
    if let Ok(xml) = std::fs::read_to_string(mp_path) {
        let parsed = load_mp_param_metadata_from_xml(&xml);
        if !parsed.is_empty() {
            return parsed;
        }
    }
    core_param_metadata()
        .into_iter()
        .map(|p| ParamMetaItem {
            name: p.name.to_string(),
            display_name: p.display_name.to_string(),
            description: p.description.to_string(),
            range: p.range.to_string(),
            units: p.units.to_string(),
            values: String::new(),
            bitmask: String::new(),
            default_val: p.default_val,
        })
        .collect()
}

/// ArduPilot / PX4 parameter metadata entry (mirrors Mission Planner `ParameterMetaDataBackup.xml`).
#[derive(Clone, Debug)]
pub struct ParamMetaEntry {
    pub name: &'static str,
    pub display_name: &'static str,
    pub description: &'static str,
    pub range: &'static str,
    pub units: &'static str,
    pub default_val: f32,
}

/// Built-in core ArduPilot/PX4 parameter metadata dictionary (zero external file dependency).
pub fn core_param_metadata() -> Vec<ParamMetaEntry> {
    vec![
        ParamMetaEntry {
            name: "ATC_RAT_RLL_P",
            display_name: "Roll Rate P",
            description: "Roll axis rate controller P gain",
            range: "0.01..0.50",
            units: "",
            default_val: 0.135,
        },
        ParamMetaEntry {
            name: "ATC_RAT_RLL_I",
            display_name: "Roll Rate I",
            description: "Roll axis rate controller I gain",
            range: "0.01..2.00",
            units: "",
            default_val: 0.135,
        },
        ParamMetaEntry {
            name: "ATC_RAT_RLL_D",
            display_name: "Roll Rate D",
            description: "Roll axis rate controller D gain",
            range: "0.00..0.05",
            units: "",
            default_val: 0.0036,
        },
        ParamMetaEntry {
            name: "ATC_RAT_PIT_P",
            display_name: "Pitch Rate P",
            description: "Pitch axis rate controller P gain",
            range: "0.01..0.50",
            units: "",
            default_val: 0.135,
        },
        ParamMetaEntry {
            name: "ATC_RAT_PIT_I",
            display_name: "Pitch Rate I",
            description: "Pitch axis rate controller I gain",
            range: "0.01..2.00",
            units: "",
            default_val: 0.135,
        },
        ParamMetaEntry {
            name: "ATC_RAT_PIT_D",
            display_name: "Pitch Rate D",
            description: "Pitch axis rate controller D gain",
            range: "0.00..0.05",
            units: "",
            default_val: 0.0036,
        },
        ParamMetaEntry {
            name: "ATC_RAT_YAW_P",
            display_name: "Yaw Rate P",
            description: "Yaw axis rate controller P gain",
            range: "0.10..2.50",
            units: "",
            default_val: 0.180,
        },
        ParamMetaEntry {
            name: "MOT_THST_HOVER",
            display_name: "Hover Throttle",
            description: "Learned mid-throttle hover ratio (0.125..0.6875)",
            range: "0.125..0.687",
            units: "",
            default_val: 0.35,
        },
        ParamMetaEntry {
            name: "INS_GYRO_FILTER",
            display_name: "Gyro Low-Pass",
            description: "Gyro low-pass filter cutoff frequency",
            range: "5..256",
            units: "Hz",
            default_val: 20.0,
        },
        ParamMetaEntry {
            name: "INS_HNTCH_ENABLE",
            display_name: "Harmonic Notch Enable",
            description: "Enable dynamic harmonic notch filter on gyro",
            range: "0..1",
            units: "bool",
            default_val: 1.0,
        },
        ParamMetaEntry {
            name: "INS_HNTCH_MODE",
            display_name: "Harmonic Notch Mode",
            description: "0=Fixed, 1=Throttle, 3=ESC, 4=FFT Dynamic",
            range: "0..5",
            units: "enum",
            default_val: 4.0,
        },
        ParamMetaEntry {
            name: "INS_HNTCH_FREQ",
            display_name: "Notch Center Freq",
            description: "Base notch center frequency",
            range: "10..500",
            units: "Hz",
            default_val: 85.0,
        },
        ParamMetaEntry {
            name: "INS_HNTCH_BW",
            display_name: "Notch Bandwidth",
            description: "Harmonic notch filter bandwidth",
            range: "5..250",
            units: "Hz",
            default_val: 40.0,
        },
        ParamMetaEntry {
            name: "FFT_ENABLE",
            display_name: "In-Flight FFT Enable",
            description: "Enable real-time gyro FFT noise tracker",
            range: "0..1",
            units: "bool",
            default_val: 1.0,
        },
        ParamMetaEntry {
            name: "FFT_MINHZ",
            display_name: "FFT Min Freq",
            description: "Minimum tracked motor noise frequency",
            range: "10..200",
            units: "Hz",
            default_val: 50.0,
        },
        ParamMetaEntry {
            name: "FFT_MAXHZ",
            display_name: "FFT Max Freq",
            description: "Maximum tracked motor noise frequency",
            range: "50..500",
            units: "Hz",
            default_val: 350.0,
        },
        ParamMetaEntry {
            name: "FENCE_ENABLE",
            display_name: "GeoFence Enable",
            description: "Enable cylindrical/polygon safety geofence",
            range: "0..1",
            units: "bool",
            default_val: 1.0,
        },
        ParamMetaEntry {
            name: "FENCE_ALT_MAX",
            display_name: "Fence Max Alt",
            description: "Maximum altitude above home before RTL",
            range: "10..1000",
            units: "m",
            default_val: 120.0,
        },
        ParamMetaEntry {
            name: "FENCE_RADIUS",
            display_name: "Fence Radius",
            description: "Maximum horizontal radius from home",
            range: "30..10000",
            units: "m",
            default_val: 300.0,
        },
        ParamMetaEntry {
            name: "FS_BATT_ENABLE",
            display_name: "Battery Failsafe",
            description: "0=Disabled, 1=Land, 2=RTL",
            range: "0..2",
            units: "enum",
            default_val: 2.0,
        },
        ParamMetaEntry {
            name: "BATT_LOW_VOLT",
            display_name: "Batt Low Voltage",
            description: "Voltage triggering low battery failsafe",
            range: "0..60",
            units: "V",
            default_val: 14.0,
        },
        ParamMetaEntry {
            name: "BATT_CRT_VOLT",
            display_name: "Batt Critical Volt",
            description: "Voltage triggering critical immediate Land",
            range: "0..60",
            units: "V",
            default_val: 13.2,
        },
        ParamMetaEntry {
            name: "BATT_CAPACITY",
            display_name: "Battery Capacity",
            description: "Total pack capacity for mAh predictor",
            range: "500..30000",
            units: "mAh",
            default_val: 5200.0,
        },
        ParamMetaEntry {
            name: "FS_THR_ENABLE",
            display_name: "Radio Failsafe",
            description: "0=Disabled, 1=RTL, 2=Continue Auto, 3=Land",
            range: "0..5",
            units: "enum",
            default_val: 1.0,
        },
        ParamMetaEntry {
            name: "FS_THR_VALUE",
            display_name: "Radio FS PWM",
            description: "Ch3 PWM threshold below which radio FS triggers",
            range: "910..1100",
            units: "us",
            default_val: 975.0,
        },
        ParamMetaEntry {
            name: "FS_GCS_ENABLE",
            display_name: "GCS Failsafe",
            description: "0=Disabled, 1=RTL, 2=Continue Auto, 5=SmartRTL",
            range: "0..5",
            units: "enum",
            default_val: 0.0,
        },
        ParamMetaEntry {
            name: "WPNAV_SPEED",
            display_name: "Waypoint Speed",
            description: "Horizontal speed in Auto missions",
            range: "100..2000",
            units: "cm/s",
            default_val: 500.0,
        },
        ParamMetaEntry {
            name: "LOIT_SPEED",
            display_name: "Loiter Max Speed",
            description: "Max horizontal speed in Loiter",
            range: "20..3500",
            units: "cm/s",
            default_val: 1250.0,
        },
        ParamMetaEntry {
            name: "EK3_SRC1_POSXY",
            display_name: "EKF3 PosXY Source",
            description: "0=None, 3=GPS, 4=Beacon, 6=ExternalNav",
            range: "0..6",
            units: "enum",
            default_val: 3.0,
        },
        ParamMetaEntry {
            name: "ARMING_CHECK",
            display_name: "Pre-Arm Checks",
            description: "Bitmask of ArduPilot pre-arm safety checks (1=All)",
            range: "0..1048575",
            units: "bitmask",
            default_val: 1.0,
        },
        ParamMetaEntry {
            name: "SERVO9_FUNCTION",
            display_name: "Aux9 Function",
            description: "0=Disabled, 10=CamTrigger, 28=Gripper/Drop",
            range: "0..140",
            units: "enum",
            default_val: 28.0,
        },
        ParamMetaEntry {
            name: "BARO_PROBE_EXT",
            display_name: "External Baro Probe",
            description: "Bitmask of external I2C baros (0=None/Lua, 2=BMP280/BME280)",
            range: "0..1023",
            units: "bitmask",
            default_val: 2.0,
        },
        ParamMetaEntry {
            name: "BARO_EXT_BUS",
            display_name: "External Baro I2C Bus",
            description: "I2C bus index for external baro (-1=Auto scan all ext buses)",
            range: "-1..3",
            units: "bus",
            default_val: -1.0,
        },
        ParamMetaEntry {
            name: "BARO_PRIMARY",
            display_name: "Primary Barometer",
            description: "0=Internal Baro1 (MS5611), 1=External Baro2 (I2C BME280)",
            range: "0..2",
            units: "idx",
            default_val: 0.0,
        },
        ParamMetaEntry {
            name: "SCR_ENABLE",
            display_name: "Lua Scripting Enable",
            description: "1=Enable APM/scripts Lua drivers (e.g. bme280_atmo.lua)",
            range: "0..1",
            units: "bool",
            default_val: 0.0,
        },
    ]
}
