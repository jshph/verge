//! Machine profiles: kinematics, printable volume, thermal limits, and 3D printhead clearance envelope.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FirmwareType {
    Marlin,
    Klipper,
    Bambu,
}

/// 3D clearance geometry of the nozzle, heater block, and fan shroud relative to the nozzle tip.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct PrintheadEnvelope {
    pub tip_radius: f64,
    pub cone_angle_deg: f64,
    pub shroud_clearance_z: f64,
    pub shroud_radius: f64,
    pub gantry_clearance_z: f64,
}

impl Default for PrintheadEnvelope {
    fn default() -> Self {
        Self {
            tip_radius: 0.5,
            cone_angle_deg: 42.0,
            shroud_clearance_z: 2.8,
            shroud_radius: 24.0,
            gantry_clearance_z: 18.0,
        }
    }
}

impl PrintheadEnvelope {
    /// Minimum Z clearance (mm above nozzle tip) of the printhead at radial distance `radius_mm`.
    #[inline]
    pub fn clearance_z(&self, radius_mm: f64) -> f64 {
        if radius_mm <= self.tip_radius {
            return 0.0;
        }
        let cone_z = (radius_mm - self.tip_radius) * self.cone_angle_deg.to_radians().tan();
        if radius_mm <= self.shroud_radius {
            cone_z.min(self.shroud_clearance_z)
        } else {
            self.gantry_clearance_z
        }
    }
}

/// 2D XY polygon on the build plate that the nozzle/extrusion must not enter
/// (e.g. filament cutter lever, bed clip, purge wiper corner).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MachineExclusionZone {
    pub name: String,
    pub polygon_xy: Vec<[f64; 2]>,
}

/// Physical thermal, retraction, and bead-geometry limits of the extruder/hotend.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ExtruderLimits {
    pub max_retract_distance: f64,
    pub min_nozzle_temp: f64,
    pub max_nozzle_temp: f64,
    pub max_bed_temp: f64,
    pub min_line_width_ratio: f64,
    pub max_line_width_ratio: f64,
    pub min_layer_height_ratio: f64,
    pub max_layer_height_ratio: f64,
}

impl Default for ExtruderLimits {
    fn default() -> Self {
        Self {
            max_retract_distance: 2.5,
            min_nozzle_temp: 160.0,
            max_nozzle_temp: 300.0,
            max_bed_temp: 120.0,
            min_line_width_ratio: 0.6,
            max_line_width_ratio: 2.2,
            min_layer_height_ratio: 0.15,
            max_layer_height_ratio: 0.85,
        }
    }
}

/// Thermal and polymer-specific material parameters for weld-strength and cooling physics.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MaterialProfile {
    pub name: String,
    pub t_glass_c: f64,
    pub t_slump_c: f64,
    pub tau_cool_s: f64,
    pub t_ambient_c: f64,
}

impl MaterialProfile {
    pub fn pla() -> Self {
        Self {
            name: "PLA".into(),
            t_glass_c: 60.0,
            t_slump_c: 165.0,
            tau_cool_s: 12.0,
            t_ambient_c: 40.0,
        }
    }

    pub fn petg() -> Self {
        Self {
            name: "PETG".into(),
            t_glass_c: 80.0,
            t_slump_c: 185.0,
            tau_cool_s: 14.0,
            t_ambient_c: 45.0,
        }
    }

    pub fn abs() -> Self {
        Self {
            name: "ABS".into(),
            t_glass_c: 105.0,
            t_slump_c: 200.0,
            tau_cool_s: 18.0,
            t_ambient_c: 60.0,
        }
    }

    pub fn tpu() -> Self {
        Self {
            name: "TPU".into(),
            t_glass_c: 45.0,
            t_slump_c: 155.0,
            tau_cool_s: 13.0,
            t_ambient_c: 38.0,
        }
    }
}

impl Default for MaterialProfile {
    fn default() -> Self {
        Self::pla()
    }
}

fn default_max_jerk() -> f64 {
    50_000.0
}

fn default_max_z_accel() -> f64 {
    500.0
}

/// Physical, kinematic, thermal, and dialect specification of a 3D printer.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MachineProfile {
    pub name: String,
    pub firmware: FirmwareType,
    pub bed_size: [f64; 2],
    pub printable_height: f64,
    pub origin: [f64; 2],
    pub bed_slinger_y: bool,
    pub nozzle_diameter: f64,
    pub filament_diameter: f64,

    // Kinematics (Klipper-style look-ahead + S-curve parameters)
    pub max_velocity: f64,
    pub max_z_velocity: f64,
    pub max_accel: f64,
    #[serde(default = "default_max_jerk")]
    pub max_jerk: f64,
    #[serde(default = "default_max_z_accel")]
    pub max_z_accel: f64,
    pub square_corner_velocity: f64,
    pub max_volumetric_flow: f64,
    pub max_retract_speed: f64,

    // Multi-axis rotary capability (0.0 for 3-axis machines)
    #[serde(default)]
    pub max_tilt_deg: f64,

    // Thermal & cooling
    pub min_layer_time: f64,
    pub min_print_speed: f64,
    pub fan_spinup_time: f64,
    #[serde(default)]
    pub material: MaterialProfile,

    // 3D collision envelope
    pub printhead: PrintheadEnvelope,

    // Declarative machine safety zones, park/purge locations, and extruder limits
    #[serde(default)]
    pub exclusion_zones: Vec<MachineExclusionZone>,
    pub park_position: [f64; 2],
    pub purge_position: [f64; 2],
    #[serde(default)]
    pub extruder: ExtruderLimits,
}

impl MachineProfile {
    /// `(xmin, xmax, ymin, ymax)` in object coordinates.
    #[inline]
    pub fn bed_bounds_object(&self) -> (f64, f64, f64, f64) {
        let (ox, oy) = (self.origin[0], self.origin[1]);
        let (bx, by) = (self.bed_size[0], self.bed_size[1]);
        (-ox, bx - ox, -oy, by - oy)
    }

    pub fn with_material(mut self, material: MaterialProfile) -> Self {
        self.material = material;
        self
    }

    pub fn with_5axis(mut self, max_tilt_deg: f64) -> Self {
        self.max_tilt_deg = max_tilt_deg.max(0.0);
        self
    }

    pub fn from_json_str(s: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(s)
    }

    pub fn to_json_pretty(&self) -> Result<String, serde_json::Error> {
        serde_json::to_string_pretty(self)
    }

    pub fn bambu_a1_mini() -> Self {
        Self {
            name: "Bambu Lab A1 mini 0.4 nozzle".into(),
            firmware: FirmwareType::Bambu,
            bed_size: [180.0, 180.0],
            printable_height: 180.0,
            origin: [90.0, 90.0],
            bed_slinger_y: true,
            nozzle_diameter: 0.4,
            filament_diameter: 1.75,
            max_velocity: 500.0,
            max_z_velocity: 15.0,
            max_accel: 10000.0,
            max_jerk: 50_000.0,
            max_z_accel: 500.0,
            square_corner_velocity: 8.0,
            max_volumetric_flow: 21.0,
            max_retract_speed: 50.0,
            max_tilt_deg: 0.0,
            min_layer_time: 6.0,
            min_print_speed: 10.0,
            fan_spinup_time: 1.2,
            material: MaterialProfile::pla(),
            printhead: PrintheadEnvelope {
                tip_radius: 0.5,
                cone_angle_deg: 42.0,
                shroud_clearance_z: 2.6,
                shroud_radius: 22.0,
                gantry_clearance_z: 18.0,
            },
            exclusion_zones: vec![MachineExclusionZone {
                name: "filament_cutter_corner".into(),
                polygon_xy: vec![
                    [-90.0, -90.0],
                    [-78.0, -90.0],
                    [-78.0, -78.0],
                    [-90.0, -78.0],
                ],
            }],
            park_position: [-75.0, 75.0],
            purge_position: [75.0, 75.0],
            extruder: ExtruderLimits::default(),
        }
    }

    pub fn bambu_p1s() -> Self {
        Self {
            name: "Bambu Lab P1S 0.4 nozzle".into(),
            firmware: FirmwareType::Bambu,
            bed_size: [256.0, 256.0],
            printable_height: 256.0,
            origin: [128.0, 128.0],
            bed_slinger_y: false,
            nozzle_diameter: 0.4,
            filament_diameter: 1.75,
            max_velocity: 500.0,
            max_z_velocity: 20.0,
            max_accel: 10000.0,
            max_jerk: 60_000.0,
            max_z_accel: 600.0,
            square_corner_velocity: 9.0,
            max_volumetric_flow: 21.0,
            max_retract_speed: 50.0,
            max_tilt_deg: 0.0,
            min_layer_time: 6.0,
            min_print_speed: 10.0,
            fan_spinup_time: 1.2,
            material: MaterialProfile::pla(),
            printhead: PrintheadEnvelope {
                tip_radius: 0.5,
                cone_angle_deg: 42.0,
                shroud_clearance_z: 2.8,
                shroud_radius: 25.0,
                gantry_clearance_z: 18.0,
            },
            exclusion_zones: vec![MachineExclusionZone {
                name: "filament_cutter_corner".into(),
                polygon_xy: vec![
                    [-128.0, -128.0],
                    [-110.0, -128.0],
                    [-110.0, -110.0],
                    [-128.0, -110.0],
                ],
            }],
            park_position: [-110.0, 110.0],
            purge_position: [110.0, 110.0],
            extruder: ExtruderLimits::default(),
        }
    }

    pub fn voron_24_klipper() -> Self {
        Self {
            name: "Voron 2.4 300 0.4 nozzle".into(),
            firmware: FirmwareType::Klipper,
            bed_size: [300.0, 300.0],
            printable_height: 280.0,
            origin: [150.0, 150.0],
            bed_slinger_y: false,
            nozzle_diameter: 0.4,
            filament_diameter: 1.75,
            max_velocity: 400.0,
            max_z_velocity: 25.0,
            max_accel: 8000.0,
            max_jerk: 50_000.0,
            max_z_accel: 500.0,
            square_corner_velocity: 5.0,
            max_volumetric_flow: 24.0,
            max_retract_speed: 60.0,
            max_tilt_deg: 0.0,
            min_layer_time: 5.0,
            min_print_speed: 10.0,
            fan_spinup_time: 1.2,
            material: MaterialProfile::pla(),
            printhead: PrintheadEnvelope {
                tip_radius: 0.6,
                cone_angle_deg: 45.0,
                shroud_clearance_z: 3.5,
                shroud_radius: 26.0,
                gantry_clearance_z: 20.0,
            },
            exclusion_zones: Vec::new(),
            park_position: [-130.0, 130.0],
            purge_position: [130.0, 130.0],
            extruder: ExtruderLimits::default(),
        }
    }
}
