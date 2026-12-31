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

fn default_max_flow_slew_rate() -> f64 {
    80.0
}

fn default_min_width_to_height_ratio() -> f64 {
    1.05
}

fn default_pressure_advance() -> f64 {
    0.020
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
    #[serde(default = "default_max_flow_slew_rate")]
    pub max_flow_slew_rate: f64,
    #[serde(default = "default_min_width_to_height_ratio")]
    pub min_width_to_height_ratio: f64,
    #[serde(default = "default_pressure_advance")]
    pub pressure_advance: f64,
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
            max_flow_slew_rate: 80.0,
            min_width_to_height_ratio: 1.05,
            pressure_advance: default_pressure_advance(),
        }
    }
}

fn default_nozzle_temp_c() -> f64 {
    215.0
}

fn default_bed_temp_c() -> f64 {
    60.0
}

fn default_max_fan_speed_pct() -> f64 {
    100.0
}

fn default_layer0_fan_speed_pct() -> f64 {
    0.0
}

fn default_thermal_conductivity_w_mk() -> f64 {
    0.16
}

fn default_h_nat_w_m2k() -> f64 {
    18.0
}

fn default_h_forced_w_m2k() -> f64 {
    55.0
}

/// Thermal and polymer-specific material parameters for weld-strength and cooling physics.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MaterialProfile {
    pub name: String,
    pub t_glass_c: f64,
    pub t_slump_c: f64,
    pub tau_cool_s: f64,
    pub t_ambient_c: f64,
    #[serde(default = "default_nozzle_temp_c")]
    pub default_nozzle_temp_c: f64,
    #[serde(default = "default_bed_temp_c")]
    pub default_bed_temp_c: f64,
    #[serde(default = "default_max_fan_speed_pct")]
    pub max_fan_speed_pct: f64,
    #[serde(default = "default_layer0_fan_speed_pct")]
    pub layer0_fan_speed_pct: f64,
    #[serde(default = "default_thermal_conductivity_w_mk")]
    pub thermal_conductivity_w_mk: f64,
    #[serde(default = "default_h_nat_w_m2k")]
    pub h_nat_w_m2k: f64,
    #[serde(default = "default_h_forced_w_m2k")]
    pub h_forced_w_m2k: f64,
}

impl MaterialProfile {
    pub fn pla() -> Self {
        Self {
            name: "PLA".into(),
            t_glass_c: 60.0,
            t_slump_c: 165.0,
            tau_cool_s: 12.0,
            t_ambient_c: 40.0,
            default_nozzle_temp_c: 215.0,
            default_bed_temp_c: 60.0,
            max_fan_speed_pct: 100.0,
            layer0_fan_speed_pct: 0.0,
            thermal_conductivity_w_mk: 0.15,
            h_nat_w_m2k: 18.0,
            h_forced_w_m2k: 55.0,
        }
    }

    pub fn petg() -> Self {
        Self {
            name: "PETG".into(),
            t_glass_c: 80.0,
            t_slump_c: 185.0,
            tau_cool_s: 14.0,
            t_ambient_c: 45.0,
            default_nozzle_temp_c: 245.0,
            default_bed_temp_c: 80.0,
            max_fan_speed_pct: 50.0,
            layer0_fan_speed_pct: 0.0,
            thermal_conductivity_w_mk: 0.17,
            h_nat_w_m2k: 18.0,
            h_forced_w_m2k: 55.0,
        }
    }

    pub fn abs() -> Self {
        Self {
            name: "ABS".into(),
            t_glass_c: 105.0,
            t_slump_c: 200.0,
            tau_cool_s: 18.0,
            t_ambient_c: 60.0,
            default_nozzle_temp_c: 260.0,
            default_bed_temp_c: 105.0,
            max_fan_speed_pct: 30.0,
            layer0_fan_speed_pct: 0.0,
            thermal_conductivity_w_mk: 0.19,
            h_nat_w_m2k: 18.0,
            h_forced_w_m2k: 55.0,
        }
    }

    pub fn tpu() -> Self {
        Self {
            name: "TPU".into(),
            t_glass_c: 45.0,
            t_slump_c: 155.0,
            tau_cool_s: 13.0,
            t_ambient_c: 38.0,
            default_nozzle_temp_c: 225.0,
            default_bed_temp_c: 50.0,
            max_fan_speed_pct: 80.0,
            layer0_fan_speed_pct: 0.0,
            thermal_conductivity_w_mk: 0.18,
            h_nat_w_m2k: 18.0,
            h_forced_w_m2k: 55.0,
        }
    }
}

impl Default for MaterialProfile {
    fn default() -> Self {
        Self::pla()
    }
}

fn default_aux_fan_index() -> u8 {
    2
}

fn default_chamber_fan_index() -> u8 {
    3
}

/// Auxiliary and chamber cooling fan configuration for multi-fan printers.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct FanConfig {
    #[serde(default)]
    pub has_aux_fan: bool,
    #[serde(default)]
    pub has_chamber_fan: bool,
    #[serde(default = "default_aux_fan_index")]
    pub aux_fan_index: u8,
    #[serde(default = "default_chamber_fan_index")]
    pub chamber_fan_index: u8,
}

impl Default for FanConfig {
    fn default() -> Self {
        Self {
            has_aux_fan: false,
            has_chamber_fan: false,
            aux_fan_index: 2,
            chamber_fan_index: 3,
        }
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
    pub fans: FanConfig,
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

    // Optional start/end G-code templates (supporting `{nozzle_temp}` and `{bed_temp}` placeholders)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_gcode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub end_gcode: Option<String>,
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

    /// Effective extruder pressure-advance time constant (seconds) used as the
    /// minimum physical response window for volumetric flow-slew evaluation.
    #[inline]
    pub fn flow_slew_time_constant_s(&self) -> f64 {
        let pa = self.extruder.pressure_advance;
        let base = if pa.is_finite() && pa > 0.0 {
            pa
        } else {
            0.020
        };
        base.clamp(0.015, 0.080)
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
            fans: FanConfig::default(),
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
            start_gcode: Some(
                "; Bambu Lab A1 mini start G-code\n\
                 M140 S{bed_temp} ; start bed heating\n\
                 M104 S{nozzle_temp} ; start nozzle heating\n\
                 G28 ; home all axes\n\
                 M190 S{bed_temp} ; wait for bed temp\n\
                 M109 S{nozzle_temp} ; wait for nozzle temp"
                    .into(),
            ),
            end_gcode: Some(
                "; Bambu Lab A1 mini end G-code\n\
                 G1 E-2.0 F1800 ; retract filament\n\
                 G91 ; relative positioning\n\
                 G1 Z10 F600 ; lift nozzle\n\
                 G90 ; absolute positioning\n\
                 G0 X15 Y165 F6000 ; park head and present bed\n\
                 M106 P1 S0 ; part cooling fan off\n\
                 M104 S0 ; nozzle heater off\n\
                 M140 S0 ; bed heater off\n\
                 M84 ; disable steppers"
                    .into(),
            ),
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
            fans: FanConfig {
                has_aux_fan: true,
                has_chamber_fan: true,
                aux_fan_index: 2,
                chamber_fan_index: 3,
            },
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
            start_gcode: Some(
                "; Bambu Lab P1S start G-code\n\
                 M140 S{bed_temp} ; start bed heating\n\
                 M104 S{nozzle_temp} ; start nozzle heating\n\
                 G28 ; home all axes\n\
                 M190 S{bed_temp} ; wait for bed temp\n\
                 M109 S{nozzle_temp} ; wait for nozzle temp"
                    .into(),
            ),
            end_gcode: Some(
                "; Bambu Lab P1S end G-code\n\
                 G1 E-2.0 F1800 ; retract filament\n\
                 G91 ; relative positioning\n\
                 G1 Z10 F600 ; lift nozzle\n\
                 G90 ; absolute positioning\n\
                 G0 X18 Y238 F6000 ; park head safely\n\
                 M106 P1 S0 ; part cooling fan off\n\
                 M104 S0 ; nozzle heater off\n\
                 M140 S0 ; bed heater off\n\
                 M84 ; disable steppers"
                    .into(),
            ),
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
            fans: FanConfig::default(),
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
            start_gcode: Some(
                "; Voron 2.4 Klipper start G-code\n\
                 PRINT_START EXTRUDER={nozzle_temp} BED={bed_temp}"
                    .into(),
            ),
            end_gcode: Some(
                "; Voron 2.4 Klipper end G-code\n\
                 G1 E-2.0 F1800 ; retract filament\n\
                 G91 ; relative positioning\n\
                 G1 Z10 F600 ; lift nozzle\n\
                 G90 ; absolute positioning\n\
                 G0 X20 Y280 F6000 ; park rear-left\n\
                 M107 ; part cooling fan off\n\
                 M104 S0 ; nozzle heater off\n\
                 M140 S0 ; bed heater off\n\
                 PRINT_END ; Klipper end macro (preserves flying gantry)"
                    .into(),
            ),
        }
    }

    pub fn prusa_mk4() -> Self {
        Self {
            name: "Prusa MK4 0.4 nozzle".into(),
            firmware: FirmwareType::Marlin,
            bed_size: [250.0, 210.0],
            printable_height: 220.0,
            origin: [125.0, 105.0],
            bed_slinger_y: true,
            nozzle_diameter: 0.4,
            filament_diameter: 1.75,
            max_velocity: 400.0,
            max_z_velocity: 12.0,
            max_accel: 12000.0,
            max_jerk: 50_000.0,
            max_z_accel: 400.0,
            square_corner_velocity: 8.0,
            max_volumetric_flow: 24.0,
            max_retract_speed: 50.0,
            max_tilt_deg: 0.0,
            min_layer_time: 6.0,
            min_print_speed: 10.0,
            fan_spinup_time: 1.2,
            fans: FanConfig::default(),
            material: MaterialProfile::pla(),
            printhead: PrintheadEnvelope::default(),
            exclusion_zones: Vec::new(),
            park_position: [-115.0, 95.0],
            purge_position: [115.0, 95.0],
            extruder: ExtruderLimits::default(),
            start_gcode: Some(
                "; Prusa MK4 start G-code\n\
                 M140 S{bed_temp} ; start bed heating\n\
                 M104 S{nozzle_temp} ; start nozzle heating\n\
                 G28 ; home all axes\n\
                 M190 S{bed_temp} ; wait for bed temp\n\
                 M109 S{nozzle_temp} ; wait for nozzle temp"
                    .into(),
            ),
            end_gcode: Some(
                "; Prusa MK4 end G-code\n\
                 G1 E-2.0 F1800 ; retract filament\n\
                 G91 ; relative positioning\n\
                 G1 Z10 F600 ; lift nozzle\n\
                 G90 ; absolute positioning\n\
                 G0 X10 Y200 F6000 ; present print\n\
                 M107 ; part cooling fan off\n\
                 M104 S0 ; nozzle heater off\n\
                 M140 S0 ; bed heater off\n\
                 M84 ; disable steppers"
                    .into(),
            ),
        }
    }

    pub fn elegoo_cc2_cosmos() -> Self {
        Self {
            name: "Elegoo Centauri Carbon 2 COSMOS 0.4 nozzle".into(),
            firmware: FirmwareType::Klipper,
            bed_size: [256.0, 256.0],
            printable_height: 256.0,
            origin: [128.0, 128.0],
            bed_slinger_y: false,
            nozzle_diameter: 0.4,
            filament_diameter: 1.75,
            max_velocity: 500.0,
            max_z_velocity: 20.0,
            max_accel: 10000.0,
            max_jerk: 50_000.0,
            max_z_accel: 500.0,
            square_corner_velocity: 5.0,
            max_volumetric_flow: 18.0,
            max_retract_speed: 50.0,
            max_tilt_deg: 0.0,
            min_layer_time: 8.0,
            min_print_speed: 10.0,
            fan_spinup_time: 0.5,
            fans: FanConfig {
                has_aux_fan: true,
                has_chamber_fan: true,
                aux_fan_index: 2,
                chamber_fan_index: 3,
            },
            material: MaterialProfile::pla(),
            printhead: PrintheadEnvelope::default(),
            exclusion_zones: vec![MachineExclusionZone {
                name: "front_right_cutter_corner".into(),
                polygon_xy: vec![
                    [118.0, -128.0],
                    [128.0, -128.0],
                    [128.0, -108.0],
                    [118.0, -108.0],
                ],
            }],
            park_position: [-110.0, 110.0],
            purge_position: [110.0, 110.0],
            extruder: ExtruderLimits::default(),
            start_gcode: Some(
                "; Elegoo Centauri Carbon 2 COSMOS start G-code\n\
                 PRINT_START EXTRUDER={nozzle_temp} BED={bed_temp}"
                    .into(),
            ),
            end_gcode: Some(
                "; Elegoo Centauri Carbon 2 COSMOS end G-code\n\
                 G1 E-2.0 F1800 ; retract filament\n\
                 G91 ; relative positioning\n\
                 G1 Z10 F600 ; lift nozzle\n\
                 G90 ; absolute positioning\n\
                 G0 X18 Y238 F6000 ; park head safely\n\
                 M106 P0 S0 ; part cooling fan off\n\
                 M106 P2 S0 ; auxiliary fan off\n\
                 M106 P3 S0 ; chamber exhaust fan off\n\
                 M104 S0 ; nozzle heater off\n\
                 M140 S0 ; bed heater off\n\
                 PRINT_END"
                    .into(),
            ),
        }
    }
}
