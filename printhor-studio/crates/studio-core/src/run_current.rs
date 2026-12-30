//! The run current of a stepper motor (the calculator of the Stepper drivers panel, after the
//! Trinamic run current): the force that moves the load of an axis, the torque it takes at the
//! motor, and the RMS current that gives that torque with a margin, within the rating of the motor
//! and the range of the driver; and what the supply voltage leaves of it at the top speed.
//!
//! - The force of an axis: its moving mass at the max acceleration (`m·a`), the friction of its
//!   guides (`μ·m·g`) and, on a vertical axis (Z), the weight (`m·g`, lifting while accelerating).
//! - The torque per motor: the force times the travel per motor turn over `2π`, over the efficiency
//!   of the drive (a belt, a rack and pinion, a lead or a ball screw: [lead_screw_efficiency]),
//!   plus the inertia of the rotor at the angular acceleration (`J·a·2π/L`). With several motors on
//!   an axis (a dual Z), each takes its share. On a Core-XY, a diagonal move turns one motor only,
//!   √2 times faster than the carriage: the force per motor is `F/√2`, its speed and acceleration
//!   `√2` times the axis'.
//! - The current: with micro-stepping (sine currents), the torque of a motor is its holding torque
//!   times the RMS current over its rated current.
//! - The speed: each phase needs `V² = (R·I + E)² + (ω·L·I)²` (peak values: the back-EMF
//!   `E = kt·Ω`, `kt = T_hold / (√2·I_rated)`, at the electrical frequency `ω = Ω·steps/4`), so the
//!   supply voltage caps the current the motor gets at speed ([Motor::max_current_at]).
//! - The micro-stepping: the torque that pulls the rotor to a position grows as the sine of how far
//!   it lags (90° electrical, a full step, for the whole torque), so one micro-step of `μ` per full
//!   step pulls with `T·sin(90°/μ)` only (the incremental torque: 9.8% at 16). A load `T_load`
//!   holds the rotor `asin(T_load/T)·2μ/π` micro-steps behind ([micro_step_lag]): above the
//!   incremental torque, single micro-steps do not move it. The proposal wants the steady load
//!   (friction, weight) within one micro-step.

use std::f64::consts::{PI, SQRT_2};

/// The acceleration of gravity (m/s²)
pub const GRAVITY: f64 = 9.81;
/// The share of its rated current a motor keeps at least: below it the detent torque pulls the
/// rotor off the micro-step positions (a rule of thumb, not a datasheet figure)
pub const MIN_SHARE: f64 = 0.3;
/// The torque margin by default: what the model leaves out (cables, idlers, belt tension, wear)
pub const DEFAULT_MARGIN: f64 = 1.5;
/// The supply voltage by default (V)
pub const DEFAULT_SUPPLY: f64 = 24.0;
/// The full scale sense voltages of a TMC2208/TMC2209 (V): `vsense` low and high
const VFS_LOW: f64 = 0.325;
const VFS_HIGH: f64 = 0.180;

/// What an axis slides on
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Guide {
    /// Recirculating ball bushings on rods (LM8UU...)
    BallBushings,
    /// A profile linear rail (MGN)
    LinearRail,
    /// V-wheels on an aluminium profile
    VWheels,
    /// Bronze or sintered bushings, oiled
    Bushings,
    /// igus drylin polymer bearings, dry
    Drylin,
}

impl Guide {
    pub const ALL: [Guide; 5] = [Guide::BallBushings, Guide::LinearRail, Guide::VWheels, Guide::Bushings, Guide::Drylin];

    pub fn id(&self) -> &'static str {
        match self {
            Guide::BallBushings => "ball-bushings",
            Guide::LinearRail => "linear-rail",
            Guide::VWheels => "v-wheels",
            Guide::Bushings => "bushings",
            Guide::Drylin => "drylin",
        }
    }

    pub fn from_id(id: &str) -> Option<Guide> {
        Guide::ALL.into_iter().find(|g| g.id() == id)
    }

    pub fn label(&self) -> String {
        match self {
            Guide::BallBushings => crate::t!("Linear ball bearings on rods (LM8UU)"),
            Guide::LinearRail => crate::t!("Linear rail (MGN)"),
            Guide::VWheels => crate::t!("V-wheels on a profile"),
            Guide::Bushings => crate::t!("Bronze or sintered bushings"),
            Guide::Drylin => crate::t!("igus drylin (polymer, dry)"),
        }
    }

    /// The typical dynamic friction coefficient, with the preload and the seals: ball bushings and
    /// rails 0.002-0.01, V-wheels 0.01-0.03 (rolling and preload), oiled bushings 0.05-0.15, drylin
    /// 0.1-0.25 (igus)
    pub fn friction(&self) -> f64 {
        match self {
            Guide::BallBushings => 0.005,
            Guide::LinearRail => 0.004,
            Guide::VWheels => 0.02,
            Guide::Bushings => 0.1,
            Guide::Drylin => 0.2,
        }
    }
}

/// What turns the motor into a linear move
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drive {
    /// A toothed belt on a pulley (GT2)
    Belt,
    /// A pinion on a rack
    RackPinion,
    /// A trapezoidal lead screw with a brass nut
    LeadScrewBrass,
    /// A trapezoidal lead screw with a polymer (POM) nut
    LeadScrewPolymer,
    /// A ball screw
    BallScrew,
}

impl Drive {
    pub const ALL: [Drive; 5] = [Drive::Belt, Drive::RackPinion, Drive::LeadScrewBrass, Drive::LeadScrewPolymer, Drive::BallScrew];

    pub fn id(&self) -> &'static str {
        match self {
            Drive::Belt => "belt",
            Drive::RackPinion => "rack-pinion",
            Drive::LeadScrewBrass => "lead-screw-brass",
            Drive::LeadScrewPolymer => "lead-screw-polymer",
            Drive::BallScrew => "ball-screw",
        }
    }

    pub fn from_id(id: &str) -> Option<Drive> {
        Drive::ALL.into_iter().find(|d| d.id() == id)
    }

    pub fn label(&self) -> String {
        match self {
            Drive::Belt => crate::t!("Belt and pulley (GT2)"),
            Drive::RackPinion => crate::t!("Rack and pinion"),
            Drive::LeadScrewBrass => crate::t!("Lead screw, brass nut"),
            Drive::LeadScrewPolymer => crate::t!("Lead screw, polymer nut (POM)"),
            Drive::BallScrew => crate::t!("Ball screw"),
        }
    }

    /// A screw: its efficiency depends on its lead and its diameter
    pub fn is_lead_screw(&self) -> bool {
        matches!(self, Drive::LeadScrewBrass | Drive::LeadScrewPolymer)
    }

    /// The efficiency, a lead screw's with its lead (the travel per turn) and its diameter (mm)
    pub fn efficiency(&self, lead: f64, diameter: f64) -> f64 {
        match self {
            Drive::Belt => 0.95,
            Drive::RackPinion => 0.9,
            Drive::LeadScrewBrass => lead_screw_efficiency(lead, diameter, 0.15),
            Drive::LeadScrewPolymer => lead_screw_efficiency(lead, diameter, 0.1),
            Drive::BallScrew => 0.9,
        }
    }

    /// The usual travels per motor turn (mm), the most common first: GT2 pulleys of 20, 16, 18
    /// and 30 teeth; lead screws of 8 and 2 mm (T8), 4, 5 and 10 mm
    fn usual_travels(&self) -> &'static [f64] {
        match self {
            Drive::Belt | Drive::RackPinion => &[40.0, 32.0, 36.0, 60.0],
            Drive::LeadScrewBrass | Drive::LeadScrewPolymer | Drive::BallScrew => &[8.0, 2.0, 4.0, 5.0, 10.0],
        }
    }

    /// The full steps per turn of the motor (200: 1.8°, 400: 0.9°) that make `full_steps_per_mm` a
    /// usual travel per turn for this drive (the nearest one; 1.8° when as near)
    pub fn usual_steps_per_rev(&self, full_steps_per_mm: f64) -> u32 {
        let distance = |steps: f64| -> (usize, f64) {
            let travel = steps / full_steps_per_mm;
            self.usual_travels()
                .iter()
                .enumerate()
                .map(|(i, t)| (i, (travel / t).ln().abs()))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .unwrap_or((0, f64::INFINITY))
        };
        if !(full_steps_per_mm.is_finite() && full_steps_per_mm > 0.0) {
            return 200;
        }
        let (a, b) = (distance(200.0), distance(400.0));
        // Exact matches: the most common travel; else the nearest
        let better_400 = if a.1 < 1e-6 && b.1 < 1e-6 { b.0 < a.0 } else { b.1 < a.1 - 1e-9 };
        if better_400 { 400 } else { 200 }
    }
}

/// The efficiency of a trapezoidal lead screw (`tan λ / tan(λ + φ)`): its lead angle `λ` on the
/// pitch diameter (~0.875 of the nominal one, 7 mm on a Tr8) and the friction `μ` of the nut on
/// its 30° flanks (`φ = atan(μ / cos 15°)`)
pub fn lead_screw_efficiency(lead: f64, diameter: f64, mu: f64) -> f64 {
    let pitch_diameter = diameter * 0.875;
    let lambda = (lead / (PI * pitch_diameter)).atan();
    let phi = (mu / 15f64.to_radians().cos()).atan();
    let efficiency = lambda.tan() / (lambda + phi).tan();
    if efficiency.is_finite() { efficiency.clamp(0.01, 1.0) } else { 0.01 }
}

/// How the motors of an axis take their current
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wiring {
    /// Each motor with its own driver (or a single motor)
    Own,
    /// Several motors on one driver, in parallel (a dual Z on one socket): they share its current
    Parallel,
    /// Several motors on one driver, in series: the same current, their voltages add up
    Series,
}

impl Wiring {
    pub const ALL: [Wiring; 3] = [Wiring::Own, Wiring::Parallel, Wiring::Series];

    pub fn id(&self) -> &'static str {
        match self {
            Wiring::Own => "own",
            Wiring::Parallel => "parallel",
            Wiring::Series => "series",
        }
    }

    pub fn from_id(id: &str) -> Option<Wiring> {
        Wiring::ALL.into_iter().find(|w| w.id() == id)
    }

    pub fn label(&self) -> String {
        match self {
            Wiring::Own => crate::t!("Each on its own driver"),
            Wiring::Parallel => crate::t!("One driver, in parallel"),
            Wiring::Series => crate::t!("One driver, in series"),
        }
    }
}

/// A stepper motor, from its datasheet
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motor {
    /// Holding torque (N·m), both phases at the rated current
    pub holding_torque: f64,
    /// Rated current per phase (A)
    pub rated_current: f64,
    /// Phase resistance (Ω)
    pub resistance: f64,
    /// Phase inductance (mH)
    pub inductance: f64,
    /// Rotor inertia (g·cm²)
    pub rotor_inertia: f64,
    /// Full steps per turn: 200 (1.8°) or 400 (0.9°)
    pub steps_per_rev: u32,
}

/// A motor of the calculator's list: typical figures of the common datasheets
pub struct MotorPreset {
    pub id: &'static str,
    pub label: &'static str,
    pub motor: Motor,
}

/// The motors of the calculator's list (typical datasheet figures: check those of yours)
pub const MOTORS: &[MotorPreset] = &[
    MotorPreset {
        id: "17hs4401",
        label: "NEMA 17, 40 mm (17HS4401)",
        motor: Motor { holding_torque: 0.40, rated_current: 1.7, resistance: 1.5, inductance: 2.8, rotor_inertia: 54.0, steps_per_rev: 200 },
    },
    MotorPreset {
        id: "17hs8401",
        label: "NEMA 17, 48 mm (17HS8401)",
        motor: Motor { holding_torque: 0.52, rated_current: 1.8, resistance: 1.8, inductance: 3.2, rotor_inertia: 68.0, steps_per_rev: 200 },
    },
    MotorPreset {
        id: "17hs3401",
        label: "NEMA 17, 34 mm (17HS3401)",
        motor: Motor { holding_torque: 0.28, rated_current: 1.3, resistance: 2.4, inductance: 2.8, rotor_inertia: 34.0, steps_per_rev: 200 },
    },
];

impl Motor {
    /// The torque constant per phase (N·m per A peak, V·s/rad)
    fn kt(&self) -> f64 {
        self.holding_torque / (SQRT_2 * self.rated_current)
    }

    /// The torque of an RMS current (micro-stepping): the holding torque in proportion
    pub fn torque(&self, rms: f64) -> f64 {
        self.holding_torque * rms / self.rated_current
    }

    /// The RMS current that gives a torque
    pub fn current_for(&self, torque: f64) -> f64 {
        torque / self.holding_torque * self.rated_current
    }

    /// The highest RMS current the supply drives through a phase at `revs` turns per second: the
    /// back-EMF and the inductance take the voltage, `(R·I + E)² + (ω·L·I)² = V²`
    pub fn max_current_at(&self, revs: f64, supply: f64) -> f64 {
        let omega = 2.0 * PI * revs.max(0.0);
        let back_emf = self.kt() * omega;
        if back_emf >= supply {
            return 0.0;
        }
        let reactance = omega * f64::from(self.steps_per_rev) / 4.0 * self.inductance / 1000.0;
        let r = self.resistance;
        let a = r * r + reactance * reactance;
        if a <= 0.0 {
            return f64::INFINITY;
        }
        // a·I² + 2·R·E·I + E² - V² = 0, the positive root
        let peak = (-r * back_emf + (r * r * back_emf * back_emf - a * (back_emf * back_emf - supply * supply)).sqrt()) / a;
        peak.max(0.0) / SQRT_2
    }

    /// What does not make sense, if anything
    pub fn check(&self) -> Result<(), String> {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        if !ok(self.holding_torque, 0.01, 20.0) || !ok(self.rated_current, 0.1, 10.0) {
            return Err(crate::t!("The holding torque (0.01-20 N·m) or the rated current (0.1-10 A) is out of range."));
        }
        if !ok(self.resistance, 0.0, 100.0) || !ok(self.inductance, 0.0, 100.0) || !ok(self.rotor_inertia, 0.0, 10000.0) {
            return Err(crate::t!("The resistance (0-100 Ω), the inductance (0-100 mH) or the rotor inertia (0-10000 g·cm²) is out of range."));
        }
        Ok(())
    }
}

/// The highest RMS current of a TMC2208/TMC2209 with its sense resistor (Ω): the full scale
/// (`CS` 31, `vsense` low)
pub fn driver_max_current(rsense: f64) -> f64 {
    VFS_LOW / (rsense + 0.02) / SQRT_2
}

/// The current a TMC2208/TMC2209 sets for a run current: the current scale of printhor (as
/// TMCStepper: the high sensitivity range when the scale would be below 16), truncated, and the
/// current it gives (A RMS, `IRUN`, `vsense`)
pub fn driver_current(rsense: f64, rms: f64) -> (f64, u8, bool) {
    let scale = |vfs: f64| (32.0 * SQRT_2 * rms * (rsense + 0.02) / vfs - 1.0).clamp(0.0, 255.0) as u8;
    let (vsense, cs) = match scale(VFS_LOW) {
        cs if cs < 16 => (true, scale(VFS_HIGH)),
        cs => (false, cs),
    };
    let irun = cs.min(31);
    let vfs = if vsense { VFS_HIGH } else { VFS_LOW };
    (f64::from(irun + 1) / 32.0 * vfs / (rsense + 0.02) / SQRT_2, irun, vsense)
}

/// An axis and what it moves
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axis {
    /// The moving mass (kg)
    pub mass: f64,
    /// The friction coefficient of its guides
    pub friction: f64,
    /// The efficiency of its drive
    pub efficiency: f64,
    /// The travel per motor turn (mm): the pulley's circumference, the lead of the screw
    pub travel_per_turn: f64,
    /// The motors that move it together (a dual Z: 2)
    pub motors: u32,
    /// How they take their current (with several)
    pub wiring: Wiring,
    /// Vertical: it lifts its weight (Z)
    pub vertical: bool,
    /// An axis of a Core-XY (X, Y): a diagonal move turns one motor
    pub core_xy: bool,
    /// The top speed (mm/s) and the max acceleration (mm/s²)
    pub speed: f64,
    pub accel: f64,
    /// The micro-steps per full step of its driver
    pub micro_steps: f64,
}

/// Why the proposed current is not the one the torque asks for
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Limit {
    /// Raised to [MIN_SHARE] of the rated current
    Floor,
    /// Capped at the rated current of the motor
    Motor,
    /// Capped at the most the driver gives
    Driver,
    /// Raised so that a micro-step moves the rotor against the steady load (friction, weight)
    MicroStep,
}

/// The figures of an axis
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sizing {
    /// The forces on the axis (N): accelerating its mass, the friction, its weight
    pub inertia_force: f64,
    pub friction_force: f64,
    pub gravity_force: f64,
    /// The force per motor (N)
    pub force: f64,
    /// The torque per motor (N·m): the load through the drive, and the rotor's inertia
    pub load_torque: f64,
    pub rotor_torque: f64,
    pub torque: f64,
    /// The RMS current of that torque, without margin (A)
    pub current: f64,
    /// The RMS current proposed per motor (A): with the margin, within the limits, in steps of
    /// 10 mA
    pub proposal: f64,
    /// The run current of the driver for it (A RMS): the motors' sum when they share it in
    /// parallel
    pub setting: f64,
    pub limit: Option<Limit>,
    /// The most RMS current the supply drives through a motor at the top speed (A)
    pub top_current: f64,
    /// The speed (mm/s) above which the proposal no longer gives the torque with its margin, when
    /// below the top speed
    pub full_torque_speed: Option<f64>,
    /// The steady torque per motor (N·m): friction and weight, at constant speed
    pub steady_torque: f64,
    /// The RMS current whose incremental torque (one micro-step) carries the steady load (A)
    pub micro_step_current: f64,
    /// The incremental torque of one micro-step with the proposal (N·m)
    pub incremental_torque: f64,
    /// How far behind the rotor runs with the proposal (micro-steps): under the steady load, and
    /// accelerating at the max (`None`: the load is above the torque, it stalls)
    pub steady_lag: Option<f64>,
    pub accel_lag: Option<f64>,
    /// The travel of one micro-step (mm of the motor's belt or screw)
    pub micro_step_mm: f64,
}

/// How many micro-steps a load holds the rotor behind with a torque: `asin(load/torque)·2μ/π`
/// (`None` above the torque: it stalls)
pub fn micro_step_lag(load: f64, torque: f64, micro_steps: f64) -> Option<f64> {
    (torque > 0.0 && load <= torque).then(|| (load.max(0.0) / torque).asin() * 2.0 * micro_steps / PI)
}

/// The share of the torque one micro-step pulls with: `sin(90°/μ)`
pub fn incremental_share(micro_steps: f64) -> f64 {
    (PI / (2.0 * micro_steps.max(1.0))).sin()
}

impl Axis {
    /// The speed and acceleration factor of the motor over the axis: √2 on a Core-XY
    fn motor_factor(&self) -> f64 {
        if self.core_xy { SQRT_2 } else { 1.0 }
    }

    /// The turns per second of the motor at a speed of the axis (mm/s)
    fn revs(&self, speed: f64) -> f64 {
        self.motor_factor() * speed / self.travel_per_turn
    }

    /// The torque per motor without acceleration and its growth per m/s² (N·m)
    fn torque_line(&self, motor: &Motor) -> (f64, f64) {
        let share = 1.0 / (f64::from(self.motors.max(1)) * self.motor_factor());
        let radius = self.travel_per_turn / 1000.0 / (2.0 * PI);
        let lever = radius / self.efficiency;
        let base = (self.friction + if self.vertical { 1.0 } else { 0.0 }) * self.mass * GRAVITY * share * lever;
        // The rotor turns at a / radius rad/s² (√2 times faster on a Core-XY): J in kg·m²
        let per_accel = self.mass * share * lever + motor.rotor_inertia * 1e-7 * self.motor_factor() / radius;
        (base, per_accel)
    }

    /// The highest acceleration (mm/s²) an RMS current drives with a margin
    pub fn max_accel(&self, motor: &Motor, rms: f64, margin: f64) -> f64 {
        let (base, per_accel) = self.torque_line(motor);
        ((motor.torque(rms) / margin - base) / per_accel * 1000.0).max(0.0)
    }

    /// What does not make sense, if anything
    pub fn check(&self) -> Result<(), String> {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        if !ok(self.mass, 0.001, 500.0) || !ok(self.friction, 0.0, 1.0) {
            return Err(crate::t!("The moving mass (0.001-500 kg) or the friction coefficient (0-1) is out of range."));
        }
        if !ok(self.travel_per_turn, 0.1, 1000.0) || !ok(self.efficiency, 0.01, 1.0) || !(1..=8).contains(&self.motors) {
            return Err(crate::t!("The travel per turn (0.1-1000 mm), the efficiency or the motors (1-8) is out of range."));
        }
        if !ok(self.speed, 0.1, 10000.0) || !ok(self.accel, 0.1, 1_000_000.0) {
            return Err(crate::t!("The speed (0.1-10000 mm/s) or the acceleration (0.1-1000000 mm/s²) is out of range."));
        }
        if !ok(self.micro_steps, 1.0, 256.0) {
            return Err(crate::t!("The micro-steps (1-256) are out of range."));
        }
        Ok(())
    }
}

/// The figures of an axis with a motor, a supply (V), a torque margin and the sense resistor of the
/// driver (Ω, `None`: no driver limit); `None` when something does not make sense
pub fn size(axis: &Axis, motor: &Motor, supply: f64, margin: f64, rsense: Option<f64>) -> Option<Sizing> {
    axis.check().ok()?;
    motor.check().ok()?;
    if !(supply.is_finite() && supply > 0.0 && margin.is_finite() && margin >= 1.0) {
        return None;
    }
    let accel = axis.accel / 1000.0;
    let inertia_force = axis.mass * accel;
    let friction_force = axis.friction * axis.mass * GRAVITY;
    let gravity_force = if axis.vertical { axis.mass * GRAVITY } else { 0.0 };
    let force = (inertia_force + friction_force + gravity_force) / (f64::from(axis.motors) * axis.motor_factor());
    let (base, per_accel) = axis.torque_line(motor);
    let torque = base + per_accel * accel;
    let rotor_torque = motor.rotor_inertia * 1e-7 * axis.motor_factor() * accel / (axis.travel_per_turn / 1000.0 / (2.0 * PI));
    let current = motor.current_for(torque);
    // A micro-step pulls with sin(90°/μ) of the torque: enough for the steady load
    let pull = incremental_share(axis.micro_steps);
    let micro_step_current = motor.current_for(base / pull);
    // With the margin and the micro-step, at least the floor, at most the motor and the driver, to
    // 10 mA
    let floor = MIN_SHARE * motor.rated_current;
    // Motors in parallel share the driver's current
    let share = if axis.motors > 1 && axis.wiring == Wiring::Parallel { f64::from(axis.motors) } else { 1.0 };
    let driver = rsense.map(driver_max_current).unwrap_or(f64::INFINITY) / share;
    let wanted = (current * margin).max(micro_step_current);
    let (proposal, limit) = if wanted > motor.rated_current.min(driver) {
        if driver < motor.rated_current { (driver, Some(Limit::Driver)) } else { (motor.rated_current, Some(Limit::Motor)) }
    } else if wanted < floor {
        (floor, Some(Limit::Floor))
    } else if micro_step_current > current * margin {
        (wanted, Some(Limit::MicroStep))
    } else {
        (wanted, None)
    };
    let mut proposal = match limit {
        Some(Limit::Motor | Limit::Driver) => (proposal * 100.0 + 1e-9).floor() / 100.0,
        _ => (proposal * 100.0 - 1e-9).ceil() / 100.0,
    };
    // The driver truncates its current scale (a step of 1/32): up to the setting it gives in full
    if let (Some(rsense), None | Some(Limit::Floor | Limit::MicroStep)) = (rsense, limit) {
        let cap = motor.rated_current.min(driver);
        for _ in 0..100 {
            let next = ((proposal + 0.01) * 100.0).round() / 100.0;
            if driver_current(rsense, proposal * share).0 >= wanted.max(floor) * share - 1e-9 || next > cap + 1e-9 {
                break;
            }
            proposal = next;
        }
    }
    // Motors in series: the supply drives the resistance, the inductance and the back-EMF of all
    let chain = if axis.motors > 1 && axis.wiring == Wiring::Series {
        let n = f64::from(axis.motors);
        Motor { holding_torque: motor.holding_torque * n, resistance: motor.resistance * n, inductance: motor.inductance * n, ..*motor }
    } else {
        *motor
    };
    let top_current = chain.max_current_at(axis.revs(axis.speed), supply);
    // The proposal holds while the supply drives the current the torque asks for with its margin
    let holds = |speed: f64| motor.torque(proposal.min(chain.max_current_at(axis.revs(speed), supply))) >= torque * margin;
    let full_torque_speed = (!holds(axis.speed)).then(|| {
        let (mut lo, mut hi) = (0.0, axis.speed);
        if !holds(lo) {
            return 0.0;
        }
        for _ in 0..50 {
            let mid = (lo + hi) / 2.0;
            if holds(mid) { lo = mid } else { hi = mid }
        }
        lo
    });
    Some(Sizing {
        inertia_force,
        friction_force,
        gravity_force,
        force,
        load_torque: torque - rotor_torque,
        rotor_torque,
        torque,
        current,
        proposal,
        setting: proposal * share,
        limit,
        top_current,
        full_torque_speed,
        steady_torque: base,
        micro_step_current,
        incremental_torque: motor.torque(proposal) * pull,
        steady_lag: micro_step_lag(base, motor.torque(proposal), axis.micro_steps),
        accel_lag: micro_step_lag(torque, motor.torque(proposal), axis.micro_steps),
        micro_step_mm: axis.travel_per_turn / (f64::from(motor.steps_per_rev) * axis.micro_steps),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tolerance: f64) -> bool {
        (a - b).abs() <= tolerance * b.abs()
    }

    const NEMA17: Motor = MOTORS[0].motor;

    /// A bed-slinger X: 0.5 kg on ball bushings, a 20-tooth GT2 pulley (40 mm per turn)
    fn x_axis() -> Axis {
        Axis {
            mass: 0.5,
            friction: Guide::BallBushings.friction(),
            efficiency: Drive::Belt.efficiency(40.0, 0.0),
            travel_per_turn: 40.0,
            motors: 1,
            wiring: Wiring::Own,
            vertical: false,
            core_xy: false,
            speed: 300.0,
            accel: 3000.0,
            micro_steps: 16.0,
        }
    }

    #[test]
    fn the_torque_of_a_belt_axis() {
        let s = size(&x_axis(), &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        // 0.5 kg × 3 m/s² = 1.5 N, friction 0.005 × 0.5 × 9.81 = 0.0245 N
        assert!(close(s.inertia_force, 1.5, 1e-12));
        assert!(close(s.friction_force, 0.005 * 0.5 * GRAVITY, 1e-12));
        assert_eq!(s.gravity_force, 0.0);
        // Through a 6.37 mm radius at 95%, and the rotor: 54 g·cm² at 3 / 0.00637 rad/s²
        let radius = 0.04 / (2.0 * PI);
        assert!(close(s.load_torque, s.force * radius / 0.95, 1e-9));
        assert!(close(s.rotor_torque, 54e-7 * 3.0 / radius, 1e-9));
        assert!(close(s.current, s.torque / 0.40 * 1.7, 1e-12));
        // A light axis: the floor (30% of 1.7 A)
        assert!(s.current * 1.5 < 0.51);
        assert_eq!(s.limit, Some(Limit::Floor));
        // (up to what the driver gives in full: see the_proposal_is_what_the_driver_gives)
        assert!((0.51..0.57).contains(&s.proposal), "{}", s.proposal);
        assert_eq!(s.full_torque_speed, None);
    }

    #[test]
    fn a_heavy_fast_axis_needs_more_current_and_hits_the_limits() {
        let heavy = Axis { mass: 3.0, accel: 20000.0, ..x_axis() };
        let s = size(&heavy, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert!(s.current > 0.51);
        // 0.11 Ω: the TMC2209 gives 1.77 A at most, above the 1.7 A of the motor
        assert!(close(driver_max_current(0.11), 1.768, 1e-3));
        assert!(s.current * 1.5 > 1.7);
        assert_eq!(s.limit, Some(Limit::Motor));
        assert!(close(s.proposal, 1.7, 1e-9));
        // A driver with 0.22 Ω gives less than the motor takes
        let s = size(&heavy, &NEMA17, 24.0, 1.5, Some(0.22)).expect("valid figures");
        assert_eq!(s.limit, Some(Limit::Driver));
        assert!(s.proposal <= driver_max_current(0.22));
        // The acceleration it drives with the margin is below the one asked for
        assert!(heavy.max_accel(&NEMA17, s.proposal, 1.5) < heavy.accel);
    }

    #[test]
    fn the_max_acceleration_inverts_the_current() {
        let x = Axis { mass: 4.0, accel: 5000.0, ..x_axis() };
        let s = size(&x, &NEMA17, 24.0, 1.5, None).expect("valid figures");
        assert_eq!(s.limit, None);
        // The unrounded current drives exactly the acceleration asked for
        assert!(close(x.max_accel(&NEMA17, s.current * 1.5, 1.5), x.accel, 1e-9));
        assert!(x.max_accel(&NEMA17, s.proposal, 1.5) >= x.accel);
    }

    #[test]
    fn a_vertical_axis_lifts_its_weight_through_a_lead_screw() {
        let efficiency = Drive::LeadScrewBrass.efficiency(8.0, 8.0);
        let z = Axis { mass: 1.5, efficiency, travel_per_turn: 8.0, vertical: true, speed: 10.0, accel: 100.0, ..x_axis() };
        let s = size(&z, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert!(close(s.gravity_force, 1.5 * GRAVITY, 1e-12));
        // A dual Z: each motor half the force
        let dual = size(&Axis { motors: 2, ..z }, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert!(close(dual.force, s.force / 2.0, 1e-12));
        assert!(dual.torque < s.torque);
    }

    #[test]
    fn lead_screw_efficiencies() {
        // Tr8×8 with brass ~66%, Tr8×2 ~36%: the finer lead loses more to the friction
        let coarse = lead_screw_efficiency(8.0, 8.0, 0.15);
        let fine = lead_screw_efficiency(2.0, 8.0, 0.15);
        assert!((0.62..0.70).contains(&coarse), "{coarse}");
        assert!((0.33..0.40).contains(&fine), "{fine}");
        assert!(Drive::LeadScrewPolymer.efficiency(2.0, 8.0) > fine);
        assert_eq!(Drive::Belt.efficiency(40.0, 8.0), 0.95);
    }

    #[test]
    fn the_proposal_is_what_the_driver_gives() {
        // The floor of a light X, 510 mA, the driver truncates to 490 mA: up to one it gives in full
        let s = size(&x_axis(), &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert_eq!(s.limit, Some(Limit::Floor));
        let (actual, _, _) = driver_current(0.11, s.setting);
        assert!(actual >= MIN_SHARE * NEMA17.rated_current - 1e-9, "{} {actual}", s.setting);
        assert!(s.setting < MIN_SHARE * NEMA17.rated_current + 0.06, "{}", s.setting);
        // Without the sense resistor, to 10 mA
        let s = size(&x_axis(), &NEMA17, 24.0, 1.5, None).expect("valid figures");
        assert!(close(s.proposal, 0.51, 1e-9), "{}", s.proposal);
    }

    #[test]
    fn micro_stepping_lowers_the_torque_of_a_step() {
        // One micro-step of 16 pulls with sin(5.625°) = 9.8% of the torque, of 8 with 19.5%
        assert!(close(incremental_share(16.0), 0.0980, 1e-3));
        assert!(close(incremental_share(8.0), 0.1951, 1e-3));
        assert_eq!(incremental_share(1.0), 1.0);
        // The lag: half the torque is 30° electrical, a third of a full step
        assert!(close(micro_step_lag(0.5, 1.0, 16.0).expect("below the torque"), 16.0 / 3.0, 1e-9));
        assert_eq!(micro_step_lag(1.1, 1.0, 16.0), None);
        // A belt X: the friction is far below a micro-step's torque
        let x = size(&x_axis(), &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert!(x.steady_lag.expect("moves") < 0.1);
        assert!(close(x.incremental_torque, NEMA17.torque(x.proposal) * incremental_share(16.0), 1e-12));
        // 40 mm per turn of 200 full steps of 16 micro-steps: 12.5 µm each
        assert!(close(x.micro_step_mm, 0.0125, 1e-12));
    }

    #[test]
    fn a_z_screw_lifting_needs_the_current_of_a_micro_step() {
        // 1.5 kg on a Tr8×8 brass nut: ~0.0285 N·m of steady load, 0.146 N·m for a micro-step of 8
        let z = Axis {
            mass: 1.5,
            efficiency: Drive::LeadScrewBrass.efficiency(8.0, 8.0),
            travel_per_turn: 8.0,
            vertical: true,
            speed: 10.0,
            accel: 100.0,
            micro_steps: 8.0,
            ..x_axis()
        };
        let s = size(&z, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert_eq!(s.limit, Some(Limit::MicroStep));
        assert!(close(s.micro_step_current, NEMA17.current_for(s.steady_torque / incremental_share(8.0)), 1e-12));
        assert!((0.55..0.7).contains(&s.proposal), "{}", s.proposal);
        // With it, the steady load within one micro-step
        assert!(s.steady_lag.expect("moves") <= 1.0);
        // 16 micro-steps: twice the current, about
        let fine = size(&Axis { micro_steps: 16.0, ..z }, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert!(fine.proposal > 1.8 * s.proposal, "{} {}", fine.proposal, s.proposal);
        // 64: beyond the motor, capped, several micro-steps behind
        let finer = size(&Axis { micro_steps: 64.0, ..z }, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert_eq!(finer.limit, Some(Limit::Motor));
        assert!(finer.steady_lag.expect("moves") > 1.0);
    }

    #[test]
    fn motors_on_one_driver_share_its_current_or_its_voltage() {
        let z = Axis { motors: 2, vertical: true, speed: 10.0, accel: 100.0, travel_per_turn: 8.0, ..x_axis() };
        let own = size(&z, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert_eq!(own.setting, own.proposal);
        // In parallel: the driver gives both
        let parallel = size(&Axis { wiring: Wiring::Parallel, ..z }, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert_eq!(parallel.proposal, own.proposal);
        assert!(close(parallel.setting, 2.0 * own.proposal, 1e-12));
        // ... up to its full scale: 1.77 A, 0.88 A each
        let heavy = Axis { wiring: Wiring::Parallel, mass: 20.0, ..z };
        let heavy = size(&heavy, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert_eq!(heavy.limit, Some(Limit::Driver));
        assert!(heavy.setting <= driver_max_current(0.11) && heavy.setting > 1.7, "{}", heavy.setting);
        // In series: the same current, half the voltage each, less current at speed
        let fast = Axis { speed: 40.0, ..z };
        let series = size(&Axis { wiring: Wiring::Series, ..fast }, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        let alone = size(&fast, &NEMA17, 24.0, 1.5, Some(0.11)).expect("valid figures");
        assert_eq!(series.setting, series.proposal);
        assert!(series.top_current > 0.0 && series.top_current < alone.top_current, "{} {}", series.top_current, alone.top_current);
        for wiring in Wiring::ALL {
            assert_eq!(Wiring::from_id(wiring.id()), Some(wiring));
        }
    }

    #[test]
    fn the_supply_caps_the_current_at_speed() {
        // At rest, Ohm's law: 24 V over 1.5 Ω is far above the rating
        assert!(NEMA17.max_current_at(0.0, 24.0) > 10.0);
        // 500 mm/s on 40 mm per turn: 12.5 turns/s, ~1.17 A RMS with 24 V, ~0.62 A with a 0.9° motor
        let at = NEMA17.max_current_at(12.5, 24.0);
        assert!((1.1..1.25).contains(&at), "{at}");
        let fine = Motor { steps_per_rev: 400, ..NEMA17 }.max_current_at(12.5, 24.0);
        assert!((0.55..0.7).contains(&fine), "{fine}");
        // 12 V: less
        assert!(NEMA17.max_current_at(12.5, 12.0) < at);
        // Beyond the back-EMF of the supply, nothing
        assert_eq!(NEMA17.max_current_at(1000.0, 24.0), 0.0);
    }

    #[test]
    fn the_speed_where_the_torque_falls_short() {
        let fast = Axis { mass: 1.5, speed: 1000.0, accel: 5000.0, ..x_axis() };
        let s = size(&fast, &Motor { steps_per_rev: 400, ..NEMA17 }, 12.0, 1.5, Some(0.11)).expect("valid figures");
        let v = s.full_torque_speed.expect("short at 1000 mm/s on 12 V");
        assert!(v > 0.0 && v < 1000.0, "{v}");
        assert!(s.top_current < s.proposal);
    }

    #[test]
    fn core_xy_motors_take_a_diagonal() {
        let cartesian = size(&x_axis(), &NEMA17, 24.0, 1.5, None).expect("valid figures");
        let core_xy = size(&Axis { core_xy: true, ..x_axis() }, &NEMA17, 24.0, 1.5, None).expect("valid figures");
        assert!(close(core_xy.force, cartesian.force / SQRT_2, 1e-12));
        assert!(close(core_xy.rotor_torque, cartesian.rotor_torque * SQRT_2, 1e-12));
    }

    #[test]
    fn the_driver_sets_its_current_scale() {
        // The SKR Mini E3 V3 X: 580 mA is IRUN 17 with vsense, ~551 mA (as the catalog says)
        let (actual, irun, vsense) = driver_current(0.11, 0.58);
        assert_eq!((irun, vsense), (17, true));
        assert!((0.545..0.556).contains(&actual), "{actual}");
        // 800 mA: IRUN 25, ~789 mA
        let (actual, irun, vsense) = driver_current(0.11, 0.8);
        assert_eq!((irun, vsense), (25, true));
        assert!((0.78..0.80).contains(&actual), "{actual}");
        // 1.5 A: the low range
        let (_, _, vsense) = driver_current(0.11, 1.5);
        assert!(!vsense);
    }

    #[test]
    fn the_usual_motor_of_a_travel() {
        // 10 full steps/mm on a belt: a 0.9° motor on a 20-tooth pulley (40 mm)
        assert_eq!(Drive::Belt.usual_steps_per_rev(10.0), 400);
        // 5: a 1.8° motor on it
        assert_eq!(Drive::Belt.usual_steps_per_rev(5.0), 200);
        // A lead screw: 50 full steps/mm is 8 mm with 0.9° (4 mm with 1.8°), 100 is 2 mm with 1.8°,
        // 25 is 8 mm with 1.8°
        assert_eq!(Drive::LeadScrewBrass.usual_steps_per_rev(50.0), 400);
        assert_eq!(Drive::LeadScrewBrass.usual_steps_per_rev(100.0), 200);
        assert_eq!(Drive::LeadScrewBrass.usual_steps_per_rev(25.0), 200);
        assert_eq!(Drive::Belt.usual_steps_per_rev(0.0), 200);
    }

    #[test]
    fn nonsense_has_no_figures() {
        assert!(size(&Axis { mass: 0.0, ..x_axis() }, &NEMA17, 24.0, 1.5, None).is_none());
        assert!(size(&Axis { motors: 0, ..x_axis() }, &NEMA17, 24.0, 1.5, None).is_none());
        assert!(size(&Axis { micro_steps: 0.0, ..x_axis() }, &NEMA17, 24.0, 1.5, None).is_none());
        assert!(size(&x_axis(), &Motor { rated_current: 0.0, ..NEMA17 }, 24.0, 1.5, None).is_none());
        assert!(size(&x_axis(), &NEMA17, 0.0, 1.5, None).is_none());
        assert!(size(&x_axis(), &NEMA17, 24.0, 0.5, None).is_none());
        for guide in Guide::ALL {
            assert_eq!(Guide::from_id(guide.id()), Some(guide));
        }
        for drive in Drive::ALL {
            assert_eq!(Drive::from_id(drive.id()), Some(drive));
        }
    }
}
