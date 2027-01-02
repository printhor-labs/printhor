//! Motion Real Time status persistence
use crate::hwa;
use hwa::SyncMutexStrategy;
use hwa::math::{CoordSel, Real, TVector};
#[allow(unused)]
use hwa::{Contract, HwiContract};

/// The projection of a world position (logical: the G-code coordinates, `M114`) to the space of
/// the motors. Two stages:
///
/// 1. The bed leveling (`with-mesh-leveling`, see `bed_mesh::level`): the logical position to
///    the physical one (where the tool is in the frame), the height of the bed under the tool,
///    relative to the probe point, added to its Z (faded with the height).
/// 2. The kinematics of the machine ([HwiContract::project_to_space]: identity on a Cartesian, `A =
///    X + Y`, `B = X − Y` on a Core-XY).
///
/// Without the bed leveling, the kinematics alone (the same code). Every position of the planner
/// and of the reports goes through it (see [Position]); [space_to_world] is its inverse. A
/// direction or a displacement is projected by the kinematics alone (the leveling is not linear)
#[inline(always)]
pub fn world_to_space(world: &TVector<Real>) -> Result<TVector<Real>, ()> {
    #[cfg(feature = "with-mesh-leveling")]
    let world = &super::bed_mesh::level(world);
    Contract.project_to_space(world)
}

/// The projection of a position of the motors (space) to the world (logical), the inverse of
/// [world_to_space]: the inverse kinematics ([HwiContract::project_to_world]), then the bed leveling
/// taken out (`with-mesh-leveling`, see `bed_mesh::unlevel`)
#[inline(always)]
pub fn space_to_world(space: &TVector<Real>) -> Result<TVector<Real>, ()> {
    let world = Contract.project_to_world(space);
    #[cfg(feature = "with-mesh-leveling")]
    let world = world.map(|w| super::bed_mesh::unlevel(&w));
    world
}

#[derive(Clone, Copy)]
/// A position in world and workspace coordinates
///
/// - is_set: Indicates the position is initialized
/// - world_pos: The position in world coordinates
/// - space_pos: The position in space coordinates
pub struct Position {
    pub is_set: bool,
    pub world_pos: TVector<Real>,
    pub space_pos: TVector<Real>,
}

impl Position {
    pub const fn new() -> Self {
        Self {
            is_set: false,
            world_pos: TVector::new_with_coord(CoordSel::all_axis(), Some(Real::zero())),
            space_pos: TVector::new(),
        }
    }

    pub const fn new_from(world_pos: TVector<Real>, space_pos: TVector<Real>) -> Self {
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-e-axis")] {
                Self {
                    is_set: true,
                    world_pos: world_pos.copy_with_coords(CoordSel::E, Some(hwa::math::ZERO)),
                    space_pos: space_pos.copy_with_coords(CoordSel::E, Some(hwa::math::ZERO)),
                }
            }
            else {
                Self {
                    is_set: true,
                    world_pos,
                    space_pos,
                }
            }
        }
    }

    pub fn new_from_space_projection(space_pos: &TVector<Real>) -> Self {
        let mut pos = Self::new();
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-e-axis")] {
                pos.world_pos.e = Some(hwa::math::ZERO);
                pos.space_pos.e = Some(hwa::math::ZERO);
            }
        }
        pos.update_from_space_coordinates(space_pos);
        pos
    }

    pub fn new_with_world_projection(world_position: &TVector<Real>) -> Self {

        Self::new().complete_and_project(world_position)
    }

    pub fn upsert(&mut self, new: &Position) {
        self.is_set = true;
        self.world_pos
            .assign_if_set(CoordSel::motion_relevant_axis(), &new.world_pos);
        self.space_pos
            .assign_if_set(CoordSel::motion_relevant_axis(), &new.space_pos);
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-e-axis")] {
                self.world_pos.e = Some(hwa::math::ZERO);
                self.space_pos.e = Some(hwa::math::ZERO);
            }
        }
    }

    pub fn update_from_world_coordinates(&mut self, updated_world_coordinates: &TVector<Real>) {
        self.world_pos
            .assign_if_set(CoordSel::motion_relevant_axis(), updated_world_coordinates);
        // Keep world and space consistent: an unreachable target is replaced by the closest
        // reachable one (the effector would end there anyway), so that the planned position, the
        // reported position (M114) and relative moves all refer to the real effector position.
        let reachable = Contract.clamp_to_workspace(&self.world_pos);
        if reachable != self.world_pos {
            hwa::warn!(
                "[Position] Target {:?} is outside the reachable workspace. Moving to {:?}",
                self.world_pos,
                reachable
            );
            self.world_pos = reachable;
        }
        match world_to_space(&self.world_pos) {
            Ok(space_pos) => {
                self.is_set = true;
                self.space_pos = space_pos;
            }
            Err(_) => {
                hwa::error!("Unable to project world coordinate");
                self.is_set = false;
                self.space_pos = TVector::new();
            }
        }
    }

    pub fn update_from_space_coordinates(&mut self, updated_space_coordinates: &TVector<Real>) {
        #[cfg(feature = "debug-motion")]
        hwa::info!(
            "Updating space coords {:#?}",
            CoordSel::motion_relevant_axis()
        );
        self.space_pos
            .assign_if_set(CoordSel::motion_relevant_axis(), updated_space_coordinates);
        match space_to_world(&self.space_pos) {
            Ok(world_pos) => {
                self.is_set = true;
                self.world_pos = world_pos;
            }
            Err(_) => {
                hwa::error!("Unable to project world coordinate");
                self.is_set = false;
                self.world_pos = TVector::new();
            }
        }
    }

    pub fn complete_and_project(&self, updated_world_coordinates: &TVector<Real>) -> Self {
        let mut pos = *self;
        pos.update_from_world_coordinates(updated_world_coordinates);
        pos
    }

    /// The world position of the motors, physical (the leveling stage of [world_to_space] applied:
    /// the height of the bed under the tool added to the logical Z): where the tool physically is in
    /// the frame. The logical position without the mesh (or with it not applied)
    #[cfg(feature = "with-mesh-leveling")]
    pub fn physical_world(&self) -> TVector<Real> {
        super::bed_mesh::level(&self.world_pos)
    }

    /// The position whose motors are at the physical world position `physical` (see
    /// [Self::physical_world]), completing it with this one: its logical Z follows the leveling
    /// (the homing finds where the motors physically are)
    #[cfg(feature = "with-mesh-leveling")]
    pub fn complete_from_physical(&self, physical: &TVector<Real>) -> Self {
        let mut world = self.physical_world();
        world.assign_if_set(CoordSel::motion_relevant_axis(), physical);
        self.complete_and_project(&super::bed_mesh::unlevel(&world))
    }

    /// The same motors, their logical position projected again ([space_to_world]): after a change of
    /// the leveling (the mesh, its fade height, applied or not), which moves the logical Z of the
    /// motors, never the motors
    #[cfg(feature = "with-mesh-leveling")]
    pub fn reprojected(&self) -> Self {
        let mut position = *self;
        if self.is_set {
            position.update_from_space_coordinates(&self.space_pos);
        }
        position
    }
}

impl Default for Position {
    fn default() -> Self {
        Self::new()
    }
}

/// Wraps the actual motion status
pub struct MotionStatus {
    cfg: hwa::StaticSyncController<hwa::types::MotionStatusMutexStrategy>,
}

impl MotionStatus {
    pub fn new(cfg: hwa::StaticSyncController<hwa::types::MotionStatusMutexStrategy>) -> Self {
        Self { cfg }
    }

    pub fn set_absolute_positioning(&self, absolute_is_set: bool) {
        self.cfg.apply_mut(|m| {
            m.absolute_positioning = absolute_is_set;
        });
    }

    /// Update last planned position. E is always ignored (So far, only relative E moves are implemented)
    pub fn update_last_planned_position(&self, _order_num: u32, updated_position: &Position) {
        self.cfg.apply_mut(|m| {
            hwa::debug!(
                "[MotionStatus] order_num:{:?} going to update current position: [{:?}] [{:?}]",
                _order_num,
                updated_position.world_pos,
                updated_position.space_pos,
            );
            m.last_planned_position.upsert(updated_position);
            #[cfg(feature = "debug-motion")]
            hwa::info!(
                "[MotionStatus] order_num:{:?} Last planned position updated to world: [{:?}] {}",
                _order_num,
                m.last_planned_position.world_pos,
                Contract::WORLD_UNIT_MAGNITUDE,
            );
            #[cfg(feature = "debug-motion")]
            hwa::info!(
                "[MotionStatus] order_num:{:?} Last planned position updated to space: [{:#?}] {}",
                _order_num,
                m.last_planned_position.space_pos,
                Contract::SPACE_UNIT_MAGNITUDE,
            );
        });
    }

    /// Update current position. E is always ignored (So far, only relative E moves are implemented)
    pub fn update_current_position(&self, _order_num: u32, updated_position: &Position) {
        self.cfg.apply_mut(|m| {
            hwa::debug!(
                "[MotionStatus] order_num:{:?} going to update current position: [{:?}] [{:?}]",
                _order_num,
                updated_position.world_pos,
                updated_position.space_pos,
            );
            m.current_position.upsert(updated_position);
            #[cfg(feature = "grbl-compat")]
            {
                m.along = None;
            }
            #[cfg(feature = "debug-motion")]
            hwa::info!(
                "[MotionStatus] order_num:{:?} Current position updated to world: [{:?}] {}",
                _order_num,
                m.current_position.world_pos,
                Contract::WORLD_UNIT_MAGNITUDE,
            );
            #[cfg(feature = "debug-motion")]
            hwa::info!(
                "[MotionStatus] order_num:{:?} Current position updated to space: [{:#?}] {}",
                _order_num,
                m.current_position.space_pos,
                Contract::SPACE_UNIT_MAGNITUDE,
            );
        });
    }

    /// The motors moved `displacement` (space units) at rest, out of the queue: the current position
    /// follows, and the last planned one too unless a move was planned meanwhile (that move starts
    /// by correcting it, as any deviation)
    #[cfg(all(feature = "with-homing", feature = "with-trinamic"))]
    pub fn displace_at_rest(&self, displacement: &TVector<Real>) {
        let from = self.get_current_position();
        let mut space = from.space_pos;
        displacement.foreach_values(|coord, d| {
            if let Some(p) = space.get_coord(coord) {
                space.set_coord(coord, Some(p + *d));
            }
        });
        let mut to = from;
        to.update_from_space_coordinates(&space);
        self.update_current_position(0, &to);
        self.cfg.apply_mut(|m| {
            let mut is_planned_here = true;
            displacement.foreach_values(|coord, d| {
                let planned = m.last_planned_position.space_pos.get_coord(coord);
                let at = from.space_pos.get_coord(coord);
                // Closer to where it was than the displacement (a step at least)
                is_planned_here &= matches!((planned, at), (Some(p), Some(a)) if (p - a).abs() < d.abs());
            });
            if is_planned_here {
                m.last_planned_position.upsert(&to);
            }
        });
    }

    /// Get a copy of the last planned position.
    ///
    /// Returns the last planned position in world and (work)space units in a tuple
    pub fn get_last_planned_position(&self) -> Position {
        self.cfg.apply(|m| m.last_planned_position)
    }

    /// Get a copy of the current real position
    pub fn get_current_position(&self) -> Position {
        self.cfg.apply(|m| m.current_position)
    }

    /// The move being executed is `distance` from its start (native coordinates), in its direction: see
    /// [Self::get_live_position]. Until the current position is updated, at its end
    #[cfg(feature = "grbl-compat")]
    pub fn set_along(&self, start: &TVector<Real>, direction: &TVector<Real>, distance: Real) {
        self.cfg.apply_mut(|m| m.along = Some((*start, *direction, distance)));
    }

    /// Where the head is, also along a move (the current position is only updated at its end): ahead of
    /// the motors by the step windows queued, a few tens of ms at most
    #[cfg(feature = "grbl-compat")]
    pub fn get_live_position(&self) -> Position {
        let (mut position, along) = self.cfg.apply(|m| (m.current_position, m.along));
        if let Some((start, direction, distance)) = along {
            let known = position.is_set;
            position.update_from_space_coordinates(&(start + direction * distance));
            position.is_set &= known;
        }
        position
    }

    pub fn is_absolute_positioning(&self) -> bool {
        self.cfg.apply(|m| m.absolute_positioning)
    }

    /// Selects the plane of the arcs (G17/G18/G19)
    pub fn set_plane(&self, plane: super::Plane) {
        self.cfg.apply_mut(|m| m.plane = plane);
    }

    /// The plane of the arcs (G17/G18/G19)
    pub fn get_plane(&self) -> super::Plane {
        self.cfg.apply(|m| m.plane)
    }

    /// Sets the extruder positioning mode (M82: absolute, M83: relative)
    pub fn set_relative_extrusion(&self, relative: bool) {
        self.cfg.apply_mut(|m| m.relative_extrusion = relative);
    }

    pub fn is_relative_extrusion(&self) -> bool {
        self.cfg.apply(|m| m.relative_extrusion)
    }

    /// Whether E words must be interpreted as relative displacements.
    ///
    /// As in Marlin, E is relative when either G91 (all axis relative) or M83 is in effect.
    pub fn is_e_relative(&self) -> bool {
        self.cfg
            .apply(|m| !m.absolute_positioning || m.relative_extrusion)
    }

    /// The last planned logical position of the extruder in world units (affected by G92 E)
    pub fn get_logical_e(&self) -> Real {
        self.cfg.apply(|m| m.logical_e_wu)
    }

    pub fn set_logical_e(&self, e: Real) {
        self.cfg.apply_mut(|m| m.logical_e_wu = e);
    }

    /// The modal feed rate in world units per second (last `F` word received)
    pub fn get_feed_rate(&self) -> Option<Real> {
        self.cfg.apply(|m| m.feed_rate_wu_s)
    }

    pub fn set_feed_rate(&self, feed_rate_wu_s: Real) {
        self.cfg.apply_mut(|m| m.feed_rate_wu_s = Some(feed_rate_wu_s));
    }

    /// No modal feed rate, as at the start: the moves without `F` take the default travel speed
    /// until an `F` is received (a new job of the plotting tools, `s_plot` and `laser_plot`)
    #[allow(unused)]
    pub fn reset_feed_rate(&self) {
        self.cfg.apply_mut(|m| m.feed_rate_wu_s = None);
    }

    /// Whether the filament is retracted by the firmware (G10, until G11)
    #[cfg(feature = "with-firmware-retraction")]
    pub fn is_retracted(&self) -> bool {
        self.cfg.apply(|m| m.retracted.is_some())
    }

    /// What the firmware retraction in effect took (G10), recovered by G11
    #[cfg(feature = "with-firmware-retraction")]
    pub fn get_retracted(&self) -> Option<Retracted> {
        self.cfg.apply(|m| m.retracted)
    }

    #[cfg(feature = "with-firmware-retraction")]
    pub fn set_retracted(&self, retracted: Option<Retracted>) {
        self.cfg.apply_mut(|m| m.retracted = retracted);
    }

    /// The Z lift of the firmware retraction in effect (world units, `M207 Z`): the planned
    /// position includes it, the Z of the G-code does not. Zero while not retracted
    pub fn get_lift(&self) -> Real {
        #[cfg(feature = "with-firmware-retraction")]
        return self.cfg.apply(|m| m.retracted.map_or(hwa::math::ZERO, |r| r.z_hop));
        #[cfg(not(feature = "with-firmware-retraction"))]
        hwa::math::ZERO
    }

    /// Nothing left to lower by the recover (G11), the filament still retracted: the nozzle is
    /// where it is known to be (homed, stopped), not a lift above the Z of the G-code
    pub fn forget_lift(&self) {
        #[cfg(feature = "with-firmware-retraction")]
        self.cfg.apply_mut(|m| m.forget_lift());
    }

    /// Marks the position as unknown, so that homing is required before any move. The firmware
    /// retraction is kept, as Marlin: the filament is still retracted (only G10/G11 change it).
    /// Not its Z lift, which goes with the position (see [Self::forget_lift])
    pub fn invalidate_position(&self) {
        self.cfg.apply_mut(|m| {
            #[cfg(feature = "with-firmware-retraction")]
            m.forget_lift();
            m.last_planned_position.is_set = false;
            m.current_position.is_set = false;
            m.homed_axes = CoordSel::empty();
        });
    }

    /// Marks the position as not (completely) known, keeping the axes already homed: a homing of
    /// some axes while others are still unknown (e.g. `G28 X Y` before Z is homed). Homing is
    /// required before any move
    pub fn set_position_unknown(&self) {
        self.cfg.apply_mut(|m| {
            #[cfg(feature = "with-firmware-retraction")]
            m.forget_lift();
            m.last_planned_position.is_set = false;
            m.current_position.is_set = false;
        });
    }

    /// The axes whose position comes from a homing (the end-stops are where the machine bounds
    /// say), see [hwa::controllers::HomingPlan]
    pub fn set_homed_axes(&self, axes: CoordSel) {
        self.cfg.apply_mut(|m| m.homed_axes = axes);
    }

    pub fn homed_axes(&self) -> CoordSel {
        self.cfg.apply(|m| m.homed_axes)
    }

    /// Every axis found by the homing is homed
    pub fn is_homed(&self) -> bool {
        let axes = self.homed_axes();
        !axes.is_empty() && axes.contains(hwa::controllers::HomingPlan::homing_axes())
    }

    /// Soft end-stops (M211 S): moves are clipped to the travel of the axes once homed
    pub fn set_soft_endstops(&self, enabled: bool) {
        self.cfg.apply_mut(|m| m.soft_endstops = enabled);
    }

    pub fn soft_endstops(&self) -> bool {
        self.cfg.apply(|m| m.soft_endstops)
    }
}

impl Clone for MotionStatus {
    fn clone(&self) -> Self {
        MotionStatus::new(self.cfg.clone())
    }
}

/// What a firmware retraction (G10) took, as Marlin's: the recover (G11) gives it back, whatever
/// M207 says by then
#[cfg(feature = "with-firmware-retraction")]
#[derive(Clone, Copy, Debug)]
pub struct Retracted {
    /// The filament length retracted (world units)
    pub length: Real,
    /// The Z lift (world units) the nozzle is above the Z of the G-code: every absolute Z
    /// commanded meanwhile keeps it (see `MotionQueue::lift_z`), the recover takes it back
    pub z_hop: Real,
}

/// Represents the motion status with optional real and planned positions,
/// absolute positioning flag, and an optional laser flag when the `with-laser-or-spindle` feature is enabled.
pub struct MotionStatusContent {
    /// Last recorded real position in World Units and (Work)Space Units. See [Position]
    pub current_position: Position,
    /// Along the move being executed: its start, its direction (native) and the distance done
    #[cfg(feature = "grbl-compat")]
    pub along: Option<(TVector<Real>, TVector<Real>, Real)>,
    /// Last planned position in World Units and (Work)Space Units. See [Position]
    pub last_planned_position: Position,
    /// Flag indicating if absolute positioning is enabled.
    pub absolute_positioning: bool,
    /// Flag indicating if E words are relative (M83) regardless of G90
    pub relative_extrusion: bool,
    /// Logical extruder position in world units
    pub logical_e_wu: Real,
    /// Modal feed rate in world units per second
    pub feed_rate_wu_s: Option<Real>,
    /// The firmware retraction in effect (G10), recovered by G11
    #[cfg(feature = "with-firmware-retraction")]
    pub retracted: Option<Retracted>,
    /// The axes whose position comes from a homing
    pub homed_axes: CoordSel,
    /// Soft end-stops enabled (M211)
    pub soft_endstops: bool,
    /// The plane of the arcs (G17/G18/G19)
    pub plane: super::Plane,
    /// Flag indicating if the laser is enabled (only present when the `with-laser-or-spindle` feature is enabled).
    #[cfg(feature = "with-laser-or-spindle")]
    #[allow(unused)]
    pub laser: bool,
}

impl MotionStatusContent {
    /// Creates a new `MotionStatus` with default values.
    ///
    /// # Returns
    ///
    /// A new instance of `MotionStatus` with `last_real_pos` and `last_planned_pos` set to `None`,
    /// `absolute_positioning` set to `true`, and `laser` set to `false` when the `with-laser-or-spindle` feature is enabled.
    pub const fn new() -> Self {
        Self {
            current_position: Position::new(),
            #[cfg(feature = "grbl-compat")]
            along: None,
            last_planned_position: Position::new(),
            absolute_positioning: true,
            relative_extrusion: false,
            logical_e_wu: Real::zero(),
            feed_rate_wu_s: None,
            #[cfg(feature = "with-firmware-retraction")]
            retracted: None,
            homed_axes: CoordSel::empty(),
            soft_endstops: true,
            plane: super::Plane::XY,
            #[cfg(feature = "with-laser-or-spindle")]
            laser: false,
        }
    }

    /// See [MotionStatus::forget_lift]
    #[cfg(feature = "with-firmware-retraction")]
    fn forget_lift(&mut self) {
        if let Some(r) = self.retracted.as_mut() {
            r.z_hop = hwa::math::ZERO;
        }
    }
}

impl Default for MotionStatusContent {
    fn default() -> Self {
        Self::new()
    }
}
