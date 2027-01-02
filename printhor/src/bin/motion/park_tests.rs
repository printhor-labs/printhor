//! The park after a homing (`G28`, and the one after a bed probing, `G29`): a planned rapid move of
//! X and Y to the start of their travel at the default travel speed (`DEFAULT_TRAVEL_SPEED_PS`),
//! never above the maximum speed of an axis (`M203`), with the maximum acceleration and jerk of the
//! axes (`M201`, `M800`) or the travel acceleration (`M204 T`). The slicers give their travels an
//! `F`: the park may be the fastest move a machine makes.
//!
//! Planned by the motion planner (its queue, [MotionQueue]: the planner without the hardware), as
//! `G28` plans it right behind the homing, from where the homing ends.
use crate::hwa;
use hwa::HwiContract;
use hwa::controllers::{self, ExecPlan, MotionQueue, Segment};
use hwa::math::{Real, TVector};

fn leak<T>(x: T) -> &'static T {
    Box::leak(Box::new(x))
}

/// The planner of a machine with the limits of a P3Steel (80 steps/mm on X and Y), its maximum
/// speeds those of `max_speed` and its travel speed `travel` (mm/s), and its event bus
pub(super) async fn machine(max_speed: TVector<Real>, travel: f32) -> (MotionQueue, hwa::types::EventBus) {
    type EventBusStrategy = <hwa::Contract as HwiContract>::EventBusMutexStrategy;
    let event_bus: hwa::types::EventBus = hwa::GenericEventBus::new(hwa::StaticAsyncController::new(
        EventBusStrategy::new(leak(hwa::AsyncMutex::new(hwa::EventBusChannelController::new(leak(
            hwa::EventBusPubSubType::new(),
        ))))),
    ));
    let defer_channel = hwa::types::DeferChannel::new(leak(hwa::DeferChannelChannelType::new()));
    let motion_config = controllers::MotionConfig::new(hwa::StaticSyncController::new(
        hwa::types::MotionConfigMutexStrategy::new(leak(hwa::SyncMutex::new(core::cell::RefCell::new(
            controllers::MotionConfigContent::new(),
        )))),
    ));
    let motion_status = controllers::MotionStatus::new(hwa::StaticSyncController::new(
        hwa::types::MotionStatusMutexStrategy::new(leak(hwa::SyncMutex::new(core::cell::RefCell::new(
            controllers::MotionStatusContent::new(),
        )))),
    ));
    let queue = MotionQueue::new_detached(defer_channel, motion_config, motion_status);
    let cfg = queue.motion_config();
    cfg.set_max_speed(max_speed);
    cfg.set_max_accel(hwa::make_vector_real!(x = 3000.0, y = 3000.0, z = 500.0));
    cfg.set_max_jerk(hwa::make_vector_real!(x = 40000.0, y = 40000.0, z = 20000.0));
    cfg.set_default_travel_speed(Real::from_f32(travel));
    cfg.set_space_units_per_world_unit(hwa::make_vector_real!(x = 10.0, y = 10.0, z = 50.0));
    cfg.set_micro_steps_per_axis(hwa::make_vector!(x = 8, y = 8, z = 8));
    cfg.set_world_center(hwa::make_vector_real!(x = 110.0, y = 110.0, z = 110.0));
    cfg.set_world_size(hwa::make_vector_real!(x = 220.0, y = 220.0, z = 220.0));
    cfg.set_flow_rate(100);
    cfg.set_speed_rate(100);
    cfg.compute_min_speed();
    queue.start(&event_bus).await;
    (queue, event_bus)
}

/// The park `G28` plans behind the full homing, from where the homing ends (the safe homing point,
/// Z at the clearance), as it is executed, and the length of the path of the head (world units)
async fn homing_park(queue: &MotionQueue, event_bus: &hwa::types::EventBus) -> (Segment, f64) {
    let cfg = queue.motion_config();
    let plan = queue.plan_homing(hwa::CoordSel::empty()).expect("the full homing is always planned");
    let park = plan.park.expect("the full homing parks X and Y");
    let end = controllers::Position::new_with_world_projection(&cfg.logical_from_native(&plan.end));
    queue.motion_status().update_last_planned_position(0, &end);
    queue.motion_status().update_current_position(0, &end);
    let planned = queue
        .plan_park(hwa::CommChannel::Internal, &cfg.logical_from_native(&park), event_bus, 1, None)
        .await;
    assert!(planned.is_ok(), "the park is planned");
    let segment = match queue.next_plan(event_bus).await {
        ExecPlan::Segment(segment, _, _) => segment,
        _ => panic!("the park is a move"),
    };
    // As executed: the queue moves on to the next entry
    queue.consume_current_plan(event_bus).await;
    let along = |coord| match (segment.dest_world_pos.get_coord(coord), end.world_pos.get_coord(coord)) {
        (Some(to), Some(from)) => (to - from).to_f64(),
        _ => 0.0,
    };
    let head = along(hwa::CoordSel::X).hypot(along(hwa::CoordSel::Y));
    (segment, head)
}

/// A speed or an acceleration of the park as the planner gives it (along the path of the motors)
/// along the path of the head (`head`: its length). The same on a Cartesian machine; on a Core-XY
/// the path of the motors is √2 times that of the head (`A = X + Y`, `B = X − Y`)
fn of_the_head(park: &Segment, head: f64, x: Real) -> f64 {
    x.to_f64() * head / park.displacement_su.to_f64()
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-3 * b.abs().max(1.0)
}

/// The travel speed, below the maxima of the axes: the park runs at it, X and Y together along
/// the path of the head, with the maximum acceleration and jerk of the motors (the travel
/// acceleration, `M204 T`, of the head, when set)
#[futures_test::test]
async fn the_park_runs_at_the_travel_speed() {
    // 450 mm/s on X and Y, a travel speed of 300 mm/s. Also within the motors of a Core-XY, whose
    // motor A alone runs the diagonal park, √2 times as fast as the head (424 mm/s): at 350 mm/s
    // the head was limited to 247 (see `the_park_never_runs_an_axis_above_its_maximum`)
    let (queue, event_bus) = machine(hwa::make_vector_real!(x = 450.0, y = 450.0, z = 100.0), 300.0).await;
    let (park, head) = homing_park(&queue, &event_bus).await;
    let c = park.constraints;
    let speed = of_the_head(&park, head, c.v_max);
    assert!(close(speed, 300.0), "the park at the travel speed: {speed} mm/s ({:?} of the motors)", c.v_max);
    assert!(close(c.a_max.to_f64(), 3000.0), "the maximum acceleration: {:?}", c.a_max);
    assert!(close(c.j_max.to_f64(), 40000.0), "the maximum jerk: {:?}", c.j_max);
    // X and Y only: Z stays at the clearance the homing left
    let dest = park.dest_world_pos;
    assert!(dest.z.is_none(), "Z does not move: {dest:?}");
    // The travel acceleration (M204 T) limits it, as any travel (along the path of the head)
    queue.motion_config().set_travel_accel(Some(Real::from_f32(1500.0)));
    let (park, head) = homing_park(&queue, &event_bus).await;
    let accel = of_the_head(&park, head, park.constraints.a_max);
    assert!(close(accel, 1500.0), "M204 T: {accel} mm/s² ({:?} of the motors)", park.constraints.a_max);
}

/// The travel speed above the maximum of an axis: never faster than that axis along the path
#[futures_test::test]
async fn the_park_never_runs_an_axis_above_its_maximum() {
    let (queue, event_bus) = machine(hwa::make_vector_real!(x = 100.0, y = 100.0, z = 10.0), 300.0).await;
    let (park, _) = homing_park(&queue, &event_bus).await;
    let u = park.unit_vector_dir.abs();
    let v = park.constraints.v_max.to_f64();
    for (axis, max) in [(u.x, 100.0), (u.y, 100.0)] {
        let along = axis.map_or(0.0, |u| u.to_f64() * v);
        assert!(along <= max * (1.0 + 1e-6), "{along} mm/s above {max}");
    }
    assert!((100.0..300.0).contains(&v), "capped by the slower axis along the diagonal: {v}");
}
