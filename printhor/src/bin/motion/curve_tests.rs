//! The segments of the curves (`G2`/`G3`, `G5`): on the curve, within its chordal tolerance, and long only
//! where they do not slow it down
use super::park_tests::machine;
use crate::hwa;
use crate::processing::{ARC, BEZIER, GCodeCmd, GCodeValue};
use hwa::CoordSel;
use hwa::controllers::ExecPlan;
use hwa::math::Real;

const START: f64 = 100.0;

fn real(v: f64) -> Real {
    Real::from_f32(v as f32)
}

/// The points a curve goes through, planned from (100, 100) to `end`, and the chordal tolerance
async fn points(curve: GCodeValue, end: (f64, f64)) -> (Vec<(f64, f64)>, f64) {
    let (planner, bus) = machine(hwa::make_vector_real!(x = 350.0, y = 350.0), 300.0).await;
    planner.motion_config().set_corner_speed_change(real(7.0));
    let start = hwa::controllers::Position::new_with_world_projection(&hwa::make_vector_real!(
        x = 100.0,
        y = 100.0,
        z = 1.0
    ));
    planner.motion_status().update_last_planned_position(0, &start);
    let gcode = GCodeCmd::new(1, None, curve);
    // Taken while it is planned: it may not fit in the queue
    let take = async {
        let mut points = vec![(START, START)];
        while points.last().is_none_or(|p| (p.0 - end.0).hypot(p.1 - end.1) > 1e-3) {
            let ExecPlan::Segment(segment, _, _) = planner.next_plan(&bus).await else {
                panic!("only moves")
            };
            let at = |axis| segment.dest_world_pos.get_coord(axis).expect("a coordinate").to_f64();
            points.push((at(CoordSel::X), at(CoordSel::Y)));
            planner.consume_current_plan(&bus).await;
        }
        points
    };
    let plan = planner.plan(hwa::CommChannel::Internal, &gcode, true, &bus);
    let (planned, points) = embassy_futures::join::join(plan, take).await;
    assert!(planned.is_ok());
    assert_eq!(planner.num_queued().await, 0, "the curve ends at its target");
    (points, planner.chord_tolerance().to_f64())
}

fn longest(points: &[(f64, f64)]) -> f64 {
    points.windows(2).map(|p| (p[1].0 - p[0].0).hypot(p[1].1 - p[0].1)).fold(0.0, f64::max)
}

/// An arc of 10 mm of radius `radius`, counter-clockwise, centered at (100 + radius, 100)
fn arc(radius: f64, f: f64) -> (GCodeValue, (f64, f64)) {
    let angle = 10.0 / radius;
    let end = (START + radius - radius * angle.cos(), START - radius * angle.sin());
    let mut arc = ARC::new();
    (arc.i, arc.j) = (Some(real(radius)), Some(real(0.0)));
    (arc.coords.x, arc.coords.y, arc.coords.f) = (Some(real(end.0)), Some(real(end.1)), Some(real(f * 60.0)));
    (GCodeValue::G3(arc), end)
}

#[futures_test::test]
async fn the_segments_of_an_arc_follow_it_within_the_tolerance() {
    for (radius, f) in [(5.0, 30.0), (40.0, 30.0), (90.0, 30.0), (40.0, 300.0)] {
        let (curve, end) = arc(radius, f);
        let (points, tolerance) = points(curve, end).await;
        for p in &points {
            let off = ((p.0 - START - radius).hypot(p.1 - START) - radius).abs();
            assert!(off < 2e-3, "R{radius}: {p:?} is {off} mm off the arc");
        }
        let chord = longest(&points);
        let sagitta = chord * chord / (8.0 * radius);
        assert!(sagitta < tolerance * 1.05, "R{radius}: {sagitta} mm between the arc and a segment");
    }
}

#[futures_test::test]
async fn the_segments_of_an_arc_are_long_only_where_they_do_not_slow_it_down() {
    let (curve, end) = arc(90.0, 30.0);
    let (slow, tolerance) = points(curve, end).await;
    // As the tolerance lets, longer than 1 mm
    let allowed = (8.0 * 90.0 * tolerance).sqrt().min(5.0);
    assert!(longest(&slow) > 1.2 && longest(&slow) <= allowed * 1.01, "{}", longest(&slow));
    // 300 mm/s on R40: a junction lets the speed through with 7·40/300 mm at most
    let (curve, end) = arc(40.0, 300.0);
    let (fast, _) = points(curve, end).await;
    assert!(longest(&fast) <= 1.01, "{}", longest(&fast));
}

#[futures_test::test]
async fn the_segments_of_a_spline_go_through_its_points() {
    let p = [(0.0, 0.0), (4.0, 3.0), (6.0, -3.0), (10.0, 2.0)];
    for f in [30.0, 300.0] {
        let mut curve = BEZIER::new();
        (curve.i, curve.j) = (Some(real(p[1].0)), Some(real(p[1].1)));
        (curve.p, curve.q) = (Some(real(p[2].0 - p[3].0)), Some(real(p[2].1 - p[3].1)));
        (curve.coords.x, curve.coords.y) = (Some(real(START + p[3].0)), Some(real(START + p[3].1)));
        curve.coords.f = Some(real(f * 60.0));
        let (points, _) = points(GCodeValue::G5(curve), (START + p[3].0, START + p[3].1)).await;
        let n = (points.len() - 1) as f64;
        for (k, at) in points.iter().enumerate() {
            let t = k as f64 / n;
            let u = 1.0 - t;
            let b = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t];
            let x: f64 = START + b.iter().zip(p).map(|(b, p)| b * p.0).sum::<f64>();
            let y: f64 = START + b.iter().zip(p).map(|(b, p)| b * p.1).sum::<f64>();
            assert!((at.0 - x).hypot(at.1 - y) < 2e-3, "{k}/{n}: {at:?}, not {:?}", (x, y));
        }
    }
}
